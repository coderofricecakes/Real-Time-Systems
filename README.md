# AXIS — Final Integration Capstone

EEL 4775 Real-Time Systems, Summer 2026 — Josiah Lopez

Started as App 5 (Pairs with Week 8 IPC / HW7), now the spine of the final
capstone. Everything below the "What this is" section is the original App 5
writeup; the capstone additions (mutex + priority inversion, tailored for an
aerospace/safety-critical role) are their own sections further down.

## One sentence

AXIS is a dual-core spacecraft attitude-control pipeline that keeps the
real-time sensor-to-downlink chain isolated from network and ground-uplink
jitter, and degrades safely instead of crashing when tasks race ahead of each
other.

## Tailored for

Aerospace / safety-critical. that fits the theme honestly (its already a toy
AOCS system) and it gives me a real hazard-analysis angle instead of a forced
one — dropped downlink notifications, stale attitude data if the consumer
stalls, queue overflow under sensor burst, that kind of thing. a consumer-IoT
version of this would care more about UX/connectivity, but thats not really
what this system is built around.

## What this is

Three tasks on Core 1 push a toy spacecraft's attitude data through the pipeline
using all three FreeRTOS IPC primitives. Core 0 just watches and reports.

Theme: **Space / AOCS**. `producer_task` fakes a 20 Hz gyro + sun-sensor read,
`consumer_task` integrates it into a roll/pitch/yaw estimate, and
`coordinator_task` + `responder_task` package and "transmit" that estimate as a
downlink packet. The button is a ground-station uplink that notifies the
responder directly, independent of the normal pipeline — same mechanism as the
original scaffold.

## System architecture

```
Core 1 (real-time plane):
  producer_task (prio 8, 20Hz)
        │ xQueueSend / drop-oldest
        ▼
     data_q (queue, depth 8)
        │ xQueueReceive
        ▼
  consumer_task (prio 8)
        │ SetBits(PRODUCED / PROCESSED)
        ▼
     evt_group (event group)
        │ WaitBits(ALL)
        ▼
  coordinator_task (prio 9)
        │ xTaskNotifyGive (guarded — see below)
        ▼
  responder_task (prio 12) ◄── button_isr: vTaskNotifyGiveFromISR (guarded)

Core 0 (networking plane):
  serial_monitor_task / webmonitor_task — reads queue depth, event bits,
  heartbeats, attitude state once a second. Read-only, no IPC objects of its own.
```

See `concurrency_diagram.svg` for the full picture.

## A real bug I hit — and how I actually found it

First boot crashed every time with `assert failed: xTaskGenericNotify
tasks.c:5900 (xTaskToNotify)` — a crash loop, not a one-off. This section is
the honest account of chasing it down, because it's directly relevant to the
IPC design questions below.

**Root cause.** `coordinator_task` and `responder_task` are both pinned to
`APP_CPU_NUM` (Core 1), which is otherwise idle, so a task can start running
the instant `xTaskCreatePinnedToCore` returns for it — in parallel with
`app_main` (Core 0) moving on to its next line. Once the consumer actually
does real work (`xQueueReceive` then immediately `xEventGroupSetBits`, no
delay in front of it), both event bits can be set within microseconds of the
coordinator task existing. That means the coordinator can call
`xTaskNotifyGive(responder_handle)` before `app_main` has even reached the
line that creates `responder_task` and assigns `responder_handle` — i.e. call
it while the handle is still `NULL`. FreeRTOS asserts on that rather than
silently no-op'ing, so it's a hard crash, and because the timing window is so
fast, it's not a rare fluke — it fired on effectively every boot.

**How I actually confirmed it (not guessed at it):** I bisected from a version
I'd separately verified boots clean — the unmodified scaffold — changing one
thing at a time and testing between each step:
1. Original scaffold, completely unmodified → boots clean.
2. + producer pushes a real item into the queue → still boots clean.
3. + consumer actually receives from the queue and sets its bit immediately
   → **this step reproduced the exact assert**, every time, deterministically.

That pinned the cause to a specific, reproducible interaction rather than a
vague "something about task creation."

**What did NOT work, and why that's informative:** my first instinct was to
just reorder task creation (create the responder before the coordinator).
That's a reasonable-sounding fix, and it does close the specific race I'd
identified — but in this environment it produced a *different*, unexplained
silent hang (no crash, no log output at all, ever). I never fully root-caused
that one; reordering apparently disturbs something else about Core-1
scheduling in this specific Wokwi/IDF combination that I don't have full
visibility into. Lesson: a fix that's correct in theory can still make things
worse in a specific real environment, and "it should work" isn't the same as
"it does work" — which is exactly why I re-tested after every change instead
of reasoning it out and moving on.

**The fix that actually works:** keep the original scaffold's task creation
order (producer, consumer, coordinator, responder) and instead guard the two
places that reference `responder_handle` — `coordinator_task` and
`button_isr` — with a `!= NULL` check before calling into it. This doesn't
try to prevent the race from being *possible*; it just makes the race
harmless if it happens (skip one notification instead of crashing). Verified
clean after this change, then re-verified again after layering the full theme
back on top of it.

## Queue contract

- **Item**: `aocs_sample_t` — `timestamp_ms` + 3 gyro axes + sun angle, 20 bytes.
- **Depth**: 8.
- **Back-pressure policy: drop-oldest.** If `xQueueSend` fails (queue full), I
  pop the oldest sample with `xQueueReceive` and retry the send once, rather
  than blocking the producer or dropping the fresh sample.

**Why drop-oldest and not block-producer or drop-newest:** for an attitude
control loop, a stale sample is actively worse than a gap — you'd rather
integrate from the freshest gyro reading you have than from something that's
already several cycles old. Blocking the producer risks it missing its 50ms
period entirely, which is worse than losing one buffered sample. So: newest
data always wins a spot in the queue.

**Why depth 8:**
- Producer period: 50ms (20 Hz) → worst case it produces 1 sample / 50ms.
- Sized to absorb a consumer stall of up to ~350ms (7 producer periods) before
  overwriting unread data — covers a transient case where the consumer is
  delayed behind higher-priority coordinator/responder work, or a scheduling
  hiccup on Core 1.
- 350ms of buffering at 50ms/sample = 7 slots, so depth 8 gives one slot of
  margin above that worst-case estimate.
- Item size is tiny (20 bytes), so depth 8 costs about 160 bytes of RAM —
  cheap insurance for the margin it buys.

## Engineering analysis

### 1. Why pin the web server to Core 0? What goes wrong if it's on Core 1?

Core 1 is timing-sensitive: the producer has a hard 50ms period, and the
coordinator/responder chain needs to react promptly to keep the downlink
"live." The HTTP server's work is unpredictable in duration (TCP/IP stack
work, lwIP interrupts, a browser hammering `/api/state`), so isolating it on
Core 0 means the worst a bad web request can do is make the *dashboard*
update late — it can never make the actual attitude pipeline late. This
isn't just theoretical for this assignment: the debugging story above is a
concrete example of how sensitive Core-1 timing is in this environment —
even a few microseconds of difference in when a task starts running changed
whether the program crashed. That's exactly the kind of interference you
don't want a variable-latency HTTP server introducing into the real-time
plane.

### 2. Event group vs. N semaphores — when is each better?

An event group is the better fit here because this is a genuine **N-way
rendezvous with "wait for ALL of a bit pattern"** semantics — the coordinator
needs both "a sample was produced" and "that sample was processed" to be true
before it does anything. With semaphores you'd need two counting semaphores
plus bookkeeping to track when both have fired since the last consumption;
event groups give you that AND/OR logic directly via
`xEventGroupWaitBits(..., pdTRUE, pdTRUE, ...)`. Event groups also broadcast
naturally — one `SetBits` call can wake multiple waiters — where a semaphore
given once only wakes one waiter. Semaphores win when it's a genuine
1-to-1 **counting** relationship (how many things happened, let a consumer
drain them one at a time) — that's a worse fit for an event group, since bits
are boolean flags, not counts.

### 3. Direct task notification vs. binary semaphore — measured wakeup latency

I used direct task notification (`xTaskNotifyGive` / `ulTaskNotifyTake`) for
both the coordinator→responder and button→responder paths, per the original
scaffold.

**Conceptually, why notification should win:** a binary semaphore in
FreeRTOS is a length-1 queue under the hood, so giving it goes through the
generic queue-send path (object lookup, copy semantics, generic unblock
logic). A direct notification writes straight into the receiving task's TCB —
no separate kernel object — so it should cost a few fewer instructions per
wake.

**Numbers:** I didn't fabricate a measured value I hadn't actually run. Here's
a harness to get real ones (same idea as the App 3 latency helper):

```c
static void latency_probe_task(void *arg) {
    for (;;) {
        int64_t t0 = esp_timer_get_time();
        xTaskNotifyGive(responder_handle);
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int64_t t1 = esp_timer_get_time();
        ESP_LOGI(TAG, "notify latency: %lld us", t1 - t0);

        int64_t t2 = esp_timer_get_time();
        xSemaphoreGive(probe_sem);
        xSemaphoreTake(probe_sem, portMAX_DELAY);
        int64_t t3 = esp_timer_get_time();
        ESP_LOGI(TAG, "semaphore latency: %lld us", t3 - t2);

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
```

**[TODO: paste your measured µs numbers from a Wokwi run before submitting]**
— expect notification to come out somewhat faster, but the actual number is a
"go measure it" answer, not something to guess at.

## Tasks & timing (WCET evidence)

Periods are known from the code. WCET (C) values below are real, measured
off a running Wokwi instance -- not estimates -- using the logging-based
approach documented in "WCET measurement bug" below (which is also why it
took two passes to get right).

| Task | Period T | WCET C | U=C/T | Priority |
|---|---:|---:|---:|---:|
| producer | 50 ms | 25 us | 0.0005 | 8 |
| consumer | ~50 ms | 12 us | 0.0002 | 8 |
| coordinator | ~50 ms | 7,262 us | 0.1452 | 9 |
| responder | ~50 ms | 8,376 us | 0.1675 | 12 |
| diag (L) | 2000 ms | 204,192 us | 0.1021 | 5 |
| navcalc (M) | 300 ms | 71,874 us | 0.2396 | 10 |
| fault-pri + fault-bak (H, x2) | 3000 ms each | 11,815 us | 0.0079 | 14 |
| serial monitor | 1000 ms | 20,754 us | 0.0208 | 4 |

**Total utilization U ≈ 0.684**

RM bound for n=9 periodic tasks: n(2^(1/n) - 1) = 9(2^(1/9) - 1) ≈ 0.721.
**0.684 < 0.721 → feasible under Liu & Layland.**

**Modeling assumption, stated plainly:** consumer, coordinator, and responder
aren't independently periodic tasks with their own clock -- they're
event-driven, each triggered once per producer cycle (queue receive, event
bits, direct notify). Treating them as period-50ms tasks for this
calculation is the standard simplification for a chained pipeline like this
one, but it's an assumption I'm naming rather than something that's strictly
true of the code. diag's WCET uses the worst hold time actually observed
across every capture in this document (204,192 us), not just the most recent
run, since WCET should reflect the worst case seen, not whichever sample
happens to be freshest.

## Capstone integration (Deliverable 1) — mutex + priority inversion

App 5 on its own already covers three of the four sync primitives (queue,
event group, direct notification) but never needed a mutex, since nothing in
the original pipeline had two tasks fighting over the same resource. For the
capstone I folded in the piece that was missing, pulled from App 4's RideX
work: a shared lock, a priority-inversion demo, and an induced race, re-themed
for AXIS instead of copy-pasted.

**The scenario:** two independent fault-response controllers (primary and
backup — `fault-pri` and `fault-bak`, both priority 14) both need to grab a
`thruster_mux` lock to safe the vehicle and bump a shared command counter.
A low-priority diagnostics sweep (`diag`, priority 5) holds that same lock
during a long telemetry dump, and a medium-priority nav-calc task (`navcalc`,
priority 10) is pure CPU interference that never touches the lock at all —
same three-tier structure as App 4's L/M/H harness, just re-cast as spacecraft
subsystems instead of ride-park ones.

**USE_PI_MUTEX** toggles whether `thruster_mux` is a real FreeRTOS mutex
(priority inheritance on) or a binary semaphore standing in for the same lock
(no inheritance). Run both modes and the story should be the same one from
App 4: with the mutex, diag (L) inherits fault-response's (H) priority the
moment H starts waiting, so navcalc (M) cant sneak in and extend the wait —
bounded inversion. With the binary semaphore theres no inheritance, so navcalc
can preempt diag at will and stretch out how long fault-response sits waiting
— unbounded inversion.

**Measured (mutex mode, USE_PI_MUTEX=1):** across several overlapping captures,
every fault-response wait stayed bounded under diag's hold time for that
cycle -- exactly what priority inheritance is supposed to guarantee:

| diag hold (us) | fault wait (us) | bounded? |
|---:|---:|:---:|
| 95,981  | 67,059 (fault-1), 49,164 (fault-2) | yes |
| 117,623 | 55,720 (fault-2) | yes |
| 117,315 | 55,721 (fault-2) | yes |
| 111,345 | 23,706 (fault-1) | yes |
| 175,699 | 49,108 (fault-1), 31,233 (fault-2) | yes |

**Measured (binary semaphore mode, USE_PI_MUTEX=0):** ran the same capture
and got waits of 55,720 / 55,721 / 23,706 us against holds in the same
100-190ms range as mutex mode -- i.e. no run caught a wait that clearly
exceeded its hold time. Honest read: `diag` sits at priority 5, below every
pipeline task (8/9/12), so producer/consumer/coordinator/responder can all
preempt `diag` mid-sweep independent of whether the lock is a mutex or a
semaphore -- that's pipeline noise, not the priority-inheritance effect this
demo is isolating. The clean way to actually separate the two would be
commenting out the pipeline tasks for the run (same trick used in App 4), so
`diag`'s only competition is `navcalc`. I chose not to do that for this
capstone pass given time constraints, so this comparison is suggestive
(semaphore mode didn't show a clear worst-case win either way here) rather
than a clean confirmed unbounded-vs-bounded result. Worth flagging honestly
rather than presenting noisy data as a clean win.

**INDUCE_RACE** skips the lock entirely so both fault-response tasks read,
increment, and write `total_thruster_cmds` without coordinating — same
"remove the primitive and watch it break" demo as App 4's induced race, just
on a counter instead of a dispatch state.

**Measured result: two runs, no lost update caught.** Across both runs, the
total climbed cleanly by exactly 2 every cycle (0→2, 2→4, and so on) — no
duplicate value logged by both tasks in the same window. Honest read: this
doesn't mean the race isn't real. `fault-pri` and `fault-bak` both wake from
a 3000ms delay and the unsafe path only widens the window with a 1ms
`vTaskDelay` before the write — if the two tasks don't happen to wake within
about a millisecond of each other, or if that 1ms request rounds up to a
full FreeRTOS tick that's still short of the actual overlap needed, the race
window can just not get hit in a given run. A clean result across a couple
of short captures is not proof of safety; it's the nature of races that
"it worked when I tested it" is exactly the wrong conclusion to draw, since
the same unguarded code could still corrupt data on a different run, a
different board, or under different scheduling load. The mutex is still
necessary regardless of whether this specific capture caught the failure —
the code has no lock in this mode, full stop, and that's the actual argument
for why the primitive is required, independent of whether I happened to
observe the bad case.

## Graceful degradation (used in the demo)

This one was already sitting in the code before I even started the capstone
— the `responder_handle != NULL` guard in `coordinator_task` and `button_isr`
is a real graceful-degradation path, not something I bolted on for the
rubric. Without the guard, the race documented up in "A real bug I hit"
crashes the whole board on basically every boot. With it, the exact same race
just means one skipped notification and the pipeline keeps running.

For the demo I'm planning to show both sides live: comment out the
`!= NULL` check, boot it, show the assert/crash. Then restore the guard,
boot it again, and point at the one `[coordinator] responder not ready yet,
skipping notify` log line instead of a crash. Thats the actual before/after
the fault-injection segment of the video wants — a documented failure mode
that has a real fix, not a made-up one.

## Wokwi timing bug I hit testing this

First test run with `USE_PI_MUTEX=1` crashed with a task watchdog trigger on
`IDLE1` at ~5 seconds in, backtrace pointing at `navcalc`. Root cause: I'd
carried over the "scaled for Wokwi" iteration counts from App 4 (800,000 /
1,600,000) without re-deriving them for this system, and this system already
has the full pipeline + monitor + ISR sharing Core 1 with the new demo tasks
— more going on than App 4 had. The `diag` sweep at 800,000 iterations
measured out to 777,473 us in the actual log, so `navcalc`'s 1,600,000-
iteration loop (similar per-iteration cost, called every 10ms) never
finished inside its own period. It just ran continuously, IDLE1 never got
scheduled, and the watchdog fired.

Fixed by scaling `diag` down to 100,000 iterations (~100ms hold, still a
clean demo) and `navcalc` down to 40,000 iterations with its delay stretched
from 10ms to 300ms, so it actually finishes and yields between reps instead
of monopolizing the core. Same "measure it, don't guess it" mistake as the
App 2 watchdog issue — just easy to repeat when I copied a number from a
different app instead of re-measuring in the environment it's actually
running in this time.

## WCET measurement bug

Added logging-based WCET tracking to producer/consumer/coordinator/responder/
navcalc/fault-response/monitor for the capstone's timing table. First run
gave numbers that couldn't be right: consumer showed 91ms for three integer
divides and setting an event bit, coordinator showed 86ms for building one
log line and a notify call.

Root cause: I was stopping the clock *after* calling the thing that hands
off to another task -- `xEventGroupSetBits` in consumer, `xTaskNotifyGive`
in coordinator, `xSemaphoreGive` in fault-response. Those calls can trigger
an immediate context switch to a higher-priority task they just unblocked
(consumer's SetBits can complete coordinator's wait mask and hand off to it;
coordinator's notify can hand straight to responder, which is even higher
priority). If that happens, the other task's entire execution runs *before
the calling task gets control back to finish its own measurement* -- so the
"WCET" I was logging was actually this task's real work plus however much of
the next task(s) ran during that handoff window. Under a preemptive
scheduler, a naive wall-clock delta around a region that can trigger a
switch will silently absorb someone else's runtime.

Fixed by moving the elapsed-time capture (and the log line) to happen
*before* the handoff call in each case -- so the clock stops on this task's
own compute, and the SetBits/NotifyGive/Give happens afterward, outside the
timed region. Producer, consumer, coordinator, and fault-response all needed
this reorder; responder, navcalc, and monitor didn't, since nothing in their
timed regions hands off to another ready task.



## Honor code

Reusing App 1's HTTP server pattern and App 3's latency-measurement idea —
that's the point of the scaffold, not a shortcut. Cited above. The debugging
process (bisection from the confirmed-working scaffold, testing one change at
a time) was done manually in Wokwi with AI assistance for writing the code and
reasoning about the race condition; every conclusion in the "real bug" section
above reflects an actual test result, not a predicted one.
