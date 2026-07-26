# AXIS demo video script

timed to the handout's segments. runs a little over 3:30 -- closer to 4:00 --
which is fine since the deliverable allows 3 to 5 minutes.

---

**[0:00-0:30] theme + system in one sentence**

"Hey, this is my final capstone for Real-Time Systems, EEE 4775 with Dr.
Sundaram. This is AXIS -- its a dual-core spacecraft attitude-control
pipeline, and the whole point of it is keeping the real-time sensor-to-
downlink chain isolated from network jitter, and making it degrade safely
instead of crashing when tasks race ahead of each other. It started as my
App 5 and became the spine for this whole capstone."

---

**[0:30-1:30] live demo**

"So heres it actually running." [switch to serial monitor or web dashboard]
"Core 1 is doing the real work -- a producer task fakes a 20Hz gyro and sun
sensor reading, pushes it into a queue, a consumer task integrates that into
a roll-pitch-yaw estimate, and a coordinator plus responder task package
that up and 'transmit' it as a downlink packet. You can see the sequence
number climbing, the heartbeats all incrementing together, queue depth
staying at zero because the consumer's keeping up fine. Core 0's just
watching -- either a serial log or this web dashboard -- and it never
touches anything on the real-time side."

---

**[1:30-2:30] architecture + task table walkthrough**

[point at the diagram] "So heres the layout. Everything on Core 1 is the
real-time plane -- producer, consumer, coordinator, responder, and then this
piece down here I added for the capstone: a mutex-protected thruster command
lock, contested by two fault-response controllers, with a low-priority
diagnostics task and a medium-priority nav-calc task playing the same roles
App 4's priority-inversion demo used. I pulled that in specifically because
App 5 on its own never needed a mutex -- adding it means this system
actually exercises all four sync primitives instead of just the three.

And this is the actual measured data" [point at task table] "diag holds the
lock for something like 100 to 190 milliseconds, and every time a fault
task had to wait on it, the wait stayed bounded under that hold time -- which
is exactly what priority inheritance is supposed to guarantee."

---

**[2:30-3:30] induced failure / fault injection**

"Now heres the part that actually matters for a safety-critical system --
what happens when something goes wrong. Early on I hit a real bug: the
coordinator task can race ahead and try to notify the responder task before
app_main's even finished creating it. That's a NULL-notify assert, which
means a hard crash, and it happened on basically every boot until I found
it."

[demo: comment out the null guard, rebuild, show the crash]

"So watch -- if I pull the guard out," [show crash] "yeah, boots, crashes
almost immediately. Now I put it back," [restore guard, rebuild] "same
exact race can still happen, but instead of crashing it just logs one
skipped notification and keeps running." [point at the
'responder not ready yet, skipping notify' log line] "That's the graceful
degradation story -- the system doesn't pretend the race isn't there, it
just makes sure the race can't take the whole thing down."

---

**[3:30-4:00] what's next / what scales to production**

"If I kept going with this, the biggest thing I'd want is real profiling on
every task instead of just the ones I've measured so far, so I can actually
compute total utilization and check it against the RM bound properly. And
on a real spacecraft, obviously none of the sensor data is fake and there's
a lot more hazard analysis that'd need sign-off before this touched real
hardware. But the core idea -- isolate the real-time plane, use the right
primitive for the right job, and fail safe instead of failing loud -- thats
the part I'd carry into any embedded system, not just this one."

---

## notes for recording

- keep the fault-injection segment genuinely live if you can -- dont fake
  the crash, actually pull the guard and rebuild
- the theme sentence at the very top should be word-for-word the same one
  thats in the README and the portfolio site, since the handout says you
  reuse it in both places
- if you're using the web dashboard for the live demo instead of serial,
  say so out loud since the README documents both modes
