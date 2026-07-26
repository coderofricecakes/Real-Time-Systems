# AXIS — hazard analysis

tailored for aerospace / safety-critical. these are the real failure modes
i actually hit or deliberately induced while building this, not a generic
list.

**responder handle races ahead of creation.** coordinator_task and
button_isr can both try to notify responder_task before app_main finishes
creating it and assigning the handle -- confirmed by bisecting from the
scaffold one change at a time (see main README for the full story). without
a guard this is a NULL-notify assert, i.e. a crash on basically every boot.
mitigation: null-check on responder_handle in both places -- skips one
notification instead of crashing. this is also the graceful-degradation
path used in the demo.

**two fault-response tasks race on a shared counter.** primary and backup
fault-response controllers both increment total_thruster_cmds. without a
lock this is a lost update -- INDUCE_RACE=1 demonstrates it on demand.
mitigation: thruster_mux (mutex) serializes access.

**priority inversion on thruster_mux.** a low-priority diagnostics task can
hold the lock while a high-priority fault-response task is waiting on it,
and without priority inheritance a medium-priority task can keep preempting
the low-priority holder and stretch the wait arbitrarily. mitigation: real
FreeRTOS mutex with priority inheritance bounds the wait to the low-priority
task's remaining critical section -- measured and confirmed bounded across
multiple captures (see task-table.md).

**queue overflow under sensor burst.** if the consumer stalls, data_q fills
up. for an attitude pipeline a stale sample is worse than a gap, so the
policy is drop-oldest -- the newest reading always wins a slot instead of
blocking the producer or losing the freshest data. depth 8 is sized to
absorb about 7 producer periods (~350ms) of consumer stall before this
kicks in.

**web server jitter on Core 0.** an HTTP request's duration is unpredictable
(lwIP interrupts, a browser hammering /api/state). if this ran on Core 1 it
could delay the real-time pipeline. mitigation: monitor task pinned to
Core 0, read-only, owns no IPC objects of its own -- worst case a bad
request makes the dashboard late, never the attitude pipeline.
