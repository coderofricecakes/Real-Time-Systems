# AXIS — tasks & timing (WCET evidence)

periods are known from the code. WCET (C) is only real once its actually been
measured off a running system, not estimated. status column tracks which is
which.

| Task | Period T | WCET C | Status | Priority |
|---|---:|---:|---|---:|
| producer | 50 ms | -- | measure | 8 |
| consumer | ~50 ms (event-driven) | -- | measure | 8 |
| coordinator | ~50 ms (event-driven) | -- | measure | 9 |
| responder | notify-driven | -- | measure | 12 |
| diag (L) | 2000 ms | ~100-190 ms | measured | 5 |
| navcalc (M) | 300 ms | -- | measure | 10 |
| fault-pri / fault-bak (H) | 3000 ms | -- | measure | 14 |
| serial/web monitor | 1000 ms | -- | measure | 4 |

total utilization U = ΣCi/Ti = [fill in once every WCET is measured]. check
against the RM bound (or EDF <= 1.0) before calling this feasible -- dont
skip this step just because most rows are already filled in.

## priority-inversion result (mutex mode, USE_PI_MUTEX=1)

| diag hold | fault wait | bounded? |
|---:|---:|---|
| 95,981 us | 67,059 / 49,164 us | yes |
| 117,623 us | 55,720 us | yes |
| 175,699 us | 49,108 / 31,233 us | yes |

every capture stayed bounded under diag's hold time, which is what priority
inheritance is supposed to guarantee. semaphore-mode (no inheritance)
comparison run came out noisier -- diag sits at priority 5, below every
pipeline task, so pipeline preemption alone explains most of the hold-time
variance i saw, independent of navcalc. see the README for the honest
writeup on that instead of a made-up clean result.
