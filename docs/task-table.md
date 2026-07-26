# AXIS — tasks & timing (WCET evidence)

periods are known from the code. WCET (C) below is real, measured off a
running Wokwi instance -- see the README's "WCET measurement bug" section
for why it took two passes to get right (first pass had a naive
wall-clock-around-a-context-switch bug that inflated several of these).

| Task | Period T | WCET C | U=C/T | Priority |
|---|---:|---:|---:|---:|
| producer | 50 ms | 25 us | 0.0005 | 8 |
| consumer | ~50 ms (event-driven) | 12 us | 0.0002 | 8 |
| coordinator | ~50 ms (event-driven) | 7,262 us | 0.1452 | 9 |
| responder | notify-driven | 8,376 us | 0.1675 | 12 |
| diag (L) | 2000 ms | 204,192 us | 0.1021 | 5 |
| navcalc (M) | 300 ms | 71,874 us | 0.2396 | 10 |
| fault-pri / fault-bak (H, x2) | 3000 ms each | 11,815 us | 0.0079 | 14 |
| serial monitor | 1000 ms | 20,754 us | 0.0208 | 4 |

total utilization U = ΣCi/Ti ≈ 0.684

RM bound for n=9 periodic tasks: n(2^(1/n)-1) = 9(2^(1/9)-1) ≈ 0.721.
0.684 < 0.721 -> feasible under Liu & Layland.

modeling assumption: consumer/coordinator/responder aren't independently
periodic, they're event-driven off the producer's cycle. treating them as
period-50ms tasks here is the standard simplification for a chained
pipeline, naming it rather than pretending its literally true. diag's WCET
is the worst hold time actually observed across every capture, not just the
most recent run.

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
