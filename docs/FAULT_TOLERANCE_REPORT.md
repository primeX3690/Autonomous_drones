# Motor-loss fault tolerance (SITL)

Pass: correct motor detected, thrust-axis tilt < 75 deg, touchdown sink < 3.5 m/s. Horizontal touchdown speed is reported but is not a pass criterion.

## True state

| Motor | Detect ms | Max tilt deg | Sink m/s | Ground speed m/s | Result |
|---|---|---|---|---|---|
| 0 | 7.8 | 30.8 | 0.80 | 0.31 | PASS |
| 1 | 7.8 | 24.6 | 0.80 | 0.14 | PASS |
| 2 | 7.8 | 30.8 | 0.80 | 0.31 | PASS |
| 3 | 7.8 | 24.6 | 0.80 | 0.14 | PASS |

## EKF + noise over UDP

| Motor | Detect ms | Max tilt deg | Sink m/s | Ground speed m/s | Result |
|---|---|---|---|---|---|
| 0 | 7.8 | 27.3 | 0.76 | 5.17 | PASS |
| 1 | 7.8 | 27.2 | 0.77 | 3.33 | PASS |
| 2 | 7.8 | 27.4 | 0.76 | 5.21 | PASS |
| 3 | 7.8 | 27.3 | 0.77 | 3.34 | PASS |

## Randomised motor loss (true state, 8 ms detection)

300 runs per row: speed 0-20 m/s, height 10-60 m, mass +-15%, inertia +-20%, wind as a drag force.

| Motor lag ms | Seed | Passed | Worst tilt deg | Runs over 45 deg | Worst sink m/s |
|---|---|---|---|---|---|
| 10-20 | 2026 | 300/300 | 39.4 | 0 | 1.17 |
| 10-20 | 7 | 300/300 | 40.4 | 0 | 1.17 |
| 10-20 | 99 | 300/300 | 39.9 | 0 | 1.17 |
| 10-30 | 2026 | 300/300 | 51.4 | 16 | 1.17 |
| 10-30 | 7 | 300/300 | 51.4 | 15 | 1.17 |
| 10-30 | 99 | 300/300 | 52.5 | 21 | 1.17 |

**45 deg requirement over the full 10-30 ms lag range: NOT MET** (52 of 900 runs over 45 deg). It is met when motor lag is 20 ms or less. During the peak the healthy pair is at full throttle and the opposite motor at zero, so gains cannot lower it; detection time and motor lag set it. Real motor lag must be measured on a test stand.

## False detections

0 of 200 healthy 10 s gust flights (motor lag 10-40 ms, ESC feedback noise 3% of full scale) declared a failure.

## Limits

- Detection needs per-motor ESC feedback, passed directly with no transport delay.
- Controller constants were tuned in this simulator.
- Sensor noise and aerodynamic yaw damping (0.5 N m s/rad) are assumed values.
- Simulation only. No hardware or HIL evidence.
