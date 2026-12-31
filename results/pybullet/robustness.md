Robustness, PyBullet Crazyflie simulator: the same 1000 held-out throws without and with disturbances (steady wind 0-2 m/s², payload -10 % to +30 %).

| Controller | Collisions: calm → disturbed | False alarms: calm → disturbed | Crashes: calm → disturbed |
|---|---|---|---|
| PID autopilot only | 100.0% → 100.0% | 0.0% → 0.0% | 0.0% → 0.0% |
| Hand-tuned circuit | 74.9% → 54.7% | 96.8% → 98.1% | 59.1% → 33.2% |
| Evolved in the toy sim | 49.9% → 37.0% | 0.9% → 1.3% | 34.1% → 24.9% |
| Evolved on the Crazyflie (calm) | 0.0% → 2.6% | 4.7% → 5.1% | 0.0% → 0.0% |
| Evolved on the Crazyflie with disturbances | 0.0% → 1.0% | 100.0% → 100.0% | 0.0% → 0.0% |
