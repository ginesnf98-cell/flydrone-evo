Robustness, PyBullet Crazyflie simulator: the same 1000 held-out throws without and with disturbances (steady wind 0-2 m/s², payload -10 % to +30 %).

| Controller | Collisions: calm → disturbed | False alarms: calm → disturbed | Crashes: calm → disturbed |
|---|---|---|---|
| PID autopilot only | 100.0% → 100.0% | 0.0% → 0.0% | 0.0% → 0.0% |
| Hand-tuned circuit | 21.5% → 23.2% | 98.4% → 98.1% | 2.0% → 1.1% |
| Evolved in the toy sim | 1.2% → 1.9% | 0.6% → 0.6% | 0.8% → 0.5% |
| Evolved on the Crazyflie (calm) | 0.0% → 1.5% | 9.5% → 10.4% | 0.0% → 0.0% |
| Evolved on the Crazyflie with disturbances | 0.0% → 1.8% | 1.6% → 1.9% | 0.0% → 0.1% |
