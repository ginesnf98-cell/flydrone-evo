Held-out test: 1000 random throws (~70% on collision course), PyBullet Crazyflie simulator, with wind and payload disturbances.

| Controller | Collision rate (threats) | False alarms (near misses) | Crashes | Mean effort | Cost |
|---|---|---|---|---|---|
| Hover controller only | 100.0% | 0.0% | 0.0% | 0.1 | 68.40 |
| Hand-tuned circuit | 54.7% | 98.1% | 33.2% | 795.0 | 91.45 |
| Evolved circuit | 1.0% | 100.0% | 0.0% | 27.6 | 5.24 |
