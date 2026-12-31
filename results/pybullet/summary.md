Held-out test: 1000 random throws (~70% on collision course), PyBullet Crazyflie simulator.

| Controller | Collision rate (threats) | False alarms (near misses) | Crashes | Mean effort | Cost |
|---|---|---|---|---|---|
| Hover controller only | 100.0% | 0.0% | 0.0% | 0.0 | 68.40 |
| Hand-tuned circuit | 74.9% | 96.8% | 59.1% | 1946.0 | 172.56 |
| Transferred parameters, unchanged | 49.9% | 0.9% | 34.1% | 1208.2 | 94.64 |
| Evolved circuit | 0.0% | 4.7% | 0.0% | 20.1 | 1.15 |
