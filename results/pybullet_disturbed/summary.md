Held-out test: 1000 random throws (~70% on collision course), PyBullet Crazyflie simulator, with wind and payload disturbances.

| Controller | Collision rate (threats) | False alarms (near misses) | Crashes | Mean effort | Cost |
|---|---|---|---|---|---|
| Hover controller only | 100.0% | 0.0% | 0.0% | 0.1 | 68.40 |
| Hand-tuned circuit | 23.2% | 98.1% | 1.1% | 144.0 | 27.50 |
| Toy-evolved circuit, unchanged | 1.5% | 10.4% | 0.0% | 23.5 | 2.60 |
| Evolved circuit | 1.8% | 1.9% | 0.1% | 63.5 | 4.43 |
