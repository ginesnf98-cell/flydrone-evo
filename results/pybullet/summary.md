Held-out test: 1000 random throws (~70% on collision course), PyBullet Crazyflie simulator.

| Controller | Collision rate (threats) | False alarms (near misses) | Crashes | Mean effort | Cost |
|---|---|---|---|---|---|
| Hover controller only | 100.0% | 0.0% | 0.0% | 0.0 | 68.40 |
| Hand-tuned circuit | 21.5% | 98.4% | 2.0% | 199.1 | 29.57 |
| Toy-evolved circuit, unchanged | 1.2% | 0.6% | 0.8% | 95.3 | 5.68 |
| Evolved circuit | 0.0% | 9.5% | 0.0% | 25.2 | 1.56 |
