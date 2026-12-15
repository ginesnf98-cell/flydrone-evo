Held-out test: 1000 random throws (~70% on collision course), PyBullet Crazyflie simulator.

| Controller | Collision rate (threats) | False alarms (near misses) | Crashes | Mean effort | Cost |
|---|---|---|---|---|---|
| Hover controller only | 100.0% | 0.0% | 0.0% | 0.0 | 68.40 |
| Hand-tuned TTC baseline | 26.6% | 93.7% | 25.2% | 1023.6 | 83.94 |
| Evolved TTC baseline | 3.1% | 100.0% | 0.0% | 14.5 | 5.98 |
