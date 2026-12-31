Collisions / false alarms on held-out throws, median of 5 seeds (range of false alarms). Parameters chosen on training throws for each collision budget.

**Geometry + noise** (`pybullet-noisy`)

| Controller | Budget 2% | Budget 5% | Budget 10% | 5% choice in the full simulator (seed 0) |
|---|---|---|---|---|
| Fly circuit (LPLC2 + LC4) | 2.3% / **100%** (100% to 100%) | 5.8% / **45%** (39% to 59%) | 10.1% / **26%** (24% to 43%) | 5.6% / 53% |
| Fly circuit without LC4 | 3.1% / **96%** (93% to 99%) | 6.4% / **67%** (65% to 67%) | 9.6% / **47%** (44% to 49%) | 7.5% / 66% |
| Fly circuit without opponency | 1.9% / **100%** (100% to 100%) | 1.9% / **100%** (100% to 100%) | 7.7% / **99%** (94% to 100%) | 2.2% / 100% |
| Engineering rule (time to contact + bearing rate) | 1.5% / **18%** (17% to 19%) | 4.2% / **8%** (6% to 9%) | 8.2% / **3%** (3% to 5%) | 6.1% / 11% |

**Eye, 1500 pixels (fly)** (`pybullet-eye`)

| Controller | Budget 2% | Budget 5% | Budget 10% | 5% choice in the full simulator (seed 0) |
|---|---|---|---|---|
| Fly circuit (LPLC2 + LC4) | 3.7% / **100%** (100% to 100%) | 4.7% / **100%** (100% to 100%) | 9.2% / **95%** (93% to 97%) | 5.8% / 100% |
| Fly circuit without LC4 | 3.4% / **100%** (100% to 100%) | 3.4% / **100%** (100% to 100%) | 3.4% / **100%** (100% to 100%) | 4.1% / 100% |
| Fly circuit without opponency | 3.1% / **100%** (100% to 100%) | 3.5% / **100%** (99% to 100%) | 9.9% / **98%** (96% to 100%) | 6.3% / 100% |
| Engineering rule (time to contact + bearing rate) | 2.8% / **100%** (100% to 100%) | 4.8% / **99%** (98% to 100%) | 12.0% / **97%** (94% to 98%) | 6.3% / 99% |

**Eye, 6000 pixels** (`pybullet-eye6000`)

| Controller | Budget 2% | Budget 5% | Budget 10% | 5% choice in the full simulator (seed 0) |
|---|---|---|---|---|
| Fly circuit (LPLC2 + LC4) | 4.1% / **82%** (75% to 92%) | 6.4% / **58%** (52% to 69%) | 10.8% / **34%** (29% to 41%) | 6.6% / 58% |
| Fly circuit without LC4 | 4.4% / **79%** (77% to 88%) | 6.4% / **55%** (54% to 69%) | 10.4% / **38%** (38% to 41%) | 5.6% / 66% |
| Fly circuit without opponency | 2.5% / **100%** (100% to 100%) | 3.9% / **100%** (99% to 100%) | 9.4% / **96%** (96% to 97%) | 7.2% / 100% |
| Engineering rule (time to contact + bearing rate) | 4.8% / **56%** (54% to 59%) | 6.6% / **40%** (39% to 42%) | 10.2% / **21%** (19% to 24%) | 7.7% / 43% |
