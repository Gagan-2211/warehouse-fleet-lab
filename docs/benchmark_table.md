# Phase 9: cost auction against nearest eligible robot

Written by `scripts/benchmark.py`. Both rules played the same streams (`config/benchmark.yaml`). Change = cost minus nearest. Interval: 95 %, from resampling the streams; if it contains zero there is no clear difference. Energy is a calculated proxy, battery and repair are simulated. Different seeds are different task lists in the same hall.

## Gazebo

24 declared runs: 24 PASS.

| stream | seed | rule | state | why |
|---|---|---|---|---|
| light | 1201 | cost | PASS |  |
| light | 1201 | nearest | PASS |  |
| light | 1202 | cost | PASS |  |
| light | 1202 | nearest | PASS |  |
| light | 1203 | cost | PASS |  |
| light | 1203 | nearest | PASS |  |
| congested | 1201 | cost | PASS |  |
| congested | 1201 | nearest | PASS |  |
| congested | 1202 | cost | PASS |  |
| congested | 1202 | nearest | PASS |  |
| congested | 1203 | cost | PASS |  |
| congested | 1203 | nearest | PASS |  |
| mixed | 1201 | cost | PASS |  |
| mixed | 1201 | nearest | PASS |  |
| mixed | 1202 | cost | PASS |  |
| mixed | 1202 | nearest | PASS |  |
| mixed | 1203 | cost | PASS |  |
| mixed | 1203 | nearest | PASS |  |
| freight | 1201 | cost | PASS |  |
| freight | 1201 | nearest | PASS |  |
| freight | 1202 | cost | PASS |  |
| freight | 1202 | nearest | PASS |  |
| freight | 1203 | cost | PASS |  |
| freight | 1203 | nearest | PASS |  |

### Gazebo: light

3 of 3 declared pairs are complete. In 0 pairs both rules gave the same figures. Of 28 awards of the cost auction with two or more bids, the cheapest robot was also the nearest in 20.

| mean per run | cost | nearest | change | 95 % interval | pairs |  |
|---|---|---|---|---|---|---|
| tasks done | 9.00 | 9.00 | +0.00 | - | 3 | too few pairs |
| tasks failed or not reachable | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| deadlines missed | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| motion goals missed | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| contacts | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| nearest solid, m | 0.62 | 0.63 | -0.00 | - | 3 | too few pairs |
| closest two robots, m | 0.80 | 0.79 | +0.01 | - | 3 | too few pairs |
| real loads set down | - | - | - | - | 0 | not measured |
| loads badly placed, slipped or handled while moving | - | - | - | - | 0 | not measured |
| touches of loads with anything else | - | - | - | - | 0 | not measured |
| driven below 20 % battery, m | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| lowest battery, % | 48.10 | 43.30 | +4.80 | - | 3 | too few pairs |
| wait for an award, s | 20.97 | 23.30 | -2.33 | - | 3 | too few pairs |
| waiting for floor, s | 206.27 | 239.23 | -32.97 | - | 3 | too few pairs |
| mean time to done, s | 110.07 | 112.40 | -2.33 | - | 3 | too few pairs |
| longest time to done, s | 230.43 | 239.73 | -9.30 | - | 3 | too few pairs |
| all settled after, s | 434.47 | 445.47 | -11.00 | - | 3 | too few pairs |
| tasks per hour | 75.20 | 73.13 | +2.07 | - | 3 | too few pairs |
| share of time a robot is on a mission | 0.36 | 0.35 | +0.01 | - | 3 | too few pairs |
| driven, m | 547.70 | 533.80 | +13.90 | - | 3 | too few pairs |
| energy PROXY (calculated), kJ | 67.43 | 67.17 | +0.26 | - | 3 | too few pairs |
| exchanged routes | 0.33 | 0.00 | +0.33 | - | 3 | too few pairs |
| against a one-way lane, m | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| lateral error, rms, cm | 1.34 | 1.36 | -0.02 | - | 3 | too few pairs |
| lateral error, largest, cm | 3.47 | 3.27 | +0.20 | - | 3 | too few pairs |
| heading error, rms, deg | 0.83 | 0.90 | -0.06 | - | 3 | too few pairs |
| robots broken down | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| of these back in service | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| auction decision, median ms | 115.00 | 114.00 | +1.00 | - | 3 | too few pairs |
| processor, % | 7.90 | 18.37 | -10.47 | - | 3 | too few pairs |
| most memory, MB | 3055.67 | 3017.33 | +38.33 | - | 3 | too few pairs |
| real-time factor | 0.52 | 0.51 | +0.00 | - | 3 | too few pairs |
| clean end of all programs | 1.00 | 1.00 | +0.00 | - | 3 | too few pairs |

### Gazebo: congested

3 of 3 declared pairs are complete. In 0 pairs both rules gave the same figures. Of 29 awards of the cost auction with two or more bids, the cheapest robot was also the nearest in 25.

| mean per run | cost | nearest | change | 95 % interval | pairs |  |
|---|---|---|---|---|---|---|
| tasks done | 14.00 | 14.00 | +0.00 | - | 3 | too few pairs |
| tasks failed or not reachable | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| deadlines missed | 1.33 | 1.33 | +0.00 | - | 3 | too few pairs |
| motion goals missed | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| contacts | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| nearest solid, m | 0.63 | 0.63 | +0.00 | - | 3 | too few pairs |
| closest two robots, m | 0.81 | 0.73 | +0.08 | - | 3 | too few pairs |
| real loads set down | - | - | - | - | 0 | not measured |
| loads badly placed, slipped or handled while moving | - | - | - | - | 0 | not measured |
| touches of loads with anything else | - | - | - | - | 0 | not measured |
| driven below 20 % battery, m | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| lowest battery, % | 43.97 | 43.57 | +0.40 | - | 3 | too few pairs |
| wait for an award, s | 61.23 | 60.90 | +0.33 | - | 3 | too few pairs |
| waiting for floor, s | 335.07 | 539.00 | -203.93 | - | 3 | too few pairs |
| mean time to done, s | 146.83 | 152.07 | -5.23 | - | 3 | too few pairs |
| longest time to done, s | 298.27 | 339.37 | -41.10 | - | 3 | too few pairs |
| all settled after, s | 391.83 | 426.90 | -35.07 | - | 3 | too few pairs |
| tasks per hour | 129.33 | 118.87 | +10.47 | - | 3 | too few pairs |
| share of time a robot is on a mission | 0.61 | 0.63 | -0.01 | - | 3 | too few pairs |
| driven, m | 827.63 | 839.23 | -11.60 | - | 3 | too few pairs |
| energy PROXY (calculated), kJ | 102.91 | 112.89 | -9.97 | - | 3 | too few pairs |
| exchanged routes | 0.00 | 0.67 | -0.67 | - | 3 | too few pairs |
| against a one-way lane, m | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| lateral error, rms, cm | 1.37 | 1.35 | +0.01 | - | 3 | too few pairs |
| lateral error, largest, cm | 3.45 | 3.44 | +0.01 | - | 3 | too few pairs |
| heading error, rms, deg | 0.81 | 0.82 | -0.01 | - | 3 | too few pairs |
| robots broken down | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| of these back in service | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| auction decision, median ms | 124.67 | 125.67 | -1.00 | - | 3 | too few pairs |
| processor, % | 9.33 | 9.30 | +0.03 | - | 3 | too few pairs |
| most memory, MB | 3277.67 | 3283.33 | -5.67 | - | 3 | too few pairs |
| real-time factor | 0.66 | 0.66 | -0.00 | - | 3 | too few pairs |
| clean end of all programs | 1.00 | 1.00 | +0.00 | - | 3 | too few pairs |

### Gazebo: mixed

3 of 3 declared pairs are complete. In 0 pairs both rules gave the same figures. Of 27 awards of the cost auction with two or more bids, the cheapest robot was also the nearest in 24.

| mean per run | cost | nearest | change | 95 % interval | pairs |  |
|---|---|---|---|---|---|---|
| tasks done | 12.00 | 12.00 | +0.00 | - | 3 | too few pairs |
| tasks failed or not reachable | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| deadlines missed | 1.33 | 1.33 | +0.00 | - | 3 | too few pairs |
| motion goals missed | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| contacts | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| nearest solid, m | 0.63 | 0.63 | +0.00 | - | 3 | too few pairs |
| closest two robots, m | 0.52 | 0.51 | +0.00 | - | 3 | too few pairs |
| real loads set down | - | - | - | - | 0 | not measured |
| loads badly placed, slipped or handled while moving | - | - | - | - | 0 | not measured |
| touches of loads with anything else | - | - | - | - | 0 | not measured |
| driven below 20 % battery, m | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| lowest battery, % | 33.17 | 28.73 | +4.43 | - | 3 | too few pairs |
| wait for an award, s | 95.57 | 97.27 | -1.70 | - | 3 | too few pairs |
| waiting for floor, s | 387.67 | 352.93 | +34.73 | - | 3 | too few pairs |
| mean time to done, s | 216.30 | 211.70 | +4.60 | - | 3 | too few pairs |
| longest time to done, s | 424.33 | 413.00 | +11.33 | - | 3 | too few pairs |
| all settled after, s | 518.43 | 493.90 | +24.53 | - | 3 | too few pairs |
| tasks per hour | 86.00 | 89.10 | -3.10 | - | 3 | too few pairs |
| share of time a robot is on a mission | 0.58 | 0.57 | +0.01 | - | 3 | too few pairs |
| driven, m | 941.90 | 898.77 | +43.13 | - | 3 | too few pairs |
| energy PROXY (calculated), kJ | 127.01 | 116.63 | +10.38 | - | 3 | too few pairs |
| exchanged routes | 2.67 | 2.33 | +0.33 | - | 3 | too few pairs |
| against a one-way lane, m | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| lateral error, rms, cm | 1.37 | 1.37 | +0.00 | - | 3 | too few pairs |
| lateral error, largest, cm | 4.40 | 4.04 | +0.35 | - | 3 | too few pairs |
| heading error, rms, deg | 0.93 | 0.96 | -0.03 | - | 3 | too few pairs |
| robots broken down | 0.67 | 0.67 | +0.00 | - | 3 | too few pairs |
| of these back in service | 0.67 | 0.67 | +0.00 | - | 3 | too few pairs |
| auction decision, median ms | 107.33 | 107.33 | +0.00 | - | 3 | too few pairs |
| processor, % | 9.53 | 9.43 | +0.10 | - | 3 | too few pairs |
| most memory, MB | 3675.00 | 3630.33 | +44.67 | - | 3 | too few pairs |
| real-time factor | 0.66 | 0.66 | +0.00 | - | 3 | too few pairs |
| clean end of all programs | 1.00 | 1.00 | +0.00 | - | 3 | too few pairs |

### Gazebo: freight

3 of 3 declared pairs are complete. In 0 pairs both rules gave the same figures. Of 20 awards of the cost auction with two or more bids, the cheapest robot was also the nearest in 15.

| mean per run | cost | nearest | change | 95 % interval | pairs |  |
|---|---|---|---|---|---|---|
| tasks done | 9.00 | 9.00 | +0.00 | - | 3 | too few pairs |
| tasks failed or not reachable | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| deadlines missed | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| motion goals missed | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| contacts | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| nearest solid, m | 0.63 | 0.63 | +0.00 | - | 3 | too few pairs |
| closest two robots, m | 0.90 | 0.90 | -0.00 | - | 3 | too few pairs |
| real loads set down | 2.00 | 2.00 | +0.00 | - | 3 | too few pairs |
| loads badly placed, slipped or handled while moving | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| touches of loads with anything else | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| driven below 20 % battery, m | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| lowest battery, % | 44.17 | 44.47 | -0.30 | - | 3 | too few pairs |
| wait for an award, s | 33.77 | 33.87 | -0.10 | - | 3 | too few pairs |
| waiting for floor, s | 167.73 | 170.63 | -2.90 | - | 3 | too few pairs |
| mean time to done, s | 133.97 | 134.07 | -0.10 | - | 3 | too few pairs |
| longest time to done, s | 381.10 | 378.50 | +2.60 | - | 3 | too few pairs |
| all settled after, s | 502.97 | 500.37 | +2.60 | - | 3 | too few pairs |
| tasks per hour | 65.13 | 65.43 | -0.30 | - | 3 | too few pairs |
| share of time a robot is on a mission | 0.34 | 0.34 | -0.00 | - | 3 | too few pairs |
| driven, m | 566.63 | 565.63 | +1.00 | - | 3 | too few pairs |
| energy PROXY (calculated), kJ | 76.29 | 76.24 | +0.05 | - | 3 | too few pairs |
| exchanged routes | 2.00 | 2.00 | +0.00 | - | 3 | too few pairs |
| against a one-way lane, m | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| lateral error, rms, cm | 1.37 | 1.38 | -0.01 | - | 3 | too few pairs |
| lateral error, largest, cm | 3.49 | 3.49 | +0.00 | - | 3 | too few pairs |
| heading error, rms, deg | 0.89 | 0.93 | -0.04 | - | 3 | too few pairs |
| robots broken down | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| of these back in service | 0.00 | 0.00 | +0.00 | - | 3 | too few pairs |
| auction decision, median ms | 117.00 | 120.33 | -3.33 | - | 3 | too few pairs |
| processor, % | 13.17 | 13.27 | -0.10 | - | 3 | too few pairs |
| most memory, MB | 3504.00 | 3516.00 | -12.00 | - | 3 | too few pairs |
| real-time factor | 0.65 | 0.65 | +0.00 | - | 3 | too few pairs |
| clean end of all programs | 1.00 | 1.00 | +0.00 | - | 3 | too few pairs |

## Point robots, no physics

240 declared runs: 240 PASS.

| stream | seed | rule | state | why |
|---|---|---|---|---|
| light | 1201 | cost | PASS |  |
| light | 1201 | nearest | PASS |  |
| light | 1202 | cost | PASS |  |
| light | 1202 | nearest | PASS |  |
| light | 1203 | cost | PASS |  |
| light | 1203 | nearest | PASS |  |
| light | 1204 | cost | PASS |  |
| light | 1204 | nearest | PASS |  |
| light | 1205 | cost | PASS |  |
| light | 1205 | nearest | PASS |  |
| light | 1206 | cost | PASS |  |
| light | 1206 | nearest | PASS |  |
| light | 1207 | cost | PASS |  |
| light | 1207 | nearest | PASS |  |
| light | 1208 | cost | PASS |  |
| light | 1208 | nearest | PASS |  |
| light | 1209 | cost | PASS |  |
| light | 1209 | nearest | PASS |  |
| light | 1210 | cost | PASS |  |
| light | 1210 | nearest | PASS |  |
| light | 1211 | cost | PASS |  |
| light | 1211 | nearest | PASS |  |
| light | 1212 | cost | PASS |  |
| light | 1212 | nearest | PASS |  |
| light | 1213 | cost | PASS |  |
| light | 1213 | nearest | PASS |  |
| light | 1214 | cost | PASS |  |
| light | 1214 | nearest | PASS |  |
| light | 1215 | cost | PASS |  |
| light | 1215 | nearest | PASS |  |
| light | 1216 | cost | PASS |  |
| light | 1216 | nearest | PASS |  |
| light | 1217 | cost | PASS |  |
| light | 1217 | nearest | PASS |  |
| light | 1218 | cost | PASS |  |
| light | 1218 | nearest | PASS |  |
| light | 1219 | cost | PASS |  |
| light | 1219 | nearest | PASS |  |
| light | 1220 | cost | PASS |  |
| light | 1220 | nearest | PASS |  |
| light | 1221 | cost | PASS |  |
| light | 1221 | nearest | PASS |  |
| light | 1222 | cost | PASS |  |
| light | 1222 | nearest | PASS |  |
| light | 1223 | cost | PASS |  |
| light | 1223 | nearest | PASS |  |
| light | 1224 | cost | PASS |  |
| light | 1224 | nearest | PASS |  |
| light | 1225 | cost | PASS |  |
| light | 1225 | nearest | PASS |  |
| light | 1226 | cost | PASS |  |
| light | 1226 | nearest | PASS |  |
| light | 1227 | cost | PASS |  |
| light | 1227 | nearest | PASS |  |
| light | 1228 | cost | PASS |  |
| light | 1228 | nearest | PASS |  |
| light | 1229 | cost | PASS |  |
| light | 1229 | nearest | PASS |  |
| light | 1230 | cost | PASS |  |
| light | 1230 | nearest | PASS |  |
| congested | 1201 | cost | PASS |  |
| congested | 1201 | nearest | PASS |  |
| congested | 1202 | cost | PASS |  |
| congested | 1202 | nearest | PASS |  |
| congested | 1203 | cost | PASS |  |
| congested | 1203 | nearest | PASS |  |
| congested | 1204 | cost | PASS |  |
| congested | 1204 | nearest | PASS |  |
| congested | 1205 | cost | PASS |  |
| congested | 1205 | nearest | PASS |  |
| congested | 1206 | cost | PASS |  |
| congested | 1206 | nearest | PASS |  |
| congested | 1207 | cost | PASS |  |
| congested | 1207 | nearest | PASS |  |
| congested | 1208 | cost | PASS |  |
| congested | 1208 | nearest | PASS |  |
| congested | 1209 | cost | PASS |  |
| congested | 1209 | nearest | PASS |  |
| congested | 1210 | cost | PASS |  |
| congested | 1210 | nearest | PASS |  |
| congested | 1211 | cost | PASS |  |
| congested | 1211 | nearest | PASS |  |
| congested | 1212 | cost | PASS |  |
| congested | 1212 | nearest | PASS |  |
| congested | 1213 | cost | PASS |  |
| congested | 1213 | nearest | PASS |  |
| congested | 1214 | cost | PASS |  |
| congested | 1214 | nearest | PASS |  |
| congested | 1215 | cost | PASS |  |
| congested | 1215 | nearest | PASS |  |
| congested | 1216 | cost | PASS |  |
| congested | 1216 | nearest | PASS |  |
| congested | 1217 | cost | PASS |  |
| congested | 1217 | nearest | PASS |  |
| congested | 1218 | cost | PASS |  |
| congested | 1218 | nearest | PASS |  |
| congested | 1219 | cost | PASS |  |
| congested | 1219 | nearest | PASS |  |
| congested | 1220 | cost | PASS |  |
| congested | 1220 | nearest | PASS |  |
| congested | 1221 | cost | PASS |  |
| congested | 1221 | nearest | PASS |  |
| congested | 1222 | cost | PASS |  |
| congested | 1222 | nearest | PASS |  |
| congested | 1223 | cost | PASS |  |
| congested | 1223 | nearest | PASS |  |
| congested | 1224 | cost | PASS |  |
| congested | 1224 | nearest | PASS |  |
| congested | 1225 | cost | PASS |  |
| congested | 1225 | nearest | PASS |  |
| congested | 1226 | cost | PASS |  |
| congested | 1226 | nearest | PASS |  |
| congested | 1227 | cost | PASS |  |
| congested | 1227 | nearest | PASS |  |
| congested | 1228 | cost | PASS |  |
| congested | 1228 | nearest | PASS |  |
| congested | 1229 | cost | PASS |  |
| congested | 1229 | nearest | PASS |  |
| congested | 1230 | cost | PASS |  |
| congested | 1230 | nearest | PASS |  |
| mixed | 1201 | cost | PASS |  |
| mixed | 1201 | nearest | PASS |  |
| mixed | 1202 | cost | PASS |  |
| mixed | 1202 | nearest | PASS |  |
| mixed | 1203 | cost | PASS |  |
| mixed | 1203 | nearest | PASS |  |
| mixed | 1204 | cost | PASS |  |
| mixed | 1204 | nearest | PASS |  |
| mixed | 1205 | cost | PASS |  |
| mixed | 1205 | nearest | PASS |  |
| mixed | 1206 | cost | PASS |  |
| mixed | 1206 | nearest | PASS |  |
| mixed | 1207 | cost | PASS |  |
| mixed | 1207 | nearest | PASS |  |
| mixed | 1208 | cost | PASS |  |
| mixed | 1208 | nearest | PASS |  |
| mixed | 1209 | cost | PASS |  |
| mixed | 1209 | nearest | PASS |  |
| mixed | 1210 | cost | PASS |  |
| mixed | 1210 | nearest | PASS |  |
| mixed | 1211 | cost | PASS |  |
| mixed | 1211 | nearest | PASS |  |
| mixed | 1212 | cost | PASS |  |
| mixed | 1212 | nearest | PASS |  |
| mixed | 1213 | cost | PASS |  |
| mixed | 1213 | nearest | PASS |  |
| mixed | 1214 | cost | PASS |  |
| mixed | 1214 | nearest | PASS |  |
| mixed | 1215 | cost | PASS |  |
| mixed | 1215 | nearest | PASS |  |
| mixed | 1216 | cost | PASS |  |
| mixed | 1216 | nearest | PASS |  |
| mixed | 1217 | cost | PASS |  |
| mixed | 1217 | nearest | PASS |  |
| mixed | 1218 | cost | PASS |  |
| mixed | 1218 | nearest | PASS |  |
| mixed | 1219 | cost | PASS |  |
| mixed | 1219 | nearest | PASS |  |
| mixed | 1220 | cost | PASS |  |
| mixed | 1220 | nearest | PASS |  |
| mixed | 1221 | cost | PASS |  |
| mixed | 1221 | nearest | PASS |  |
| mixed | 1222 | cost | PASS |  |
| mixed | 1222 | nearest | PASS |  |
| mixed | 1223 | cost | PASS |  |
| mixed | 1223 | nearest | PASS |  |
| mixed | 1224 | cost | PASS |  |
| mixed | 1224 | nearest | PASS |  |
| mixed | 1225 | cost | PASS |  |
| mixed | 1225 | nearest | PASS |  |
| mixed | 1226 | cost | PASS |  |
| mixed | 1226 | nearest | PASS |  |
| mixed | 1227 | cost | PASS |  |
| mixed | 1227 | nearest | PASS |  |
| mixed | 1228 | cost | PASS |  |
| mixed | 1228 | nearest | PASS |  |
| mixed | 1229 | cost | PASS |  |
| mixed | 1229 | nearest | PASS |  |
| mixed | 1230 | cost | PASS |  |
| mixed | 1230 | nearest | PASS |  |
| freight | 1201 | cost | PASS |  |
| freight | 1201 | nearest | PASS |  |
| freight | 1202 | cost | PASS |  |
| freight | 1202 | nearest | PASS |  |
| freight | 1203 | cost | PASS |  |
| freight | 1203 | nearest | PASS |  |
| freight | 1204 | cost | PASS |  |
| freight | 1204 | nearest | PASS |  |
| freight | 1205 | cost | PASS |  |
| freight | 1205 | nearest | PASS |  |
| freight | 1206 | cost | PASS |  |
| freight | 1206 | nearest | PASS |  |
| freight | 1207 | cost | PASS |  |
| freight | 1207 | nearest | PASS |  |
| freight | 1208 | cost | PASS |  |
| freight | 1208 | nearest | PASS |  |
| freight | 1209 | cost | PASS |  |
| freight | 1209 | nearest | PASS |  |
| freight | 1210 | cost | PASS |  |
| freight | 1210 | nearest | PASS |  |
| freight | 1211 | cost | PASS |  |
| freight | 1211 | nearest | PASS |  |
| freight | 1212 | cost | PASS |  |
| freight | 1212 | nearest | PASS |  |
| freight | 1213 | cost | PASS |  |
| freight | 1213 | nearest | PASS |  |
| freight | 1214 | cost | PASS |  |
| freight | 1214 | nearest | PASS |  |
| freight | 1215 | cost | PASS |  |
| freight | 1215 | nearest | PASS |  |
| freight | 1216 | cost | PASS |  |
| freight | 1216 | nearest | PASS |  |
| freight | 1217 | cost | PASS |  |
| freight | 1217 | nearest | PASS |  |
| freight | 1218 | cost | PASS |  |
| freight | 1218 | nearest | PASS |  |
| freight | 1219 | cost | PASS |  |
| freight | 1219 | nearest | PASS |  |
| freight | 1220 | cost | PASS |  |
| freight | 1220 | nearest | PASS |  |
| freight | 1221 | cost | PASS |  |
| freight | 1221 | nearest | PASS |  |
| freight | 1222 | cost | PASS |  |
| freight | 1222 | nearest | PASS |  |
| freight | 1223 | cost | PASS |  |
| freight | 1223 | nearest | PASS |  |
| freight | 1224 | cost | PASS |  |
| freight | 1224 | nearest | PASS |  |
| freight | 1225 | cost | PASS |  |
| freight | 1225 | nearest | PASS |  |
| freight | 1226 | cost | PASS |  |
| freight | 1226 | nearest | PASS |  |
| freight | 1227 | cost | PASS |  |
| freight | 1227 | nearest | PASS |  |
| freight | 1228 | cost | PASS |  |
| freight | 1228 | nearest | PASS |  |
| freight | 1229 | cost | PASS |  |
| freight | 1229 | nearest | PASS |  |
| freight | 1230 | cost | PASS |  |
| freight | 1230 | nearest | PASS |  |

### Point robots, no physics: light

30 of 30 declared pairs are complete. In 12 pairs both rules gave the same figures. Of 269 awards of the cost auction with two or more bids, the cheapest robot was also the nearest in 209.

| mean per run | cost | nearest | change | 95 % interval | pairs |  |
|---|---|---|---|---|---|---|
| tasks done | 9.00 | 9.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| tasks failed or not reachable | 0.00 | 0.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| deadlines missed | 0.17 | 0.07 | +0.10 | +0.00 to +0.23 | 30 | no clear difference |
| motion goals missed | - | - | - | - | 0 | not measured |
| contacts | - | - | - | - | 0 | not measured |
| nearest solid, m | - | - | - | - | 0 | not measured |
| closest two robots, m | - | - | - | - | 0 | not measured |
| real loads set down | - | - | - | - | 0 | not measured |
| loads badly placed, slipped or handled while moving | - | - | - | - | 0 | not measured |
| touches of loads with anything else | - | - | - | - | 0 | not measured |
| driven below 20 % battery, m | 0.00 | 0.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| lowest battery, % | 47.02 | 45.59 | +1.43 | +0.02 to +3.02 | 30 | differs |
| wait for an award, s | 7.16 | 7.21 | -0.05 | -0.94 to +0.81 | 30 | no clear difference |
| waiting for floor, s | 145.05 | 154.32 | -9.27 | -26.69 to +9.02 | 30 | no clear difference |
| mean time to done, s | 90.25 | 89.98 | +0.27 | -1.52 to +2.13 | 30 | no clear difference |
| longest time to done, s | 171.08 | 168.94 | +2.14 | -5.92 to +11.42 | 30 | no clear difference |
| all settled after, s | 392.47 | 388.98 | +3.50 | -5.72 to +12.88 | 30 | no clear difference |
| tasks per hour | 86.60 | 86.90 | -0.29 | -2.51 to +2.11 | 30 | no clear difference |
| share of time a robot is on a mission | - | - | - | - | 0 | not measured |
| driven, m | 509.08 | 509.52 | -0.44 | -5.52 to +5.13 | 30 | no clear difference |
| energy PROXY (calculated), kJ | 60.59 | 61.11 | -0.51 | -1.61 to +0.57 | 30 | no clear difference |
| exchanged routes | 0.07 | 0.07 | +0.00 | -0.13 to +0.13 | 30 | no clear difference |
| against a one-way lane, m | - | - | - | - | 0 | not measured |
| lateral error, rms, cm | - | - | - | - | 0 | not measured |
| lateral error, largest, cm | - | - | - | - | 0 | not measured |
| heading error, rms, deg | - | - | - | - | 0 | not measured |
| robots broken down | 0.00 | 0.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| of these back in service | 0.00 | 0.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| auction decision, median ms | - | - | - | - | 0 | not measured |
| processor, % | - | - | - | - | 0 | not measured |
| most memory, MB | - | - | - | - | 0 | not measured |
| real-time factor | - | - | - | - | 0 | not measured |
| clean end of all programs | - | - | - | - | 0 | not measured |

### Point robots, no physics: congested

30 of 30 declared pairs are complete. In 19 pairs both rules gave the same figures. Of 335 awards of the cost auction with two or more bids, the cheapest robot was also the nearest in 265.

| mean per run | cost | nearest | change | 95 % interval | pairs |  |
|---|---|---|---|---|---|---|
| tasks done | 14.00 | 14.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| tasks failed or not reachable | 0.00 | 0.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| deadlines missed | 1.63 | 1.50 | +0.13 | +0.03 to +0.27 | 30 | cost auction WORSE |
| motion goals missed | - | - | - | - | 0 | not measured |
| contacts | - | - | - | - | 0 | not measured |
| nearest solid, m | - | - | - | - | 0 | not measured |
| closest two robots, m | - | - | - | - | 0 | not measured |
| real loads set down | - | - | - | - | 0 | not measured |
| loads badly placed, slipped or handled while moving | - | - | - | - | 0 | not measured |
| touches of loads with anything else | - | - | - | - | 0 | not measured |
| driven below 20 % battery, m | 0.00 | 0.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| lowest battery, % | 42.39 | 42.22 | +0.17 | -0.65 to +1.05 | 30 | no clear difference |
| wait for an award, s | 79.04 | 79.42 | -0.38 | -2.36 to +1.35 | 30 | no clear difference |
| waiting for floor, s | 561.97 | 559.86 | +2.11 | -25.47 to +33.32 | 30 | no clear difference |
| mean time to done, s | 179.22 | 178.28 | +0.94 | -1.98 to +4.07 | 30 | no clear difference |
| longest time to done, s | 407.65 | 400.94 | +6.71 | -3.70 to +18.21 | 30 | no clear difference |
| all settled after, s | 475.81 | 469.09 | +6.72 | -2.06 to +16.89 | 30 | no clear difference |
| tasks per hour | 109.46 | 111.42 | -1.95 | -4.44 to +0.11 | 30 | no clear difference |
| share of time a robot is on a mission | - | - | - | - | 0 | not measured |
| driven, m | 835.60 | 834.89 | +0.70 | -3.70 to +5.58 | 30 | no clear difference |
| energy PROXY (calculated), kJ | 111.61 | 111.49 | +0.12 | -1.12 to +1.52 | 30 | no clear difference |
| exchanged routes | 0.23 | 0.20 | +0.03 | -0.17 to +0.23 | 30 | no clear difference |
| against a one-way lane, m | - | - | - | - | 0 | not measured |
| lateral error, rms, cm | - | - | - | - | 0 | not measured |
| lateral error, largest, cm | - | - | - | - | 0 | not measured |
| heading error, rms, deg | - | - | - | - | 0 | not measured |
| robots broken down | 0.00 | 0.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| of these back in service | 0.00 | 0.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| auction decision, median ms | - | - | - | - | 0 | not measured |
| processor, % | - | - | - | - | 0 | not measured |
| most memory, MB | - | - | - | - | 0 | not measured |
| real-time factor | - | - | - | - | 0 | not measured |
| clean end of all programs | - | - | - | - | 0 | not measured |

### Point robots, no physics: mixed

30 of 30 declared pairs are complete. In 15 pairs both rules gave the same figures. Of 293 awards of the cost auction with two or more bids, the cheapest robot was also the nearest in 232.

| mean per run | cost | nearest | change | 95 % interval | pairs |  |
|---|---|---|---|---|---|---|
| tasks done | 12.00 | 12.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| tasks failed or not reachable | 0.00 | 0.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| deadlines missed | 1.80 | 1.87 | -0.07 | -0.23 to +0.07 | 30 | no clear difference |
| motion goals missed | - | - | - | - | 0 | not measured |
| contacts | - | - | - | - | 0 | not measured |
| nearest solid, m | - | - | - | - | 0 | not measured |
| closest two robots, m | - | - | - | - | 0 | not measured |
| real loads set down | - | - | - | - | 0 | not measured |
| loads badly placed, slipped or handled while moving | - | - | - | - | 0 | not measured |
| touches of loads with anything else | - | - | - | - | 0 | not measured |
| driven below 20 % battery, m | 0.00 | 0.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| lowest battery, % | 30.41 | 28.00 | +2.41 | -1.26 to +6.63 | 30 | no clear difference |
| wait for an award, s | 84.64 | 86.98 | -2.34 | -5.16 to +0.27 | 30 | no clear difference |
| waiting for floor, s | 542.22 | 563.79 | -21.57 | -90.85 to +40.34 | 30 | no clear difference |
| mean time to done, s | 226.28 | 230.44 | -4.17 | -10.35 to +1.06 | 30 | no clear difference |
| longest time to done, s | 531.20 | 554.93 | -23.73 | -63.39 to +9.33 | 30 | no clear difference |
| all settled after, s | 612.42 | 632.22 | -19.80 | -51.99 to +8.09 | 30 | no clear difference |
| tasks per hour | 75.13 | 72.47 | +2.66 | -0.60 to +6.48 | 30 | no clear difference |
| share of time a robot is on a mission | - | - | - | - | 0 | not measured |
| driven, m | 889.92 | 917.30 | -27.38 | -61.09 to +0.49 | 30 | no clear difference |
| energy PROXY (calculated), kJ | 126.84 | 130.25 | -3.41 | -9.89 to +1.84 | 30 | no clear difference |
| exchanged routes | 1.90 | 2.13 | -0.23 | -0.63 to +0.10 | 30 | no clear difference |
| against a one-way lane, m | - | - | - | - | 0 | not measured |
| lateral error, rms, cm | - | - | - | - | 0 | not measured |
| lateral error, largest, cm | - | - | - | - | 0 | not measured |
| heading error, rms, deg | - | - | - | - | 0 | not measured |
| robots broken down | 0.67 | 0.77 | -0.10 | -0.20 to +0.00 | 30 | no clear difference |
| of these back in service | 0.67 | 0.77 | -0.10 | -0.20 to +0.00 | 30 | no clear difference |
| auction decision, median ms | - | - | - | - | 0 | not measured |
| processor, % | - | - | - | - | 0 | not measured |
| most memory, MB | - | - | - | - | 0 | not measured |
| real-time factor | - | - | - | - | 0 | not measured |
| clean end of all programs | - | - | - | - | 0 | not measured |

### Point robots, no physics: freight

30 of 30 declared pairs are complete. In 16 pairs both rules gave the same figures. Of 208 awards of the cost auction with two or more bids, the cheapest robot was also the nearest in 159.

| mean per run | cost | nearest | change | 95 % interval | pairs |  |
|---|---|---|---|---|---|---|
| tasks done | 9.00 | 9.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| tasks failed or not reachable | 0.00 | 0.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| deadlines missed | 0.10 | 0.13 | -0.03 | -0.10 to +0.00 | 30 | no clear difference |
| motion goals missed | - | - | - | - | 0 | not measured |
| contacts | - | - | - | - | 0 | not measured |
| nearest solid, m | - | - | - | - | 0 | not measured |
| closest two robots, m | - | - | - | - | 0 | not measured |
| real loads set down | 2.00 | 2.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| loads badly placed, slipped or handled while moving | - | - | - | - | 0 | not measured |
| touches of loads with anything else | - | - | - | - | 0 | not measured |
| driven below 20 % battery, m | 0.00 | 0.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| lowest battery, % | 43.66 | 43.33 | +0.33 | -0.16 to +0.81 | 30 | no clear difference |
| wait for an award, s | 40.89 | 41.65 | -0.76 | -2.41 to +1.21 | 30 | no clear difference |
| waiting for floor, s | 208.00 | 210.39 | -2.39 | -17.02 to +12.96 | 30 | no clear difference |
| mean time to done, s | 150.27 | 152.51 | -2.24 | -4.97 to +0.59 | 30 | no clear difference |
| longest time to done, s | 440.00 | 449.35 | -9.35 | -18.23 to -1.76 | 30 | cost auction better |
| all settled after, s | 566.84 | 576.19 | -9.35 | -18.23 to -1.76 | 30 | cost auction better |
| tasks per hour | 58.26 | 57.22 | +1.03 | +0.21 to +1.98 | 30 | cost auction better |
| share of time a robot is on a mission | - | - | - | - | 0 | not measured |
| driven, m | 555.39 | 555.51 | -0.11 | -2.30 to +1.84 | 30 | no clear difference |
| energy PROXY (calculated), kJ | 76.83 | 76.97 | -0.14 | -0.87 to +0.58 | 30 | no clear difference |
| exchanged routes | 2.07 | 2.10 | -0.03 | -0.10 to +0.00 | 30 | no clear difference |
| against a one-way lane, m | - | - | - | - | 0 | not measured |
| lateral error, rms, cm | - | - | - | - | 0 | not measured |
| lateral error, largest, cm | - | - | - | - | 0 | not measured |
| heading error, rms, deg | - | - | - | - | 0 | not measured |
| robots broken down | 0.00 | 0.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| of these back in service | 0.00 | 0.00 | +0.00 | +0.00 to +0.00 | 30 | no clear difference |
| auction decision, median ms | - | - | - | - | 0 | not measured |
| processor, % | - | - | - | - | 0 | not measured |
| most memory, MB | - | - | - | - | 0 | not measured |
| real-time factor | - | - | - | - | 0 | not measured |
| clean end of all programs | - | - | - | - | 0 | not measured |

