# Batch 17B planning-only regression

Sample indices 1–20 use the original seed 20261129; 21–30 are subsequent deterministic samples, held out from planner development. These are private planning results, not physical sorting outcomes.

| Sample | Colour | Pickup X,Y m | Baseline | Improved |
|---:|---|---|---|---|
| 1 | red | -0.01720, 0.13931 | not run | not run |
| 2 | green | 0.09169, 0.12238 | not run | not run |
| 3 | red | -0.04689, 0.14347 | not run | not run |
| 4 | red | 0.08473, 0.12324 | not run | not run |
| 5 | blue | 0.03296, 0.13693 | not run | not run |
| 6 | green | -0.05622, 0.12972 | not run | not run |
| 7 | blue | -0.00806, 0.14918 | not run | not run |
| 8 | blue | -0.06419, 0.13765 | PASS (42.9 s; 1 candidates) | PASS (44.6 s; 1 candidates) |
| 9 | blue | 0.05819, 0.13477 | not run | not run |
| 10 | green | 0.09072, 0.11446 | REJECTED (74.1 s; unavailable candidates) | REJECTED (31.5 s; 7 candidates) |
| 11 | green | 0.01301, 0.15217 | not run | not run |
| 12 | red | 0.05033, 0.14126 | PASS (111.9 s; 8 candidates) | PASS (110.5 s; 8 candidates) |
| 13 | blue | -0.03881, 0.14407 | PASS (94.6 s; 8 candidates) | PASS (73.9 s; 7 candidates) |
| 14 | green | 0.03804, 0.13541 | PASS (69.1 s; 8 candidates) | PASS (65.5 s; 7 candidates) |
| 15 | red | -0.00474, 0.14336 | not run | not run |
| 16 | red | 0.01248, 0.15327 | PASS (74.7 s; 1 candidates) | PASS (72.8 s; 1 candidates) |
| 17 | blue | 0.04312, 0.14521 | PASS (67.1 s; 1 candidates) | PASS (57.4 s; 1 candidates) |
| 18 | blue | -0.03046, 0.14857 | PASS (63.8 s; 1 candidates) | PASS (55.8 s; 1 candidates) |
| 19 | red | 0.05087, 0.13508 | PASS (80.4 s; 8 candidates) | PASS (75.9 s; 7 candidates) |
| 20 | green | -0.06178, 0.13697 | TIMEOUT (191.6 s; unavailable candidates) | REJECTED (54.3 s; 7 candidates) |
| 21 | red | -0.00384, 0.15095 | PASS (71.6 s; 1 candidates) | PASS (62.1 s; 1 candidates) |
| 22 | blue | 0.02043, 0.13880 | PASS (71.7 s; 8 candidates) | PASS (74.7 s; 7 candidates) |
| 23 | green | 0.01448, 0.14947 | PASS (121.4 s; 8 candidates) | PASS (98.6 s; 7 candidates) |
| 24 | green | 0.05903, 0.13056 | PASS (73.8 s; 8 candidates) | PASS (68.6 s; 7 candidates) |
| 25 | blue | 0.02741, 0.14764 | PASS (141.5 s; 8 candidates) | PASS (115.0 s; 7 candidates) |
| 26 | red | -0.01409, 0.14324 | PASS (84.9 s; 8 candidates) | PASS (84.0 s; 7 candidates) |
| 27 | blue | -0.00982, 0.14513 | PASS (66.1 s; 8 candidates) | PASS (74.5 s; 7 candidates) |
| 28 | green | 0.08741, 0.11413 | not run | not run |
| 29 | blue | -0.04097, 0.13904 | not run | not run |
| 30 | green | 0.04807, 0.13696 | not run | not run |

Baseline: 15/17 tested; mean planning time 88.3 s.

Improved: 15/17 tested; mean planning time 71.8 s.

Paired cases: 17; baseline passed 15, improved passed 15.
Mean paired time difference (improved minus baseline): -16.5 s.

The improved fast path returns the first complete pickup-and-carry plan. If it fails, the fallback ranks validated alternatives by modeled clearance, joint-limit margin and transit length. Exact historical scenes were not retained. Candidate snapshots and replayed trajectories are saved alongside stage-specific private scenes and bounded checked-state traces for newer rejections. Python MoveIt contact conversion remains unavailable; the separate C++ tool can report contacts on captured scenes. Missing per-phase or clearance fields in early records are unavailable rather than zero.
