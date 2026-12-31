# UAST dynamic-margin validation

Generated 2026-12-31 11:44:09 (tracking/range window 3–40 s simulation).

## Comparison

| metric | baseline | loop_pilot11 | loop_pilot13 | demo_final |
|---|---:|---:|---:|---:|
| runs | 12 | 1 | 1 | 1 |
| contact-free runs | 7 | 1 | 1 | 1 |
| tracker dynamic contacts | 4 | 0 | 0 | 0 |
| tracker gate contacts | 2 | 0 | 0 | 0 |
| target dynamic contacts | 13 | 0 | 0 | 0 |
| target-contact-free runs | 4 | 1 | 1 | 1 |
| worst min dynamic gap (m) | -0.12 | 0.23 | 0.50 | 0.59 |
| worst target dynamic gap (m) | -0.12 | 0.32 | 0.30 | 0.30 |
| mean per-run min gap (m) | 0.02 | 0.23 | 0.50 | 0.59 |
| median per-run min gap (m) | 0.03 | 0.23 | 0.50 | 0.59 |
| <0.10 m samples | 190 | 0 | 0 | 0 |
| <0.20 m samples | 387 | 0 | 0 | 0 |
| tracking ratio | 0.875 | 0.899 | 0.622 | 0.626 |
| tracking ratio (after target starts) | 0.879 | 0.900 | 0.623 | 0.627 |
| mean range (m) | 2.47 | 3.69 | 4.01 | 4.14 |
| mean speed (m/s) | 0.68 | 0.63 | 0.58 | 0.74 |
| mean target speed (m/s) | 0.62 | 1.13 | 1.15 | 1.15 |
| mean moving target speed (m/s) | 0.68 | 1.34 | 1.35 | 1.34 |
| first gate mean (sim s) | 25.00 | — | — | — |
| first gate median (sim s) | 20.31 | — | — | — |
| mean RTF | 0.935 | — | — | 0.909 |

## baseline

| phase | speed | sim_end | tracker/dyn contacts | tracker/gate contacts | min dyn gap (m) | target/dyn contacts | target gap (m) | tracking | mean range (m) | mean speed (m/s) | target speed (m/s) | first gate (sim s) | RTF |
|---:|---:|---:|---|---|---|---|---|---:|---:|---:|---:|---:|---:|
| 0.5 | 0.6 | 45.8 | dyn_ped_east | — | -0.09 @22.3s ped_east (SLOW) | dyn_box_east | -0.04 @23.8s box_east | 0.937 | 2.85 | 0.65 | 0.62 | 20.31 | 0.96 |
| 0.5 | 0.85 | 46.1 | — | fpv_gate_annex_entry | 0.03 @11.3s ped_west (CLEAR) | dyn_ped_east | -0.12 @19.5s ped_east | 0.917 | 2.88 | 0.68 | 0.61 | 28.91 | 0.94 |
| 0.5 | 1.1 | 46.0 | — | — | 0.12 @9.2s ped_west (CLEAR) | dyn_ped_east | -0.03 @17.0s ped_east | 0.939 | 2.25 | 0.73 | 0.62 | 20.00 | 0.93 |
| 0 | 0.6 | 45.3 | — | — | 0.01 @4.5s box_west (CLEAR) | dyn_box_east | -0.04 @23.8s box_east | 0.983 | 2.29 | 0.63 | 0.62 | 19.40 | 0.92 |
| 0 | 0.85 | 45.3 | — | — | 0.04 @20.4s ped_east (SIDESTEP) | — | 0.05 @23.9s box_east | 0.605 | 2.93 | 0.78 | 0.62 | 42.96 | 0.94 |
| 0 | 1.1 | 45.2 | — | — | -0.04 @11.2s ped_west (CLEAR) | dyn_ped_east | -0.12 @19.1s ped_east | 0.972 | 2.29 | 0.65 | 0.61 | 19.70 | 0.93 |
| 1.5 | 0.6 | 45.6 | — | fpv_gate_annex_entry | 0.13 @8.1s ped_west (CLEAR) | dyn_ped_east | -0.05 @17.7s ped_east | 0.924 | 2.69 | 0.61 | 0.64 | 29.20 | — |
| 1.5 | 0.85 | 45.5 | — | — | 0.15 @6.1s ped_west (CLEAR) | — | 0.02 @24.2s box_east | 0.960 | 2.33 | 0.68 | 0.61 | 19.25 | 0.94 |
| 1.5 | 1.1 | 45.2 | dyn_box_west,dyn_ped_west | — | -0.12 @10.1s ped_west (CLEAR) | — | 0.27 @3.9s ped_west | 0.638 | 2.19 | 0.72 | 0.61 | 40.60 | 0.91 |
| 1 | 0.6 | 45.2 | — | — | -0.01 @10.3s ped_west (CLEAR) | dyn_ped_east | -0.05 @18.1s ped_east | 0.937 | 2.23 | 0.67 | 0.61 | 19.30 | — |
| 1 | 0.85 | 46.1 | — | — | 0.11 @5.5s box_west (CLEAR) | dyn_ped_east | -0.05 @18.3s ped_east | 0.977 | 2.22 | 0.68 | 0.65 | 19.81 | 0.94 |
| 1 | 1.1 | 45.9 | dyn_ped_east | — | -0.07 @22.5s ped_east (SLOW) | — | 0.03 @23.9s box_east | 0.707 | 2.50 | 0.64 | 0.62 | 20.55 | 0.94 |

- runs: **12**, contact-free (tracker vs dyn/gate): **7**
- tracker dynamic contacts: **4**, tracker gate contacts: **2**
- target dynamic contacts: **13**; target-contact-free runs: **4/12**, worst target gap: **-0.12 m**
- worst minimum dynamic gap: **-0.12 m** (p1.5_s1.1_r1 @ 10.129 s, dyn_ped_west)
- mean/median per-run min gap: 0.02 / 0.03 m
- low-margin samples: 190 below 0.10 m, 387 below 0.20 m
- mean tracking ratio: 0.875; mean range: 2.47 m; mean speed: 0.68 m/s; mean target speed (all / moving): 0.62 / 0.68 m/s
- first gate PASSED: mean 25.00 s, median 20.31 s
- guard totals: {'CLEAR': 8606, 'SLOW': 1179, 'SIDESTEP': 1321, 'YIELD_SIDESTEP': 209, 'YIELD_SLOW': 156, 'YIELD_RETREAT': 89, 'YIELD_BRAKE': 23, 'BRAKE': 62, 'RETREAT': 71, 'NO_SCAN': 1}
- RTF: mean 0.935 (from follower wall/sim stamps; run start excluded)

### By speed

| speed | runs | tracker dyn | tracker gate | worst gap | target dyn | target gap | tracking | range | speed | target speed | first gate |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.6 | 4 | 1 | 1 | -0.09 | 4 | -0.05 | 0.945 | 2.52 | 0.64 | 0.62/0.69 | 22.05 |
| 0.85 | 4 | 0 | 1 | 0.03 | 5 | -0.12 | 0.865 | 2.59 | 0.71 | 0.62/0.69 | 27.73 |
| 1.1 | 4 | 3 | 0 | -0.12 | 4 | -0.12 | 0.814 | 2.31 | 0.68 | 0.62/0.68 | 25.21 |

### By phase

| phase | runs | tracker dyn | tracker gate | worst gap | target dyn | target gap | tracking | range | speed | target speed | first gate |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.0 | 3 | 0 | 0 | -0.04 | 3 | -0.12 | 0.853 | 2.50 | 0.69 | 0.62/0.68 | 27.35 |
| 0.5 | 3 | 1 | 1 | -0.09 | 6 | -0.12 | 0.931 | 2.66 | 0.69 | 0.62/0.68 | 23.07 |
| 1.0 | 3 | 1 | 0 | -0.07 | 3 | -0.05 | 0.874 | 2.32 | 0.67 | 0.63/0.69 | 19.89 |
| 1.5 | 3 | 2 | 1 | -0.12 | 1 | -0.05 | 0.841 | 2.40 | 0.67 | 0.62/0.69 | 29.68 |

## loop_pilot11

| phase | speed | sim_end | tracker/dyn contacts | tracker/gate contacts | min dyn gap (m) | target/dyn contacts | target gap (m) | tracking | mean range (m) | mean speed (m/s) | target speed (m/s) | first gate (sim s) | RTF |
|---:|---:|---:|---|---|---|---|---|---:|---:|---:|---:|---:|---:|
| 0.5 | 0.85 | 45.7 | — | — | 0.23 @31.3s ped_east (CLEAR) | — | 0.32 @21.4s ped_east | 0.899 | 3.69 | 0.63 | 1.13 | — | — |

- runs: **1**, contact-free (tracker vs dyn/gate): **1**
- tracker dynamic contacts: **0**, tracker gate contacts: **0**
- target dynamic contacts: **0**; target-contact-free runs: **1/1**, worst target gap: **0.32 m**
- worst minimum dynamic gap: **0.23 m** (p0.5_s0.85_r1 @ 31.31 s, dyn_ped_east)
- mean/median per-run min gap: 0.23 / 0.23 m
- low-margin samples: 0 below 0.10 m, 0 below 0.20 m
- mean tracking ratio: 0.899; mean range: 3.69 m; mean speed: 0.63 m/s; mean target speed (all / moving): 1.13 / 1.34 m/s
- first gate PASSED: mean — s, median — s
- guard totals: {'CLEAR': 637, 'SLOW': 170, 'SIDESTEP': 109, 'YIELD_SIDESTEP': 26, 'YIELD_SLOW': 5, 'YIELD_BRAKE': 8, 'YIELD_RETREAT': 7, 'RETREAT': 8, 'BRAKE': 12}
- RTF: mean — (from follower wall/sim stamps; run start excluded)

### By speed

| speed | runs | tracker dyn | tracker gate | worst gap | target dyn | target gap | tracking | range | speed | target speed | first gate |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.85 | 1 | 0 | 0 | 0.23 | 0 | 0.32 | 0.899 | 3.69 | 0.63 | 1.13/1.34 | — |

### By phase

| phase | runs | tracker dyn | tracker gate | worst gap | target dyn | target gap | tracking | range | speed | target speed | first gate |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.5 | 1 | 0 | 0 | 0.23 | 0 | 0.32 | 0.899 | 3.69 | 0.63 | 1.13/1.34 | — |

## loop_pilot13

| phase | speed | sim_end | tracker/dyn contacts | tracker/gate contacts | min dyn gap (m) | target/dyn contacts | target gap (m) | tracking | mean range (m) | mean speed (m/s) | target speed (m/s) | first gate (sim s) | RTF |
|---:|---:|---:|---|---|---|---|---|---:|---:|---:|---:|---:|---:|
| 0.5 | 0.85 | 45.7 | — | — | 0.50 @20.8s box_doorway (SIDESTEP) | — | 0.30 @21.1s ped_east | 0.622 | 4.01 | 0.58 | 1.15 | — | — |

- runs: **1**, contact-free (tracker vs dyn/gate): **1**
- tracker dynamic contacts: **0**, tracker gate contacts: **0**
- target dynamic contacts: **0**; target-contact-free runs: **1/1**, worst target gap: **0.30 m**
- worst minimum dynamic gap: **0.50 m** (p0.5_s0.85_r1 @ 20.824 s, dyn_box_doorway)
- mean/median per-run min gap: 0.50 / 0.50 m
- low-margin samples: 0 below 0.10 m, 0 below 0.20 m
- mean tracking ratio: 0.622; mean range: 4.01 m; mean speed: 0.58 m/s; mean target speed (all / moving): 1.15 / 1.35 m/s
- first gate PASSED: mean — s, median — s
- guard totals: {'CLEAR': 696, 'YIELD_SIDESTEP': 11, 'SLOW': 135, 'YIELD_SLOW': 6, 'YIELD_BRAKE': 1, 'YIELD_RETREAT': 4, 'SIDESTEP': 116, 'BRAKE': 7, 'RETREAT': 6}
- RTF: mean — (from follower wall/sim stamps; run start excluded)

### By speed

| speed | runs | tracker dyn | tracker gate | worst gap | target dyn | target gap | tracking | range | speed | target speed | first gate |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.85 | 1 | 0 | 0 | 0.50 | 0 | 0.30 | 0.622 | 4.01 | 0.58 | 1.15/1.35 | — |

### By phase

| phase | runs | tracker dyn | tracker gate | worst gap | target dyn | target gap | tracking | range | speed | target speed | first gate |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.5 | 1 | 0 | 0 | 0.50 | 0 | 0.30 | 0.622 | 4.01 | 0.58 | 1.15/1.35 | — |

## demo_final

| phase | speed | sim_end | tracker/dyn contacts | tracker/gate contacts | min dyn gap (m) | target/dyn contacts | target gap (m) | tracking | mean range (m) | mean speed (m/s) | target speed (m/s) | first gate (sim s) | RTF |
|---:|---:|---:|---|---|---|---|---|---:|---:|---:|---:|---:|---:|
| 0.5 | 0.85 | 45.9 | — | — | 0.59 @27.3s ped_east (CLEAR) | — | 0.30 @21.1s ped_east | 0.626 | 4.14 | 0.74 | 1.15 | — | 0.91 |

- runs: **1**, contact-free (tracker vs dyn/gate): **1**
- tracker dynamic contacts: **0**, tracker gate contacts: **0**
- target dynamic contacts: **0**; target-contact-free runs: **1/1**, worst target gap: **0.30 m**
- worst minimum dynamic gap: **0.59 m** (p0.5_s0.85_r1 @ 27.324 s, dyn_ped_east)
- mean/median per-run min gap: 0.59 / 0.59 m
- low-margin samples: 0 below 0.10 m, 0 below 0.20 m
- mean tracking ratio: 0.626; mean range: 4.14 m; mean speed: 0.74 m/s; mean target speed (all / moving): 1.15 / 1.34 m/s
- first gate PASSED: mean — s, median — s
- guard totals: {'CLEAR': 765, 'SLOW': 62, 'SIDESTEP': 133, 'YIELD_SIDESTEP': 10, 'YIELD_SLOW': 3, 'BRAKE': 6, 'YIELD_RETREAT': 2}
- RTF: mean 0.909 (from follower wall/sim stamps; run start excluded)

### By speed

| speed | runs | tracker dyn | tracker gate | worst gap | target dyn | target gap | tracking | range | speed | target speed | first gate |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.85 | 1 | 0 | 0 | 0.59 | 0 | 0.30 | 0.626 | 4.14 | 0.74 | 1.15/1.34 | — |

### By phase

| phase | runs | tracker dyn | tracker gate | worst gap | target dyn | target gap | tracking | range | speed | target speed | first gate |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.5 | 1 | 0 | 0 | 0.59 | 0 | 0.30 | 0.626 | 4.14 | 0.74 | 1.15/1.34 | — |
