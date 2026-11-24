# pilot_v1 scene validity (pilot_validity.py)

Rule 2 (post-encounter re-approach, allowance 4.0 s, goal region 2.0 m): after its encounter ended a pedestrian is never < 2.0 m from the robot outside the FOV (robot late by 0..allowance), and does not enter the goal region before the nominal arrival + allowance. Scene valid = rule 1 and rule 2. Per-scene columns in validity.csv.

Rule 1: every interacting pedestrian enters the camera FOV (87 deg, 0.3-7.0 m, not fully occluded by the known static map or other pedestrians) at least t_min before the nominal min-distance time; t_min = reachable-set yield time (limits a in [-2, 1], |w| <= 1.2, v <= 1.5, 0.3 s delay, margin 0.093 m on 0.50 m).

| scenario | ped | d_min (m) | t_mind (s) | FOV entry (s) | lead (s) | t_min (s) | margin (s) | range at entry (m) | valid | reason |
|---|---|---|---|---|---|---|---|---|---|---|
| pilot1_P1_M2_I2_low_s1001 | 101 | 0.08 | 10.45 | 7.05 | 3.40 | 1.40 | 2.00 | 7.11 | yes |  |
| pilot1_P1_M2_I2_low_s1001 | 102 | 1.26 | 12.70 | 2.00 | 10.70 | 0.00 | 10.70 | 7.20 | yes |  |
| pilot1_P1_M2_I2_low_s1002 | 101 | 0.08 | 11.05 | 7.75 | 3.30 | 1.40 | 1.90 | 7.59 | yes |  |
| pilot1_P1_M2_I2_low_s1002 | 102 | 1.26 | 13.20 | 6.65 | 6.55 | 0.00 | 6.55 | 5.21 | yes |  |
| pilot1_P1_M2_I2_low_s1004 | 101 | 0.04 | 10.75 | 6.70 | 4.05 | 1.40 | 2.65 | 7.57 | yes |  |
| pilot1_P1_M2_I2_low_s1004 | 102 | 0.19 | 13.80 | 5.75 | 8.05 | 1.40 | 6.65 | 6.70 | yes |  |
| pilot1_P1_M2_I2_low_s1005 | 101 | 1.24 | 13.15 | 5.50 | 7.65 | 0.00 | 7.65 | 6.19 | yes |  |
| pilot1_P1_M2_I2_low_s1005 | 102 | 0.11 | 11.40 | 7.20 | 4.20 | 1.30 | 2.90 | 7.32 | yes |  |
| pilot1_P1_M2_I2_low_s1011 | 101 | 0.06 | 10.95 | 6.95 | 4.00 | 1.30 | 2.70 | 7.26 | yes |  |
| pilot1_P1_M2_I2_low_s1011 | 102 | 1.12 | 12.75 | 7.25 | 5.50 | 0.00 | 5.50 | 5.03 | yes |  |
| pilot1_P1_M2_I2_low_s1012 | 101 | 1.28 | 13.25 | 4.75 | 8.50 | 0.00 | 8.50 | 7.25 | yes |  |
| pilot1_P1_M2_I2_low_s1012 | 102 | 0.08 | 11.95 | 7.25 | 4.70 | 1.40 | 3.30 | 7.31 | yes |  |
| pilot1_P1_M2_I2_low_s1014 | 101 | 1.16 | 12.75 | 2.00 | 10.75 | 0.00 | 10.75 | 7.22 | yes |  |
| pilot1_P1_M2_I2_low_s1014 | 102 | 0.04 | 11.65 | 6.90 | 4.75 | 1.40 | 3.35 | 7.39 | yes |  |
| pilot1_P2_M2_I2_low_s1001 | 101 | 0.08 | 10.45 | 7.05 | 3.40 | 1.40 | 2.00 | 7.11 | yes |  |
| pilot1_P2_M2_I2_low_s1001 | 102 | 1.26 | 12.70 | 2.00 | 10.70 | 0.00 | 10.70 | 7.20 | yes |  |
| pilot1_P2_M2_I2_low_s1002 | 101 | 0.08 | 11.05 | 7.75 | 3.30 | 1.40 | 1.90 | 7.59 | yes |  |
| pilot1_P2_M2_I2_low_s1002 | 102 | 1.26 | 13.20 | 6.65 | 6.55 | 0.00 | 6.55 | 5.21 | yes |  |
| pilot1_P2_M2_I2_low_s1004 | 101 | 0.04 | 10.75 | 6.70 | 4.05 | 1.40 | 2.65 | 7.57 | yes |  |
| pilot1_P2_M2_I2_low_s1004 | 102 | 0.19 | 13.80 | 5.75 | 8.05 | 1.40 | 6.65 | 6.70 | yes |  |
| pilot1_P2_M2_I2_low_s1005 | 101 | 1.24 | 13.15 | 5.50 | 7.65 | 0.00 | 7.65 | 6.19 | yes |  |
| pilot1_P2_M2_I2_low_s1005 | 102 | 0.11 | 11.40 | 7.20 | 4.20 | 1.30 | 2.90 | 7.32 | yes |  |
| pilot1_P2_M2_I2_low_s1011 | 101 | 0.06 | 10.95 | 6.95 | 4.00 | 1.30 | 2.70 | 7.26 | yes |  |
| pilot1_P2_M2_I2_low_s1011 | 102 | 1.12 | 12.75 | 7.25 | 5.50 | 0.00 | 5.50 | 5.03 | yes |  |
| pilot1_P2_M2_I2_low_s1012 | 101 | 1.28 | 13.25 | 4.75 | 8.50 | 0.00 | 8.50 | 7.25 | yes |  |
| pilot1_P2_M2_I2_low_s1012 | 102 | 0.08 | 11.95 | 7.25 | 4.70 | 1.40 | 3.30 | 7.31 | yes |  |
| pilot1_P2_M2_I2_low_s1014 | 101 | 1.16 | 12.75 | 2.00 | 10.75 | 0.00 | 10.75 | 7.22 | yes |  |
| pilot1_P2_M2_I2_low_s1014 | 102 | 0.04 | 11.65 | 6.90 | 4.75 | 1.40 | 3.35 | 7.39 | yes |  |
| pilot1_P3_M2_I4_low_s1001 | 101 | 1.35 | 8.95 | 5.70 | 3.25 | 0.00 | 3.25 | 7.16 | yes |  |
| pilot1_P3_M2_I4_low_s1001 | 111 | 0.87 | 10.70 | 4.75 | 5.95 | 0.00 | 5.95 | 4.03 | yes |  |
| pilot1_P3_M2_I4_low_s1003 | 101 | 1.07 | 13.40 | 8.00 | 5.40 | 0.00 | 5.40 | 5.94 | yes |  |
| pilot1_P3_M2_I4_low_s1004 | 101 | 1.26 | 8.55 | 5.30 | 3.25 | 0.00 | 3.25 | 7.35 | yes |  |
| pilot1_P3_M2_I4_low_s1004 | 108 | 1.52 | 15.05 | 2.30 | 12.75 | 0.00 | 12.75 | 7.40 | yes |  |
| pilot1_P3_M2_I4_low_s1006 | 101 | 1.31 | 12.75 | 6.15 | 6.60 | 0.00 | 6.60 | 6.73 | yes |  |
| pilot1_P3_M2_I4_low_s1012 | 101 | 3.76 | 7.65 | 3.90 | 3.75 | 0.00 | 3.75 | 7.53 | yes |  |
| pilot1_P3_M2_I4_low_s1013 | 101 | 1.29 | 10.50 | 7.15 | 3.35 | 0.00 | 3.35 | 7.21 | yes |  |
| pilot1_P3_M2_I4_low_s1013 | 109 | 0.18 | 10.00 | 7.10 | 2.90 | 1.10 | 1.80 | 7.20 | yes |  |
| pilot1_P3_M2_I4_low_s1015 | 101 | 0.11 | 11.60 | 8.45 | 3.15 | 1.30 | 1.85 | 4.50 | yes |  |
| pilot1_P4_M1_I6_mid_s1001 | 101 | 6.09 | 4.20 | 2.40 | 1.80 | 0.00 | 1.80 | 7.26 | yes |  |
| pilot1_P4_M1_I6_mid_s1001 | 102 | 1.69 | 7.10 | 3.85 | 3.25 | 0.00 | 3.25 | 8.04 | yes |  |
| pilot1_P4_M1_I6_mid_s1001 | 133 | 4.78 | 17.40 | 13.80 | 3.60 | 0.00 | 3.60 | 7.34 | yes |  |
| pilot1_P4_M1_I6_mid_s1001 | 135 | 3.82 | 16.40 | 5.15 | 11.25 | 0.00 | 11.25 | 5.95 | yes |  |
| pilot1_P4_M1_I6_mid_s1002 | 101 | 1.81 | 13.65 | 9.75 | 3.90 | 0.00 | 3.90 | 7.44 | yes |  |
| pilot1_P4_M1_I6_mid_s1002 | 102 | 0.07 | 12.50 | 8.85 | 3.65 | 1.40 | 2.25 | 7.20 | yes |  |
| pilot1_P4_M1_I6_mid_s1002 | 104 | 4.75 | 15.80 | 9.80 | 6.00 | 0.00 | 6.00 | 7.27 | yes |  |
| pilot1_P4_M1_I6_mid_s1002 | 114 | 5.03 | 15.80 | 8.25 | 7.55 | 0.00 | 7.55 | 7.18 | yes |  |
| pilot1_P4_M1_I6_mid_s1003 | 101 | 0.05 | 9.95 | 6.60 | 3.35 | 1.40 | 1.95 | 7.23 | yes |  |
| pilot1_P4_M1_I6_mid_s1003 | 103 | 4.80 | 16.65 | 3.35 | 13.30 | 0.00 | 13.30 | 7.26 | yes |  |
| pilot1_P4_M1_I6_mid_s1003 | 107 | 2.14 | 9.75 | 6.70 | 3.05 | 1.20 | 1.85 | 7.59 | yes |  |
| pilot1_P4_M1_I6_mid_s1003 | 114 | 3.75 | 15.75 | 3.80 | 11.95 | 0.00 | 11.95 | 6.93 | yes |  |
| pilot1_P4_M1_I6_mid_s1004 | 101 | 2.20 | 7.00 | 4.05 | 2.95 | 0.00 | 2.95 | 7.50 | yes |  |
| pilot1_P4_M1_I6_mid_s1004 | 108 | 4.79 | 4.40 | 1.30 | 3.10 | 0.00 | 3.10 | 7.25 | yes |  |
| pilot1_P4_M1_I6_mid_s1004 | 133 | 3.75 | 15.75 | 1.45 | 14.30 | 0.00 | 14.30 | 7.23 | yes |  |
| pilot1_P4_M1_I6_mid_s1004 | 149 | 4.61 | 15.75 | 3.70 | 12.05 | 0.00 | 12.05 | 6.14 | yes |  |
| pilot1_P4_M1_I6_mid_s1005 | 101 | 2.50 | 15.75 | 1.15 | 14.60 | 0.00 | 14.60 | 7.22 | yes |  |
| pilot1_P4_M1_I6_mid_s1005 | 102 | 2.29 | 8.75 | 6.05 | 2.70 | 0.00 | 2.70 | 4.22 | yes |  |
| pilot1_P4_M1_I6_mid_s1005 | 119 | 5.10 | 15.80 | 12.95 | 2.85 | 0.00 | 2.85 | 5.61 | yes |  |
| pilot1_P4_M1_I6_mid_s1005 | 120 | 0.13 | 12.10 | 8.75 | 3.35 | 1.40 | 1.95 | 7.16 | yes |  |
| pilot1_P4_M1_I6_mid_s1006 | 101 | 3.06 | 16.15 | 5.90 | 10.25 | 0.00 | 10.25 | 3.60 | yes |  |
| pilot1_P4_M1_I6_mid_s1006 | 102 | 1.46 | 14.80 | 11.80 | 3.00 | 0.00 | 3.00 | 7.55 | yes |  |
| pilot1_P4_M1_I6_mid_s1006 | 103 | 5.11 | 16.20 | 6.65 | 9.55 | 0.00 | 9.55 | 5.82 | yes |  |
| pilot1_P4_M1_I6_mid_s1006 | 200 | 3.49 | 9.60 | 5.00 | 4.60 | 0.00 | 4.60 | 8.05 | yes |  |
| pilot1_P4_M1_I6_mid_s1007 | 101 | 0.06 | 7.05 | 4.10 | 2.95 | 1.30 | 1.65 | 7.21 | yes |  |
| pilot1_P4_M1_I6_mid_s1007 | 102 | 2.96 | 15.35 | 1.50 | 13.85 | 0.00 | 13.85 | 7.29 | yes |  |
| pilot1_P4_M1_I6_mid_s1007 | 114 | 3.90 | 15.80 | 8.40 | 7.40 | 0.00 | 7.40 | 4.37 | yes |  |
| pilot1_P4_M1_I6_mid_s1007 | 115 | 2.07 | 6.55 | 3.40 | 3.15 | 0.80 | 2.35 | 7.48 | yes |  |
| pilot1_P4_M1_I6_mid_s1011 | 101 | 0.69 | 6.50 | 3.30 | 3.20 | 0.00 | 3.20 | 7.30 | yes |  |
| pilot1_P4_M1_I6_mid_s1011 | 109 | 4.27 | 15.75 | 1.70 | 14.05 | 0.00 | 14.05 | 7.23 | yes |  |
| pilot1_P4_M1_I6_mid_s1011 | 110 | 3.32 | 15.10 | 1.35 | 13.75 | 0.00 | 13.75 | 7.46 | yes |  |
| pilot1_P4_M1_I6_mid_s1011 | 136 | 5.10 | 15.80 | 8.80 | 7.00 | 0.00 | 7.00 | 6.45 | yes |  |
| pilot1_P4_M1_I6_mid_s1012 | 101 | 4.26 | 14.45 | 2.10 | 12.35 | 0.00 | 12.35 | 7.51 | yes |  |
| pilot1_P4_M1_I6_mid_s1012 | 102 | 2.85 | 5.65 | 0.00 | 5.65 | 0.00 | 5.65 | 7.71 | yes |  |
| pilot1_P4_M1_I6_mid_s1012 | 106 | 3.77 | 15.75 | 2.55 | 13.20 | 0.00 | 13.20 | 7.28 | yes |  |
| pilot1_P4_M1_I6_mid_s1012 | 113 | 0.88 | 7.20 | 4.30 | 2.90 | 0.00 | 2.90 | 7.25 | yes |  |
| pilot1_P4_M1_I6_mid_s1013 | 101 | 3.10 | 6.20 | 1.90 | 4.30 | 0.00 | 4.30 | 7.19 | yes |  |
| pilot1_P4_M1_I6_mid_s1013 | 102 | 2.08 | 10.05 | 6.90 | 3.15 | 0.00 | 3.15 | 7.44 | yes |  |
| pilot1_P4_M1_I6_mid_s1013 | 110 | 4.41 | 7.55 | 3.75 | 3.80 | 0.00 | 3.80 | 7.50 | yes |  |
| pilot1_P4_M1_I6_mid_s1013 | 205 | 0.89 | 11.00 | 7.70 | 3.30 | 0.00 | 3.30 | 7.28 | yes |  |
| pilot1_P4_M1_I6_mid_s1014 | 101 | 4.02 | 6.15 | 1.45 | 4.70 | 0.00 | 4.70 | 7.31 | yes |  |
| pilot1_P4_M1_I6_mid_s1014 | 102 | 2.66 | 9.10 | 5.55 | 3.55 | 0.60 | 2.95 | 8.58 | yes |  |
| pilot1_P4_M1_I6_mid_s1014 | 105 | 0.32 | 9.60 | 6.60 | 3.00 | 1.10 | 1.90 | 7.21 | yes |  |
| pilot1_P4_M1_I6_mid_s1014 | 119 | 2.39 | 15.85 | 5.00 | 10.85 | 0.00 | 10.85 | 3.23 | yes |  |
| pilot1_P5_M1_I1_low_s1001 | 101 | 0.20 | 10.00 | 6.90 | 3.10 | 1.30 | 1.80 | 7.24 | yes |  |
| pilot1_P5_M1_I1_low_s1002 | 101 | 0.09 | 7.55 | 3.30 | 4.25 | 1.30 | 2.95 | 7.22 | yes |  |
| pilot1_P5_M1_I1_low_s1003 | 101 | 0.05 | 8.45 | 3.95 | 4.50 | 1.40 | 3.10 | 7.22 | yes |  |
| pilot1_P5_M1_I1_low_s1011 | 101 | 0.01 | 8.90 | 5.60 | 3.30 | 1.40 | 1.90 | 7.23 | yes |  |
| pilot1_P5_M1_I1_low_s1012 | 101 | 0.06 | 10.20 | 6.55 | 3.65 | 1.40 | 2.25 | 7.22 | yes |  |
| pilot1_P5_M1_I1_low_s1013 | 101 | 0.86 | 7.35 | 3.85 | 3.50 | 0.00 | 3.50 | 7.61 | yes |  |

## Seed selection (first 3 generated AND valid seeds per range)

- P1/pilot: selected [1001, 1002, 1005]; skipped 1003 (generation failed (30 outer attempts, 3145 s): attempt 0: I2: 40 attempts failed; last: va); 1004 (invalid: post-encounter: ped 102 enters the goal region (1.56 m from the goal) at t=13.85 ); 1006 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1007 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1008 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1009 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1010 (not attempted (the range already had 3 valid seeds, or the generator was not run for it))
- P1/calibration: selected [1011, 1012, 1014]; skipped 1013 (generation failed (30 outer attempts, 1860 s): attempt 0: I2: 40 attempts failed; last: va); 1015 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1016 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1017 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1018 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1019 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1020 (not attempted (the range already had 3 valid seeds, or the generator was not run for it))
- P2/pilot: selected [1001, 1002, 1005]; skipped 1003 (generation failed (30 outer attempts, 3145 s): attempt 0: I2: 40 attempts failed; last: va); 1004 (invalid: post-encounter: ped 102 enters the goal region (1.56 m from the goal) at t=13.85 ); 1006 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1007 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1008 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1009 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1010 (not attempted (the range already had 3 valid seeds, or the generator was not run for it))
- P2/calibration: selected [1011, 1012, 1014]; skipped 1013 (generation failed (30 outer attempts, 1860 s): attempt 0: I2: 40 attempts failed; last: va); 1015 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1016 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1017 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1018 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1019 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1020 (not attempted (the range already had 3 valid seeds, or the generator was not run for it))
- P3/pilot: selected [1001, 1003, 1006]; skipped 1002 (generation failed (30 outer attempts, 1220 s): attempt 0: I4: 40 attempts failed; last: I4); 1004 (invalid: post-encounter: ped 108 enters the goal region (1.52 m from the goal) at t=15.10 ); 1005 (generation failed (30 outer attempts, 661 s): attempt 0: I4: 40 attempts failed; last: I4 ); 1007 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1008 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1009 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1010 (not attempted (the range already had 3 valid seeds, or the generator was not run for it))
- P3/calibration: selected [1012, 1013, 1015]; skipped 1011 (generation failed (30 outer attempts, 1099 s): attempt 0: I4: 40 attempts failed; last: I4); 1014 (generation failed (30 outer attempts, 760 s): attempt 0: I4: 40 attempts failed; last: I4 ); 1016 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1017 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1018 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1019 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1020 (not attempted (the range already had 3 valid seeds, or the generator was not run for it))
- P4/pilot: selected [1002, 1003, 1007]; skipped 1001 (invalid: post-encounter: ped 101 enters the goal region (1.98 m from the goal) at t=8.95 s); 1004 (invalid: post-encounter: ped 108 enters the goal region (1.94 m from the goal) at t=9.65 s); 1005 (invalid: post-encounter: ped 102 enters the goal region (1.99 m from the goal) at t=12.05 ); 1006 (invalid: post-encounter: ped 200 enters the goal region (1.96 m from the goal) at t=11.65 ); 1008 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1009 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1010 (not attempted (the range already had 3 valid seeds, or the generator was not run for it))
- P4/calibration: selected [1011, 1012, 1014]; skipped 1013 (invalid: post-encounter: ped 101 enters the goal region (1.96 m from the goal) at t=11.30 ); 1015 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1016 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1017 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1018 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1019 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1020 (not attempted (the range already had 3 valid seeds, or the generator was not run for it))
- P5/pilot: selected [1001, 1002, 1003]; skipped 1004 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1005 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1006 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1007 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1008 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1009 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1010 (not attempted (the range already had 3 valid seeds, or the generator was not run for it))
- P5/calibration: selected [1011, 1012, 1013]; skipped 1014 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1015 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1016 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1017 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1018 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1019 (not attempted (the range already had 3 valid seeds, or the generator was not run for it)); 1020 (not attempted (the range already had 3 valid seeds, or the generator was not run for it))

## 2026-11-24: clause (b) dropped (coordinator/user decision)

The goal-zone clause of rule 2 (clause (b): no pedestrian within 2.0 m of the goal between its closest approach and t_goal_nominal + 4 s) is removed from the validity decision. It was never approved; the user approved only two rejection rules, rear overtakes (rule 1) and out-of-FOV re-approach (rule 2 clause (a)). Clause (b) also rejected visible same-direction flow, which is I6 content. The code path is deleted from pilot_validity.py (not kept as a diagnostic); rule 1 and clause (a) are unchanged (allowance 4.0 s). The text above this section is the state before the change (its per-scene "valid" column and the "Seed selection" list still show the goal-region rejections). All scene files were left as built (md5 of every P*/*.yaml identical before and after the re-evaluation, no scene regenerated); validity.csv, validity_peds.csv, failures.json, manifest.csv, validity_selection.json and the queues were rewritten by `make_pilot_scenes.py --finalize`.

Result: every built scene (38 files) passes rule 1 and clause (a); the 7 seeds rejected before (P1/P2 1004, P3 1004, P4 1001 1004 1005 1006 and P4 calibration 1013; 8 scene files counting the P2 twin) were all rejected by clause (b) alone (no scene was rejected by clause (a) in the final scene set). Selection rule unchanged: per variant the first 3 seeds that generate and pass, in 1001-1010 (pilot) and 1011-1020 (calibration).

| variant | range | old selection | new selection | change |
|---|---|---|---|---|
| P1 = P2 | pilot | 1001 1002 1005 | 1001 1002 1004 | 1004 enters (was clause (b): ped 102 within 1.56 m of the goal at t=13.85 s); 1005 leaves (it is the 4th valid seed) |
| P1 = P2 | calibration | 1011 1012 1014 | 1011 1012 1014 | none |
| P3 | pilot | 1001 1003 1006 | 1001 1003 1004 | 1004 enters (was clause (b): ped 108 within 1.52 m of the goal at t=15.10 s); 1006 leaves |
| P3 | calibration | 1012 1013 1015 | 1012 1013 1015 | none (1011 and 1014 fail to generate) |
| P4 | pilot | 1002 1003 1007 | 1001 1002 1003 | 1001 enters (was clause (b): ped 101, 1.98 m from the goal); 1007 leaves |
| P4 | calibration | 1011 1012 1014 | 1011 1012 1013 | 1013 enters (was clause (b): ped 101, 1.96 m from the goal); 1014 leaves |
| P5 | pilot | 1001 1002 1003 | 1001 1002 1003 | none |
| P5 | calibration | 1011 1012 1013 | 1011 1012 1013 | none |

Seeds that were rejected only by clause (b) and are now valid but not selected: P4 pilot 1004 1005 1006 1007; P3 pilot 1006; P1/P2 pilot 1005; P4 calibration 1014. They stay as built scene files in P*/ but are not in the queues. Seeds that do not generate (unchanged): P1/P2 1003 and 1013; P3 1002, 1005, 1011, 1014. No seed needs generation: every selected seed was already built, and all earlier seeds of each range were either built or failed to generate.

Checks: all 6 selected P1/P2 seeds have P2 identical to P1 after removing the skin fields (skin, skin_mode, skin_pair, skin_assignment, similar_appearance, repeat_count, variant, scenario_id), and every selected scene file exists; the 10 queues hold 15 run lines each (5 front ends x pilot/calib; 3 seeds x 5 variant scenes).

Seed selection after the change (validity_selection.json):

- P1/pilot: selected [1001, 1002, 1004]; skipped 1003 (generation failed (30 outer attempts, 3145 s): attempt 0: I2)
- P1/calibration: selected [1011, 1012, 1014]; skipped 1013 (generation failed (30 outer attempts, 1860 s): attempt 0: I2)
- P2/pilot: selected [1001, 1002, 1004]; skipped 1003 (generation failed (30 outer attempts, 3145 s): attempt 0: I2)
- P2/calibration: selected [1011, 1012, 1014]; skipped 1013 (generation failed (30 outer attempts, 1860 s): attempt 0: I2)
- P3/pilot: selected [1001, 1003, 1004]; skipped 1002 (generation failed (30 outer attempts, 1220 s): attempt 0: I4); 1005 (generation failed (30 outer attempts, 661 s): attempt 0: I4:)
- P3/calibration: selected [1012, 1013, 1015]; skipped 1011 (generation failed (30 outer attempts, 1099 s): attempt 0: I4); 1014 (generation failed (30 outer attempts, 760 s): attempt 0: I4:)
- P4/pilot: selected [1001, 1002, 1003]; skipped none
- P4/calibration: selected [1011, 1012, 1013]; skipped none
- P5/pilot: selected [1001, 1002, 1003]; skipped none
- P5/calibration: selected [1011, 1012, 1013]; skipped none
