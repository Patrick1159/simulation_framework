# study_v1 laptop check

```
{
 "expected": 360,
 "built": 163,
 "failed_to_build": 197,
 "checked": 163,
 "pass": 163,
 "fail": 0,
 "queue_duration_mismatch": [],
 "total_yaml_bytes": 4844563,
 "elapsed_s": 17.9,
 "generator": "0f10b84+dirty",
 "check_counts": {
  "validator:pass": 163,
  "progress_compatible:pass": 163,
  "held_invisible_until_trigger:pass": 163,
  "shift_robust:pass": 163,
  "density_band:pass": 163,
  "events_consistent:pass": 163,
  "duration_cover:pass": 163,
  "speed_band:pass": 163,
  "skins:pass": 163,
  "static_ped_clear:pass": 163,
  "static_route_keepout:pass": 163,
  "static_counts:pass": 163,
  "occlusion_level:pass": 42,
  "s2_pairing:pass": 5
 }
}
```

| cell | built | pass | density (in-view level min/med/max, band) | persons | occlusion / design | static (counts mean l/m/t/p, cover % med, min gap m, S med) | MB |
|---|---|---|---|---|---|---|---|
| M1_I1_low_S1 | 10/10 | 10 | 1/1/1 [1-3] | 1-1 |  | 3.0/2.0/2.0/2.0; 3.5%; 0.65; 11.8 | 0.21 |
| M1_I2_low_S1 | 10/10 | 10 | 2/2/2 [1-3] | 2-2 | 9 (d,th) combos; sim 5/dist 5 | 3.0/2.0/2.0/2.0; 3.0%; 0.62; 11.7 | 0.36 |
| M1_I2_mid_S1 | 3/10 | 3 | 4/4/4 [4-8] | 4-5 | 3 (d,th) combos; sim 1/dist 2 | 3.0/2.0/2.0/2.0; 2.9%; 0.61; 11.3 | 0.22 |
| M1_I3_low_S1 | 8/10 | 8 | 2/2/3 [1-3] | 2-3 | size {2: 5, 3: 3} mode {'against': 6, 'across': 2} | 3.0/2.0/2.0/2.0; 3.4%; 0.60; 11.6 | 0.33 |
| M1_I5_low_S1 | 10/10 | 10 | 1/1/1 [1-3] | 1-1 | modes {('stop', 'headon'): 3, ('turn_back', 'headon'): 3, ('stop', 'cross'): 2, ('turn_back', 'cross'): 2} | 3.0/2.0/2.0/2.0; 3.7%; 0.72; 11.8 | 0.21 |
| M1_I6_mid_S1 | 7/10 | 7 | 4/4/4 [4-8] | 4-4 | flow total [4, 4, 4, 4, 4, 4, 4] | 3.0/2.0/2.0/2.0; 2.8%; 0.62; 11.1 | 0.47 |
| M1_I6_high_S1 | 2/10 | 2 | 3/3/4 [9-15] | 5-5 | flow total [5, 5] | 3.0/2.0/2.0/2.0; 3.2%; 0.62; 10.9 | 0.16 |
| M2_I1_low_S1 | 10/10 | 10 | 1/1/1 [1-3] | 1-1 |  | 2.0/1.0/1.0/2.0; 1.6%; 0.61; 11.6 | 0.20 |
| M2_I2_low_S1 | 0/10 | 0 | - | - | - | - | 0.00 |
| M2_I2_mid_S1 | 0/10 | 0 | - | - | - | - | 0.00 |
| M2_I3_low_S1 | 5/10 | 5 | 2/2/2 [1-3] | 2-2 | size {2: 5} mode {'against': 5} | 2.0/1.0/1.0/2.0; 1.6%; 0.80; 11.3 | 0.18 |
| M2_I3_mid_S1 | 0/10 | 0 | - | - | - | - | 0.00 |
| M2_I4_low_S1 | 6/10 | 6 | 1/1/1 [1-3] | 1-1 | occlu s 0.40/0.73/1.75; {'short': 4, 'medium': 2} | 2.0/1.0/1.0/2.0; 1.9%; 0.70; 11.7 | 0.13 |
| M2_I4_mid_S1 | 0/10 | 0 | - | - | - | - | 0.00 |
| M2_I5_low_S1 | 10/10 | 10 | 1/1/1 [1-3] | 1-1 | modes {('stop', 'headon'): 3, ('turn_back', 'headon'): 3, ('stop', 'cross'): 2, ('turn_back', 'cross'): 2} | 2.0/1.0/1.0/2.0; 1.6%; 0.65; 11.8 | 0.21 |
| M2_I5_mid_S1 | 0/10 | 0 | - | - | - | - | 0.00 |
| M2_I6_mid_S1 | 0/10 | 0 | - | - | - | - | 0.00 |
| M2_I6_high_S1 | 3/10 | 3 | 2/3/3 [9-15] | 2-3 | flow total [2, 3, 3] | 2.0/1.0/1.0/2.0; 1.4%; 1.08; 11.4 | 0.14 |
| M2_I2_low_S2 | 0/10 | 0 | - | - | - | - | 0.00 |
| M2_I2_mid_S2 | 0/10 | 0 | - | - | - | - | 0.00 |
| M2_I4_low_S2 | 5/10 | 5 | 1/1/1 [1-3] | 1-1 | occlu s 0.65/0.80/1.75; {'short': 3, 'medium': 2} | 4.0/2.0/2.0/4.0; 3.7%; 0.66; 11.7 | 0.11 |
| M2_I4_mid_S2 | 0/10 | 0 | - | - | - | - | 0.00 |
| M2_I10robot_low_S1 | 10/10 | 10 | 1/1/1 [1-3] | 1-1 | cross 5 / headon 5 | 2.0/1.0/1.0/2.0; 1.7%; 0.61; 11.3 | 0.35 |
| M2_I10cart_low_S1 | 4/10 | 4 | 1/1/1 [1-3] | 1-1 | cross 0 / headon 4 | 2.0/1.0/1.0/2.0; 2.1%; 0.68; 11.1 | 0.14 |
| M2_I10box_low_S1 | 10/10 | 10 | 1/1/1 [1-3] | 1-1 | cross 5 / headon 5 | 2.0/1.0/1.0/2.0; 1.6%; 0.62; 11.5 | 0.35 |
| M3_I1_low_S1 | 10/10 | 10 | 1/1/1 [1-3] | 1-1 |  | 3.0/2.0/2.0/2.0; 3.2%; 0.60; 11.8 | 0.22 |
| M3_I2_low_S1 | 3/10 | 3 | 2/2/2 [1-3] | 2-2 | 3 (d,th) combos; sim 1/dist 2 | 3.0/2.0/2.0/2.0; 2.6%; 0.60; 11.6 | 0.11 |
| M3_I4_low_S1 | 1/10 | 1 | 1/1/1 [1-3] | 1-1 | occlu s 0.75/0.75/0.75; {'short': 1} | 3.0/2.0/2.0/2.0; 3.8%; 0.85; 11.8 | 0.02 |
| M3_I4_mid_S1 | 0/10 | 0 | - | - | - | - | 0.00 |
| M3_I5_low_S1 | 6/10 | 6 | 1/1/1 [1-3] | 1-1 | modes {('stop', 'headon'): 3, ('turn_back', 'headon'): 3} | 3.0/2.0/2.0/2.0; 3.6%; 0.61; 11.8 | 0.13 |
| M3_I6_mid_S1 | 0/10 | 0 | - | - | - | - | 0.00 |
| M3_I10mixed_low_S1 | 0/10 | 0 | - | - | - | - | 0.00 |
| M4_I2_low_S1 | 0/10 | 0 | - | - | - | - | 0.00 |
| M4_I9short_low_S1 | 10/10 | 10 | 1/1/1 [1-3] | 1-1 | block s 1.00/1.17/1.35; {'short': 10} | 2.0/2.0/2.0/2.0; 4.6%; 0.71; 11.0 | 0.19 |
| M4_I9medium_low_S1 | 10/10 | 10 | 1/1/1 [1-3] | 1-1 | block s 1.50/2.25/2.65; {'medium': 10} | 2.0/2.0/2.0/2.0; 4.6%; 0.61; 11.1 | 0.19 |
| M4_I9long_low_S1 | 10/10 | 10 | 1/1/1 [1-3] | 1-1 | block s 2.85/3.15/3.45; {'long': 10} | 2.0/2.0/2.0/2.0; 4.5%; 0.69; 11.0 | 0.19 |

## build failures

- M1_I2_mid_S1 s3: timeout after 300s (attempts ['running'])
- M1_I2_mid_S1 s1: timeout after 300s (attempts ['running'])
- M1_I2_mid_S1 s7: timeout after 300s (attempts ['running'])
- M1_I2_mid_S1 s5: timeout after 300s (attempts ['running'])
- M1_I2_mid_S1 s8: timeout after 300s (attempts ['running'])
- M1_I3_low_S1 s4: attempt 0: I3: 40 attempts failed; last: I3: no straight hidden source; counters {'route:sink_leg': 5, 'walk:ok': 5, 'build_fail:I3: member off free space / visible': 5, 'walk:no_source': 35, 'build_fail:I3: no straight hidden source': 35}; attempt 1: I3: 40 attempts failed; last: I3: member off fre
- M1_I3_low_S1 s8: attempt 0: I3: 40 attempts failed; last: I3: no straight hidden source; counters {'walk:no_source': 36, 'build_fail:I3: no straight hidden source': 36, 'route:sink_leg': 4, 'walk:ok': 4, 'build_fail:I3: member off free space / visible': 4}; attempt 1: I3: 40 attempts failed; last: I3: no straight hi
- M2_I2_low_S1 s1: attempt 0: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 992, 'route:sink_leg': 48, 'walk:realize_failed:onset -0.50 < 0': 2, 'walk:realize_failed:onset -1.00 < 0': 2, 'walk:no_source': 26, 'build_fail:I2: no hidden source': 40, 'walk:realize_failed:onset
- M2_I2_low_S1 s4: attempt 0: I2: 40 attempts failed; last: validator: ped_overlap: peds 101,102 closest 0.00 m < 0.50 m at t=9.10; pair_gap: ped-ped cross 101,102: achieved gap -0.50 m vs designed 0.60 m; counters {'route:sink_leg': 609, 'walk:realize_failed:onset -12.10 < 0': 2, 'walk:source_too_far_for_T': 551, 'wa
- M2_I2_low_S1 s3: attempt 0: I2: 40 attempts failed; last: validator: ped_overlap: peds 101,102 closest 0.02 m < 0.50 m at t=9.30; pair_gap: ped-ped cross 101,102: achieved gap -0.48 m vs designed 1.00 m; counters {'walk:source_too_far_for_T': 1207, 'route:sink_leg': 207, 'walk:realize_failed:onset -14.20 < 0': 1, 'w
- M2_I2_low_S1 s5: attempt 0: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 1471, 'route:sink_leg': 84, 'walk:source_visible_after_realize': 19, 'walk:realize_failed:onset -0.75 < 0': 2, 'walk:no_source': 35, 'build_fail:I2: no hidden source': 35, 'walk:realize_failed:onset
- M2_I2_low_S1 s7: attempt 0: I2: 40 attempts failed; last: validator: ped_overlap: peds 101,102 closest 0.00 m < 0.50 m at t=10.65; pair_gap: ped-ped cross 101,102: achieved gap -0.50 m vs designed 1.00 m; counters {'walk:source_too_far_for_T': 713, 'route:sink_leg': 455, 'walk:ok': 44, 'walk:realize_failed:onset -15
- M2_I2_low_S1 s8: attempt 0: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 1408, 'route:sink_leg': 193, 'walk:ok': 31, 'check_fail:validator': 12, 'walk:realize_failed:onset -13.30 < 0': 2, 'walk:realize_failed:onset -16.55 < 0': 1, 'walk:realize_failed:onset -13.50 < 0': 
- M2_I2_low_S1 s6: attempt 0: I2: 40 attempts failed; last: validator: ped_overlap: peds 101,102 closest 0.43 m < 0.50 m at t=9.20; pair_gap: ped-ped cross 101,102: achieved gap -0.07 m vs designed 0.30 m; counters {'walk:source_too_far_for_T': 372, 'route:sink_leg': 1021, 'walk:realize_failed:onset -1.05 < 0': 3, 'wa
- M2_I2_low_S1 s9: attempt 0: I2: 40 attempts failed; last: validator: ped_overlap: peds 101,102 closest 0.00 m < 0.50 m at t=10.75; pair_gap: ped-ped cross 101,102: achieved gap -0.50 m vs designed 0.60 m; counters {'route:sink_leg': 1749, 'walk:realize_failed:onset -0.05 < 0': 1, 'walk:realize_failed:onset -0.70 < 0
- M2_I2_low_S1 s10: attempt 0: I2: 40 attempts failed; last: validator: ped_overlap: peds 101,102 closest 0.00 m < 0.50 m at t=11.40; pair_gap: ped-ped cross 101,102: achieved gap -0.50 m vs designed 0.60 m; counters {'route:sink_leg': 1264, 'walk:realize_failed:onset -0.90 < 0': 3, 'walk:source_visible_after_realize':
- M2_I2_low_S1 s2: attempt 0: I2: 40 attempts failed; last: validator: ped_overlap: peds 101,102 closest 0.00 m < 0.50 m at t=9.20; pair_gap: ped-ped cross 101,102: achieved gap -0.50 m vs designed 0.60 m; counters {'walk:source_too_far_for_T': 809, 'route:sink_leg': 1504, 'walk:realize_failed:onset -1.60 < 0': 3, 'wa
- M2_I3_low_S1 s2: timeout after 300s (attempts ['running'])
- M2_I4_low_S1 s3: attempt 0: I4: 40 attempts failed; last: I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates; counters {'i4:proxy_no_pattern': 1824, 'i4:proxy_leaves_free_space': 13060, 'i4:proxy_dur_0s': 1105, 'i4:proxy_out_of_band': 1116, 'build_fail:I4 long: no occluded pass in band [2.8, 12.0) af
- M2_I4_low_S1 s2: attempt 0: I4: 40 attempts failed; last: I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates; counters {'i4:proxy_no_pattern': 2547, 'i4:proxy_leaves_free_space': 12743, 'i4:proxy_dur_0s': 605, 'i4:proxy_out_of_band': 698, 'i4:proxy_dur_1s': 105, 'build_fail:I4 medium: no occluded pa
- M2_I3_low_S1 s4: timeout after 300s (attempts ['running'])
- M2_I3_low_S1 s6: timeout after 300s (attempts ['clutter: 20 layout draws failed; reasons ["layout: no layout for counts {\'low\': 2, \'mid\': 1} after 20 attempts, rejections {\'gap\': 25", "layout: no layout for counts {\'low\': 2, \'mid\': 1} after 20 atte', 'running'])
- M2_I3_low_S1 s8: timeout after 300s (attempts ['clutter: 20 layout draws failed; reasons ["layout: no layout for counts {\'low\': 2, \'mid\': 1} after 20 attempts, rejections {\'gap\': 22", "layout: no layout for counts {\'low\': 2, \'mid\': 1} after 20 atte', 'running'])
- M2_I3_low_S1 s10: timeout after 300s (attempts ['clutter: 20 layout draws failed; reasons ["layout: no layout for counts {\'tall\': 1, \'pole\': 2} after 20 attempts, rejections {\'near_r", "layout: no layout for counts {\'tall\': 1, \'pole\': 2} after 20 at', 'running'])
- M2_I4_low_S1 s6: attempt 0: I4: 40 attempts failed; last: I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates; counters {'i4:proxy_leaves_free_space': 14307, 'i4:proxy_no_pattern': 1219, 'i4:proxy_dur_1s': 294, 'i4:proxy_out_of_band': 468, 'i4:proxy_dur_2s': 115, 'i4:proxy_dur_0s': 64, 'build_fail:I4 
- M2_I4_low_S1 s9: attempt 0: I4: 40 attempts failed; last: I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates; counters {'i4:proxy_leaves_free_space': 13807, 'i4:proxy_dur_0s': 1584, 'i4:proxy_out_of_band': 1584, 'i4:proxy_no_pattern': 609, 'build_fail:I4 long: no occluded pass in band [2.8, 12.0) aft
- M3_I2_low_S1 s1: attempt 0: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:line_not_free': 40, 'build_fail:I2: no hidden source': 40}; attempt 1: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 1109, 'walk:no_source': 38, 'build_fail:I2: no hidden sourc
- M3_I2_low_S1 s2: attempt 0: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 1080, 'walk:no_source': 40, 'build_fail:I2: no hidden source': 40}; attempt 1: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 397, 'route:sink_leg': 191, 
- M3_I2_low_S1 s7: attempt 0: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 1077, 'walk:no_source': 40, 'build_fail:I2: no hidden source': 40, 'walk:source_visible': 3}; attempt 1: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:line_not_free': 31, 'buil
- M3_I2_low_S1 s8: attempt 0: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:line_not_free': 40, 'build_fail:I2: no hidden source': 40}; attempt 1: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:line_not_free': 28, 'build_fail:I2: no hidden source': 40, 'walk:source_too_far_fo
- M3_I2_low_S1 s4: attempt 0: clutter: 20 layout draws failed; reasons ["layout: no layout for counts {'low': 3, 'mid': 2} after 20 attempts, rejections {'gap': 21", "layout: no layout for counts {'low': 3, 'mid': 2} after 20 attempts, rejections {'gap': 23", "layout: no layout for counts {'low': 3, 'mid': 2} after 20
- M3_I4_low_S1 s2: attempt 0: I4: 40 attempts failed; last: I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates; counters {'i4:proxy_leaves_free_space': 11730, 'i4:no_free_point_behind': 4265, 'build_fail:I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates': 40, 'i4:proxy_no_pattern': 5
- M3_I4_low_S1 s1: attempt 0: I4: 40 attempts failed; last: I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates; counters {'i4:proxy_leaves_free_space': 12195, 'i4:no_free_point_behind': 3797, 'build_fail:I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates': 40, 'i4:proxy_no_pattern': 8};
- M3_I2_low_S1 s5: attempt 0: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:line_not_free': 23, 'build_fail:I2: no hidden source': 40, 'walk:source_too_far_for_T': 450, 'walk:no_source': 17, 'route:sink_leg': 55, 'walk:source_visible_after_realize': 9, 'walk:realize_failed:onset -0.30 < 0': 2, 'w
- M3_I4_low_S1 s3: attempt 0: I4: 40 attempts failed; last: I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates; counters {'i4:proxy_leaves_free_space': 9258, 'i4:no_free_point_behind': 6728, 'i4:proxy_no_pattern': 14, 'build_fail:I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates': 40};
- M3_I4_low_S1 s6: attempt 0: I4: 40 attempts failed; last: I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates; counters {'i4:proxy_leaves_free_space': 10542, 'i4:no_free_point_behind': 5449, 'build_fail:I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates': 40, 'i4:proxy_no_pattern': 9};
- M3_I4_low_S1 s5: attempt 0: I4: 40 attempts failed; last: I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates; counters {'i4:proxy_leaves_free_space': 11790, 'i4:no_free_point_behind': 4203, 'build_fail:I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates': 40, 'i4:proxy_no_pattern': 7
- M3_I5_low_S1 s3: attempt 0: I5: 40 attempts failed; last: I5: no hidden source; counters {'walk:line_not_free': 40, 'build_fail:I5: no hidden source': 40}; attempt 1: I5: 40 attempts failed; last: I5: no hidden source; counters {'walk:line_not_free': 40, 'build_fail:I5: no hidden source': 40}
- M3_I5_low_S1 s4: attempt 0: I5: 40 attempts failed; last: I5: no hidden source; counters {'walk:line_not_free': 40, 'build_fail:I5: no hidden source': 40}; attempt 1: I5: 40 attempts failed; last: I5: no hidden source; counters {'walk:line_not_free': 40, 'build_fail:I5: no hidden source': 40}
- M3_I5_low_S1 s7: attempt 0: I5: 40 attempts failed; last: I5: no hidden source; counters {'walk:line_not_free': 40, 'build_fail:I5: no hidden source': 40}; attempt 1: I5: 40 attempts failed; last: I5: no hidden source; counters {'walk:line_not_free': 40, 'build_fail:I5: no hidden source': 40}
- M3_I5_low_S1 s8: attempt 0: I5: 40 attempts failed; last: I5: no hidden source; counters {'walk:line_not_free': 40, 'build_fail:I5: no hidden source': 40}; attempt 1: I5: 40 attempts failed; last: I5: no hidden source; counters {'walk:line_not_free': 40, 'build_fail:I5: no hidden source': 40}
- M3_I2_low_S1 s3: attempt 0: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 1026, 'walk:no_source': 38, 'build_fail:I2: no hidden source': 40, 'walk:line_not_free': 2}; attempt 1: clutter: 20 layout draws failed; reasons ["layout: no layout for counts {'low': 3, 'mid': 2} a
- M3_I10mixed_low_S1 s1: attempt 0: I10: 40 attempts failed; last: I10 robot cross: no hidden source; counters {'walk:line_not_free': 26, 'build_fail:I10 robot cross: no hidden source': 35, 'walk:source_too_far_for_T': 395, 'walk:no_source': 11, 'route:sink_leg': 21, 'walk:ok': 8, 'pair:gap_violation': 3, 'build_fail:I10 mi
- M3_I10mixed_low_S1 s3: attempt 0: I10: 40 attempts failed; last: I10 box cross: no hidden source; counters {'walk:source_too_far_for_T': 483, 'walk:no_source': 18, 'build_fail:I10 box cross: no hidden source': 39, 'route:sink_fallback_retrace': 3, 'route:sink_leg': 6, 'walk:source_visible_after_realize': 2, 'walk:line_not
- M3_I4_low_S1 s7: attempt 0: I4: 40 attempts failed; last: I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates; counters {'i4:proxy_leaves_free_space': 10465, 'i4:no_free_point_behind': 5517, 'build_fail:I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates': 40, 'i4:proxy_no_pattern': 18}
- M3_I10mixed_low_S1 s2: attempt 0: I10: 40 attempts failed; last: I10 box cross: no hidden source; counters {'walk:source_too_far_for_T': 277, 'walk:no_source': 9, 'build_fail:I10 box cross: no hidden source': 36, 'walk:line_not_free': 27, 'route:sink_fallback_retrace': 4, 'route:sink_leg': 10, 'walk:ok': 8, 'pair:gap_viol
- M3_I10mixed_low_S1 s5: attempt 0: I10: 40 attempts failed; last: I10 box cross: no hidden source; counters {'walk:line_not_free': 21, 'build_fail:I10 box cross: no hidden source': 37, 'walk:source_too_far_for_T': 443, 'walk:no_source': 16, 'route:sink_leg': 14, 'walk:ok': 6, 'pair:gap_violation': 3, 'build_fail:I10 mixed:
- M3_I10mixed_low_S1 s4: attempt 0: I10: 40 attempts failed; last: I10 cart headon: no hidden source; counters {'walk:line_not_free': 23, 'build_fail:I10 robot cross: no hidden source': 35, 'walk:source_too_far_for_T': 407, 'walk:no_source': 14, 'route:sink_leg': 63, 'walk:ok': 8, 'pair:gap_violation': 3, 'build_fail:I10 mi
- M3_I4_low_S1 s8: attempt 0: I4: 40 attempts failed; last: I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates; counters {'i4:no_free_point_behind': 3633, 'i4:proxy_leaves_free_space': 12356, 'build_fail:I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates': 40, 'i4:proxy_no_pattern': 1
- M3_I10mixed_low_S1 s7: attempt 0: I10: 40 attempts failed; last: I10 robot cross: no hidden source; counters {'walk:line_not_free': 23, 'build_fail:I10 robot cross: no hidden source': 37, 'walk:source_too_far_for_T': 477, 'walk:no_source': 15, 'route:sink_leg': 24, 'walk:source_visible_after_realize': 1, 'walk:ok': 5, 'pa
- M3_I10mixed_low_S1 s9: attempt 0: I10: 40 attempts failed; last: I10 box cross: no hidden source; counters {'walk:source_too_far_for_T': 582, 'walk:no_source': 20, 'build_fail:I10 box cross: no hidden source': 37, 'route:sink_leg': 14, 'walk:ok': 4, 'pair:gap_violation': 1, 'build_fail:I10 mixed: agents too close': 1, 'wa
- M4_I2_low_S1 s2: attempt 0: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 667, 'route:sink_leg': 30, 'walk:ok': 9, 'walk:no_source': 36, 'build_fail:I2: no hidden source': 36, 'walk:realize_failed:onset -1.15 < 0': 3, 'walk:realize_failed:onset -0.35 < 0': 2, 'walk:realiz
- M3_I10mixed_low_S1 s8: attempt 0: I10: 40 attempts failed; last: I10 box cross: no hidden source; counters {'walk:source_too_far_for_T': 483, 'walk:no_source': 19, 'build_fail:I10 box cross: no hidden source': 38, 'walk:line_not_free': 20, 'route:sink_leg': 6, 'walk:ok': 3, 'pair:gap_violation': 1, 'build_fail:I10 mixed: 
- M3_I4_low_S1 s9: attempt 0: I4: 40 attempts failed; last: I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates; counters {'i4:proxy_leaves_free_space': 11061, 'i4:no_free_point_behind': 4902, 'build_fail:I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates': 40, 'i4:proxy_no_pattern': 37}
- M3_I10mixed_low_S1 s10: attempt 0: I10: 40 attempts failed; last: I10 robot cross: no hidden source; counters {'walk:line_not_free': 24, 'build_fail:I10 robot cross: no hidden source': 37, 'walk:source_too_far_for_T': 436, 'walk:no_source': 14, 'route:sink_leg': 26, 'walk:ok': 5, 'pair:gap_violation': 2, 'build_fail:I10 mi
- M4_I2_low_S1 s4: attempt 0: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 634, 'route:sink_leg': 38, 'walk:realize_failed:onset -1.25 < 0': 2, 'walk:no_source': 39, 'build_fail:I2: no hidden source': 39, 'walk:source_visible': 7, 'walk:realize_failed:onset -1.55 < 0': 2, 
- M4_I2_low_S1 s8: attempt 0: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 647, 'walk:no_source': 40, 'build_fail:I2: no hidden source': 40, 'route:sink_leg': 30, 'walk:realize_failed:onset -0.25 < 0': 1, 'walk:realize_failed:onset -1.50 < 0': 2, 'walk:realize_failed:onset
- M4_I2_low_S1 s3: attempt 0: I2: 40 attempts failed; last: validator: pair_gap: ped-ped cross 101,102: achieved gap 0.29 m vs designed 1.00 m; counters {'walk:source_too_far_for_T': 272, 'route:sink_leg': 144, 'walk:ok': 72, 'walk:realize_failed:onset -0.15 < 0': 1, 'check_fail:validator': 32, 'walk:realize_failed:on
- M4_I2_low_S1 s7: attempt 0: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 637, 'route:sink_leg': 36, 'walk:realize_failed:onset -1.25 < 0': 1, 'walk:no_source': 40, 'build_fail:I2: no hidden source': 40, 'walk:realize_failed:onset -1.50 < 0': 1, 'walk:realize_failed:onset
- M4_I2_low_S1 s5: attempt 0: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 666, 'walk:no_source': 40, 'build_fail:I2: no hidden source': 40, 'walk:source_visible': 6, 'route:sink_leg': 14, 'route:sink_fallback_retrace': 2, 'walk:realize_failed:onset -1.35 < 0': 2, 'walk:re
- M3_I10mixed_low_S1 s6: attempt 0: I10: 40 attempts failed; last: I10 box cross: no hidden source; counters {'walk:line_not_free': 41, 'build_fail:I10 box cross: no hidden source': 33, 'walk:source_too_far_for_T': 796, 'route:sink_fallback_retrace': 7, 'route:sink_leg': 1180, 'walk:ok': 76, 'pair:gap_violation': 68, 'walk:
- M3_I4_low_S1 s10: attempt 0: I4: 40 attempts failed; last: I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates; counters {'i4:no_free_point_behind': 4486, 'i4:proxy_leaves_free_space': 11501, 'build_fail:I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates': 40, 'i4:proxy_no_pattern': 13}
- M4_I2_low_S1 s9: attempt 0: I2: 40 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 649, 'route:sink_leg': 34, 'walk:realize_failed:onset -1.20 < 0': 2, 'walk:source_visible': 40, 'walk:no_source': 40, 'build_fail:I2: no hidden source': 40, 'walk:realize_failed:onset -1.30 < 0': 3,
- M4_I2_low_S1 s1: attempt 0: I2: 40 attempts failed; last: validator: ped_overlap: peds 101,102 closest 0.00 m < 0.50 m at t=10.05; pair_gap: ped-ped cross 101,102: achieved gap -0.50 m vs designed 0.30 m; counters {'walk:source_too_far_for_T': 135, 'route:sink_leg': 134, 'walk:ok': 80, 'walk:source_visible_after_rea
- M4_I2_low_S1 s10: attempt 0: I2: 40 attempts failed; last: validator: ped_overlap: peds 101,102 closest 0.00 m < 0.50 m at t=10.00; pair_gap: ped-ped cross 101,102: achieved gap -0.50 m vs designed 0.60 m; counters {'walk:source_too_far_for_T': 119, 'route:sink_leg': 144, 'walk:realize_failed:onset -6.65 < 0': 1, 'wa
- M4_I2_low_S1 s6: attempt 0: I2: 40 attempts failed; last: validator: ped_overlap: peds 101,102 closest 0.00 m < 0.50 m at t=7.95; pair_gap: ped-ped cross 101,102: achieved gap -0.50 m vs designed 0.30 m; counters {'route:sink_leg': 126, 'walk:realize_failed:onset -1.25 < 0': 1, 'walk:source_too_far_for_T': 129, 'wal
- M2_I2_low_S2 s1: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_low_S1/study1_M2_I2_low_S1_s1.yaml
- M2_I2_low_S2 s2: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_low_S1/study1_M2_I2_low_S1_s2.yaml
- M2_I2_low_S2 s4: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_low_S1/study1_M2_I2_low_S1_s4.yaml
- M2_I2_low_S2 s5: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_low_S1/study1_M2_I2_low_S1_s5.yaml
- M2_I2_low_S2 s6: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_low_S1/study1_M2_I2_low_S1_s6.yaml
- M2_I2_low_S2 s7: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_low_S1/study1_M2_I2_low_S1_s7.yaml
- M2_I2_low_S2 s8: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_low_S1/study1_M2_I2_low_S1_s8.yaml
- M2_I2_low_S2 s9: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_low_S1/study1_M2_I2_low_S1_s9.yaml
- M2_I2_low_S2 s3: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_low_S1/study1_M2_I2_low_S1_s3.yaml
- M2_I2_low_S2 s10: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_low_S1/study1_M2_I2_low_S1_s10.yaml
- M2_I4_low_S2 s2: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I4_low_S1/study1_M2_I4_low_S1_s2.yaml
- M2_I4_low_S2 s3: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I4_low_S1/study1_M2_I4_low_S1_s3.yaml
- M2_I4_low_S2 s6: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I4_low_S1/study1_M2_I4_low_S1_s6.yaml
- M2_I4_low_S2 s9: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I4_low_S1/study1_M2_I4_low_S1_s9.yaml
- M2_I4_low_S2 s10: S2: clutter: 20 layout draws failed; reasons ["layout: no layout for counts {'low': 2, 'mid': 1} after 20 attempts, rejections {'gap': 47", 'occlusion_level: recomputed 0.15, band [0.40, 1.40), designed 0.4; events_consistent: occl', 'occlusion_level: recomputed None, band [0.40, 1.40), designed 0.4
- M2_I5_mid_S1 s1: timeout after 300s (attempts ["I5: 8 attempts failed; last: I5: no hidden source; counters {'walk:source_too_far_for_T': 10824, 'walk:no_source': 142, 'build_fail:I5: no hidden source': 2, 'route:sink_leg': 5046, 'walk:ok': 731, 'w", 'running'])
- M2_I5_mid_S1 s3: timeout after 300s (attempts ["I5: 8 attempts failed; last: density 2 < 4; counters {'walk:source_too_far_for_T': 23489, 'route:sink_leg': 3065, 'walk:ok': 953, 'walk:line_not_free': 205, 'pair:gap_violation': 941, 'walk:source_vis", 'running'])
- M2_I5_mid_S1 s2: timeout after 300s (attempts ["I5: 8 attempts failed; last: I5: no hidden source; counters {'walk:source_too_far_for_T': 9986, 'route:sink_leg': 4645, 'walk:ok': 743, 'pair:gap_violation': 732, 'walk:source_visible_after_realize': ", 'running'])
- M2_I5_mid_S1 s4: timeout after 300s (attempts ["I5: 8 attempts failed; last: density 2 < 4; counters {'route:sink_leg': 5364, 'walk:ok': 1093, 'walk:source_too_far_for_T': 16227, 'walk:realize_failed:onset -0.25 < 0': 12, 'pair:gap_violation': 1080", 'running'])
- M1_I2_mid_S1 s9: timeout after 300s (attempts ['running'])
- M1_I2_mid_S1 s10: timeout after 300s (attempts ['running'])
- M2_I5_mid_S1 s5: timeout after 300s (attempts ["I5: 8 attempts failed; last: I5: no hidden source; counters {'walk:source_too_far_for_T': 1241, 'route:sink_leg': 3961, 'walk:source_visible_after_realize': 99, 'walk:no_source': 14, 'build_fail:I5: n", 'running'])
- M2_I5_mid_S1 s6: timeout after 300s (attempts ["I5: 8 attempts failed; last: I5: no hidden source; counters {'route:sink_leg': 4200, 'walk:ok': 653, 'walk:line_not_free': 160, 'walk:source_visible': 442, 'walk:source_too_far_for_T': 9946, 'pair:gap", 'running'])
- M2_I5_mid_S1 s7: timeout after 300s (attempts ["I5: 8 attempts failed; last: density 1 < 4; counters {'route:sink_leg': 2578, 'walk:ok': 1059, 'walk:source_too_far_for_T': 27349, 'walk:source_visible': 959, 'walk:no_source': 358, 'pair:gap_violatio", 'running'])
- M2_I5_mid_S1 s8: timeout after 300s (attempts ["I5: 8 attempts failed; last: density 2 < 4; counters {'walk:source_too_far_for_T': 12051, 'route:sink_leg': 5914, 'walk:realize_failed:onset -0.25 < 0': 11, 'walk:ok': 962, 'pair:gap_violation': 946, ", 'running'])
- M1_I6_mid_S1 s4: timeout after 300s (attempts ['clutter: 20 layout draws failed; reasons ["layout: no layout for counts {\'low\': 3, \'mid\': 2} after 20 attempts, rejections {\'ped\': 25", "layout: no layout for counts {\'low\': 3, \'mid\': 2} after 20 atte', 'running'])
- M2_I5_mid_S1 s10: attempt 0: I5: 8 attempts failed; last: I5: no hidden source; counters {'walk:source_too_far_for_T': 2139, 'walk:no_source': 24, 'build_fail:I5: no hidden source': 5, 'route:sink_leg': 3063, 'walk:source_visible_after_realize': 99, 'walk:source_visible': 136, 'walk:realize_failed:route does not outl
- M1_I6_mid_S1 s6: timeout after 300s (attempts ['running'])
- M2_I5_mid_S1 s9: timeout after 300s (attempts ["I5: 8 attempts failed; last: density 1 < 4; counters {'walk:source_too_far_for_T': 15135, 'route:sink_leg': 1808, 'walk:source_visible_after_realize': 101, 'walk:no_source': 217, 'build_fail:I5: no hi", 'running'])
- M2_I6_mid_S1 s1: timeout after 300s (attempts ["I6: 8 attempts failed; last: I6: in-view level 2 < 4 after 300 candidates; counters {'route:sink_leg': 5428, 'walk:realize_failed:onset -0.50 < 0': 8, 'walk:source_too_far_for_T': 14389, 'walk:source_", 'running'])
- M2_I6_mid_S1 s2: timeout after 300s (attempts ["I6: 8 attempts failed; last: I6: in-view level 2 < 4 after 300 candidates; counters {'walk:line_not_free': 231, 'route:sink_leg': 10106, 'walk:source_visible_after_realize': 229, 'walk:ok': 1048, 'pai", 'running'])
- M1_I6_mid_S1 s9: timeout after 300s (attempts ['clutter: 20 layout draws failed; reasons ["layout: no layout for counts {\'low\': 3, \'mid\': 2} after 20 attempts, rejections {\'gap\': 44", "layout: no layout for counts {\'low\': 3, \'mid\': 2} after 20 atte', 'running'])
- M2_I6_mid_S1 s3: timeout after 300s (attempts ["I6: 8 attempts failed; last: I6: in-view level 2 < 4 after 300 candidates; counters {'route:sink_leg': 7867, 'walk:ok': 1066, 'walk:source_too_far_for_T': 13969, 'walk:source_visible': 709, 'walk:no_s", 'running'])
- M1_I6_high_S1 s1: timeout after 300s (attempts ['running'])
- M1_I6_high_S1 s2: timeout after 300s (attempts ['running'])
- M1_I6_high_S1 s3: timeout after 300s (attempts ['running'])
- M2_I6_mid_S1 s4: timeout after 300s (attempts ["I6: 8 attempts failed; last: I6: in-view level 1 < 4 after 300 candidates; counters {'walk:source_too_far_for_T': 29416, 'walk:source_visible': 1013, 'walk:no_source': 435, 'route:sink_leg': 3092, 'wa", 'running'])
- M2_I6_mid_S1 s5: timeout after 300s (attempts ["I6: 8 attempts failed; last: I6: in-view level 3 < 4 after 300 candidates; counters {'walk:source_too_far_for_T': 13845, 'route:sink_leg': 6211, 'walk:ok': 1204, 'pair:gap_violation': 1187, 'walk:line", 'running'])
- M2_I6_mid_S1 s6: timeout after 300s (attempts ["I6: 8 attempts failed; last: I6: in-view level 3 < 4 after 300 candidates; counters {'walk:source_too_far_for_T': 17991, 'route:sink_leg': 6544, 'walk:ok': 1146, 'pair:gap_violation': 1129, 'walk:sour", 'running'])
- M1_I6_high_S1 s4: timeout after 300s (attempts ['running'])
- M2_I6_mid_S1 s7: timeout after 300s (attempts ["I6: 8 attempts failed; last: I6: in-view level 2 < 4 after 300 candidates; counters {'walk:source_too_far_for_T': 11396, 'route:sink_leg': 6259, 'walk:ok': 1100, 'pair:gap_violation': 1087, 'walk:sour", 'running'])
- M1_I6_high_S1 s6: timeout after 300s (attempts ['running'])
- M1_I6_high_S1 s7: timeout after 300s (attempts ['running'])
- M2_I6_mid_S1 s8: timeout after 300s (attempts ["I6: 8 attempts failed; last: I6: in-view level 2 < 4 after 300 candidates; counters {'route:sink_leg': 6872, 'walk:ok': 1093, 'walk:source_visible_after_realize': 282, 'pair:gap_violation': 1076, 'wal", 'running'])
- M2_I6_mid_S1 s9: timeout after 300s (attempts ["I6: 8 attempts failed; last: I6: in-view level 2 < 4 after 300 candidates; counters {'walk:source_too_far_for_T': 22925, 'route:sink_leg': 4036, 'walk:ok': 1008, 'walk:source_visible': 902, 'walk:no_s", 'running'])
- M2_I6_mid_S1 s10: timeout after 300s (attempts ["I6: 8 attempts failed; last: I6: in-view level 1 < 4 after 300 candidates; counters {'route:sink_leg': 9787, 'walk:realize_failed:onset -0.25 < 0': 8, 'walk:ok': 1082, 'walk:source_too_far_for_T': 214", 'running'])
- M1_I6_high_S1 s8: timeout after 300s (attempts ['running'])
- M2_I2_mid_S1 s1: attempt 0: I2: 8 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 194, 'route:sink_leg': 6, 'walk:realize_failed:onset -1.00 < 0': 1, 'walk:realize_failed:onset -1.65 < 0': 1, 'walk:no_source': 5, 'build_fail:I2: no hidden source': 8, 'walk:line_not_free': 3, 'walk
- M2_I2_mid_S1 s4: attempt 0: I2: 8 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 192, 'route:sink_leg': 10, 'walk:realize_failed:onset -15.75 < 0': 1, 'walk:realize_failed:onset -15.10 < 0': 1, 'walk:no_source': 5, 'build_fail:I2: no hidden source': 8, 'walk:realize_failed:onset 
- M1_I6_high_S1 s9: timeout after 300s (attempts ['running'])
- M2_I6_high_S1 s1: timeout after 300s (attempts ['running'])
- M2_I2_mid_S1 s3: attempt 0: I2: 8 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 12433, 'route:sink_leg': 971, 'walk:ok': 386, 'walk:source_visible': 326, 'walk:no_source': 181, 'build_fail:I2: no hidden source': 5, 'walk:realize_failed:onset -1.30 < 0': 1, 'walk:source_visible_a
- M2_I2_mid_S1 s5: attempt 0: I2: 8 attempts failed; last: density 3 < 4; counters {'walk:source_too_far_for_T': 6770, 'route:sink_leg': 4165, 'walk:realize_failed:onset -10.95 < 0': 1, 'walk:ok': 610, 'walk:source_visible_after_realize': 181, 'walk:realize_failed:onset -3.90 < 0': 3, 'pair:gap_violation': 600, 'walk:
- M2_I2_mid_S1 s7: attempt 0: I2: 8 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 230, 'walk:source_visible': 3, 'walk:no_source': 6, 'build_fail:I2: no hidden source': 8, 'route:sink_leg': 14, 'walk:realize_failed:onset -15.15 < 0': 1, 'walk:realize_failed:onset -15.80 < 0': 1, '
- M2_I6_high_S1 s2: timeout after 300s (attempts ['running'])
- M2_I6_high_S1 s3: timeout after 300s (attempts ['running'])
- M2_I2_mid_S1 s2: attempt 0: I2: 8 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 11042, 'walk:source_visible': 456, 'route:sink_leg': 3695, 'walk:realize_failed:onset -25.40 < 0': 1, 'walk:realize_failed:onset -30.55 < 0': 1, 'walk:realize_failed:onset -23.50 < 0': 1, 'walk:reali
- M2_I2_mid_S1 s8: attempt 0: I2: 8 attempts failed; last: I2: no hidden source; counters {'walk:source_too_far_for_T': 6187, 'route:sink_leg': 1624, 'walk:realize_failed:onset -15.05 < 0': 1, 'walk:realize_failed:onset -11.90 < 0': 1, 'walk:realize_failed:onset -47.75 < 0': 1, 'walk:realize_failed:onset -15.50 < 0': 
- M2_I2_mid_S1 s6: attempt 0: I2: 8 attempts failed; last: I2: no hidden source; counters {'route:sink_leg': 5342, 'walk:source_visible_after_realize': 126, 'walk:source_too_far_for_T': 1718, 'walk:ok': 405, 'pair:gap_violation': 397, 'walk:source_visible': 156, 'walk:realize_failed:onset -3.25 < 0': 2, 'walk:realize_
- M2_I6_high_S1 s7: timeout after 300s (attempts ['running'])
- M3_I4_mid_S1 s1: attempt 0: I4: 8 attempts failed; last: I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates; counters {'i4:proxy_leaves_free_space': 2585, 'i4:no_free_point_behind': 613, 'build_fail:I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates': 8, 'i4:proxy_no_pattern': 2}; att
- M3_I4_mid_S1 s2: attempt 0: I4: 8 attempts failed; last: I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates; counters {'i4:proxy_leaves_free_space': 2476, 'i4:no_free_point_behind': 720, 'build_fail:I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates': 8, 'i4:proxy_no_pattern': 4}; a
- M2_I2_mid_S1 s9: timeout after 300s (attempts ["I2: 8 attempts failed; last: density 2 < 4; counters {'walk:source_visible': 561, 'walk:source_too_far_for_T': 11775, 'route:sink_leg': 8532, 'walk:ok': 908, 'walk:source_visible_after_realize': 240, ", 'running'])
- M2_I6_high_S1 s8: timeout after 300s (attempts ['running'])
- M2_I6_high_S1 s9: timeout after 300s (attempts ['running'])
- M3_I4_mid_S1 s3: attempt 0: I4: 8 attempts failed; last: I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates; counters {'i4:no_free_point_behind': 867, 'i4:proxy_leaves_free_space': 2330, 'i4:proxy_no_pattern': 3, 'build_fail:I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates': 8}; att
- M3_I4_mid_S1 s5: attempt 0: I4: 8 attempts failed; last: I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates; counters {'i4:no_free_point_behind': 739, 'i4:proxy_leaves_free_space': 2457, 'build_fail:I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates': 8, 'i4:proxy_no_pattern': 4}; a
- M3_I4_mid_S1 s4: attempt 0: I4: 8 attempts failed; last: I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates; counters {'i4:proxy_leaves_free_space': 2356, 'i4:no_free_point_behind': 844, 'build_fail:I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates': 8}; attempt 1: I4: 8 attempts fai
- M2_I2_mid_S1 s10: timeout after 300s (attempts ["I2: 8 attempts failed; last: density 3 < 4; counters {'route:sink_leg': 6393, 'walk:realize_failed:onset -27.45 < 0': 1, 'walk:source_too_far_for_T': 3221, 'walk:realize_failed:onset -24.75 < 0': 1, '", 'running'])
- M2_I6_high_S1 s10: timeout after 300s (attempts ['running'])
- M3_I4_mid_S1 s6: attempt 0: I4: 8 attempts failed; last: I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates; counters {'i4:proxy_leaves_free_space': 2113, 'i4:no_free_point_behind': 1084, 'build_fail:I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates': 8, 'i4:proxy_no_pattern': 3}; at
- M3_I4_mid_S1 s9: attempt 0: no layout for counts {'low': 3, 'mid': 2} after 20 attempts, rejections {'wall': 2600, 'gap': 318, 'keepout': 394, 'route': 170, 'object_failed': 20, 'attempt_failed': 20, 'near_route': 4}; attempt 1: I4: 8 attempts failed; last: I4 long: no occluded pass in band [2.8, 12.0) after 400 can
- M3_I4_mid_S1 s7: attempt 0: I4: 8 attempts failed; last: I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates; counters {'i4:no_free_point_behind': 1106, 'i4:proxy_leaves_free_space': 2084, 'i4:proxy_no_pattern': 10, 'build_fail:I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates': 8}; a
- M3_I4_mid_S1 s8: attempt 0: I4: 8 attempts failed; last: I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates; counters {'i4:proxy_leaves_free_space': 2221, 'i4:no_free_point_behind': 975, 'build_fail:I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates': 8, 'i4:proxy_no_pattern': 4}; a
- M3_I4_mid_S1 s10: attempt 0: I4: 8 attempts failed; last: I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates; counters {'i4:proxy_leaves_free_space': 2614, 'i4:no_free_point_behind': 583, 'build_fail:I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates': 8, 'i4:proxy_no_pattern': 3}; att
- M2_I3_mid_S1 s1: timeout after 300s (attempts ["I3: 8 attempts failed; last: density 2 < 4; counters {'route:sink_leg': 3742, 'walk:ok': 1022, 'pair:gap_violation': 1007, 'walk:source_too_far_for_T': 13687, 'walk:realize_failed:onset -0.10 < 0': 10", 'running'])
- M2_I3_mid_S1 s2: timeout after 300s (attempts ["I3: 8 attempts failed; last: density 3 < 4; counters {'route:sink_leg': 7969, 'walk:ok': 1251, 'walk:line_not_free': 200, 'walk:source_too_far_for_T': 12086, 'walk:realize_failed:onset -0.30 < 0': 8, ", 'running'])
- M2_I3_mid_S1 s3: timeout after 300s (attempts ["I3: 8 attempts failed; last: density 2 < 4; counters {'walk:source_too_far_for_T': 15096, 'route:sink_leg': 4965, 'walk:ok': 1068, 'walk:source_visible': 739, 'walk:source_visible_after_realize': 278,", 'running'])
- M3_I6_mid_S1 s2: attempt 0: I6: 8 attempts failed; last: I6: in-view level 3 < 4 after 300 candidates; counters {'walk:source_too_far_for_T': 7151, 'route:sink_leg': 2862, 'walk:ok': 753, 'walk:source_visible_after_realize': 109, 'walk:source_visible': 476, 'pair:gap_violation': 735, 'walk:realize_failed:onset -0.90
- M3_I6_mid_S1 s1: attempt 0: I6: 8 attempts failed; last: I6: in-view level 2 < 4 after 300 candidates; counters {'walk:line_not_free': 256, 'walk:source_too_far_for_T': 6148, 'walk:source_visible': 270, 'walk:no_source': 110, 'route:sink_leg': 4397, 'walk:ok': 745, 'pair:gap_violation': 729, 'walk:realize_failed:ons
- M2_I3_mid_S1 s4: timeout after 300s (attempts ['running'])
- M3_I6_mid_S1 s3: attempt 0: I6: 8 attempts failed; last: I6: in-view level 1 < 4 after 300 candidates; counters {'walk:source_visible': 341, 'walk:source_too_far_for_T': 4978, 'route:sink_leg': 3038, 'walk:realize_failed:onset -1.55 < 0': 1, 'walk:ok': 788, 'pair:gap_violation': 770, 'walk:source_visible_after_reali
- M3_I6_mid_S1 s4: timeout after 300s (attempts ["I6: 8 attempts failed; last: I6: in-view level 2 < 4 after 300 candidates; counters {'route:sink_leg': 7962, 'walk:ok': 738, 'walk:source_too_far_for_T': 4159, 'walk:source_visible': 219, 'walk:source", 'running'])
- M2_I3_mid_S1 s5: timeout after 300s (attempts ["I3: 8 attempts failed; last: density 2 < 4; counters {'route:sink_leg': 6464, 'walk:ok': 1150, 'walk:source_too_far_for_T': 10569, 'pair:gap_violation': 1136, 'walk:source_visible': 674, 'walk:source_", 'running'])
- M2_I3_mid_S1 s6: timeout after 300s (attempts ["I3: 8 attempts failed; last: density 3 < 4; counters {'walk:source_too_far_for_T': 9967, 'route:sink_leg': 6647, 'walk:ok': 1074, 'pair:gap_violation': 1066, 'walk:source_visible': 601, 'walk:source_v", 'running'])
- M3_I6_mid_S1 s6: attempt 0: I6: 8 attempts failed; last: I6: in-view level 1 < 4 after 300 candidates; counters {'route:sink_leg': 4723, 'walk:ok': 689, 'walk:line_not_free': 313, 'walk:source_too_far_for_T': 5565, 'pair:gap_violation': 672, 'walk:source_visible_after_realize': 98, 'walk:realize_failed:route does no
- M3_I6_mid_S1 s7: attempt 0: I6: 8 attempts failed; last: I6: in-view level 3 < 4 after 300 candidates; counters {'route:sink_leg': 2611, 'walk:ok': 781, 'walk:line_not_free': 418, 'walk:source_too_far_for_T': 9333, 'pair:gap_violation': 761, 'walk:source_visible': 491, 'walk:source_visible_after_realize': 140, 'walk
- M3_I6_mid_S1 s5: attempt 0: I6: 8 attempts failed; last: I6: in-view level 2 < 4 after 300 candidates; counters {'walk:source_too_far_for_T': 1678, 'walk:source_visible': 99, 'route:sink_leg': 7620, 'walk:source_visible_after_realize': 78, 'walk:ok': 729, 'pair:gap_violation': 712, 'walk:line_not_free': 108, 'walk:r
- M2_I3_mid_S1 s7: timeout after 300s (attempts ["I3: 8 attempts failed; last: density 2 < 4; counters {'route:sink_leg': 6292, 'walk:ok': 957, 'walk:source_too_far_for_T': 16822, 'pair:gap_violation': 944, 'walk:source_visible': 664, 'walk:no_source", 'running'])
- M2_I3_mid_S1 s8: timeout after 300s (attempts ["I3: 8 attempts failed; last: density 3 < 4; counters {'route:sink_leg': 7938, 'walk:ok': 996, 'walk:source_too_far_for_T': 16157, 'pair:gap_violation': 988, 'walk:source_visible': 638, 'walk:no_source", 'running'])
- M2_I4_mid_S1 s1: attempt 0: I4: 8 attempts failed; last: I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates; counters {'i4:proxy_dur_0s': 42, 'i4:proxy_out_of_band': 18, 'i4:proxy_leaves_free_space': 2993, 'i4:proxy_no_pattern': 165, 'walk:source_too_far_for_T': 971, 'walk:no_source': 24, 'i4:no_walk
- M2_I4_mid_S1 s3: attempt 0: I4: 8 attempts failed; last: I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates; counters {'i4:proxy_leaves_free_space': 3011, 'i4:proxy_dur_0s': 30, 'i4:proxy_out_of_band': 33, 'i4:proxy_no_pattern': 156, 'build_fail:I4 long: no occluded pass in band [2.8, 12.0) after 400
- M3_I6_mid_S1 s8: timeout after 300s (attempts ["I6: 8 attempts failed; last: I6: in-view level 2 < 4 after 300 candidates; counters {'walk:source_visible': 227, 'route:sink_leg': 6258, 'walk:source_visible_after_realize': 103, 'walk:source_too_far_", 'running'])
- M2_I4_mid_S1 s2: attempt 0: I4: 8 attempts failed; last: I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates; counters {'i4:proxy_leaves_free_space': 2917, 'i4:proxy_no_pattern': 282, 'build_fail:I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates': 8, 'i4:proxy_dur_0s': 1, 'i4:proxy_
- M2_I4_mid_S1 s5: attempt 0: I4: 8 attempts failed; last: I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates; counters {'i4:proxy_leaves_free_space': 2816, 'i4:proxy_no_pattern': 324, 'i4:proxy_dur_0s': 58, 'i4:proxy_out_of_band': 60, 'build_fail:I4 medium: no occluded pass in band [1.4, 2.8) after 4
- M2_I3_mid_S1 s9: timeout after 300s (attempts ["I3: 8 attempts failed; last: density 3 < 4; counters {'route:sink_leg': 8241, 'walk:ok': 985, 'walk:source_too_far_for_T': 6827, 'walk:source_visible': 440, 'pair:gap_violation': 971, 'walk:line_not_f", 'running'])
- M2_I4_mid_S1 s6: attempt 0: I4: 8 attempts failed; last: I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates; counters {'i4:proxy_leaves_free_space': 2732, 'i4:proxy_no_pattern': 365, 'i4:proxy_dur_0s': 103, 'i4:proxy_out_of_band': 103, 'build_fail:I4 long: no occluded pass in band [2.8, 12.0) after 4
- M2_I4_mid_S1 s8: attempt 0: I4: 8 attempts failed; last: I4 medium: no occluded pass in band [1.4, 2.8) after 400 candidates; counters {'i4:proxy_leaves_free_space': 3117, 'i4:proxy_dur_0s': 34, 'i4:proxy_out_of_band': 34, 'i4:proxy_no_pattern': 49, 'build_fail:I4 medium: no occluded pass in band [1.4, 2.8) after 40
- M2_I3_mid_S1 s10: timeout after 300s (attempts ["I3: 8 attempts failed; last: density 3 < 4; counters {'route:sink_leg': 9317, 'walk:ok': 945, 'walk:source_too_far_for_T': 12278, 'pair:gap_violation': 937, 'walk:line_not_free': 197, 'walk:source_vis", 'running'])
- M2_I4_mid_S1 s9: attempt 0: I4: 8 attempts failed; last: I4 long: no occluded pass in band [2.8, 12.0) after 400 candidates; counters {'i4:proxy_no_pattern': 297, 'i4:proxy_leaves_free_space': 2683, 'i4:proxy_dur_0s': 217, 'i4:proxy_out_of_band': 220, 'i4:proxy_dur_1s': 3, 'build_fail:I4 long: no occluded pass in ba
- M3_I6_mid_S1 s10: attempt 0: I6: 8 attempts failed; last: I6: in-view level 1 < 4 after 300 candidates; counters {'walk:line_not_free': 229, 'walk:source_too_far_for_T': 2406, 'route:sink_leg': 4997, 'walk:ok': 770, 'walk:realize_failed:onset -2.25 < 0': 1, 'pair:gap_violation': 754, 'walk:source_visible': 207, 'walk
- M3_I6_mid_S1 s9: attempt 0: I6: 8 attempts failed; last: I6: in-view level 1 < 4 after 300 candidates; counters {'walk:source_too_far_for_T': 6135, 'route:sink_leg': 6319, 'walk:ok': 647, 'pair:gap_violation': 631, 'walk:line_not_free': 255, 'walk:source_visible': 253, 'walk:no_source': 113, 'walk:source_visible_aft
- M2_I4_mid_S1 s4: attempt 0: I4: 8 attempts failed; last: I4 short: no occluded pass in band [0.4, 1.4) after 400 candidates; counters {'i4:proxy_leaves_free_space': 1328, 'i4:proxy_dur_0s': 65, 'i4:proxy_out_of_band': 55, 'i4:proxy_no_pattern': 167, 'walk:source_too_far_for_T': 5373, 'route:sink_leg': 2850, 'walk:ok
- M2_I4_mid_S1 s10: attempt 0: I4: 8 attempts failed; last: density 2 < 4; counters {'i4:proxy_leaves_free_space': 80, 'i4:proxy_no_pattern': 3, 'i4:proxy_dur_0s': 8, 'route:sink_leg': 3043, 'walk:ok': 371, 'walk:source_too_far_for_T': 8660, 'walk:line_not_free': 562, 'walk:no_source': 157, 'walk:source_visible': 215, 
- M2_I4_mid_S1 s7: timeout after 300s (attempts ['running'])
- M2_I2_mid_S2 s3: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_mid_S1/study1_M2_I2_mid_S1_s3.yaml
- M2_I2_mid_S2 s1: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_mid_S1/study1_M2_I2_mid_S1_s1.yaml
- M2_I2_mid_S2 s2: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_mid_S1/study1_M2_I2_mid_S1_s2.yaml
- M2_I2_mid_S2 s4: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_mid_S1/study1_M2_I2_mid_S1_s4.yaml
- M2_I2_mid_S2 s6: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_mid_S1/study1_M2_I2_mid_S1_s6.yaml
- M2_I2_mid_S2 s7: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_mid_S1/study1_M2_I2_mid_S1_s7.yaml
- M2_I2_mid_S2 s5: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_mid_S1/study1_M2_I2_mid_S1_s5.yaml
- M2_I2_mid_S2 s8: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_mid_S1/study1_M2_I2_mid_S1_s8.yaml
- M2_I2_mid_S2 s10: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_mid_S1/study1_M2_I2_mid_S1_s10.yaml
- M2_I2_mid_S2 s9: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I2_mid_S1/study1_M2_I2_mid_S1_s9.yaml
- M2_I4_mid_S2 s3: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I4_mid_S1/study1_M2_I4_mid_S1_s3.yaml
- M2_I4_mid_S2 s1: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I4_mid_S1/study1_M2_I4_mid_S1_s1.yaml
- M2_I4_mid_S2 s4: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I4_mid_S1/study1_M2_I4_mid_S1_s4.yaml
- M2_I4_mid_S2 s5: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I4_mid_S1/study1_M2_I4_mid_S1_s5.yaml
- M2_I4_mid_S2 s6: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I4_mid_S1/study1_M2_I4_mid_S1_s6.yaml
- M2_I4_mid_S2 s2: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I4_mid_S1/study1_M2_I4_mid_S1_s2.yaml
- M2_I4_mid_S2 s10: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I4_mid_S1/study1_M2_I4_mid_S1_s10.yaml
- M2_I4_mid_S2 s7: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I4_mid_S1/study1_M2_I4_mid_S1_s7.yaml
- M2_I4_mid_S2 s9: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I4_mid_S1/study1_M2_I4_mid_S1_s9.yaml
- M2_I4_mid_S2 s8: S1 partner scene missing: /home/tina-pat/SCOT_re/code/simulation_framework/harness/arena/scot/scenes/study_v1/M2_I4_mid_S1/study1_M2_I4_mid_S1_s8.yaml
- M2_I10cart_low_S1 s1: timeout after 300s (attempts ['clutter: 20 layout draws failed; reasons ["layout: no layout for counts {\'low\': 2, \'mid\': 1} after 20 attempts, rejections {\'gap\': 26", "layout: no layout for counts {\'low\': 2, \'mid\': 1} after 20 atte', 'running'])
- M2_I10cart_low_S1 s3: timeout after 300s (attempts ['running'])
- M2_I10cart_low_S1 s5: timeout after 300s (attempts ['clutter: 20 layout draws failed; reasons ["layout: no layout for counts {\'low\': 2, \'mid\': 1} after 20 attempts, rejections {\'gap\': 23", "layout: no layout for counts {\'low\': 2, \'mid\': 1} after 20 atte', 'running'])
- M2_I10cart_low_S1 s7: timeout after 300s (attempts ['clutter: 20 layout draws failed; reasons ["layout: no layout for counts {\'low\': 2, \'mid\': 1} after 20 attempts, rejections {\'gap\': 25", "layout: no layout for counts {\'low\': 2, \'mid\': 1} after 20 atte', 'running'])
- M2_I10cart_low_S1 s8: timeout after 300s (attempts ['clutter: 20 layout draws failed; reasons ["layout: no layout for counts {\'low\': 2, \'mid\': 1} after 20 attempts, rejections {\'gap\': 27", "layout: no layout for counts {\'low\': 2, \'mid\': 1} after 20 atte', 'running'])
- M2_I10cart_low_S1 s9: timeout after 300s (attempts ['running'])
