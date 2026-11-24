# lowobs_probe (2026-11-21)

Closed-loop low-obstacle probe, design in `.planning/2026-11-20-harness-speedup/brief_probe.md`. Scenes derived from
`library_g1/arena_lib_map_empty_v1.2_s{11,12,13}.yaml`: scripted pedestrians removed (`pedestrians: []`; the validator accepts it),
the two library occluders (tall boxes, 3.3 m or more from the route) kept, `arena.clutter` added. Three objects centred ON the straight
start -> goal line, yaw = route heading (long side across the route), at 30 / 55 / 80 % of the route length.

Objects: B15 = 0.05 m (along route) x 0.60 m (across) x h 0.15 m; B30 = same footprint, h 0.30 m; X15 = 0.40 x 0.40 m, h 0.15 m.

| scene | clutter_0 (30 %) | clutter_1 (55 %) | clutter_2 (80 %) |
|---|---|---|---|
| s11 (route 11.32 m) | B15 at 3.40 m | B30 at 6.23 m | X15 at 9.06 m |
| s12 (route 13.81 m) | B30 at 4.14 m | X15 at 7.59 m | B15 at 11.05 m |
| s13 (route 13.68 m) | X15 at 4.10 m | B15 at 7.52 m | B30 at 10.94 m |

(distance along the route from the start). `static_clearance_sources_min_m` has the keys `clutter_0..2` in this order.

## Probe 2: one object per run (2026-11-21, with `--ref-path global`)
`arena_lowobs1_<B15|B30|X15>_map_empty_s<11|12|13>.yaml`: the same three scenes as above (routes of s11/s12/s13), but only ONE object, centred on the straight start -> goal line at 50 % of the route (5.66 / 6.91 / 6.84 m from the start), yaw = route heading, no pedestrians. `static_clearance_sources_min_m` `clutter_0` is that object. Sizes as above.
