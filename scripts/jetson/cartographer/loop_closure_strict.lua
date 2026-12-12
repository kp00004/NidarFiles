-- STRICT loop closure (NIDAR_LOOP_CLOSURE=1, start_jetson.sh puts these lines
-- in place of nidar_2d.lua's "optimize_every_n_nodes = 0").
-- Off by default: on 2026-11-25 a loose loop closure (defaults) moved the sim
-- drone 1.45 m / 36 deg into a wall. Here a match must be:
--   * very good: min_score 0.80 (default 0.55)
--   * close by: only submaps within 4 m (default 15) -- a maze's corridors
--     look alike, so no far-away "this looks like that corridor" matches
--   * small: the match may only move the pose 1 m / 10 deg (search windows,
--     defaults 7 m / 30 deg), so one closure can't throw the drone across a cell
-- and it runs often (every 20 nodes) so corrections stay small and steady.
POSE_GRAPH.optimize_every_n_nodes = 20
POSE_GRAPH.constraint_builder.min_score = 0.80
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.90
POSE_GRAPH.constraint_builder.max_constraint_distance = 4.
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 1.
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.angular_search_window = math.rad(10.)
POSE_GRAPH.global_sampling_ratio = 0.
