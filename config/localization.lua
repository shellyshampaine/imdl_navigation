-- Localization in a saved map (localization.launch.py). Same sensor setup and scan matching as
-- mapping: everything comes from navigation.lua, only the settings below differ.

include "navigation.lua"

-- Keep only the newest submaps of this run; the saved map is loaded frozen and never changes.
TRAJECTORY_BUILDER.pure_localization_trimmer = {
  max_submaps_to_keep = 3,
}

-- Match against the saved map often, so the start pose is corrected within seconds. While the
-- robot stands still, a scan is only used every max_time_seconds.
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 1.
POSE_GRAPH.optimize_every_n_nodes = 3
POSE_GRAPH.constraint_builder.sampling_ratio = 1.

-- Never search all headings. The area is nearly rectangular, so a full search can lock on turned
-- by 180 deg. Matching stays within 30 deg of the heading given at start (initial_yaw).
POSE_GRAPH.global_constraint_search_after_n_seconds = 1e10  -- i.e. never

return options
