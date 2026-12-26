# Studies

Research scripts: each explores a question or made results for a paper. They are not function tests, and most check nothing by themselves. They moved here on 2026-12-25 with their code unchanged; two were repaired later that day (`..._voronoi_planning_alt_paths_local` and `..._alternate_path_generation`).

Run `script_demo_BoundedAStar` first, which sets the paths. Some studies take minutes, and some save figures or GIFs into the current folder. The scripts that load `..\Test_Fixtures\` must be started from inside a folder of this repo, such as `Studies/`.

`app_gui_cost_function_tuning_front_end.mlapp` is an app for trying out cost functions on a map. It moved here from `Functions/ToAStar/` on 2026-12-26, and was not opened to check it. It still calls the old functions in `Functions/DEPRECATED/`.

"MECC2025" marks the five that are meant for the MECC2025 scripts (Sean, 2025-11-01).

| Study | Planner | Name before | Meant for |
|---|---|---|---|
| `script_study_3d_intersection_checking_multiple_facets` | timespace | `script_test_3d_intersection_checking_multiple_facets` |  |
| `script_study_3d_polytope` | timespace | `script_test_3d_polytope` |  |
| `script_study_3d_polytope_multiple` | timespace | `script_test_3d_polytope_multiple` |  |
| `script_study_3d_polytope_multiple_goal_sorting_heuristic` | timespace | `script_test_3d_polytope_multiple_goal_sorting_heuristic` |  |
| `script_study_3d_polytope_multiple_threadpulling` | timespace | `script_test_3d_polytope_multiple_threadpulling` |  |
| `script_study_3d_rectangle` | timespace | `script_test_3d_rectangle` |  |
| `script_study_Path_Planning_testing` | bounded A\* | `script_Path_Planning_testing` |  |
| `script_study_alternate_path_generation` | A\* | `script_test_alternate_path_generation` | MECC2025 |
| `script_study_animate_dilation_replan` | A\* | `script_animate_dilation_replan` | MECC2025 |
| `script_study_basic_map_gen_and_path_planning` | A\* | `script_basic_map_gen_and_path_planning` |  |
| `script_study_basic_map_gen_and_path_planning_starting_in_obstacle` | A\* | `script_basic_map_gen_and_path_planning_starting_in_obstacle` |  |
| `script_study_concave_visibility_and_planning` | A\* | `script_test_concave_visibility_and_planning` |  |
| `script_study_generate_through_at_vertices_data` | straight planner | `script_generate_through_at_vertices_data` |  |
| `script_study_linear_occupancy` | straight planner | `script_test_linear_occupancy` |  |
| `script_study_planning_performed_at_multiple_costs` | straight planner | `script_planning_performed_at_multiple_costs` |  |
| `script_study_polytope_canyon` | A\* | `script_test_polytope_canyon` |  |
| `script_study_polytope_canyon_corridor_width_incentive_weighting` | A\* | `script_test_polytope_canyon_corridor_width_incentive_weighting` | MECC2025 |
| `script_study_polytope_canyon_replan` | A\* | `script_test_polytope_canyon_replan` | MECC2025 |
| `script_study_polytope_canyon_replan_with_dilation` | A\* | `script_test_polytope_canyon_replan_with_dilation` | MECC2025 |
| `script_study_potential_field_hybrid` | timespace | `script_test_potential_field_hybrid` |  |
| `script_study_potential_field_hybrid_small` | timespace | `script_test_potential_field_hybrid_small` |  |
| `script_study_repeated_basic_map_gen_and_path_planning` | A\* | `script_repeated_basic_map_gen_and_path_planning` |  |
| `script_study_vgraph_compression` | A\* | `script_test_vgraph_compression` |  |
| `script_study_voronoi_compare_vgraph_corridor_width` | medial axis | `script_test_voronoi_compare_vgraph_corridor_width` |  |
| `script_study_voronoi_planning` | medial axis | `script_test_voronoi_planning` |  |
| `script_study_voronoi_planning_alt_paths` | medial axis | `script_test_voronoi_planning_alt_paths` |  |
| `script_study_voronoi_planning_alt_paths_from_node` | medial axis | `script_test_voronoi_planning_alt_paths_from_node` |  |
| `script_study_voronoi_planning_alt_paths_local` | medial axis | `script_test_voronoi_planning_alt_paths_local` |  |
| `script_study_voronoi_planning_hill` | medial axis | `script_test_voronoi_planning_hill` |  |
| `script_study_voronoi_planning_interface` | medial axis | `script_test_voronoi_planning_interface` |  |
