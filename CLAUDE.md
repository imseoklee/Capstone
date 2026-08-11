# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this project is

Capstone scenario where two AMRs cooperate in Isaac Sim + ROS 2 Jazzy + Nav2 to "dig" target pallets out of warehouse rows and deliver them to a PackingStation. For any pallet line `<L>`, `PalletBin_<L>_01` is the blocker (in front), `PalletBin_<L>_02` is the target. AMR1 extracts the blocker → holds at stay_zone → AMR2 retrieves the target → AMR1 places the blocker into the former target slot. This is **version 4**: it processes a *queue* of orders (`target_pallets` list), not just one, and delivers each target to the PackingStation. The goal is one standardized, line-agnostic algorithm that works for any pallet line.

## Workspace layout (important)

- Project root: `~/Capstone-Capstone_version4_2/` (`$CAPSTONE_ROOT`). Ported from the original Ubuntu 22.04 / ROS 2 Humble machine (`/home/nsl/Capstone-version4_complete/`) to Ubuntu 24.04 / ROS 2 Jazzy.
- The `amr_navigation` package is **symlinked** into the shared overlay at `~/IsaacSim-ros_workspaces/jazzy_ws/src/capstone/amr_navigation` → `~/Capstone-Capstone_version4_2/amr_navigation`, built there with `iw_hub_navigation` via `colcon build --symlink-install`.
- Paths are **no longer hardcoded**: every IPC/log/result/map path in `pallet_rules.yaml`, `capstone_task_planner.py`, and `isaac_lift_bridge.py` resolves from `$CAPSTONE_ROOT` / `$CAPSTONE_LIFT_DIR` (injected at launch by `amr_navigation.launch.py`; the YAML keeps them as comments). Override via those env vars, not by editing YAML.
- **Every terminal must `source use_v4_env.sh` first** (sets `$CAPSTONE_ROOT`/`$CAPSTONE_LIFT_DIR`, sources Jazzy + the `jazzy_ws` overlay). Verify with `ros2 pkg prefix amr_navigation` → `~/IsaacSim-ros_workspaces/jazzy_ws/install/amr_navigation`.

## File ownership (where to look)

- `amr_navigation/config/pallet_rules.yaml` — every tunable parameter (order queue, pre_dock_distance, lift_align_*, stay_align_*, amr2_wait_*, packing_*, pallet_delete, log/result paths). Always check here first when asked about a threshold, gain, or distance.
- `amr_navigation/amr_navigation/capstone_logic.py` — geometry primitives only (343 lines): `Pose3D`, `RobotSpec`, `PalletSpec`, `PreDockProcessResult`, `load_order_list`, `load_top_level_pallets`, `load_robot_specs`, `pre_dock_process_from_pair`, `rect_clearance`. The shared pre_dock math lives here.
- `amr_navigation/amr_navigation/capstone_task_planner.py` — ~6500-line state-machine planner. Owns the order queue (`order_plans`), AMR1/AMR2 assignment, Nav2→manual handoff, all manual docking sub-phases, lift/reverse, stay_zone, PackingStation delivery + delete, replace flow, multi-order loop. Edit here for transition logic; edit `pallet_rules.yaml` for numbers.
- `amr_navigation/amr_navigation/initial_pose_publisher.py` — publishes `/iw_hub_ros[_01]/initialpose` after waiting for subscribers.
- `amr_navigation/isaac_lift_bridge.py` — runs inside Isaac Sim Script Editor (NOT a ROS 2 node). Watches `lift_cmd.json` → drives `lift_joint` → writes `lift_state.json`; also watches `pallet_delete.json` → `UsdGeom.Imageable.MakeInvisible()` on the delivered prim. Binds a wheel/caster friction material (`CapstoneWheelFrictionPhysics`) for left/right symmetry.
- `occupancy_map/maps/Map01_robot_structure.txt` — AMR initial poses (`/iw_hub_ROS` at (7,−8,0.08), `/iw_hub_ROS_01` at (7,−10,0.08)).
- `occupancy_map/maps/Map01_prim_structure.txt` — pallet & PackingStation ground-truth poses. `_01`/`_02` follow the blocker/target convention.

## High-level architecture

The planner pre-expands the whole order queue into an `order_plans` list **in the order written in `PalletBin_Order` (FIFO — first line is the first order; no re-sorting)**. AMR1 and AMR2 each walk the queue by index.

**Order handover (no barrier).** `_docking_state` is stored per namespace in `_docking_states`, so both AMRs can dock at once. When a robot finishes its role for the active order it calls `_mark_role_finished_and_dispatch`: the **first** finisher becomes the next order's SUPPORT and is dispatched to that order's blocker pre_dock *immediately*, carrying `blocker`/`target`/`pre_dock_process` in its Nav2 goal context; the **second** finisher triggers `_launch_next_order(..., dispatch_support=False)`, which swaps the shared order context and re-binds the role slots without re-dispatching the robot already en route. The shared `blocker`/`target`/`*_pre_dock_process` fields must not be swapped by the first finisher — `_start_amr2_packing_post_sequence` reads `_mission_state["target"]` to pick the pallet to delete, so an early swap deletes the wrong one. If SUPPORT somehow reaches the next pre_dock before the handover, it holds in `WAIT_FOR_SLOT` via `next_order_dock_pending` and `_coordination_step` resumes it. `_launch_next_order` must also stamp `amr1_goal_sent_time` on the `dispatch_support=False` path: that value is otherwise only set for stage `amr1_pre_dock`, and `_maybe_start_amr2` returns early without it, so MAIN would never depart.

Per-order mission flow (sequence-critical):

1. AMR1: `MOVE_TO_PRE_DOCK` (Nav2) → `DIGGING` (manual approach) → `LIFTING_UP` → `TRANSPORTING` (loaded reverse to pre_dock) → `ALIGNING_TO_STAY` (rotate at pre_dock) → `MOVING_TO_STAY` (loaded reverse to stay_zone) → `WAIT` (at stay_zone)
2. AMR2: `WAIT_DELAYED_START` → `MOVE_TO_PRE_DOCK` → `APPROACHING_GATE` (manual creep) → `WAIT_AT_GATE` (stop) → `MOVE_TO_PRE_DOCK` (resume after AMR1 clears) → `DIGGING` → `LIFTING_UP` → `TRANSPORTING` → `MOVING_TO_PACKING` (Nav2) → `PACKING_FINALIZING` (publish `pallet_delete.json` → bridge hides prim) → `PACKING_LIFTDOWN` → `PACKING_TURN_180` → next order's `target_pre_dock` (Nav2) or `COMPLETED`
3. AMR1 relocation: `MOVE_TO_RELOCATION` (manual loaded stay_zone→pre_dock) → `RELOCATING` (loaded approach to former target slot) → `LOWERING` → `RETURNING` (unloaded reverse + home_backoff) → next order's `blocker_pre_dock` (Nav2, DIGGING restart) or `MOVING_HOME` → `COMPLETED`

Mission state values are coarse-grained labels per robot in `_mission_state["robot_states"]`. The fine-grained step is in `_docking_state["phase"]` (e.g. `pre_turn_forward`, `dock`, `lift_align`, `settle`, `lift`, `reverse`, `stay_align`, `stay_reverse`, `move_to_relocation`, `amr1_home_backoff`).

Coordinate primitives (all derived at runtime, no per-line hardcoding):

- **Shared pre_dock**: `pre_dock_process_from_pair`. If blocker/target share y, pre_dock sits ±`pre_dock_distance` (= 2.5 m) on the opposite x side of the blocker from the target. Same logic on y axis if they share x.
- **AMR2 wait gate** (no fixed waypoint): cancels Nav2 at `amr2_wait_trigger_distance + amr2_wait_precancel_margin` (= 3.5 m), slow manual approach to `amr2_wait_trigger_distance` (= 3.0 m), resumes when AMR1 in WAIT and ≥ `amr1_clear_distance_for_amr2` (= 1.0 m) from pre_dock.
- **stay_zone**: `_compute_amr1_retreat_pose` — pre_dock + perpendicular offset by `amr1_retreat_distance`, away from AMR2's side.
- **PackingStation**: `load_named_prim_pose("/Root/PackingStation")` from prim file, falls back to YAML `packing_station_x/y`.

Manual docking sub-phases (dispatched in `_docking_step`):
`pre_dock_fine_approach → pre_turn_forward → start_settle → dock → lift_align → settle → lift → reverse` then branches: `stay_align → stay_reverse` (AMR1 to stay_zone), packing handoff (AMR2 to Nav2), `amr1_home_backoff` (AMR1 home), `move_to_relocation` (manual stay_zone→pre_dock for AMR1 replace).

`pre_dock_fine_approach` exists because Nav2 declares a goal reached anywhere inside `xy_goal_tolerance` (0.25 m), so manual docking used to start up to 0.25 m off pre_dock and that error carried straight into the `dock` phase's cross-track error. Every docking entry point funnels through `_start_docking_from_current_pose`, which now creeps to the exact pre_dock pose first (tolerance 0.03 m, 12 s timeout fallback). Tune via `pre_dock_fine_approach_*` in `pallet_rules.yaml`.

Two-AMR safety, two independent layers:

- **Manual phases** — `_apply_peer_proximity_guard`, called from `_publish_cmd_vel`, the single choke point for every planner-issued command. Manual docking drives `cmd_vel` directly and bypasses Nav2 and its costmaps entirely, so `peer_obstacle_layer` cannot help there. The guard uses `rect_clearance` (signed: negative = penetration depth) between the two oriented footprints and blocks the linear term **only when the command would reduce clearance** — commands that increase it always pass, otherwise both robots freeze against each other and never separate. Thresholds in `pallet_rules.yaml` (`peer_guard_*`); 0.35 m stop was chosen because the measured minimum clearance during healthy operation is 0.526 m.
- **Nav2 phases** — the replace flow still pauses if AMR1 (stage `amr1_replace_pre_dock`) and AMR2 (stage `amr2_packing_station`) come within `amr1_replace_safety_stop_distance` (1.3 m); resumes at 1.7 m. Inline in `_coordination_step`. This is currently the *only* protection while Nav2 is driving — the manual guard cannot act because the planner publishes nothing then.

Mutual awareness: `peer_obstacle_publisher` (single node, both namespaces) turns each robot's TF pose into a `PointCloud2` footprint on `/<ns>/peer_obstacles`, consumed by `peer_obstacle_layer` in each **local** costmap (RTX lidar does not detect the other robot's mesh). Points are emitted in the *observing* robot's `base_link` frame so the ObstacleLayer raytrace-clears from the robot outward — no stale trail when the peer moves.

In-place rotation behavior (shared `_compute_braked_angular_z` via `_run_forward/reverse_in_place_rotation_step`): a one-time static-friction breakaway ramp (boost floor 0.7→2.0 rad/s) on first move, then cruise; `pre_turn_forward`/`lift_align` use one-shot boost, `stay_align` keeps stall re-trigger. Phase-specific behavior is injected via overrides — this function is load-bearing across the whole state machine, change with care.

## Common commands

**Every terminal starts by sourcing the env:**
```bash
source ~/Capstone-Capstone_version4_2/use_v4_env.sh
ros2 pkg prefix amr_navigation   # sanity-check → ~/IsaacSim-ros_workspaces/jazzy_ws/install/amr_navigation
```

**Build (after editing planner/logic):**
```bash
source ~/Capstone-Capstone_version4_2/use_v4_env.sh
cd ~/IsaacSim-ros_workspaces/jazzy_ws
colcon build --packages-select amr_navigation iw_hub_navigation --symlink-install
source install/local_setup.bash
```
YAML changes do NOT require a rebuild (params loaded at planner launch).

**Run sequence (4 terminals, each sources `use_v4_env.sh` first):**
1. Isaac Sim: `~/isaacsim/isaac-sim.sh --enable isaacsim.ros2.bridge` → load `environment/usd/Capston_Map01_RE.usd` → Script Editor: run `amr_navigation/isaac_lift_bridge.py` → Play (confirm `/clock` publishes).
2. Nav2 + RViz: `ros2 launch iw_hub_navigation multiple_robot_iw_hub_navigation.launch.py map:=$CAPSTONE_ROOT/occupancy_map/maps/Map01.yaml use_rviz:=True`
3. Planner: `ros2 launch amr_navigation amr_navigation.launch.py`
4. Optional log: `tail -f $CAPSTONE_ROOT/iw_hub_ros_log`

**Restart cleanly when stale processes interfere:**
```bash
pkill -9 -f component_container
pkill -9 -f rviz2
ros2 daemon stop && sleep 3 && ros2 daemon start
```

## Logs and reports

- `iw_hub_ros_log`, `iw_hub_ros_01_log` (workspace root) — per-robot phase tracking, ~1 line/sec. **First place to look when an AMR is stuck.**
- `isaac_lift_bridge_log` (workspace root) — lift/delete bridge activity.
- `result/result_log`, `result/latest_result.md`, `result/latest_result.json` — mission report + KPI breakdown.
- Lift/delete IPC: `amr_navigation/config/{lift_cmd,lift_state,pallet_delete}.json`.

When the user says "AMR is stuck at X", grep the per-robot log for the most recent `Manual docking state: phase=...` and `state=...` lines, then read the corresponding `_<phase>_step` in `capstone_task_planner.py` for the transition gate.

## Multi-robot Nav2 / Isaac Sim TF gotchas

These are NOT obvious from code and have wasted significant debugging time:

- Nav2 multi-robot launch auto-remaps `-r /tf:=tf -r /tf_static:=tf_static`. Inside namespace `/iw_hub_ros_01`, Nav2 subscribes to `/iw_hub_ros_01/tf`. **Isaac Sim TF Action Graph publishers must use RELATIVE topic names** (`tf`, `tf_static` — no leading slash) so they land in the same namespaced topic.
- In the `transform_tree_odometry` Action Graph: the dynamic transform node (`ros2_publish_raw_transform_tree`) must have `staticPublisher: ☐ unchecked`. The static transform nodes (`tf_tree_base_link_to_chassis`, `tf_tree_base_link_to_sensors`) must have `staticPublisher: ☑ checked`. Mixing these up causes `/tf` to be 0 Hz with publishers registered.
- Lidar `frameId` (in the `publish_*_2d_lidar_scan` nodes) must match a frame the static transform tree actually publishes (e.g., `Lidar_Front`, `Lidar_Rear`). AMCL silently waits forever if the laser scan's `frame_id` is not in `tf_static`.
- nav2_params (`global_frame: odom`, `robot_base_frame: base_link`) stay UNPREFIXED — namespace isolation handles uniqueness, prefixing breaks the launch's auto-remap pattern.
- After Action Graph property changes (especially `staticPublisher`, which affects QoS), Stop → Play in Isaac Sim is required for the publisher to be recreated. Stage save (Ctrl+S) is also required or changes revert.
- **Never Stop→Play between repeat-experiment trials.** Isaac's timeline Stop resets sim time to 0. Every `use_sim_time` node (Nav2, AMCL, RViz, `peer_obstacle_publisher`) still holds tf2 data stamped at the *previous* trial's time, so all incoming TF is rejected as `TF_OLD_DATA` forever — AMCL stops publishing poses and the AMR never starts on trial 2. `isaac_lift_bridge._soft_reset` therefore resets the stage in place (pallet visibility + pose restore, robot teleport, lift 0) and leaves the timeline running.
- Because that reset teleports rigid bodies **while physics is live**, it must not touch pallets that are already in place: snapping a body that has been resting in contact for hundreds of seconds back to its authored pose creates sub-millimetre penetration, and PhysX resolves it in one step with an unbounded depenetration velocity — the pallet launches. `_restore_pallet_positions` only moves pallets that drifted more than `PALLET_RESTORE_POSITION_EPSILON` (typically just the delivered one and the relocated blocker — 4 of 24), re-pins them every step for `PALLET_RESETTLE_FRAMES`, and `_apply_pallet_depenetration_cap` bounds `maxDepenetrationVelocity` on pallet rigid bodies. `peer_obstacle_publisher` additionally clears its own buffers on a backwards time jump or a new `/experiment/trial_seq`, as a belt-and-braces guard.

## Working with the planner

- For new pallet lines, do NOT add line-specific conditionals. Verify `pre_dock_process_from_pair` returns a sensible result for the new line's blocker/target geometry; the planner is supposed to be line-agnostic. The order queue (`target_pallets`) drives which lines run.
- When changing transition logic, the affected method is almost always `_<phase>_step` or `_coordination_step`. Read both before editing.
- When tuning rotation/lift behavior, prefer YAML changes over code changes. The planner reads ~120 parameters from `pallet_rules.yaml`.
- `_compute_braked_angular_z` is shared across phases; phase-specific behavior is injected via overrides — be careful, it's load-bearing across the whole state machine.
