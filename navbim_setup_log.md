# navbim setup log (Ubuntu 24.04 + ROS 2 Jazzy)

Log of every change made to get navbim (GPP-BIM) running for the thesis.
Each entry says **what** was changed, **why**, and **how to undo it**.
Newest entries at the bottom. Keep adding to it.

---

## Current state and next steps (updated 2026-11-30, read this first)

**What works.** The thesis HTN drives a simulated Clearpath A300 in the IDAC
building in Gazebo and uses its camera:
`interactive_search.py --cleaned_json data/cleaned_ifc/IDAC_Model_llm.json --miss_rate 0.2 --sim`
(sections C8-C12, D). navbim plans the route, Nav2's controller follows it,
localization is Gazebo ground truth, detection uses `qwen3.6:27b`
(`--detector_model`; ranking stays on `qwen3.5:9b`). Verified: Corridor <-> Lobby,
Lobby -> Meeting_room, Lobby -> Office_1, Meeting_room -> Corridor.

**How to start** (details in F, "Gazebo + navbim: how to start"). Open every
terminal with `bash sim/sim_shell.sh`, then:
1. `ros2 launch sim/launch/idac_sim.launch.py headless:=true` (wait until the robot TF is up)
2. `ros2 launch sim/launch/idac_nav.launch.py` (wait for "Managed nodes are active", twice)
3. `cd scripts/vlm_reasoning && /usr/bin/python3 interactive_search.py ... --sim`

Run Gazebo headless: with the GUI the simulation ran several times slower than
real time and MPPI then drove into walls (D, 2026-11-30). Never run two
simulations at once on one PC (`~/clearpath` is shared and regenerated at each launch).

**Open problems / next steps** (E has the full list):
1. Narrow doors (Lab, 0.9 m): navbim's path enters diagonally (it plans for a
   0.3 m circle); the 0.995 x 0.665 m A300 cannot pass. Proposed: in
   `sim/scripts/navbim_goto.py`, give the path a straight approach perpendicular
   to the wall (~1 m each side) at narrow doors.
2. Make Regulated Pure Pursuit (`FollowPathRPP`, already in
   `sim/config/controller.yaml`, `navbim_goto.py --controller`) selectable and
   the default for `--sim`; it passed the slow-simulation case where MPPI crashed.
3. Watchdog on the true map pose: a wedged robot is never aborted, because
   Nav2's progress checker uses wheel odometry, which keeps "moving".
4. Gazebo step 6: put target objects into the rooms (the IFC rooms only have
   untextured furniture, mostly chairs and desks).

**Needed on another PC.** Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic,
Clearpath simulator packages (`clearpath_gz`, `clearpath_nav2_demos`), Nav2
(incl. MPPI and Regulated Pure Pursuit), navbim built in a workspace **with
change B7** (navbim lives in its own repo; the change is saved as
`sim/patches/navbim_B7_use_robot_description.patch`, see B7), Ollama with
`qwen3.5:9b` and `qwen3.6:27b`, and IfcConvert only to regenerate the mesh (C8).
`sim/sim_shell.sh` finds this repository itself and navbim at
`<this repo>/../navbim_ws`; set `NAVBIM_WS` (and `ROS_SETUP`) if it is elsewhere.
The paths below are those of the IDAC PC.

---

Paths (on the IDAC Ubuntu PC):
- Workspace: `~/Junaidali/navbim_ws` (navbim repo cloned to `~/Junaidali/navbim_ws/src/navbim`)
- Backup / thesis files: `~/Junaidali/thesis_models`

---

## A. System changes (outside the navbim code)

| # | What | Why | Undo |
|---|------|-----|------|
| A1 | Installed ROS 2 Jazzy: `sudo apt install -y ros-jazzy-desktop ros-dev-tools` (+ `software-properties-common curl unzip htop nlohmann-json3-dev`) | Needed to run navbim | `sudo apt remove ros-jazzy-*` |
| A2 | Installed Python packages with `pip3 install --break-system-packages --ignore-installed ...` (list from navbim `Dockerfile`). Versions differ from the Dockerfile pins: numpy 1.26.4, dash 3.2.0, plotly 6.3.1 | navbim generator dependencies | `pip3 uninstall --break-system-packages <pkg>` |
| A3 | IfcConvert 0.8.5 → `/usr/local/bin/IfcConvert` (download zip from IfcOpenShell releases, `unzip -o ifcconvert.zip IfcConvert`, `sudo mv IfcConvert /usr/local/bin/ && sudo chmod +x /usr/local/bin/IfcConvert`) | Mesh export in the generator | `sudo rm /usr/local/bin/IfcConvert` |
| A4 | `rosdep install --from-paths src --ignore-src -y --skip-keys "slam_toolbox nlohmann_json"` | Install ROS dependencies of navbim | — |
| A5 | Extra 16 GB swap file `/swapfile2` (`fallocate`, `chmod 600`, `mkswap`, `swapon`). Not added to `/etc/fstab`, so it is not re-enabled after reboot, but the file stays on disk | The PC froze/restarted during `colcon build` (out of memory) | `sudo swapoff /swapfile2 && sudo rm /swapfile2` |

**Build command that works** (without it the PC runs out of memory):
```bash
cd ~/Junaidali/navbim_ws
MAKEFLAGS="-j4" colcon build --symlink-install --packages-skip nav2_system_tests --parallel-workers 4
source install/setup.bash
```

---

## B. Changes to the navbim source code

Run `cd ~/Junaidali/navbim_ws/src/navbim && git diff` to see all code changes at once.
`git checkout -- <file>` undoes a file completely. Then rebuild that package.

### B1. Topological map saved with "links" instead of "edges"
- **File:** `navbim_nav_model_gen/navbim_nav_model_gen/topology_manager.py`, line ~481 (`save_topological_map`)
- **Before:** `data = nx.node_link_data(topological_map)`
- **After:** `data = nx.node_link_data(topological_map, edges="links")`
- **Why:** newer NetworkX writes the key `"edges"`, but navbim's C++ loader (`navbim_topomap_server/src/topological_map_loader.cpp`) only reads `"links"`. The result was an empty graph ("0 vertices", "Topological graph not initialized").
- **Undo:** remove `, edges="links"`. After the change, the nav model must be generated again.

### B2. Removed the `IfcBuildingElement` block in the BIM server
- **File:** `navbim_bim_server/navbim_bim_server/bim_server.py`, `_build_element_cache` (~line 138)
- **Removed:**
  ```python
          # Also cache building elements
          for element in self.ifc_model.by_type('IfcBuildingElement'):
              if hasattr(element, 'GlobalId'):
                  self.element_cache[element.GlobalId] = element
  ```
- **Why:** IFC4X3 renamed `IfcBuildingElement` to `IfcBuiltElement`, so bim_server crashed with "Entity with name 'IfcBuildingElement' not found in schema 'IFC4X3_ADD2'". Nothing is lost, because the loop over `IfcElement` just above already includes these elements.
- **Note:** commenting the lines out by hand first broke the indentation (`IndentationError` at `def get_element_info_callback`). The block was then deleted with `sed`. Check with `python3 -m py_compile <file>`.
- **Undo:** paste the 4 lines back (8 spaces indent), then `colcon build --symlink-install --packages-select navbim_bim_server`.
- **Better alternative later (works for IFC2X3/IFC4 too):** use `IfcBuiltElement` when the schema is IFC4X3, otherwise `IfcBuildingElement`.

### B3. Topomap server no longer saves at shutdown
- **File:** `navbim_bringup/params/navbim_params.yaml`, section `topomap_server`
- **Before:** `save_at_shutdown: true` → **After:** `save_at_shutdown: false`
- **Why:** when loading failed, the server overwrote the JSON with an empty graph at shutdown.
- **Undo:** set it back to `true`. Note: PrePlanEdges still saves through its own `SaveTopologicalMap` call.

### B4. Floor smoothing switched off (test, 2026-11-12)
- **File:** `navbim_bringup/params/navbim_params.yaml`, line 53
- **Before:** `enable_floor_smoothing: true` → **After:** `enable_floor_smoothing: false`
- **Why:** to check whether smoothing causes the path to cut through walls. Result: no, the path is the same without it. Left off for now, because the distance table should use the planned path.
- **Undo:** `sed -i 's/enable_floor_smoothing: false/enable_floor_smoothing: true/' <file>` and restart navbim. No rebuild is needed (symlink-install).

### B5. Costmap parameters were never applied (FIXED and verified 2026-11-12)
- **File:** `navbim_bringup/params/navbim_params.yaml`, section starting at line ~123
- **Problem:** the section is written as `global_costmap: → global_costmap: → ros__parameters:`, which ROS reads as the node `/global_costmap/global_costmap`. But the room planner creates the costmap node as plain `/global_costmap` (`navbim_multi_costmap_2d/src/multi_costmap_2d_ros.cpp` line 46 passes an empty local namespace). So **none** of these settings are applied, and defaults are used instead. Evidence in the bringup log: `Using plugin "obstacle_layer"` appears, although the yaml lists only static_layer and inflation_layer.
- **Effect:** the default `track_unknown_space: false` makes the static layer turn "unknown" cells (value 100 in the room PNGs) into **free** cells (`nav2_costmap_2d/plugins/static_layer.cpp` line 274). The Workspace map marks the Printer_room/Storage block as unknown (checked: value 100), so the planner walked through it. Also `robot_radius` is 0.1 instead of 0.2, and the inflation settings are not used.
- **Check:** `ros2 param get /global_costmap track_unknown_space` hangs (the node runs inside room_planner_server and doesn't answer parameter requests), so instead check the bringup log: after the fix there's no `Using plugin "obstacle_layer"` line.
- **Result:** the Workspace → Office_1 path now goes around the Printer_room/Storage block (left side), as it should.
- **Fix:** remove one nesting level (`global_costmap: → ros__parameters:`), with a backup `navbim_params.yaml.bak` made first.
- **Undo:** `cp navbim_params.yaml.bak navbim_params.yaml`
- **Note:** `clearance_costmap` (clearance_server) has no section at all, so it also runs on defaults. That's not important for the path length.

### B6. Pre-planning started automatically at startup (2026-11-12)
- **File:** `navbim_bringup/params/navbim_params.yaml`, section `gpp_bim`, lines ~37-38
- **Before:** `pre_plan_paths: false`, `force_pre_plan_of_planned_paths: false` → **After:** both `true`
- **Why:** `ros2 action send_goal /pre_plan_edges ...` from a second terminal hangs at "Sending goal" (navbim never logs "Received pre-plan edges goal request"). `ros2 param get` also hung. Both terminals have the same env (`RMW` empty = Fast DDS, `ROS_DOMAIN_ID=6`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`). With these settings, gpp_bim runs pre-planning by itself 15 s after activation (`gpp_bim_server.cpp` ~line 199), without the terminal command.
- **Undo:** set both back to `false` after pre-planning is done, otherwise it re-plans on every launch. A backup of the JSON before pre-planning is in `IDAC_Model.before_preplan.json`.
- **Result (2026-11-12):** "Successfully pre-planned all 44 transition edges (26.67 ms)". The JSON was saved (64 KB → 551 KB), and `planned_distance` now has real values (about 1.5–17.8 m) instead of -1. Settings should be set back to `false` now.
- **Still open:** commands from a second terminal don't reach navbim. Possibly other ROS PCs on the lab network use domain 6 (RANGE=SUBNET). Try `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` in every terminal (incl. the one that launches navbim) + `ros2 daemon stop`.

### B7. Switch to leave out navbim's own robot model (2026-11-30, Gazebo step 4)
- **File:** `navbim_bringup/launch/bringup_launch.py`. Backup: `bringup_launch.py.bak` (same folder)
- **Change:** new launch argument `use_robot_description` (default `True` = unchanged behaviour). With `False`, `robot_launch.py` (robot_state_publisher with `navbim_description/urdf/IDOG.urdf.xacro`) is not started.
- **Why:** in Gazebo the Clearpath A300 publishes its own TF tree. IDOG's URDF also has `base_link → chassis_link`, `imu_link`, ... with other offsets, which would clash.
- **Not changed:** `pose_to_tf_publisher` still starts, but it publishes nothing until a pose arrives on `/navbim/initialpose` (RViz BimPanel). **Do not set a start pose in the BimPanel during simulation**: it would publish a fixed odom → base_link next to the A300's odometry.
- No rebuild needed (symlink-install). **Undo:** `cp bringup_launch.py.bak bringup_launch.py`
- **On another PC:** the change is saved in this repository as `sim/patches/navbim_B7_use_robot_description.patch`; apply it in the navbim repo with `cd <navbim_ws>/src/navbim && patch -p1 < <thesis repo>/sim/patches/navbim_B7_use_robot_description.patch`, then rebuild `navbim_bringup` (not needed with `--symlink-install`).

---

## C. Files added

| # | What | Why | Undo |
|---|------|-----|------|
| C1 | `~/Junaidali/thesis_models/IDAC_Model.ifc` and generated model `~/Junaidali/thesis_models/nav_model/IDAC_Model/` | First generation run (now kept as **backup**) | delete folder |
| C2 | `~/Junaidali/thesis_models/check_doors.py` | Prints which rooms each door connects (reads `"links"` from the JSON) | delete |
| C3 | Copied the IFC to `navbim_bringup/bim/IDAC_Model.ifc` and the model to `navbim_bringup/nav_model/IDAC_Model/`, then `colcon build --symlink-install --packages-select navbim_bringup` | The RViz BimPanel only looks in navbim_bringup's install `share` folder (`navbim_rviz_plugins/src/bim_panel.cpp` lines 67, 78, 129-137) and ignores custom paths | delete both, rebuild `navbim_bringup` |
| C4 | `Master_thesis/data/IDAC_Model_preplanned.json` (commit dde6b5f, pulled on the Windows PC 2026-11-12): copy of the pre-planned navbim JSON. 31 nodes, 103 links, 44/44 transition edges with `planned_distance` + `path` | Input for the room-to-room distance table script (works without ROS) | `git rm` |
| C5 | `scripts/navbim/navbim_distance_table.py` + `tests/navbim/test_distance_table.py` + output `data/distances/IDAC_Model_preplanned_walking_distances.{json,csv}` (2026-11-12) | Option A table: 15×15, keyed by IfcSpace GUID, offline (no ROS). `load_distance_function(path)` gives `distance(guid_a, guid_b)` for `optimal_visit_order(..., distance=...)` | `git rm` |
| C6 | `scripts/navbim/navbim_room_walks.py` + option B in `navbim_distance_table.py` (`--method centre`, `--check`) + `tests/navbim/test_room_walks.py` + output `data/distances/IDAC_Model_preplanned_centre_walking_distances.{json,csv}` (2026-11-12) | Option B table: room centre to room centre (see E and F). Option A output is unchanged apart from a new `"method": "door"` field; option A stays the default | `git rm` the new files; `git checkout d565794 -- scripts/navbim/navbim_distance_table.py` |
| C7 | `scripts/vlm_reasoning/htn/domain/walking.py` + `tests/htn/test_walking.py`; changes in `htn/domain/methods.py`, `htn/execution/executor.py`, `htn/cli.py`; tables rebuilt with `door_guids` (2026-11-16) | HTN visit order uses navbim walking distances by default | `git revert` the commit |
| C8 | Gazebo simulation, step 1 (2026-11-30): `sim/worlds/meshes/IDAC_Model.dae` (55 MB), `sim/worlds/idac.sdf`, `sim/launch/idac_sim.launch.py`. Mesh made with `IfcConvert --use-world-coords --exclude=entities IfcSpace IfcOpeningElement IfcDoor -- data/raw_ifc/IDAC_Model.ifc sim/worlds/meshes/IDAC_Model.dae` (15 s) | Test the thesis in Gazebo Harmonic with the Clearpath A300 (`~/clearpath/robot.yaml`). Doors left out = all doorways open. World coordinates = IFC = navbim map frame, so no alignment. Own launch file because `clearpath_gz simulation.launch.py` only accepts its 6 built-in worlds; it calls clearpath's `gz_sim.launch.py` (full path to the world) + `robot_spawn.launch.py` (world name `idac`, used in sensor topics). Default spawn = Corridor centre (35.585, 19.163) | `rm -r sim/` |
| C9 | Gazebo step 3 (2026-11-30): `sim/scripts/ground_truth_localization.py`; `sim/launch/idac_sim.launch.py` starts it (new arg `localization:=ground_truth` (default) / `none`) | map → odom for the simulation. Reads the true robot pose from Gazebo (`/world/idac/dynamic_pose/info`, model `a300_00000/robot`, via the python gz-transport bindings, no bridge) and the EKF odom → base_link from TF, publishes map → odom = truth × odom⁻¹ (x, y, yaw) on `/a300_00000/tf` at 30 Hz. map = ifc = Gazebo world frame | `git rm` the script; remove the `ExecuteProcess` from the launch file |
| C10 | Gazebo step 4 (2026-11-30): `sim/launch/idac_nav.launch.py`, `sim/config/controller.yaml`, `sim/config/cyclonedds.xml`, `sim/scripts/tf_relay.py`, `sim/scripts/navbim_goto.py` | Robot drives along navbim's paths. `idac_nav.launch.py` starts tf_relay (`/a300_00000/tf(_static)` → `/tf(_static)`), navbim bringup (`use_sim_time`, `use_robot_description:=False` (B7), params = navbim's own `navbim_params.yaml` + `SIM_OVERRIDES`: `global_costmap.robot_radius` 0.2 → 0.3, `global_costmap.inflation_layer.inflation_radius` 0.3 → 0.55, `gpp_bim.reuse_paths` → false, written to a temp file) and Nav2 `controller_server` (MPPI, from Clearpath's A300 demo config; local costmap from the Velodyne point cloud) with its lifecycle manager started 5 s later. `navbim_goto.py --room <name>` / `--xy X Y`: robot pose from TF → `/navbim_compute_path_to_pose` (use_start=true) → `/follow_path`; class `NavbimGoTo` is meant for the HTN backend (step 5) | `rm` the files; `git checkout` |
| C11 | `sim/sim_shell.sh` (2026-11-30) | Clean terminal for the simulation (see F, "Gazebo + navbim: how to start") | `rm` |
| C12 | Gazebo step 5 (2026-11-30): `scripts/vlm_reasoning/htn/execution/ros_backends.py` (new); `htn/execution/backends.py` (`NavigationBackend.finish()`, no-op by default); `htn/execution/executor.py` (calls `navigation.finish()` at the end of each executed step); `htn/cli.py` (`--sim`, `--sim_views`, `--nav_model`) | HTN actions run on the simulated A300. `RosRobot`: one rclpy node (pose from TF, `NavbimGoTo` from sim/scripts, camera `/a300_00000/sensors/camera_0/color/image`, turning on the spot via `/a300_00000/cmd_vel`). `RosNavigation`: `navigate` remembers the target space; the robot drives once (navbim route to that room's centre, rooms matched by IFC GUID) before `capture_rgb` / `manipulate_door` or at `finish()`, so it does not stop in rooms it only passes; `manipulate_door` is a no-op (no door leaves in the world). `GazeboCameraBackend`: N views (default 4, 90° apart), VisualDetector on each, best view reported (most confident find, else most confident miss); images in `results/htn_runs/<run>/images/`. `--sim`: start room = room the robot stands in; re-synced before every task. Without `--sim` nothing changes (ROS is not imported) | `rm` ros_backends.py; `git checkout` the three files |

Launch now: `ros2 launch navbim_bringup bringup_launch.py ifc:=IDAC_Model`

---

## D. Verified results

- **2026-11-12:** generator output for IDAC_Model: 31 nodes, 15 rooms (all IfcSpaces, no combined rooms), 15 doors. 14 interior doors each link 2 correct rooms. The exterior door `2BOvfVeQT2E8wiKZrVEfNM` links only Workspace (dead end; that's fine, the robot must not leave the building).
- **2026-11-12:** bringup log shows `Topological map loaded successfully: 31 vertices, 103 edges`. 15 room costmaps created for `Floor_0`.
- **2026-11-12:** after the B2 fix, bim_server starts: "Successfully loaded IFC file with 249 elements", configured and activated. The full bringup runs with no errors (`ros2 launch navbim_bringup bringup_launch.py ifc:=IDAC_Model`).
- **2026-11-12:** RViz check: BimPanel shows IDAC_Model / Floor_0. Room maps show only with the Map display's **Durability Policy = Transient Local** (maps are published once). Most test paths look correct. One path (start in upper-middle open area → goal in the upper-right room) looks wrong: it cuts through the small two-room block and seems to cross the wall into the goal room. Cause found and fixed: B5 (the costmap settings were never applied).
- The planner prints `Path distance: <m>` for every plan (gpp_bim_server.cpp ~line 738). We can use this for the distance table.
- Harmless warnings: `Robot is out of bounds of the costmap` (no robot pose yet), matplotlib `Unable to import Axes3D`, pip PATH warnings.
- **2026-11-30:** Gazebo world (C8): `gz sim -s` loads `idac.sdf` with no errors. The exported mesh spans x 13.5–52.3 m, y 14.0–29.1 m, z −0.3–3.1 m (floor top at z = 0); the navbim room centres lie inside, so the frames match. One element failed to convert: the furniture `Closet-white` (`0KyH6RnzP9LBTji6fJw_lX`, "Failed to convert IfcMaterial"), so it is missing from the world. Headless launch in a clean terminal: A300 spawns in the Corridor, lidar `/a300_00000/sensors/lidar3d_0/points` ≈ 20 Hz, camera `/a300_00000/sensors/camera_0/color/image` (640×480 rgb8) shows wall, window and floor. Not yet checked: GUI, driving through a doorway.

- **2026-11-30:** ground-truth localization (C9): at spawn map → base_link = (35.585, 19.163, 0°) = Gazebo truth. After a 10 s arc (0.4 m/s, 0.3 rad/s): map → base_link (36.526, 21.402, yaw 2.377) = Gazebo truth (36.5256, 21.4020). The EKF odometry alone ends at (36.07, 21.73), about **0.56 m off after 10 s** (mecanum wheels slip in Gazebo), so a fixed map → odom at the spawn pose is not enough. One `waiting for odom -> base_link` warning at startup is expected (EKF not running yet).

- **2026-11-30:** Gazebo step 4 (C10), A300 driving on navbim paths, Cyclone DDS, robot spawned in the Corridor: Corridor → Lobby REACHED (navbim path 5.31 m via door 29, 13.8 s, stops 0.25 m from the room centre); Lobby → Office_1 REACHED (19.09 m, doors 29, 28, 23, 57 s, 0.20 m). Earlier with Fast DDS: Lobby → Meeting_room REACHED (13.18 m, 45 s, 0.15 m). End poses match the Gazebo truth (within 1 cm). Times are wall-clock on a heavily loaded PC (other users' processes used 6–13 cores), the simulation ran slower than real time.
- **2026-11-30:** Gazebo step 5 (C12), `interactive_search.py --cleaned_json data/cleaned_ifc/IDAC_Model_llm.json --miss_rate 0.2 --sim` (model qwen3.5:9b, 4 views): "go to the lobby" from the Corridor REACHED (5.3 m, 13 s, 0.24 m); "find a sofa in the meeting room" from the Lobby: drove through the Corridor without stopping, REACHED Meeting_room (13.2 m, 41 s, 0.15 m), 4 views, all "not found" (VLM: "an office chair and desk, but no sofa", correct), outcome not_found; "go to the corridor" REACHED (10.2 m, 25 s). In a first run all 4 views had no camera image (cause not found; 8 of 8 views worked in two repeat tests, and the camera stream had no gap over 0.1 s in 45 s). 134 tests pass.
- **2026-11-30:** detector false positive in the simulation: "find the fire extinguisher" stopped in the Corridor, qwen3.5:9b reported "a fire extinguisher on the left wall" (confidence 0.9); the image and the IFC model have none. Same image, 3 runs each: qwen3.5:9b with "Current location: 5 (Corridor)" found=True 0.9 (3/3), with the room name removed found=False (3/3); qwen3-vl:30b-a3b-instruct found=False (6/6); qwen3.6:27b found=False 0.95 (6/6, ~3.5 s per image). The 9b model answers from the room name, not the image. New option `interactive_search.py --detector_model` (default qwen3.6:27b, `DEFAULT_DETECTOR_MODEL` in rank_candidates.py); `--model` (qwen3.5:9b) still interprets and ranks. Recorded in summary.json settings as detector_model.
- **2026-11-30:** why the robot gets stuck at doors (two different causes). (1) Corridor -> Lobby (1.69 m door) failed in the user's run with the Gazebo GUI (sim much slower than real time). Reproduced at real_time_factor 0.25 (gz service /world/idac/set_physics), twice: MPPI turned on the spot and drove straight north at x 35.7 into the wall beside the door (wedged at (35.72-35.76, 19.58), camera inside the wall); at rtf 1.0 the same drive swings east and passes at x 36.8 (5.3 m, 19-24 s, both directions). controller_server logs 'Control loop missed its desired rate' continuously at rtf 0.25 (loop on wall time, MPPI shifts its warm start by model_dt). Wedged robot is never aborted: the wheels spin, wheel odometry reports 0.3 m/s, and the progress checker works in the odom frame. Regulated Pure Pursuit (new `FollowPathRPP` in sim/config/controller.yaml, `navbim_goto.py --controller FollowPathRPP`) passed the same case at rtf 0.25 (77 s wall, 0.26 m). (2) Lab door (0.9 m): fails with MPPI and RPP at rtf 1.0 (RPP: 'detected collision ahead' x16, stops at (23.92, 19.63), error 104 patience exceeded). The door position is right: lidar shows the opening at x 22.94-24.51 with no points within 0.6 m of navbim's door node (23.544, 20.223), IFC placement 23.11 + 0.9 m. navbim's path enters it diagonally (135 deg, 117 deg), is straight (90 deg) for only 0.5 m and turns 153 deg right behind it: fine for navbim's 0.3 m circle, impossible for the 0.995 x 0.665 m A300 in a 0.9 m door. Earlier hypothesis (door node offset from the mesh opening) was wrong.
- **2026-11-30:** Lab NOT reached yet: from the Corridor (31.06 m path) the robot got to the Lab door (node 24, IfcDoor `1TBRTxOmH2qOCfGLFJR1Fl`, "900 x 2136", the narrowest door type) and did not get through within 300 s; no abort, no error. A test spawned at (25.0, 20.0) did not move at all (probably spawned against furniture; position was a guess). Since then the controller footprint is the exact A300 size (0.995 × 0.665 m) instead of Clearpath's padded 0.99 × 0.698 m.
- **2026-11-30:** Lab, second try (Cyclone DDS, exact footprint, 15.05 m path from the Corridor): the robot stops at **exactly the same point** as the first time, (23.5795, 20.0727), yaw ≈ 140°, while the controller still sends 0.48 m/s forward. The robot camera there shows a **closed wall corner, no doorway**. The local costmap is fine (lidar cloud in `lidar3d_0_laser`, 13 500 points; 2 034 lethal cells). So the robot is pushed into a wall right at navbim's door node 24 (23.544, 20.223). **Hypothesis (not checked):** the door hole in the Gazebo mesh is not where navbim's door node is. The IfcDoor placement point is (23.11, 20.15); if that is a door corner, the 0.9 m hole is either x 23.11–24.01 (centre 23.56 ≈ navbim's node) or x 22.21–23.11. Check in the Gazebo GUI (top view) at the Lab door.

---

## E. Open / next steps

- [x] Confirm bim_server starts after the B2 fix (2026-11-12)
- [x] Check in RViz: BimPanel → IDAC_Model / Floor_0, the TopomapPanel graph, test paths (mostly OK)
- [x] Smoothing ruled out (B4)
- [x] Wrong path Workspace → Office_1 FIXED by B5 (2026-11-12). The room order was always correct (Workspace → door 27 → Corridor → door 28 → Meeting_room → door 23 → Office_1). Inside Workspace the path cut through the Printer_room/Storage block. Checks done: the IFC wall widths are normal (0.12–0.46 m); the Workspace.png correctly marks the block as unknown (value 100). So the map was right, and the costmap turned unknown into free (B5).
- [x] PrePlanEdges done via auto pre-plan (B6), 44/44 edges, 2026-11-12. Old note: Run PrePlanEdges (`ros2 action send_goal /pre_plan_edges navbim_msgs/action/PrePlanEdges "{force_replan: true}" --feedback`). This **writes into** `IDAC_Model.json`, so back it up first
- [x] Auto pre-plan settings switched back to `false` (B6), confirmed by the user 2026-11-12
- [x] Pushed log commits (b6fdc3a) 2026-11-12; pushed d565794, f2378ea, 80cffa1 (options A, B, README) 2026-11-16
- [x] Option A table script done (C5, 2026-11-12). Result for IDAC_Model: 15 rooms, 0 unreachable pairs, symmetric, max 33.46 m (Office_1 ↔ Office_8). 28 ordered pairs = 0 m because the rooms share a door (expected for option A). Works with the existing Held-Karp: e.g. from Corridor over {Office_1, Lab, Office_5, Printer_room, Office_8} it gives a different order than straight lines. The room GUIDs in the navbim JSON match `data/cleaned_ifc/IDAC_Model_llm.json` (15/15).
- [x] Option B table done (C6, 2026-11-12). Built offline from the same JSON, NOT from the PNG maps (they are only on Ubuntu): the walk "room centre -> door" is a grid search (5 cm) inside the room outline (IfcSpace polygon), keeping 0.2 m from the walls (= navbim `robot_radius`), with every other room cut out plus a 0.125 m wall (needed because the Lab lies inside the Workspace outline). Check against the 44 door-to-door walks navbim planned: outline method is on average 0.15 m off, at most ±0.39 m. Result: 15 rooms, 0 unreachable, 0 pairs at 0 m, symmetric, max 39.03 m (Office_8 ↔ Office_1), e.g. Workspace→Lab 0 → 9.62 m, Corridor→Lobby 0 → 5.40 m. Same Held-Karp example: B gives the same order as A (81.0 m real walk vs 88.2 m with straight lines). Rebuild: `python scripts/navbim/navbim_distance_table.py data/IDAC_Model_preplanned.json --method centre --check`
- [x] README section 6 "Walking distances from navbim (any IFC model)" written: exact steps for a new IFC (2026-11-13). Option B now only cuts out rooms on the same floor (matters only for multi-storey models; IDAC result unchanged)
- [ ] Step 5 of README section 6 (copy the generated model folder from install back to `src/.../nav_model/`) is untested for a new model: check the path printed by "Navigation model folder not found: <path>"
- [x] Option B is now the HTN default for the visit order (2026-11-16): `--distance navbim` (default), table found by building name, door-graph fallback for routes through doors the robot cannot pass. See notes.txt change log 2026-11-16 and README section 5. Undo: `--distance door_graph` per run, or `git revert` the commit.
- [ ] Option B limit: the "centre" of a big room is arbitrary (Workspace: 6.5-10.5 m from its doors); furniture is not modelled
- [x] pytest installed in the venv from `requirements-dev.txt` (2026-11-16); full suite: 67 passed. Undo: `pip uninstall pytest`
- [ ] Optional: fix second-terminal communication (B6 "Still open", Plan B: `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`)
- [ ] Set robot size parameters from the URDF / `data/robot/profiles/a300.json` (navbim now uses robot_radius 0.2 placeholder) → then pre-plan again and rerun the table script
- [ ] Delete `/swapfile2` when no longer needed (A5)
- [x] Gazebo step 1: IFC → Gazebo world, A300 spawns with lidar + camera (C8, 2026-11-30)
- [x] Gazebo step 3: localization (map → odom) in the simulation (C9, ground truth, 2026-11-30). Later, for a realistic test: AMCL on a floor map from `make_grid.py` + a 2D scan from the Velodyne
- [x] Gazebo step 4: robot follows navbim's paths (C10, B7, 2026-11-30). Works for Lobby, Meeting_room, Office_1
- [ ] Gazebo step 4: robot does not get through the 0.9 m Lab door yet (see D). Next: watch it in the GUI + RViz (local costmap), then tune MPPI (CostCritic, inflation) or check the real opening width in the mesh
- [ ] Optional: let `/navigate_to_pose` work too: gpp_bim rejects `use_start=False` (`gpp_bim_server.cpp` ~line 381); it could look up the robot pose from TF instead (C++ change + rebuild). Not needed while `navbim_goto.py` is used
- [x] Gazebo step 5: HTN drives the simulated robot and uses its camera (C12, 2026-11-30): `interactive_search.py ... --sim`. Open: images are sometimes missing under heavy load (a view is then skipped); a failed drive (e.g. the Lab door) ends the task with an ExecutionError, it is not replanned around
- [ ] Gazebo step 6: put target objects (Gazebo Fuel models) in the rooms; the IFC mesh is untextured grey
- [ ] Decide whether the 55 MB `IDAC_Model.dae` goes into git (GitHub warns > 50 MB) or into `.gitignore` (it can be rebuilt with the C8 command)

---

## F. Decisions and things worth knowing

**Distance table: how room-to-room distance is defined (decided 2026-11-12)**
- **Option A (chosen to start): door to door.** Uses only the 44 pre-planned `planned_distance` values in `data/IDAC_Model_preplanned.json`. Dijkstra over the topological graph (door nodes; door-to-door edges inside a room = planned length). Offline, no ROS.
- Option B (built, C6): room centre to room centre = A plus the walk from the room centre to its doors. Planned on the room outlines from the navbim JSON instead of navbim's PNG maps (those stay on Ubuntu); validated against navbim's own door-to-door paths (±0.4 m). The room "centre" is navbim's `position` (polygon centroid), moved to the nearest walkable point when it is not walkable.
- Option C: ask navbim directly for all 105 pairs (`Path distance` in the log). Needs the second-terminal problem fixed.
- **The planned lengths respect walls** (checked 2026-11-12). Printer_room door → Corridor door inside Workspace: straight 6.25 m, planned 9.06 m, the path goes around the block (min x 28.25 < 28.66). Storage door → Corridor door: 3.09 → 4.08 m. Lab door → Corridor door: 6.54 → 6.64 m.
- Option A ignores the walk inside the start/goal room.

**How the navbim pieces fit together**
- Level 1 = topological map (JSON): floor, room and door ("transition") nodes. Level 2 = room occupancy maps (PNG/YAML) → costmaps (walls + inflation).
- The planner first finds the room/door sequence on the graph, then plans each piece inside one room on that room's costmap (ThetaStar).
- With `--symlink-install`, `install/navbim_bringup/share/.../nav_model/IDAC_Model/IDAC_Model.json` is a shortcut to `src/navbim/navbim_bringup/nav_model/IDAC_Model/IDAC_Model.json`. Editing or saving one changes the other. The yaml params are linked the same way, so a param change needs only a restart, no rebuild.
- JSON versions: `src/.../IDAC_Model.json` = current, pre-planned. `IDAC_Model.before_preplan.json` = backup. `~/Junaidali/thesis_models/...` = old first generation.
- Node ids in IDAC_Model: rooms 1-15 (Office_4, Office_3, Office_2, Office_1, Meeting_room, Lab, Printer_room, Storage, Workspace, Lobby, Corridor, Office_5, Office_8, Office_6, Office_7), doors 16-30 (30 = exterior door, Workspace only).

**RViz tips**
- BIM Panel → Select BIM model `IDAC_Model` → Select floor `Floor_0`.
- To show a room map: Add → By display type → Map, Topic `/maps/Floor_0/<Room>/map`, **Durability Policy = Transient Local** (otherwise "No map received"). Untick "BIM Model" to see it (it lies under the 3D floor).
- Test path: "2D Pose Estimate" (start) then "2D Goal Pose" (goal). The path is shown on `/planned_path`.
- The navbim default RViz config has displays for navbim's example building (Ebene_0, Floor_1). Their "No map received" can be ignored.

**Gazebo: run it in a clean terminal (found 2026-11-30)**
- In the normal shell, Clearpath's generator scripts (`generate_description`, `generate_launch`, ...) crash with `ModuleNotFoundError: No module named 'yaml'`, because `python3` is `~/geo_env/bin/python3`. The shell also has `~/nupoor_ws` on `AMENT_PREFIX_PATH` (someone else's Clearpath + Nav2 builds), probably through one of the workspaces sourced in `~/.bashrc`.
- The robot still spawned in that shell, but only from files generated earlier in `~/clearpath/`.
- Works without errors: a terminal with only `source /opt/ros/jazzy/setup.bash` (+ `~/Junaidali/navbim_ws/install/setup.bash` when navbim is needed), no `geo_env`, no other workspaces. Tested with `env -i HOME=$HOME PATH=/usr/bin:/bin bash`. `~/.bashrc` was not changed.

**Gazebo + navbim: how to start (2026-11-30)**
- **Easiest: open every terminal with `bash sim/sim_shell.sh`** (C11; finds the repo itself, navbim at `../navbim_ws` or `$NAVBIM_WS`). It starts a clean shell (no `~/.bashrc`) with exactly the settings below. Needed because a terminal that has already loaded `~/.bashrc` cannot be cleaned: it keeps `nupoor_ws` etc.
- Verified 2026-11-30 in that clean environment (headless, rviz off): robot TF had `odom` and `base_link`, navbim + controller active, `navbim_goto.py --room Lobby` from the Corridor start: REACHED, path 5.31 m, 13.5 s, 0.26 m from the goal. Launch args of idac_sim are lowercase (`headless:=true`), idac_nav takes `rviz:=False`.
- **Seen 2026-11-30 (user's terminals, normal `~/.bashrc`):** `navbim_goto.py` failed with `"base_link" passed to lookupTransform ... does not exist`. Cause: the simulation ran with `nupoor_ws`'s Clearpath packages, the A300 was spawned **without its odometry TF publisher** (`gz topic -i -t /model/a300_00000/robot/tf`: no publishers), so there was no odom → base_link on `/a300_00000/tf` (only the 4 wheel joints) and therefore no map → odom either. In the same run `tf_relay.py` had relayed one message and then disappeared from the ROS graph (process still alive, cause unknown).
- Since then the controller and `navbim_goto.py` read the robot's TF directly from `/a300_00000/tf(_static)` (controller: remap; navbim_goto: own subscription that fills a tf2 Buffer; the navbim path is relabelled from `ifc` to `map`, identity). `tf_relay.py` only feeds RViz and navbim's room tracker now.
- `~/clearpath/` (robot.yaml + generated files) is shared by every simulation on this PC and regenerated at every launch: do not run two simulations at the same time.
- Every terminal: `source /opt/ros/jazzy/setup.bash`, then **`source ~/Junaidali/navbim_ws/install/local_setup.bash`** (not `setup.bash`: navbim_ws was built in a shell that had `nupoor_ws`, `vrx_ws`, `saurabh_ws`, `turtlebot3_ws` sourced, and `setup.bash` loads all of them again, e.g. an older `clearpath_gz` from `nupoor_ws` that ignores `headless`). No `geo_env`.
- Every terminal: `export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/Junaidali/Master_thesis/sim/config/cyclonedds.xml`
- Terminal 1: `ros2 launch ~/Junaidali/Master_thesis/sim/launch/idac_sim.launch.py` (wait until the robot stands)
- Terminal 2: `ros2 launch ~/Junaidali/Master_thesis/sim/launch/idac_nav.launch.py`
- Terminal 3: `/usr/bin/python3 ~/Junaidali/Master_thesis/sim/scripts/navbim_goto.py --room Lobby`
- **Why these DDS settings** (each was a real failure):
  - `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (Fast DDS): a process started later (terminal 3) never discovers the nodes of the navbim launch, so `/tf` looked empty from outside although navbim's own nodes saw it. Probably the same as the "second terminal" problem below; with `SUBNET` it works. Domain 42 so that other lab PCs (domain 6) are not mixed in.
  - Fast DDS under load: lifecycle `change_state` replies got lost at startup ("failed to send response to /gpp_bim/change_state (timeout)"), so gpp_bim or controller_server stayed inactive and rejected every goal. Not seen with Cyclone DDS.
  - Cyclone default `MaxAutoParticipantIndex` (9) is too small for > 30 ROS processes ("Failed to find a free participant index"), hence `cyclonedds.xml`.
- Scripts that test the stack must not use `pkill -f <pattern>`: it also matched the test's own shell. Use PIDs / process groups.

**Known problem:** `ros2 param get`, `ros2 action send_goal` etc. from a second terminal hang (requests never reach navbim). Communication inside the navbim launch works fine.
