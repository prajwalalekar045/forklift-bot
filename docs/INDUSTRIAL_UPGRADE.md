# Making the forklift look and behave like a real industrial robot

This file lists what was changed in this workspace, why, and what is still worth doing.
Everything under "Done" was checked without ROS or Ignition (xacro expansion, XML/YAML/Python
parsing, unit tests, a geometry render). Nothing here has been run in Ignition Gazebo yet.

## Done

| # | Change | Where | Why a real industrial robot has it |
|---|---|---|---|
| 1 | Overhead guard (4 posts, grille roof) | `forklift.urdf.xacro`, `base_link` | The README already described it but the model did not have it. Every lift truck carries one. Posts sit inside `body_box` of `scan_filter.yaml` |
| 2 | Amber strobe beacon and red/amber/green status bars (front and rear) | same | People near a moving truck must see its state from every side |
| 3 | Four corner safety laser scanners (visual) | same | AMR forklifts use corner scanners for protective fields. Here they are a visual stand-in below the lidar plane |
| 4 | E-stops on both sides, blue warning spots, reflective tape, ID plate | same | Required or typical on mobile industrial equipment |
| 5 | Charging contacts at the rear | same | Industrial AMRs charge automatically through contacts, not a plug |
| 6 | Lift chains, hydraulic hoses, hazard stripes on the mast; camera visor | same | Mast detail is what makes the silhouette read as a lift truck |
| 7 | Bolted wheel hubs | same | Visual detail |
| 8 | Camera and IMU noise | same (`<gazebo>` sensors) | A perfect sensor hides bugs. Real data is noisy |
| 9 | Painted bay zones, stop bars and dashed AGV lanes | `tools/gen_floor_markings.py`, `small_warehouse.sdf` | Industrial floors are marked. Visual only, 4 mm thick, ignored by lidar and physics |
| 10 | Battery simulation and `/diagnostics` | `forklift_nav/robot_monitor.py`, `battery_model.py`, `monitor.launch.py` | A real truck reports battery and health to a fleet manager. Unit tested |
| 11 | Fixed `nav.launch.py` default map | `nav.launch.py`, `maps/` | The launch file pointed at `warehouse.yaml`, but the shipped map was `wearhouse_map.yaml`, so `nav.launch.py` failed on a fresh build. Maps are now `warehouse_map.*` (small_warehouse) and `warehouse.*` (generated world), chosen by `world:=` |
| 12 | Fixed the pallet in `small_warehouse.sdf` | world file | The right runner's visual was 0.5 x 0.05 m while its collision was 0.8 x 0.08 m, so the pallet looked lopsided |
| 13 | README fixes | `README.md` | The mission command needs `PICK_ID DROP_ID` and `docking.launch.py`; stray command lines were pasted after the licence; the "Look" section described parts the model lacked |
| 14 | Hygiene | repo | Removed `.DS_Store`, a 1.7 MB `.psd`, and the `build/ install/ log/` folders (8 build logs). Added `AWS_LICENSE.txt` that the world file referenced but was missing |

## Not done on purpose (needs the simulator to tune, so it is a next step)

| Priority | Item | Why |
|---|---|---|
| 1 | `nav2_collision_monitor` with a front and a rear protective zone fed by real front/rear scanners (`gpu_lidar`) | The real safety layer. It stops the truck regardless of what Nav2 plans. Needs the `cmd_vel` chain rewired, which is risky without running it |
| 2 | `robot_localization` EKF fusing wheel odometry and IMU | Wheel odometry drifts. Real robots fuse. Needs the DiffDrive TF turned off and the EKF to own `odom -> base_footprint` |
| 3 | Software E-stop and a `cmd_vel` mux with priorities (safety > docking > nav > teleop) | Real trucks never take velocity from several publishers at once |
| 4 | Keepout and speed-limit zones (`nav2_costmap_2d` filters) for the bay zones | Slow down inside the bay zones, forbid entering racking aisles |
| 5 | A charging dock in the world plus a charge-and-resume mission loop using `robot_monitor` | Closes the loop on the battery model |
| 6 | Mission queue (several pick/drop jobs, retries, a log) | Industrial robots run a job list, not one pick and place |
| 7 | Moving obstacles (a person model walking an aisle) | Needed to prove the safety zones work |
| 8 | Real pallet pockets and several pallet heights (rack levels) | Rack forklifts lift to 1 to 6 m |
