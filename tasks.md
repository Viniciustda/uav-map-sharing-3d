<!--
Author: Vinicius Trindade
Date: Nov 17, 2026
Purpose: Track implementation tasks and their completion state.
-->

# Implementation tasks

The first unchecked task is the next step. Check a task only after its result has been verified and the relevant files are in the repository. Record the actual command or observation in the task when verification is complete.

## Project setup

- [x] Add the proposal to `docs/proposal.pdf`. Verified: the copied PDF matches the original file and has two pages.
- [x] Write the README and the contributor rules. Verified: `README.md` and `AGENTS.md` are present.
- [x] Create this task list and update it after each verified milestone. Verified: checked tasks include the observation or test used to confirm them.

## 1. Simulator and sensor prototype

- [x] Create a CoppeliaSim scene with one visible drone, an obstacle, and a 3D LiDAR. Verified: `scenes/prototype.ttt` opens and the saved scene contains all three objects.
- [x] Connect from Python through the ZeroMQ API and run the scene in synchronized steps. Verified: `scripts/run_prototype.py` completed a four-step VPL-16 revolution.
- [x] Read and inspect a LiDAR scan in world coordinates. Verified: 3,495 returns matched the obstacle, spanning 0.338 m to 0.820 m in height.
- [x] Move the drone to a target at a different height. Verified: the stock Quadcopter reached within 0.051265 m of the 0.820245 m target after 1.75 s simulated. Longer route-following tests are still needed.

## 2. Local 3D mapping

- [x] Convert sensor measurements into free, occupied, and unknown voxels in each drone's local map. Verified: the three-UAV scan produced separate maps with occupied and free voxels.
- [x] Verify coordinate transforms and voxel updates with small known scenes. Verified: deterministic tests cover the CoppeliaSim matrix and 3D rays at different heights.
- [x] Make the voxel resolution a parameter and record why the prototype value was chosen. Verified: the runners require the resolution explicitly. `docs/implementation.md` records the one-quarter-width choice.

## 3. Navigation with one drone

- [x] Plan a 3D route to a known target using the current partial map. Verified: A* tests cover a 3D route around an occupied voxel, and the one-UAV runner uses it when the goal is known free.
- [x] Define how the drone moves when no complete known route to the target exists. Verified: the one-UAV runner follows a reachable frontier. It reached a lateral goal after 8.80 s simulated and 12 waypoints in one exploratory run.
- [x] Replan as new observations arrive and verify a route around an obstacle. The kinematic one-UAV occluded trial arrived at 24.60 s with one safety stop and two plans. The three-UAV shared trial arrived at 23.05 s for all UAVs, with one stop each and no contact. Legacy dynamic diagnostics remain in docs/implementation.md.
- [ ] Validate travel distance, elapsed simulation time, stops, and collisions across the obstacle scenarios. The one-UAV runner records these fields, but stop events and collision cases still need verification.

## 4. Multiple drones and map sharing

- [x] Support a configurable number of drones with three as the default. Verified: the scene builder and scan runner accept `--drone-count`, with three as the default.
- [x] Open CoppeliaSim, build a scene, and run a scan from one Python command. Verified: `scripts/run_swarm.py --drone-count 2` opened the graphical simulator, saved a two-UAV scene, and wrote scan results. The default three-UAV run is verified separately.
- [x] Give each drone its own target, sensor observations, and local map. Verified: independent target handles and LiDAR returns were measured for all three drones, and the scan runner populated three maps.
- [x] Share world-frame observations with zero alignment error. Verified: each UAV received two source-tagged snapshots and all combined views had 7,181 free and 1,785 occupied voxels.
- [x] Verify nonzero alignment error in a CoppeliaSim run. Verified: a three-UAV `shared_adaptive` trial with 0.01 m translation and 0.01 rad yaw completed three simulated seconds. One UAV stopped at the initial pose with `no_safe_route`, while two moved without detected contact.
- [x] Inject controlled alignment errors only into received data. Verified: the swarm runner passes the offset to `SharedMapStore.receive` and reads the simulator's unchanged world pose for control. The deterministic map-sharing tests also check that local occupancy stays unchanged.
- [x] Apply the same peer collision rule in all compared strategies. Kinematic commands use continuous relative body-box checks and ordered reservations before each step. Unit tests cover crossings, stationary peers, distinct heights and head-on holds. The default three-UAV occluded trial completed without detected contact. Opposing routes can still deadlock and end at the mission time limit.

## 5. Comparison and experiments

- [x] Implement the four proposal map strategies: local map only, shared map without an extra margin, shared map with a fixed margin, and shared map with an uncertainty-adjusted margin. Verified: unit tests check their clearance behavior. Closed-loop comparisons are still pending.
- [x] Keep the planner, motion controller, and drone collision handling identical across strategies. Verified: one shared runner dispatches only the `Strategy` value to `planning_view`. Short CoppeliaSim trials ran all four choices with the same controller and contact checks. These trials do not establish comparative performance.
- [x] Create open, occluded, and multi-height scene layouts with configurable obstacle width. Verified: one-second CoppeliaSim runs created the open scene and a multi-height scene with two-width obstacles. The occluded scene has longer navigation trials. A systematic width and alignment-error sweep remains pending.
- [ ] Sweep passage width and received-map alignment error across the scene layouts. The batch runner now accepts obstacle-width lists and scales a declared translation, yaw and bound across matched strategy trials. Full runs are still needed.
- [ ] Repeat each scenario with recorded initial conditions. The sequential `run_experiments.py` runner and per-trial JSON manifest were verified with one short open-scene trial. It now accepts lateral start offsets while keeping obstacles and goals lane-centered. A one-second three-UAV smoke test confirmed a quarter-width offset in all three initial positions. A repeated comparison and aggregate analysis are still pending.
- [x] Resolve the default shared-map mission failures. LiDAR-origin control, finite no-return rays, teammate filtering and cached map transforms allow all three UAVs to arrive in the occluded layout. Nonzero-error comparative trials remain in the sweep tasks above.
- [x] Save results in a reproducible format and generate figures for the article. Verified: `scripts/run_experiments.py` writes per-trial JSON and an incremental manifest. `scripts/metrics/0_run_all.py` generated CSV, SVG and separate LaTeX tables for completion, completion time, distance, stops and planning time from the short batch smoke result. A second analysis check reproduced the successful one-UAV result as completion 1.0, time 22.30 s and distance 1.006 m. A synthetic two-scale manifest produced separate rows with zero and 0.01 m translation error. Publication figures still need the full comparison data.

## 6. Delivery

- [x] Update the README with exact setup and run commands and descriptions of all code files. Verified: `python3 run_project.py --drone-count 1 --maximum-time 1 --run-timeout 120` opened the simulator and saved a one-UAV result after one simulated second. The README lists the launcher, source modules, and setup commands.
- [x] Preserve route decisions during long diagnostic runs without charging file writes to planning time. Verified: a two-second one-UAV CoppeliaSim run saved one JSONL decision matching the final result, and all 48 code tests passed. A timed-out runner now preserves the original timeout error for the owning session to clean up.
- [x] Verify that a clean checkout can run the scenes and Python program. An archive of commit `aefb8d5` with a newly installed virtual environment completed `python3 run_project.py --native --drone-count 1 --maximum-time 1 --run-timeout 150`. It created the scene, recorded 7,712 points, moved 0.065 m and finished at the requested limit without contact.
- [ ] Prepare the final article and presentation from the measured results. Both sources include the original six-condition comparison. The slide deck also shows the measured local demonstration. The original manifest and trial files are needed to independently verify the historical measurements.
- [ ] Package the README, CoppeliaSim scenes, Python source, and article as required by the course handout.


## Kinematic navigation verification, Nov 20

- [x] Integrate timestamped finite-range LiDAR rays, including no-return beams. Verified by a two-second open-scene run and 60 unit tests. The reader bounds integration even when the installed model resets its far clip.
- [x] Reach the occluded goal with one kinematic UAV. Verified at 24.60 s, 3.426 m traveled, one safety stop, two plans and no detected contact. The start and goal use the LiDAR reference with measured body offsets. Speed is one voxel per rotation, about 0.513 m/s.
- [x] Validate the same settings with three UAVs and peer motion reservations. All three shared-map UAVs reached their occluded goals at 23.05 s, each traveling 3.426 m with one stop and no detected contact. Continuous crossing, head-on and height-separated reservations are also covered by unit tests.
- [x] Demonstrate altitude changes in the multi-height layout. All three UAVs arrived without contact. The first UAV climbed over the low obstacle and arrived at 19.00 s after traveling 2.605 m. The trial ended at 23.10 s.
- [ ] Recover the historical manifest and the 24 trial JSON files, then reproduce the metrics. The original study summary reports 68 arrivals in 72 UAV missions.

## Workstation verification, Nov 22

- [x] Verify the launcher and unit suite with Python 3.12. All 82 tests passed, including from a temporary copy of the tracked files using the installed dependencies.
- [x] Run the default occluded mission with `python3 run_project.py`. All three UAVs arrived at 23.05 simulated seconds, each traveled 3.426 m with one stop and received two peer maps. No contact was detected. The recorded traces reproduced the reported distances.
- [x] Render the default trial's recorded trajectories with `scripts/metrics/trajectories.py`. The SVG and PNG are beside `results/swarm_navigation.json`.
- [x] Verify direct desktop startup with `python3 run_project.py --native --drone-count 1 --maximum-time 1 --output results/native-startup-smoke.json`. The UAV traveled 0.065 m in one simulated second, recorded 7,712 LiDAR points and detected no contact.

## Two-UAV photogrammetry

- [x] Capture overlapping calibrated RGB images of three static blocks. The two-UAV simulator run recorded eight images per vehicle at 640 × 480.
- [x] Compare image-only, exact and perturbed camera poses with the same COLMAP matches on CPU. All modes registered 16 images and exported colored PLY files. The measured geometry and coverage are in `docs/photogrammetry.md`.
