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
- [ ] Replan as new observations arrive and verify a route around or above an obstacle. At the documented hidden goal the baseline reached 44 waypoints in 30.00 s. Two runs with segment revalidation stopped at the same turn after 4.50 s because lateral tracking entered a cell with 0.256 m clearance, below the required 0.290 m. The lateral control trial reached its goal in 9.10 s. Stable obstacle passage remains open.
- [ ] Validate travel distance, elapsed simulation time, stops, and collisions across the obstacle scenarios. The one-UAV runner records these fields, but stop events and collision cases still need verification.

## 4. Multiple drones and map sharing

- [x] Support a configurable number of drones with three as the default. Verified: the scene builder and scan runner accept `--drone-count`, with three as the default.
- [x] Open CoppeliaSim, build a scene, and run a scan from one Python command. Verified: `scripts/run_swarm.py --drone-count 2` opened the graphical simulator, saved a two-UAV scene, and wrote scan results. The default three-UAV run is verified separately.
- [x] Give each drone its own target, sensor observations, and local map. Verified: independent target handles and LiDAR returns were measured for all three drones, and the scan runner populated three maps.
- [x] Share world-frame observations with zero alignment error. Verified: each UAV received two source-tagged snapshots and all combined views had 7,181 free and 1,785 occupied voxels.
- [ ] Verify nonzero alignment error in a CoppeliaSim run. The coordinate transform and error bounds currently pass deterministic unit tests only.
- [ ] Inject controlled alignment errors only into received data. Keep the simulator pose used for motion control unchanged.
- [ ] Prevent collisions between drones under the same rule in every compared strategy.

## 5. Comparison and experiments

- [x] Implement the four proposal map strategies: local map only, shared map without an extra margin, shared map with a fixed margin, and shared map with an uncertainty-adjusted margin. Verified: unit tests check their clearance behavior. Closed-loop comparisons are still pending.
- [ ] Keep the planner, motion controller, and drone collision handling identical across strategies.
- [ ] Create open, occluded, and multi-height scenes. Vary passage width and map alignment error.
- [ ] Repeat each scenario with recorded initial conditions. Compare completion without collision, time, distance, stops, and processing time.
- [ ] Save results in a reproducible format and generate figures for the article.

## 6. Delivery

- [ ] Update the README with exact setup and run commands and descriptions of all code files.
- [ ] Verify that a clean checkout can run the scenes and Python program.
- [ ] Prepare the final article and presentation from the measured results.
- [ ] Package the README, CoppeliaSim scenes, Python source, and article as required by the course handout.
