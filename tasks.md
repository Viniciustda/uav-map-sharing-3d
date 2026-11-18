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
- [x] Create this task list with the current state. Verified: all implementation tasks remain unchecked.

## 1. Simulator and sensor prototype

- [ ] Create a CoppeliaSim scene with one visible drone, an obstacle, and a 3D LiDAR. Save the scene in the repository.
- [ ] Connect from Python through the ZeroMQ API and run the scene in synchronized steps.
- [ ] Read and inspect a LiDAR scan in world coordinates. Confirm that obstacle points at different heights are present.
- [ ] Move the drone to a target at a different height. Record whether the stock Quadcopter model is stable enough or whether a simpler motion model is needed.

## 2. Local 3D mapping

- [ ] Convert sensor measurements into free, occupied, and unknown voxels in each drone's local map.
- [ ] Verify coordinate transforms and voxel updates with small known scenes.
- [ ] Make the voxel resolution a parameter and record why its default value was chosen.

## 3. Navigation with one drone

- [ ] Plan a 3D route to a known target using the current partial map.
- [ ] Define how the drone moves when no complete known route to the target exists.
- [ ] Replan as new observations arrive and verify a route around or above an obstacle.
- [ ] Record travel distance, elapsed simulation time, stops, and collisions.

## 4. Multiple drones and map sharing

- [ ] Support a configurable number of drones with three as the default.
- [ ] Give each drone its own target, sensor observations, and local map.
- [ ] Share observations and align received map data with the recipient's coordinate frame.
- [ ] Inject controlled alignment errors only into received data. Keep the simulator pose used for motion control unchanged.
- [ ] Prevent collisions between drones under the same rule in every compared strategy.

## 5. Comparison and experiments

- [ ] Implement the four proposal strategies: local map only, shared map without an extra margin, shared map with a fixed margin, and shared map with an uncertainty-adjusted margin.
- [ ] Keep the planner, motion controller, and drone collision handling identical across strategies.
- [ ] Create open, occluded, and multi-height scenes. Vary passage width and map alignment error.
- [ ] Repeat each scenario with recorded initial conditions. Compare completion without collision, time, distance, stops, and processing time.
- [ ] Save results in a reproducible format and generate figures for the article.

## 6. Delivery

- [ ] Update the README with exact setup and run commands and descriptions of all code files.
- [ ] Verify that a clean checkout can run the scenes and Python program.
- [ ] Prepare the final article and presentation from the measured results.
- [ ] Package the README, CoppeliaSim scenes, Python source, and article as required by the course handout.
