<!--
Author: Vinicius Trindade
Date: Nov 17, 2026
Purpose: Describe the implemented code and how to run it.
-->

# UAV Map Sharing 3D

This repository studies navigation with three UAVs in an initially unknown 3D environment. Each UAV builds a voxel map from a VPL-16 LiDAR. The Python code combines map snapshots with optional alignment error and plans routes through known free cells. One-UAV and synchronized multi-UAV runners follow known routes or exploration frontiers.

Contributors: Vinicius Trindade Dias Abel (2020007112) and Gustavo Ferreira Dias (2017068270).

## Repository structure

- `run_project.py` starts the default three-UAV flight from one Python command and forwards optional settings.
- `docs/proposal.pdf` is the course proposal.
- `docs/implementation.md` records the mapping method, parameter origins, and current limits.
- `article/main.tex` is the two-column article source. Its figures come from `presentation/figures/`.
- `presentation/main.pptx` is the final editable seminar presentation with three embedded videos of the exploration demonstration.
- `presentation/main.tex` is the static Beamer seminar source.
- `scenes/prototype.ttt` has one Quadcopter, one VPL-16, and one obstacle.
- `scenes/swarm_3.ttt` has three independent Quadcopters, sensors, targets, and obstacles.
- `scripts/create_prototype_scene.py` builds the one-UAV scene from installed models.
- `scripts/create_swarm_scene.py` builds a scene with a configurable drone count.
- `scripts/run_prototype.py` measures a LiDAR revolution and an altitude change.
- `scripts/measure_motion_response.py` records the drone's position and speed after a step command along one axis.
- `scripts/measure_turn_response.py` records x-axis braking at a fixed turn target.
- `scripts/run_navigation.py` follows known-free waypoints or frontiers with one UAV.
- `scripts/run_swarm_scan.py` measures one LiDAR revolution per UAV and exchanges map snapshots.
- `scripts/run_swarm.py` opens CoppeliaSim, builds a configurable scene, runs the scan, and closes the simulator.
- `scripts/run_swarm_navigation.py` opens CoppeliaSim and flies a configurable swarm with one selected map strategy.
- `scripts/run_experiments.py` runs fresh simulator trials sequentially and records a manifest beside their results.
- `scripts/run_evaluation.py` runs the six planned conditions with all four strategies and supports resuming a partial study.
- `scripts/package_submission.py` checks the final article and selected CoppeliaSim scenes before creating a submission ZIP.
- `scripts/metrics/trajectories.py` renders measured body paths, starts, goals and mission outcomes from one trial.
- `scripts/metrics/` computes one experimental metric per script and writes figures, CSV files and LaTeX tables.
- `src/uav_map_sharing/simulator_session.py` finds CoppeliaSim and owns the simulator process and wall-clock limits for automatic runs.
- `src/uav_map_sharing/lidar_scan.py` reads timestamped LiDAR rays and limits their integration range.
- `src/uav_map_sharing/peer_avoidance.py` reserves simultaneous body motions and holds conflicting commands.
- `src/uav_map_sharing/flight_control.py` converts LiDAR reference positions into body commands.
- `src/uav_map_sharing/coppelia_sensor.py` converts point clouds to world coordinates.
- `src/uav_map_sharing/__init__.py` marks the Python package.
- `src/uav_map_sharing/voxel_map.py` stores free, occupied, and unknown voxels.
- `src/uav_map_sharing/path_planner.py` plans known-space routes and frontier routes. For each search it indexes occupied voxels by row and height to speed up clearance checks.
- `src/uav_map_sharing/motion_profile.py` interpolates a straight flight segment and checks the measured position and speed before a turn.
- `src/uav_map_sharing/map_sharing.py` manages source maps, alignment error, and the four planning strategies.
- `src/uav_map_sharing/exploration_course.py` defines the three-UAV demonstration geometry and destination offsets in measured model widths.
- `src/uav_map_sharing/map_events.py` records incremental local occupancy and the peer snapshots received at each exchange.
- `src/uav_map_sharing/swarm_sensor.py` removes returns near other UAV bodies before adding stationary occupancy evidence. The filter includes the maximum return-to-voxel-center displacement.
- `tests/` covers mapping, path planning, map sharing, flight control and simulator startup.
- `requirements.txt` pins the tested ZeroMQ Python client.
- `.gitignore` excludes generated results and local environments.
- `tasks.md` tracks verified work and remaining tasks.
- `AGENTS.md` and `.agents/skills/escrita-de-codigo/SKILL.md` give contributor instructions.

## Setup

The project uses CoppeliaSim Edu 4.10.0 and the client in `requirements.txt`. The simulator and client have been tested with Python 3.10 and 3.12. Install the client in a virtual environment inside this repository.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

Plotting the recorded experiments also needs `requirements-analysis.txt`. It is separate from the simulator client dependency.

```bash
.venv/bin/python -m pip install -r requirements-analysis.txt
```

The automatic runners search for a single CoppeliaSim installation under `~/Aplicativos` and `~/Desktop/RoboticaMovel`. Use `--coppelia-root` to select a directory for one run, or set `COPPELIA_ROOT` for the shell. On the robotics workstation, the command is

```bash
export COPPELIA_ROOT="$HOME/Desktop/RoboticaMovel/CoppeliaSim_Edu_V4_10_0_rev0_Ubuntu22_04"
```

Automatic runs use a graphical desktop for the LiDAR. By default, the launcher uses Bubblewrap (`bwrap`) to restrict simulator writes. Pass `--native` to any automatic runner to launch CoppeliaSim directly with your desktop user's filesystem permissions, for example `python3 run_project.py --native`. Both modes keep simulator settings, logs and temporary files under `.runtime/` and use the current desktop's X11 authorization. The launcher waits for a simulation-state reply before starting the mission. Read `.runtime/coppelia.log` if the simulator exits during startup. The optional `--headless` flag uses CoppeliaSim's emulated headless mode. On the robotics workstation the first attempt in this mode exited before answering the API. Use the graphical command below on that machine.

## How to run

The swarm navigation runner uses fixed-attitude kinematic motion by default. The visible drone follows a bounded position reference while CoppeliaSim supplies LiDAR readings and contact checks. Select `--motion-model dynamic` to use the stock motor controller. Kinematic trials evaluate navigation and map sharing, not quadrotor dynamics. The older single-drone runner retains its dynamic controller.

The kinematic default speed is one voxel per LiDAR revolution, about 0.513 m/s with the default resolution and frequency. The default tracking margin is zero because the body follows the reference directly. Straight segments retain the measured 0.13 m/s² reference acceleration. `--maximum-speed`, `--acceleration`, and `--tracking-margin` override these values. Safety holds can be instantaneous in this geometric model. Before each kinematic step, a common peer rule checks the relative paths of measured body boxes and reserves moves in UAV identifier order. A conflicting UAV waits and restarts its motion profile. Head-on routes can remain blocked until the mission time limit.

In kinematic mode the navigation reference is the LiDAR origin. Body goals and final body positions are also saved. `--sensor-range-widths` defaults to 10 measured drone widths, twice the default goal distance. This is a configurable mapping horizon. Rays without a return mark observed space free up to that horizon. Occupied evidence takes precedence. Acquisition timestamps and transforms keep each quadrant in its original coordinate frame. `--lidar-frequency` configures both the sensor rotation and the Python scan schedule. The stock default is 5 Hz, and the frequency cannot exceed one full rotation per simulation step.

From the repository root, start the default three-UAV navigation trial with one script. It opens CoppeliaSim, creates the scene, flies the drones, and saves `results/swarm_navigation.json`. The default shared-map strategy has exact map alignment, zero extra map margin, and a 35 s simulated trial budget. These are baseline trial settings, not validated performance values. Pass runner options after the script name to change them.

```bash
python3 run_project.py
```

The launcher uses the current Python interpreter if it can import the simulator client. Otherwise it tries the repository's `.venv`. For a quick workstation check, run one UAV for one simulated second and save the output separately. The expected status is `time_limit` after the first movement.

```bash
python3 run_project.py --drone-count 1 --maximum-time 1 --run-timeout 120 --output results/workstation-smoke.json
```

Run the complete scene creation and scan from one command. The default is three drones. Pass `--drone-count 2` or another count from one to six to change it. The upper limit is a local resource precaution and can be raised after checking memory use. The voxel size defaults to one quarter of the measured drone width. The VPL-16 frequency defaults to its installed 5 Hz value.

```bash
PYTHONPATH=src .venv/bin/python scripts/run_swarm.py --keep-open
```

The simulator stays visible until you close its window with `--keep-open`. Without that option, it closes after saving `results/swarm_scan.json`. The generated scene is saved under `.runtime/`. This runner performs four simulation steps, one LiDAR revolution and map exchange while the UAVs remain at their starting positions. With `--keep-open`, the finished scene remains visible but the simulation is stopped. Startup, scene creation, and scanning have a 60 s wall-time limit, configurable with `--run-timeout`.

For a synchronized flight of three drones, close any simulator already using port 23000. The command creates a fresh scene and runs the `shared` strategy with zero alignment error. The goal is five measured drone widths ahead of each starting point, beyond its obstacle. The 35 s mission duration is a trial budget, not a validated completion time. Set a longer `--run-timeout` if the graphical simulator needs more wall time. Results are written inside the ignored `results/` directory.

```bash
PYTHONPATH=src .venv/bin/python scripts/run_swarm_navigation.py \
  --strategy shared --drone-count 3 --maximum-time 35 \
  --fixed-margin 0 --startup-timeout 120 --run-timeout 1200 \
  --output results/shared_navigation.json
```

Choose `local`, `shared`, `shared_fixed`, or `shared_adaptive` with `--strategy`. Select `open`, `occluded`, or `multi_height` with `--scenario`. The default `occluded` scene preserves the original two-width-high obstacle in each lane. `multi_height` uses obstacles one, two and three drone widths high across the first three lanes. `--obstacle-width-widths` changes their lateral width from the default one drone width. Values below four drone widths leave a geometric gap between lanes, but a narrow gap may be impassable for the physical drone. `--lateral-start-offset-widths` moves each drone's start sideways while obstacles and destinations stay on lane centers. Its default is zero and its magnitude must remain below two drone widths, half the lane spacing. For a controlled received-map offset, pass `--translation X Y Z`, `--yaw RADIANS`, and bounds at least as large as those injected values. The `shared_fixed` comparison also needs a chosen `--fixed-margin`. The kinematic reference speed defaults to one voxel per LiDAR revolution. All strategies use the same scene builder, planner, motion profile, local short-step check and collision checks. The swarm planner checks measured horizontal and vertical body extents separately. A terminal UAV's map and flight metrics stop updating at its terminal event while its body remains in the simulation. Contact continues to be checked until the whole trial ends and is reported separately as `collision_seconds`. `safety_events` records why the controller interrupted a move, lists source-tagged received voxels when they block a segment and identifies a local cell when the next short move is rejected. `planning_events` records the route chosen at each replan with its endpoint, known path length, estimated remaining grid steps and map counts. The result also includes the measured body dimensions and motion settings needed to interpret these decisions. For a long diagnostic run, pass `--planning-events-output results/decisions.jsonl` with a new filename to save each decision immediately. The line-delimited file stays available if the final result cannot be written. The LiDAR filter excludes returns within one voxel-center displacement of another UAV's body. This can also hide a fixed obstacle very close to a UAV. Pass `--include-final-map` to store each UAV's final local free and occupied voxel indices for route diagnosis.

### Cooperative exploration demonstration

The `exploration` scenario places three UAVs in an asymmetric course with 11 floor-mounted obstacles and separate destination approaches. The geometry uses the measured UAV model width as its unit. Staggered baffles and a low divider give the three starting lanes different possible detours. This layout uses its own obstacle dimensions, recorded in the navigation result as `obstacles`.

Run the demonstration with direct sharing and exact alignment. The destinations are 13 model widths ahead, beyond the default 10-width sensor horizon, so the initial scans cannot directly observe them. The demonstration grid edge is half the measured stock width of 0.4101225914 m to keep the larger course practical to record. The 65 s simulated time serves as the recording budget. Choose a new output directory for each recording.

```bash
python3 run_project.py --native --scenario exploration \
  --goal-distance-widths 13 --maximum-time 65 --include-final-map \
  --voxel-resolution 0.20506129570233878 \
  --map-events-output results/exploration/map-events.jsonl \
  --planning-events-output results/exploration/planning-events.jsonl \
  --output results/exploration/navigation.json
```

Open the generated `.runtime/swarm_exploration_3.ttt` in CoppeliaSim to inspect the course and the three sensor-equipped UAVs.

`--map-events-output` records the first scan exchange at mission time zero and each subsequent exchange at the configured scan frequency. Each UAV contributes the added free and occupied voxel indices, any removed free indices, and the reference position anchoring the snapshot. Starting with empty sets, apply the deltas in order on the same voxel grid as the navigation result to reconstruct its local map at each exchange. The transfer entries specify the source, receiver and received version. At zero alignment error they also count source occupied cells that the receiver has not observed locally. Different sources can report the same cells. A terminal navigation result may include observations made after the last exchange.

When map recording is enabled, each planning event also counts the distinct route voxels confirmed free only by received maps, excluding the route's initial cell. It separately counts occupied cells present in that planning view but absent from the planner's own observations. These fields use the map selected for that exact planning decision. The short-step movement check still uses local observations.

### Strategy comparison

The experiment runner launches a new simulator for each selected combination of scenario, obstacle width, lateral starting offset, alignment scale, strategy and repetition. It saves one JSON result per trial and updates `manifest.json` after each completed trial. Its default list contains all four strategies in the occluded scene with one starting offset, one alignment scale and one repetition, so choose a short `--maximum-time` when first checking a machine. Pass multiple values to `--lateral-start-offsets` to vary the initial condition while keeping each strategy's layout matched. Use `--alignment-scales 0 1 2` with a nonzero `--translation`, `--yaw`, and their bounds to compare zero, base, and doubled received-map errors. Scaling is an experimental convention, not a measured localization distribution. For example, this command makes four independent five-second trials.

```bash
PYTHONPATH=src .venv/bin/python scripts/run_experiments.py \
  --scenarios occluded --obstacle-widths 1 \
  --repetitions 1 --maximum-time 5 --fixed-margin 0.01 \
  --startup-timeout 120 --run-timeout 300
```

Run the planned comparison with the measured voxel edge. The command executes 24 trials sequentially, covering three layouts, zero and nonzero map error, a wider obstacle and a shifted starting position. The error is half a voxel of translation plus half a voxel of rotational displacement at the sensing horizon. The fixed margin is one voxel. These are geometric test conventions, not measured localization noise. Each condition has one deterministic trial per strategy and does not support statistical significance claims.

```bash
PYTHONPATH=src .venv/bin/python scripts/run_evaluation.py \
  --voxel-resolution 0.10253064785116939 \
  --output-directory results/evaluation
```

The resolution above is one quarter of the measured stock drone width. Measure it again if the drone model changes. Add `--resume` with the same arguments to continue an interrupted study. Completed results are validated and preserved. The default limits are 35 simulated seconds and 1200 wall-clock seconds per trial. Generate its metrics with `scripts/metrics/0_run_all.py results/evaluation/manifest.json`.

After a batch finishes, generate the five metrics with one command. Each metric also has its own runnable script under `scripts/metrics/`. The outputs are saved under `results/experiments/metrics/<scenario>/` beside the manifest. Each CSV and LaTeX table reports the number of UAV trials and eligible observations. Completion time and distance use only successful flights. Stops and planning time include failed and timed-out flights. The figures distinguish obstacle width, lateral starting offset, and alignment scale.

```bash
.venv/bin/python scripts/metrics/0_run_all.py results/experiments/manifest.json
```

Build the article PDF from the repository root with the installed LaTeX compiler. The PDF is written to the ignored `.runtime/article/` directory. The paper distinguishes the recorded occluded demonstration from the historical arrival summary. The default launcher reproduces the demonstration configuration, and the evaluation runner implements the full comparison protocol.

```bash
mkdir -p .runtime/article
pdflatex -interaction=nonstopmode -halt-on-error \
  -output-directory=.runtime/article article/main.tex
pdflatex -interaction=nonstopmode -halt-on-error \
  -output-directory=.runtime/article article/main.tex
```

Build the static seminar slides with the same compiler. The output is written to the ignored `.runtime/presentation/` directory. The slides include the historical arrival comparison, an initial occupancy slice from a separate short run, and the trajectories from a complete occluded mission.

```bash
mkdir -p .runtime/presentation
pdflatex -interaction=nonstopmode -halt-on-error \
  -output-directory=.runtime/presentation presentation/main.tex
pdflatex -interaction=nonstopmode -halt-on-error \
  -output-directory=.runtime/presentation presentation/main.tex
```

After compiling the article and exporting the CoppeliaSim scenes used for the final runs, package the submission. The archive includes the final PowerPoint and its embedded videos. The optional `--presentation-pdf` adds the compiled Beamer slides as `presentation/main.pdf`. Provide each exported final scene with a separate `--scene`. The script requires the article PDF and at least one final scene, writes `results/projeto-final-vinicius-gustavo.zip`, checks the ZIP for corruption, and refuses to overwrite an existing ZIP. It includes the README, Python program, dependencies, proposal, implementation notes, article and presentation sources, tests, task tracker, contributor rules, ignore rules, and scene files. Generated experiment results and the local environment are excluded.

```bash
python3 scripts/package_submission.py \
  --article-pdf .runtime/article/main.pdf \
  --presentation-pdf .runtime/presentation/main.pdf \
  --scene scenes/navigation_occluded.ttt
```

To run the saved three-drone scene manually, start the simulator from the repository root in one terminal. Use `-h` to run without the graphical interface, or omit it to see the drones.

```bash
"$COPPELIA_ROOT/coppeliaSim.sh" -h "-f$PWD/scenes/swarm_3.ttt"
```

In a second terminal, use the same repository root. The installed VPL-16 model rotates at 5 Hz. The example voxel size is one quarter of the measured Quadcopter width of 0.4101226 m.

```bash
PYTHONPATH=src .venv/bin/python scripts/run_swarm_scan.py \
  --drone-count 3 --lidar-frequency 5 --voxel-resolution 0.102531 \
  --output results/swarm_scan.json
```

For the one-UAV prototype, start CoppeliaSim with `scenes/prototype.ttt`, then run:

```bash
PYTHONPATH=src .venv/bin/python scripts/run_prototype.py \
  --target-height 0.820245 --arrival-radius 0.051265 \
  --lidar-frequency 5 --voxel-resolution 0.102531 \
  --maximum-time 5 --output results/prototype.json
```

For an automatic one-UAV flight, close any simulator on port 23000 first. The following command opens the prototype, requests a lateral goal two drone widths from the start and closes the simulator when the trial ends. The tolerance is half a voxel. The lateral trial allows 60 simulated seconds for acceleration, turns and braking. The 120 s startup and 600 s total wall-clock limits are operating budgets for a slower machine.

```bash
PYTHONPATH=src .venv/bin/python scripts/run_navigation.py --launch \
  --startup-timeout 120 --run-timeout 600 \
  --goal 0 0.820245 0.410123 --voxel-resolution 0.102531 \
  --lidar-frequency 5 --arrival-radius 0.051265 \
  --maximum-speed 0.09 --acceleration 0.13 \
  --maximum-time 60 --output results/navigation_lateral.json
```

To navigate in an already open prototype scene, omit `--launch` and the two wall-clock limits.

The hidden goal lies on the starting centerline five drone widths from the start, beyond the obstacle. This trial allows 90 simulated seconds for navigation. Set `--maximum-time 30` to use the same time limit as the original hidden-goal trial.

```bash
PYTHONPATH=src .venv/bin/python scripts/run_navigation.py --launch \
  --startup-timeout 120 --run-timeout 1200 \
  --goal 2.050613 0 0.410123 --voxel-resolution 0.102531 \
  --lidar-frequency 5 --arrival-radius 0.051265 \
  --maximum-speed 0.09 --acceleration 0.13 \
  --maximum-time 90 --output results/navigation_hidden.json
```

The flight controller groups consecutive grid steps in the same direction. It accelerates and brakes along each straight segment, requires the segment centerline to cross observed free voxels, checks its distance from occupied voxel volumes before each command and waits at a turn for the drone to settle. Unknown voxels beside the centerline may still touch the drone's body. Before a turn, the position error and estimated braking distance must fit together within one quarter of the arrival tolerance, unless measured movement along the old segment has stopped. The estimated braking distance must fit within that quarter in either case. The position error plus that braking distance must also fit within the full tolerance. The `waypoints_reached` count increases once per completed segment. The output lists the measured speed and position error at each of those arrivals under `segment_arrivals`. The `flight_trace` field records the measured position, commanded target and speed after each flight step following the initial scan. The `safety_events` field records why a segment was interrupted. Pass `--include-final-map` to save free and occupied voxel indices for diagnosis. The stop count measures interruptions due to safety checks.

The default speed of 0.09 m/s is an experimental 12.5% increase over the initial 0.08 m/s reference. With the same tracking margin, a 35 s hidden-goal run completed the same five segments without detected contact and reached the fifth segment 0.8 s earlier. The drone still did not reach the goal. Higher speed or a larger margin caused earlier route loss in the tested configuration. The default acceleration of 0.13 m/s² comes from the smaller measured mean horizontal braking rate up to first reversal, rounded down to two decimal places. The default `--tracking-margin` of 0.02852 m is the largest observed overshoot in the original one-voxel calibration steps. It is an experimental margin applied equally to all map strategies, not a guaranteed tracking-error bound. The quarter-tolerance braking allowance is a controller convention.

To measure the stock controller, apply a lateral step of one prototype voxel and record five simulated seconds in the saved scene.

```bash
PYTHONPATH=src .venv/bin/python scripts/measure_motion_response.py \
  --axis y --displacement 0.102531 --duration 5 --lidar-frequency 5 \
  --startup-timeout 120 --run-timeout 240 --output results/lateral_step_response.json
```

To isolate x-axis braking near the first turn of the hidden-goal route, command an x-only approach and then hold the measured turn coordinate fixed. The y and z target coordinates remain unchanged. The `--turn-x` value below is the first turn's x coordinate in the saved prototype. Speed and acceleration match the navigation runner. The five-second hold observation follows the position-step calibration window. The report records the largest advance after the fixed command and whether x velocity reversed before the observation limit. This isolated test does not reproduce the full navigation turn, which also changes its hold target and replans.

```bash
PYTHONPATH=src .venv/bin/python scripts/measure_turn_response.py \
  --turn-x 0.5639205 --duration 5 --lidar-frequency 5 \
  --maximum-speed 0.08 --acceleration 0.13 \
  --startup-timeout 120 --run-timeout 600 \
  --output results/turn_response.json
```

To rebuild a scene, start CoppeliaSim with a new default scene and run the corresponding builder. The builders need the installed models under `COPPELIA_ROOT/models`.

```bash
PYTHONPATH=src .venv/bin/python scripts/create_swarm_scene.py \
  --coppelia-root "$COPPELIA_ROOT" --drone-count 3 \
  --output scenes/swarm_3.ttt
```

Run the code tests without starting CoppeliaSim:

```bash
PYTHONPATH=src .venv/bin/python -m unittest discover -s tests -v
```

Run one simulation at a time. Stop a simulation before running another script in the same CoppeliaSim session. In the tested headless software-rendered setup, a second start in one session caused a Qt/OpenGL crash. Opening a fresh session with the saved scene worked.

### Plot a recorded flight

Render a trial's body trajectories in meters. The command writes SVG and PNG figures beside the result. It uses recorded reference offsets and does not infer obstacle geometry.

```bash
.venv/bin/python scripts/metrics/trajectories.py --result results/swarm_navigation.json
```

All three axes share the same metric span for a nondegenerate trajectory. The plotting library supplies the default canvas and limits for a stationary trial. Display choices do not affect computed flight metrics.
