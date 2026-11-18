<!--
Author: Vinicius Trindade
Date: Nov 17, 2026
Purpose: Describe the implemented code and how to run it.
-->

# UAV Map Sharing 3D

This repository studies navigation with three UAVs in an initially unknown 3D environment. Each UAV builds a voxel map from a VPL-16 LiDAR. The Python code combines map snapshots with optional alignment error and plans routes through known free cells. A one-UAV runner follows local routes and frontiers in the prototype scene. Multi-UAV route following and comparative experiments are not yet implemented.

## Repository structure

- `docs/proposal.pdf` is the course proposal.
- `docs/implementation.md` records the mapping method, parameter origins, and current limits.
- `scenes/prototype.ttt` has one Quadcopter, one VPL-16, and one obstacle.
- `scenes/swarm_3.ttt` has three independent Quadcopters, sensors, targets, and obstacles.
- `scripts/create_prototype_scene.py` builds the one-UAV scene from installed models.
- `scripts/create_swarm_scene.py` builds a scene with a configurable drone count.
- `scripts/run_prototype.py` measures a LiDAR revolution and an altitude change.
- `scripts/measure_motion_response.py` records the drone's position and speed after a step command along one axis.
- `scripts/run_navigation.py` follows known-free waypoints or frontiers with one UAV.
- `scripts/run_swarm_scan.py` measures one LiDAR revolution per UAV and exchanges map snapshots.
- `scripts/run_swarm.py` opens CoppeliaSim, builds a configurable scene, runs the scan, and closes the simulator.
- `src/uav_map_sharing/simulator_session.py` finds CoppeliaSim and owns the simulator process and wall-clock limits for automatic runs.
- `src/uav_map_sharing/coppelia_sensor.py` converts point clouds to world coordinates.
- `src/uav_map_sharing/__init__.py` marks the Python package.
- `src/uav_map_sharing/voxel_map.py` stores free, occupied, and unknown voxels.
- `src/uav_map_sharing/path_planner.py` plans known-space routes and frontier routes.
- `src/uav_map_sharing/motion_profile.py` interpolates a straight flight segment and checks the measured position and speed before a turn.
- `src/uav_map_sharing/map_sharing.py` manages source maps, alignment error, and the four planning strategies.
- `tests/` covers mapping, path planning, map sharing, flight control and simulator startup.
- `requirements.txt` pins the tested ZeroMQ Python client.
- `.gitignore` excludes generated results and local environments.
- `tasks.md` tracks verified work and remaining tasks.
- `AGENTS.md` and `.agents/skills/escrita-de-codigo/SKILL.md` give contributor instructions.

## Setup

The tested setup uses CoppeliaSim Edu 4.10.0, Python 3.10, and the client in `requirements.txt`. Install the Python package in a virtual environment inside this repository.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

The automatic runners search for a single CoppeliaSim installation under `~/Aplicativos` and `~/Desktop/RoboticaMovel`. Use `--coppelia-root` to select a directory for one run, or set `COPPELIA_ROOT` for the shell. On the robotics workstation, the command is

```bash
export COPPELIA_ROOT="$HOME/Desktop/RoboticaMovel/CoppeliaSim_Edu_V4_10_0_rev0_Ubuntu22_04"
```

Automatic runs use a graphical desktop for the LiDAR and the installed `bwrap` command to keep simulator writes inside `.runtime/`. The launcher waits for a simulation-state reply before starting the mission. Read `.runtime/coppelia.log` if the simulator exits during startup. The optional `--headless` flag uses CoppeliaSim's emulated headless mode. On the robotics workstation the first attempt in this mode exited before answering the API. Use the graphical command below on that machine.

## How to run

Run the complete scene creation and scan from one command. The default is three drones. Pass `--drone-count 2` or another count from one to six to change it. The upper limit is a local resource precaution and can be raised after checking memory use. The voxel size defaults to one quarter of the measured drone width. The VPL-16 frequency defaults to its installed 5 Hz value.

```bash
PYTHONPATH=src .venv/bin/python scripts/run_swarm.py --keep-open
```

The simulator stays visible until you close its window with `--keep-open`. Without that option, it closes after saving `results/swarm_scan.json`. The generated scene is saved under `.runtime/`. This runner performs four simulation steps, one LiDAR revolution and map exchange while the UAVs remain at their starting positions. With `--keep-open`, the finished scene remains visible but the simulation is stopped. Multi-drone flight is still a separate pending task. Startup, scene creation, and scanning have a 60 s wall-time limit, configurable with `--run-timeout`.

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
  --maximum-speed 0.08 --acceleration 0.13 \
  --maximum-time 60 --output results/navigation_lateral.json
```

To navigate in an already open prototype scene, omit `--launch` and the two wall-clock limits.

The hidden goal lies on the starting centerline five drone widths from the start, beyond the obstacle. This trial allows 90 simulated seconds for navigation. Set `--maximum-time 30` to use the same time limit as the original hidden-goal trial.

```bash
PYTHONPATH=src .venv/bin/python scripts/run_navigation.py --launch \
  --startup-timeout 120 --run-timeout 1200 \
  --goal 2.050613 0 0.410123 --voxel-resolution 0.102531 \
  --lidar-frequency 5 --arrival-radius 0.051265 \
  --maximum-speed 0.08 --acceleration 0.13 \
  --maximum-time 90 --output results/navigation_hidden.json
```

The flight controller groups consecutive grid steps in the same direction. It accelerates and brakes along each straight segment, checks local clearance before each command and waits at a turn for the drone to settle. The estimated braking distance must fit within one quarter of the arrival tolerance. The position error plus that braking distance must also fit within the full tolerance. The `waypoints_reached` count increases once per completed segment. The output lists the measured speed and position error at each of those arrivals under `segment_arrivals`. The stop count measures interruptions due to safety checks.

The default speed of 0.08 m/s comes from the smallest measured peak speed after one-voxel steps along x, y and z. The default acceleration of 0.13 m/s² comes from the smaller of the measured mean horizontal braking rates up to the first reversal. Both values were rounded down to two decimal places. The quarter-tolerance braking allowance is a controller convention.

To measure the stock controller, apply a lateral step of one prototype voxel and record five simulated seconds in the saved scene.

```bash
PYTHONPATH=src .venv/bin/python scripts/measure_motion_response.py \
  --axis y --displacement 0.102531 --duration 5 --lidar-frequency 5 \
  --startup-timeout 120 --run-timeout 240 --output results/lateral_step_response.json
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
