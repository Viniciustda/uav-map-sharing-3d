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
- `scripts/run_navigation.py` follows known-free waypoints or frontiers with one UAV.
- `scripts/run_swarm_scan.py` measures one LiDAR revolution per UAV and exchanges map snapshots.
- `scripts/run_swarm.py` opens CoppeliaSim, builds a configurable scene, runs the scan, and closes the simulator.
- `src/uav_map_sharing/coppelia_sensor.py` converts point clouds to world coordinates.
- `src/uav_map_sharing/__init__.py` marks the Python package.
- `src/uav_map_sharing/voxel_map.py` stores free, occupied, and unknown voxels.
- `src/uav_map_sharing/path_planner.py` plans known-space routes and frontier routes.
- `src/uav_map_sharing/map_sharing.py` manages source maps, alignment error, and the four planning strategies.
- `tests/` contains deterministic mapping, planning, and map-sharing tests.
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

Set `COPPELIA_ROOT` to your CoppeliaSim installation directory. The automatic runner can also find a single installation under `~/Aplicativos`. It requires a graphical desktop and the installed `bwrap` command to keep simulator writes inside `.runtime/`.

## How to run

Run the complete scene creation and scan from one command. The default is three drones. Pass `--drone-count 2` or another count from one to six to change it. The upper limit is a local resource precaution and can be raised after checking memory use. The voxel size defaults to one quarter of the measured drone width. The VPL-16 frequency defaults to its installed 5 Hz value.

```bash
PYTHONPATH=src .venv/bin/python scripts/run_swarm.py --keep-open
```

The simulator stays visible until you close its window with `--keep-open`. Without that option, it closes after saving `results/swarm_scan.json`. The generated scene is saved under `.runtime/`. This runner performs four simulation steps, one LiDAR revolution and map exchange while the UAVs remain at their starting positions. With `--keep-open`, the finished scene remains visible but the simulation is stopped. Multi-drone flight is still a separate pending task. Startup, scene creation, and scanning have a 60 s wall-time limit, configurable with `--run-timeout`.

To run the saved three-drone scene manually, start the simulator from the repository root in one terminal. Use `-h` to run without the graphical interface, or omit it to see the drones.

```bash
"$COPPELIA_ROOT/coppeliaSim.sh" -h -f scenes/swarm_3.ttt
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

The navigation runner accepts a world-coordinate goal. This example requests a lateral move of two drone widths, away from the prototype obstacle. It uses the measured model width and half a voxel as the arrival tolerance.

```bash
PYTHONPATH=src .venv/bin/python scripts/run_navigation.py \
  --goal 0 0.820245 0.410123 --voxel-resolution 0.102531 \
  --lidar-frequency 5 --arrival-radius 0.051265 \
  --maximum-time 12 --output results/navigation_lateral.json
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
