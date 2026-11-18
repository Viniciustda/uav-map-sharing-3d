<!--
Author: Vinicius Trindade
Date: Nov 18, 2026
Purpose: Record method choices, numeric origins, and verified limits.
-->

# Implementation notes

## Map and planner

Each LiDAR return marks its endpoint voxel occupied and the crossed voxels free. Cells without evidence remain unknown. An occupied cell takes precedence if rays disagree. This is a deterministic three-state map. It does not implement the probabilistic log-odds updates of [OctoMap, Section 3.2](https://www.arminhornung.de/Research/pub/hornung13auro.pdf). The ray update and unknown-space treatment follow the same mapping principles described in OctoMap Sections 3.1 and 3.2.

Routes use six-connected 3D A* on confirmed free cells. Manhattan distance is the heuristic. When the destination does not have a confirmed route, the planner can choose a reachable free cell next to unknown space. It selects the frontier closest to the destination and uses path length as a tie breaker. If the current cell is the only reachable frontier, the planner returns no movement route. The frontier concept comes from [Yamauchi, Section 2](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated2/yamauchi_frontier_explor.pdf). The goal-biased selection is this project's rule and still needs flight validation.

Each UAV keeps its own map. Received snapshots retain source identity and replace older snapshots from the same sender. This avoids counting the same remote observations repeatedly. The separation follows the local-map approach in [Simmons et al., Sections 3 and 4](https://www.cs.cmu.edu/~reids/papers/exploration.pdf).

The four planning strategies use the same grid and route planner. `local` ignores received maps. `shared` adds remote free and occupied cells without an uncertainty margin. `shared_fixed` adds a configured fixed margin around remote obstacles. `shared_adaptive` adds the declared translation bound plus `2 × horizontal distance from the sender anchor × sin(yaw bound / 2)`. This last term is the geometric maximum displacement under bounded yaw error. It is a project derivation, not a formula copied from a paper. The injection offset changes only received map data. It never changes the simulator pose used for control.

The planner measures clearance from the center of a candidate cell to an occupied voxel volume. Local obstacles use the physical drone radius. Remote obstacles also use half a voxel diagonal to cover center quantization after alignment. Local evidence takes precedence when received data conflicts with a locally free or occupied cell. The one-UAV controller measures the model's horizontal enclosing radius as 0.2900005 m and keeps route centers above the floor top plus that radius. Flight control must still verify unobserved portions of a shared route with local sensing before traversal. That control rule is not yet implemented.

## Numeric origins

| Value | Origin and use |
| --- | --- |
| Three UAVs | Configuration chosen by Vinicius. The scene builder and scan runner accept another count. |
| 5 Hz | `frequency=5` in the installed CoppeliaSim VPL-16 model script. It gives four simulation steps per revolution at the measured 0.05 s step. |
| 0.4101226 m | Measured x-axis model bounding-box width of the installed Quadcopter. |
| 0.2900005 m | Half the diagonal of the measured Quadcopter x and y bounding-box widths. The one-UAV planner uses it as a conservative enclosing radius. |
| 0.102531 m | One quarter of the measured drone width. This is an explicit grid discretization choice for the prototype, not a literature optimum. The final experiments need a resolution sensitivity check. |
| 4 drone widths between starting positions | Scene construction rule. It gives at least three drone widths of lateral gap between model centers before motion. |
| Obstacle at 3 drone widths and height of 2 widths | Scene construction rule that places a measurable obstacle in front of each starting point and extends it across drone altitude. |
| 0.820245 m altitude target | Twice the measured model width for the one-UAV vertical motion check. |
| 0.051265 m arrival radius | Half the chosen voxel edge length. It is a spatial test tolerance, not a controller setting. |
| 5 s prototype flight limit | Test timeout above the observed 1.75 s arrival time. It is not a benchmark duration. |
| Six grid neighbors | The axis-aligned 3D voxel graph. This convention avoids cutting through an obstacle corner. |
| Half voxel diagonal | Largest distance from a voxel center to a point in its volume. It bounds quantization of aligned remote cells. |
| Snapshot version 1 | First published snapshot by convention. Versions only increase when a source publishes a newer map. |
| ZeroMQ port 23000 | Default RPC port printed by the installed CoppeliaSim ZeroMQ add-on. The automatic launcher checks it before starting another instance. |
| 30 s startup timeout | Operational limit for the automatic launcher. It is configurable and is not an experimental parameter. |
| 60 s run timeout | Operational limit for simulator startup, scene creation, and a four-step scan, above the observed roughly 10 s graphical run. The limit is configurable and does not apply while keeping the window open. |
| Six UAV launcher limit | Twice the verified three-UAV default, used as a conservative machine resource cap until a larger scene is measured. The scene builder itself accepts any positive count. |
| 0.1 s startup polling and 5 s shutdown grace | Operational conventions for detecting startup and allowing clean process shutdown. Neither affects simulated time. |

Experimental translation and yaw errors, physical drone radius, and the fixed margin have no production defaults. The experiment runner will require them as explicit inputs. Their ranges should be chosen from a declared simulated localization-error model and a passage-width sweep.

## Verified behavior and limits

In an earlier one-UAV scene run, a complete LiDAR rotation returned 10,026 points. The obstacle produced returns between 0.338 m and 0.820 m. The stock Quadcopter reached within 0.051265 m of the altitude target after 1.75 s simulated. In an earlier saved three-UAV scene run, one rotation returned 12,626, 13,198, and 11,317 points respectively. Each drone received two other map snapshots. All three combined planning views contained 7,181 free and 1,785 occupied voxels. A newly generated scene can produce different counts.

In the one-UAV navigation scene, a lateral goal 0.820245 m from the start was reached after 8.80 s simulated. The drone traveled 1.263 m through 12 waypoints and no collision was reported with the prototype obstacle or floor. A goal behind the obstacle was not reached in 30 s simulated. That run recorded 4.684 m traveled, 44 waypoints, and no detected collision. The repeated replanning did not provide stable progress toward the goal. These are exploratory runs, not a collision-safety guarantee. Robustness to alignment error and improvement over local-only navigation still require the remaining tasks in `tasks.md`.
