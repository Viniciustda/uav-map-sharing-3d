<!--
Author: Vinicius Trindade
Date: Nov 17, 2026
Purpose: Describe the project and its repository contents.
-->

# UAV Map Sharing 3D

The project investigates cooperative UAV navigation in an initially unknown 3D environment. The proposed approach uses local occupancy maps built from LiDAR observations and shared map data that may have alignment errors.

The planned simulation uses CoppeliaSim and Python. Three drones form the main configuration. Additional tests can vary the drone count.

## Repository structure

- [`docs/proposal.pdf`](docs/proposal.pdf) contains the project proposal.
- [`tasks.md`](tasks.md) records completed work and the next implementation tasks.
- [`AGENTS.md`](AGENTS.md) contains the rules that contributors and coding assistants must read before changing the project.
- [`.agents/skills/escrita-de-codigo/SKILL.md`](.agents/skills/escrita-de-codigo/SKILL.md) contains the original coding skill supplied by Vinicius.
- [`.gitignore`](.gitignore) excludes local environments, generated results, and temporary files.

## How to run
