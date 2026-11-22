#!/usr/bin/env python3
"""measure_motion_response.py: measure the stock drone's response to a position step.

Author: Gustavo Ferreira Dias
Date:   Nov 18, 2026
"""

import argparse
import json
from math import ceil, isfinite
from pathlib import Path

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

from uav_map_sharing.simulator_session import (
    REPOSITORY_ROOT, add_session_arguments, simulator_root, simulator_session,
)


def measure(axis: str, displacement: float, duration: float,
            lidar_frequency: float) -> dict:
    """Sample the response along one axis in the saved prototype.

    @author Gustavo Ferreira Dias
    @date Nov 18, 2026
    @brief Measure peak speed and average braking deceleration after a step.
    @param axis - world-coordinate axis of the displacement
    @param displacement - positive position step in meters
    @param duration - observation interval in simulated seconds
    @param lidar_frequency - sensor rotation frequency in hertz
    @return step parameters, position samples and measured response
    """
    if any(not isfinite(value) or value <= 0
           for value in (displacement, duration, lidar_frequency)):
        raise ValueError("step, duration and LiDAR frequency must be positive")
    index = ("x", "y", "z").index(axis)
    client = RemoteAPIClient()
    sim = client.require("sim")
    drone = sim.getObject("/uav_1")
    target = sim.getObject("/target")
    world = sim.handle_world
    client.setStepping(True)
    sim.startSimulation()
    try:
        dt = sim.getSimulationTimeStep()
        for _ in range(ceil(1 / (lidar_frequency * dt))):
            client.step()
        initial = sim.getObjectPosition(drone, world)
        reference = list(sim.getObjectPosition(target, world))
        reference[index] += displacement
        sim.setObjectPosition(target, reference, world)
        samples = []
        previous = initial[index]
        for step in range(ceil(duration / dt)):
            client.step()
            position = sim.getObjectPosition(drone, world)
            speed = (position[index] - previous) / dt
            samples.append({"seconds": (step + 1) * dt, "position": position,
                            "axis_velocity": speed})
            previous = position[index]
    finally:
        sim.stopSimulation()
    peak = max(samples, key=lambda sample: sample["axis_velocity"])
    stopped = next((
        sample for sample in samples
        if sample["seconds"] > peak["seconds"] and sample["axis_velocity"] <= 0
    ), None)
    deceleration = None
    if stopped is not None and peak["axis_velocity"] > 0:
        deceleration = ((peak["axis_velocity"] - stopped["axis_velocity"])
                        / (stopped["seconds"] - peak["seconds"]))
    return {
        "axis": axis, "step_meters": displacement, "dt_seconds": dt,
        "duration_seconds": duration, "lidar_frequency": lidar_frequency,
        "initial_position": initial, "target": reference, "samples": samples,
        "peak_axis_velocity": peak["axis_velocity"],
        "mean_deceleration_to_first_reversal": deceleration,
        "overshoot_meters": max(
            0.0, max(sample["position"][index] for sample in samples)
            - reference[index],
        ),
    }


def main() -> None:
    """Run one position-step calibration in a fresh simulation.

    @author Gustavo Ferreira Dias
    @date Nov 18, 2026
    @brief Record the measured limits and the trajectory used to obtain them.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    add_session_arguments(parser)
    parser.add_argument("--axis", choices=("x", "y", "z"), required=True)
    parser.add_argument("--displacement", type=float, required=True)
    parser.add_argument("--duration", type=float, required=True)
    parser.add_argument("--lidar-frequency", type=float, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    with simulator_session(
        simulator_root(args.coppelia_root), args.startup_timeout,
        args.run_timeout, scene=REPOSITORY_ROOT / "scenes" / "prototype.ttt",
        native=args.native, headless=args.headless,
    ):
        report = measure(args.axis, args.displacement, args.duration,
                         args.lidar_frequency)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({key: value for key, value in report.items()
                      if key != "samples"}, indent=2))


if __name__ == "__main__":
    main()
