#!/usr/bin/env python3
"""measure_turn_response.py: measure braking at a planned x-axis turn.

Author: Vinicius Trindade
Date:   Nov 18, 2026
"""

import argparse
import json
from math import ceil, isfinite, sqrt
from pathlib import Path

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

from uav_map_sharing.motion_profile import position_reference
from uav_map_sharing.simulator_session import (
    REPOSITORY_ROOT, add_session_arguments, simulator_root, simulator_session,
)


def summarize_braking(samples: list[dict], turn_x: float,
                      hold_start_x: float) -> dict:
    """Summarize the x-axis motion after the turn target becomes fixed.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Measure the largest advance and the first velocity reversal.
    @param samples - consecutive samples after the fixed target command
    @param turn_x - commanded x coordinate at the turn
    @param hold_start_x - measured x coordinate before the fixed command
    @return braking outcome and measured x-axis distances
    """
    if not samples:
        raise ValueError("at least one hold sample is required")
    peak_x = max(
        hold_start_x, max(sample["position"][0] for sample in samples)
    )
    reversal = next(
        (sample for sample in samples if sample["x_velocity_mps"] <= 0),
        None,
    )
    return {
        "reversed": reversal is not None,
        "reversal_seconds": (
            reversal["hold_seconds"] if reversal is not None else None
        ),
        "reversal_x": (
            reversal["position"][0] if reversal is not None else None
        ),
        "maximum_x": peak_x,
        "maximum_advance_after_hold_meters": max(0.0, peak_x - hold_start_x),
        "maximum_overshoot_past_turn_meters": max(0.0, peak_x - turn_x),
    }


def measure(turn_x: float, duration: float, lidar_frequency: float,
            maximum_speed: float, acceleration: float) -> dict:
    """Fly an x-only approach and hold the first turn's x coordinate.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Isolate the stock Quadcopter's x-axis braking response.
    @param turn_x - measured x coordinate of the planned first turn
    @param duration - observation time after the target becomes fixed
    @param lidar_frequency - installed sensor rotation frequency
    @param maximum_speed - reference profile speed limit
    @param acceleration - reference profile acceleration
    @return approach samples, hold samples, and braking measurements
    """
    if any(not isfinite(value) or value <= 0 for value in (
        duration, lidar_frequency, maximum_speed, acceleration,
    )) or not isfinite(turn_x):
        raise ValueError("turn x must be finite and other inputs positive")

    client = RemoteAPIClient()
    sim = client.require("sim")
    drone = sim.getObject("/uav_1")
    target = sim.getObject("/target")
    world = sim.handle_world
    client.setStepping(True)
    sim.startSimulation()
    try:
        dt = sim.getSimulationTimeStep()
        if not isfinite(dt) or dt <= 0:
            raise RuntimeError("simulator time step must be finite and positive")
        for _ in range(ceil(1 / (lidar_frequency * dt))):
            client.step()
        initial = tuple(sim.getObjectPosition(drone, world))
        initial_target = tuple(sim.getObjectPosition(target, world))
        if turn_x <= initial[0]:
            raise ValueError("turn x must be ahead of the drone's initial x")

        turn = (turn_x, initial_target[1], initial_target[2])
        approach_start = (initial[0], initial_target[1], initial_target[2])
        distance = turn_x - initial[0]
        peak_speed = min(maximum_speed, sqrt(acceleration * distance))
        profile_duration = distance / peak_speed + peak_speed / acceleration
        start_time = sim.getSimulationTime()
        previous_x = initial[0]
        approach_samples = []
        for step in range(1, ceil(profile_duration / dt) + 2):
            reference = position_reference(
                approach_start, turn, step * dt,
                maximum_speed, acceleration,
            )
            if reference == turn:
                break
            sim.setObjectPosition(target, reference, world)
            client.step()
            position = tuple(sim.getObjectPosition(drone, world))
            approach_samples.append({
                "seconds": sim.getSimulationTime() - start_time,
                "position": position,
                "target": reference,
                "x_velocity_mps": (position[0] - previous_x) / dt,
            })
            previous_x = position[0]
        else:
            raise RuntimeError("approach profile did not reach the turn")
        hold_start_x = previous_x
        hold_samples = []
        for step in range(ceil(duration / dt)):
            sim.setObjectPosition(target, turn, world)
            client.step()
            position = tuple(sim.getObjectPosition(drone, world))
            velocity = (position[0] - previous_x) / dt
            hold_samples.append({
                "hold_seconds": (step + 1) * dt,
                "position": position,
                "target": turn,
                "x_velocity_mps": velocity,
            })
            previous_x = position[0]
            if velocity <= 0:
                break
    finally:
        sim.stopSimulation()

    return {
        "turn_x": turn_x,
        "initial_position": initial,
        "initial_target": initial_target,
        "approach_start": approach_start,
        "turn_target": turn,
        "hold_start_x": hold_start_x,
        "dt_seconds": dt,
        "profile_duration_seconds": profile_duration,
        "maximum_speed": maximum_speed,
        "acceleration": acceleration,
        "lidar_frequency": lidar_frequency,
        "hold_limit_seconds": duration,
        "approach_samples": approach_samples,
        "hold_samples": hold_samples,
        **summarize_braking(hold_samples, turn_x, hold_start_x),
    }


def main() -> None:
    """Open the saved prototype and write one turn-braking report.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Record a reproducible x-only approach to the first turn.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    add_session_arguments(parser)
    parser.add_argument("--turn-x", type=float, required=True)
    parser.add_argument("--duration", type=float, required=True)
    parser.add_argument("--lidar-frequency", type=float, required=True)
    parser.add_argument("--maximum-speed", type=float, required=True)
    parser.add_argument("--acceleration", type=float, required=True)
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args()
    with simulator_session(
        simulator_root(arguments.coppelia_root), arguments.startup_timeout,
        arguments.run_timeout, scene=REPOSITORY_ROOT / "scenes" / "prototype.ttt",
        native=arguments.native, headless=arguments.headless,
    ):
        report = measure(
            arguments.turn_x, arguments.duration, arguments.lidar_frequency,
            arguments.maximum_speed, arguments.acceleration,
        )
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    arguments.output.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({
        key: value for key, value in report.items()
        if key not in ("approach_samples", "hold_samples")
    }, indent=2))


if __name__ == "__main__":
    main()
