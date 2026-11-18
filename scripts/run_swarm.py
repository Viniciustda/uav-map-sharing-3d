#!/usr/bin/env python3
"""run_swarm.py: launch CoppeliaSim and run a configurable UAV scan.

Author: Vinicius Trindade
Date:   Nov 18, 2026
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import site
import socket
import subprocess
from math import isfinite
from time import monotonic, sleep

from create_swarm_scene import create_scene
from run_swarm_scan import run


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
SERVER_PORT = 23000
MAX_DRONE_COUNT = 6


def _simulator_root(explicit_root: Path | None) -> Path:
    """Find one installed CoppeliaSim directory.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Prefer an explicit path or environment variable over discovery.
    @param explicit_root - optional directory passed on the command line
    @return directory containing the CoppeliaSim launcher
    """
    if explicit_root is not None:
        candidates = [explicit_root]
    elif os.environ.get("COPPELIA_ROOT"):
        candidates = [Path(os.environ["COPPELIA_ROOT"])]
    else:
        candidates = list((Path.home() / "Aplicativos").glob("CoppeliaSim*"))
    valid = [path.resolve() for path in candidates if (path / "coppeliaSim.sh").is_file()]
    if len(valid) != 1:
        raise RuntimeError(
            "set COPPELIA_ROOT or --coppelia-root to one CoppeliaSim installation"
        )
    return valid[0]


def _server_is_open() -> bool:
    """Check whether the default ZeroMQ server port is in use.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Avoid connecting to an unrelated simulator instance.
    @return whether a local server accepts a connection
    """
    try:
        with socket.create_connection(("127.0.0.1", SERVER_PORT), timeout=1):
            return True
    except OSError:
        return False


def _launch_simulator(root: Path, runtime: Path) -> tuple[subprocess.Popen, object]:
    """Start CoppeliaSim with repository-local writable directories.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Restrict simulator filesystem writes to the ignored runtime folder.
    @param root - simulator installation directory
    @param runtime - writable directory within this repository
    @return simulator process and its log file
    """
    runtime.mkdir(parents=True, exist_ok=True)
    for name in ("home", "config", "cache", "tmp", "coppelia"):
        (runtime / name).mkdir(exist_ok=True)
    (runtime / "tmp").chmod(0o700)
    environment = os.environ.copy()
    environment.update({
        "HOME": str(runtime / "home"),
        "XDG_CONFIG_HOME": str(runtime / "config"),
        "XDG_CACHE_HOME": str(runtime / "cache"),
        "XDG_RUNTIME_DIR": str(runtime / "tmp"),
        "COPPELIASIM_USER_SETTINGS_DIR": str(runtime / "coppelia"),
    })
    python_paths = [site.getusersitepackages(), *site.getsitepackages()]
    environment["PYTHONPATH"] = os.pathsep.join(
        [*python_paths, environment.get("PYTHONPATH", "")]
    )
    command = [
        "bwrap", "--die-with-parent", "--ro-bind", "/", "/",
        "--bind", str(runtime), str(runtime),
        "--dev-bind", "/dev", "/dev", "--proc", "/proc",
        "--tmpfs", "/tmp",
    ]
    x11_socket = Path("/tmp/.X11-unix")
    if x11_socket.is_dir():
        command.extend(["--bind", str(x11_socket), str(x11_socket)])
    command.extend(["--", str(root / "coppeliaSim.sh")])
    log = (runtime / "coppelia.log").open("w")
    try:
        process = subprocess.Popen(
            command, cwd=REPOSITORY_ROOT, env=environment,
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
    except Exception:
        log.close()
        raise
    return process, log


def _wait_for_server(process: subprocess.Popen, timeout_seconds: float) -> None:
    """Wait until the launched simulator accepts ZeroMQ connections.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Fail when the simulator exits or its startup time limit expires.
    @param process - launched simulator process
    @param timeout_seconds - maximum wall time allowed for startup
    """
    deadline = monotonic() + timeout_seconds
    while monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError("CoppeliaSim exited before opening its API server")
        if _server_is_open():
            return
        sleep(0.1)
    raise TimeoutError("CoppeliaSim did not open its API server in time")


def _stop_simulator(process: subprocess.Popen) -> None:
    """Stop the simulator process group owned by this run.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Leave no simulator child running after success or failure.
    @param process - launched simulator process
    """
    if process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGTERM)
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def _run_timed_out(signum: int, frame: object) -> None:
    """Interrupt a stalled simulator operation.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Bound the wall time for startup, scene creation, and scanning.
    @param signum - signal number delivered by the timer
    @param frame - current interpreter frame
    """
    raise TimeoutError("simulator startup or run exceeded --run-timeout")


def main() -> None:
    """Build a swarm scene, scan it, and save the measurements.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Run the complete CoppeliaSim scan from one Python command.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--drone-count", type=int, default=3)
    parser.add_argument("--coppelia-root", type=Path)
    parser.add_argument("--lidar-frequency", type=float, default=5)
    parser.add_argument("--voxel-resolution", type=float)
    parser.add_argument("--startup-timeout", type=float, default=30)
    parser.add_argument("--run-timeout", type=float, default=60)
    parser.add_argument("--keep-open", action="store_true")
    parser.add_argument("--output", type=Path, default=Path("results/swarm_scan.json"))
    arguments = parser.parse_args()
    if not 1 <= arguments.drone_count <= MAX_DRONE_COUNT:
        parser.error(f"--drone-count must be between 1 and {MAX_DRONE_COUNT}")
    if not isfinite(arguments.lidar_frequency) or arguments.lidar_frequency <= 0:
        parser.error("--lidar-frequency must be finite and positive")
    if not isfinite(arguments.startup_timeout) or arguments.startup_timeout <= 0:
        parser.error("--startup-timeout must be finite and positive")
    if not isfinite(arguments.run_timeout) or arguments.run_timeout <= 0:
        parser.error("--run-timeout must be finite and positive")
    if arguments.voxel_resolution is not None and (
        not isfinite(arguments.voxel_resolution) or arguments.voxel_resolution <= 0
    ):
        parser.error("--voxel-resolution must be positive")
    output = arguments.output.resolve()
    if not output.is_relative_to(REPOSITORY_ROOT):
        parser.error("--output must be inside this repository")
    root = _simulator_root(arguments.coppelia_root)
    if not os.environ.get("DISPLAY"):
        parser.error("a graphical DISPLAY is required for automatic scene creation")
    runtime = REPOSITORY_ROOT / ".runtime"
    if _server_is_open():
        raise RuntimeError("port 23000 is already in use by another simulator")
    process, log = _launch_simulator(root, runtime)
    previous_handler = signal.getsignal(signal.SIGALRM)
    try:
        signal.signal(signal.SIGALRM, _run_timed_out)
        signal.setitimer(signal.ITIMER_REAL, arguments.run_timeout)
        _wait_for_server(process, arguments.startup_timeout)
        scene_path = runtime / f"swarm_{arguments.drone_count}.ttt"
        scene = create_scene(root, scene_path, arguments.drone_count)
        resolution = (
            arguments.voxel_resolution
            if arguments.voxel_resolution is not None
            else scene["drone_width"] / 4
        )
        result = run(arguments.drone_count, arguments.lidar_frequency, resolution)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps({"scene": str(scene_path), "result": result}, indent=2))
        if arguments.keep_open:
            signal.setitimer(signal.ITIMER_REAL, 0)
            process.wait()
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous_handler)
        _stop_simulator(process)
        log.close()


if __name__ == "__main__":
    main()
