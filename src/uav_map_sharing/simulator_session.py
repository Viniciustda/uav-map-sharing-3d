"""simulator_session.py: launch and clean up a local CoppeliaSim session.

Author: Gustavo Ferreira Dias
Date:   Nov 18, 2026
"""

from __future__ import annotations

import argparse
from collections.abc import Iterator
from contextlib import contextmanager
import fcntl
from math import ceil, isfinite
import os
from pathlib import Path
import signal
import site
import socket
import subprocess
from time import monotonic, sleep
from typing import TextIO

from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import zmq


REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
SERVER_PORT = 23000
CONNECTION_TIMEOUT = 1.0
SHUTDOWN_GRACE = 5


def simulator_root(explicit_root: Path | None) -> Path:
    """Locate the installed simulator launcher.

    @author Gustavo Ferreira Dias
    @date Nov 18, 2026
    @brief Resolve an explicit path, environment setting or local installation.
    @param explicit_root - optional directory passed on the command line
    @return installation directory containing coppeliaSim.sh
    """
    if explicit_root is not None:
        candidates = [explicit_root.expanduser()]
    elif os.environ.get("COPPELIA_ROOT"):
        candidates = [Path(os.environ["COPPELIA_ROOT"]).expanduser()]
    else:
        home = Path.home()
        parents = (home / "Aplicativos", home / "Desktop" / "RoboticaMovel")
        candidates = [
            path for parent in parents for path in parent.glob("CoppeliaSim*")
        ]
    valid = {
        path.resolve() for path in candidates
        if (path / "coppeliaSim.sh").is_file()
    }
    if len(valid) != 1:
        raise RuntimeError(
            "set COPPELIA_ROOT or --coppelia-root to one CoppeliaSim installation"
        )
    return valid.pop()


def add_session_arguments(parser: argparse.ArgumentParser) -> None:
    """Register automatic session options.

    @author Gustavo Ferreira Dias
    @date Nov 18, 2026
    @brief Expose the installation and wall-clock time limits to each launcher.
    @param parser - command-line parser for the simulation
    """
    parser.add_argument("--coppelia-root", type=Path)
    parser.add_argument("--startup-timeout", type=float,
                        help="wall-clock startup limit in seconds (default 30)")
    parser.add_argument("--run-timeout", type=float,
                        help="wall-clock limit for startup and run (default 60 s)")
    parser.add_argument("--native", action="store_true",
                        help="launch CoppeliaSim directly without Bubblewrap")
    parser.add_argument("--headless", action="store_true",
                        help="hide simulator windows (requires a display)")


def _server_is_open() -> bool:
    """Check whether the default ZeroMQ server port is in use.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Avoid connecting to an unrelated simulator instance.
    @return whether a local server accepts a connection
    """
    try:
        with socket.create_connection(
            ("127.0.0.1", SERVER_PORT), timeout=CONNECTION_TIMEOUT
        ):
            return True
    except OSError:
        return False


def _launch_simulator(
    root: Path, runtime: Path, scene: Path | None, headless: bool,
    native: bool = False,
) -> tuple[subprocess.Popen, TextIO]:
    """Start CoppeliaSim with repository-local writable directories.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Set project-local user directories and select the launch mode.
    @param root - simulator installation directory
    @param runtime - writable directory within this repository
    @param scene - optional saved scene to open at startup
    @param native - run directly with the current user permissions
    @param headless - hide simulator windows while keeping LiDAR rendering
    @return simulator process and its log file
    """
    runtime.mkdir(parents=True, exist_ok=True)
    for name in ("home", "config", "cache", "tmp", "coppelia"):
        (runtime / name).mkdir(exist_ok=True)
    (runtime / "tmp").chmod(0o700)
    environment = os.environ.copy()
    environment.update({
        "HOME": str(runtime / "home"),
        "TMPDIR": str(runtime / "tmp"),
        "XDG_CONFIG_HOME": str(runtime / "config"),
        "XDG_CACHE_HOME": str(runtime / "cache"),
        "XDG_RUNTIME_DIR": str(runtime / "tmp"),
        "COPPELIASIM_USER_SETTINGS_DIR": str(runtime / "coppelia"),
    })
    authority = Path(os.environ.get("XAUTHORITY") or Path.home() / ".Xauthority")
    if authority.is_file():
        authority = authority.resolve()
        environment["XAUTHORITY"] = str(authority)
    python_paths = [site.getusersitepackages(), *site.getsitepackages()]
    environment["PYTHONPATH"] = os.pathsep.join(
        [*python_paths, environment.get("PYTHONPATH", "")]
    )
    environment["LD_LIBRARY_PATH"] = os.pathsep.join((
        "/usr/local/openssl-1.1.1/lib",
        "/usr/lib/x86_64-linux-gnu/openssl-1.1",
        str(root),
        environment.get("LD_LIBRARY_PATH", ""),
    ))
    command = [str(root / "coppeliaSim")]
    if not native:
        wrapper = [
            "bwrap", "--die-with-parent", "--ro-bind", "/", "/",
            "--bind", str(runtime), str(runtime),
            "--dev-bind", "/dev", "/dev", "--proc", "/proc",
            "--tmpfs", "/tmp",
        ]
        x11_socket = Path("/tmp/.X11-unix")
        if x11_socket.is_dir():
            wrapper.extend(["--bind", str(x11_socket), str(x11_socket)])
        if authority.is_file() and authority.is_relative_to("/tmp"):
            wrapper.extend(["--ro-bind", str(authority), str(authority)])
        command = [*wrapper, "--", *command]
    if headless:
        command.append("-h")
    if scene is not None:
        command.extend(["-f", str(scene.resolve())])
    log = (runtime / "coppelia.log").open("a")
    try:
        try:
            fcntl.flock(log, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError("another automatic session is active") from error
        log.truncate(0)
        process = subprocess.Popen(
            command, cwd=REPOSITORY_ROOT, env=environment,
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
    except Exception:
        log.close()
        raise
    return process, log


def _wait_for_server(process: subprocess.Popen, timeout_seconds: float) -> None:
    """Wait until the launched simulator answers a read-only API request.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Fail when the simulator exits or its startup time limit expires.
    @param process - launched simulator process
    @param timeout_seconds - maximum wall time allowed for startup
    """
    deadline = monotonic() + timeout_seconds
    while monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(
                "CoppeliaSim exited before answering its API. "
                "See .runtime/coppelia.log"
            )
        if not _server_is_open():
            sleep(0.1)
            continue
        remaining = deadline - monotonic()
        if remaining <= 0:
            break
        probe = RemoteAPIClient()
        probe.socket.linger = 0
        probe.socket.rcvtimeo = ceil(1000 * min(remaining, CONNECTION_TIMEOUT))
        try:
            probe.call("sim.getSimulationState", [])
            return
        except zmq.Again:
            continue
        finally:
            probe.socket.close()
            probe.context.term()
    raise TimeoutError(
        "CoppeliaSim did not answer its API in time. See .runtime/coppelia.log"
    )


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
        process.wait(timeout=SHUTDOWN_GRACE)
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


@contextmanager
def simulator_session(
    root: Path, startup_timeout: float | None, run_timeout: float | None, *,
    scene: Path | None = None, headless: bool = False, keep_open: bool = False,
    native: bool = False,
) -> Iterator[None]:
    """Own the simulator process for one run.

    @author Gustavo Ferreira Dias
    @date Nov 18, 2026
    @brief Start one server and close it when its client finishes or times out.
    @param root - resolved CoppeliaSim installation directory
    @param startup_timeout - wall-clock seconds allowed for server startup
    @param run_timeout - wall-clock seconds allowed for startup and simulation
    @param scene - optional saved scene to load at startup
    @param headless - hide simulator windows while keeping sensor rendering
    @param native - run directly with the current user permissions
    @param keep_open - wait for the user to close the window after success
    @return context manager for the running server
    """
    startup_timeout = 30 if startup_timeout is None else startup_timeout
    run_timeout = 60 if run_timeout is None else run_timeout
    for name, limit in (("--startup-timeout", startup_timeout),
                        ("--run-timeout", run_timeout)):
        if not isfinite(limit) or limit <= 0:
            raise ValueError(f"{name} must be finite and positive")
    if not os.environ.get("DISPLAY"):
        raise RuntimeError("a graphical DISPLAY is required for the LiDAR")
    if headless and keep_open:
        raise ValueError("--keep-open requires a visible simulator window")
    if scene is not None and not scene.is_file():
        raise FileNotFoundError(scene)
    if _server_is_open():
        raise RuntimeError("port 23000 is already in use by another simulator")
    process, log = _launch_simulator(
        root, REPOSITORY_ROOT / ".runtime", scene, headless, native
    )
    previous_handler = signal.getsignal(signal.SIGALRM)
    try:
        signal.signal(signal.SIGALRM, _run_timed_out)
        # Interrupt a blocked client cleanup RPC after the shutdown grace.
        signal.setitimer(signal.ITIMER_REAL, run_timeout, SHUTDOWN_GRACE)
        _wait_for_server(process, startup_timeout)
        yield
        if keep_open:
            signal.setitimer(signal.ITIMER_REAL, 0)
            process.wait()
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous_handler)
        try:
            _stop_simulator(process)
        finally:
            log.close()
