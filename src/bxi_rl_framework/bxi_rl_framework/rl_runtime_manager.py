"""Core lifecycle state machine and supervised process manager for the RL controller.

Kept free of direct rclpy imports so unit tests can verify every state
transition, cancellation race, OTA guard, external lock conflict, and
graceful process-group shutdown without requiring a live ROS graph.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
import json
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import threading
import time
import uuid
from typing import Any, Callable, Protocol


PRODUCTION_SOURCE = "production"
WORKSPACE_ONCE_SOURCE = "workspace_once"
DEFAULT_PACKAGE_NAME = "bxi_example_py_elf3"
DEFAULT_LAUNCH_FILE = "example_demo_hw.launch.py"
DEFAULT_OPT_ROOT = "/opt/bxi"
DEFAULT_DATA_DIR = "/var/lib/bxi"
DEFAULT_LOG_ROOT = "/var/log/bxi_log"
DEFAULT_OTA_LOCK_FILE = "/run/bxi/ota_active.lock"
DEFAULT_OVERRIDE_FILE = "/run/bxi/rl_override.json"
DEFAULT_ROS_SETUP = "/opt/ros/humble/setup.bash"

_PACKAGE_NAME_RE = re.compile(r"^[a-z][a-z0-9_]{0,63}$")
_LAUNCH_NAME_RE = re.compile(r"^[A-Za-z0-9_.-]+\.launch\.py$")
_DIAGNOSTIC_BLOCKING_MASK = 0x2000
_DIAGNOSTIC_RESERVED_MASK = 0x1000
_DDS_ENV_KEYS = (
    "ROS_DOMAIN_ID",
    "ROS_LOCALHOST_ONLY",
    "RMW_IMPLEMENTATION",
    "CYCLONEDDS_URI",
)


def is_valid_diagnostic_code(code: int) -> bool:
    return (
        isinstance(code, int)
        and 0 <= code <= 0xFFFF
        and (code & _DIAGNOSTIC_RESERVED_MASK) == 0
        and (code & 0x0FE0) != 0
        and (code & 0x001F) != 0
    )


def is_blocking_diagnostic_code(code: int) -> bool:
    return is_valid_diagnostic_code(code) and (code & _DIAGNOSTIC_BLOCKING_MASK) != 0


def acquire_runtime_lock():
    """Hold a shared lock through worker exit. OTA takes the exclusive lock."""
    import fcntl

    path = Path(os.environ.get("BXI_OTA_ACTIVE_LOCK_FILE", "").strip() or DEFAULT_OTA_LOCK_FILE)
    path.parent.mkdir(parents=True, exist_ok=True)
    lock = path.open("a+")
    try:
        fcntl.flock(lock, fcntl.LOCK_SH | fcntl.LOCK_NB)
    except OSError:
        lock.close()
        raise
    return lock


@dataclass(frozen=True, slots=True)
class RlSelection:
    """Resolved controller runtime package, launch file, and optional workspace overlay."""

    source: str
    launch_file: str
    setup_path: Path | None
    package_name: str = DEFAULT_PACKAGE_NAME
    workspace_path: Path | None = None


def _resolve_override_path(override_path: Path | None = None) -> Path:
    if override_path is not None:
        return override_path
    env_override = os.environ.get("BXI_RL_OVERRIDE_FILE", "").strip()
    return Path(env_override) if env_override else Path(DEFAULT_OVERRIDE_FILE)


def _try_load_workspace_override(
    *,
    override_path: Path | None,
    fallback_package: str,
    fallback_launch: str,
    consume: bool,
) -> RlSelection | None:
    path = _resolve_override_path(override_path)
    if not path.is_file():
        return None
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, ValueError):
        return None
    if not isinstance(raw, dict):
        return None

    ws_raw = str(raw.get("workspace") or "").strip()
    if not ws_raw:
        return None
    ws_path = Path(ws_raw)
    if not ws_path.is_absolute():
        return None
    try:
        ws_resolved = ws_path.resolve(strict=True)
    except OSError:
        return None
    setup_path = ws_resolved / "setup.bash"
    if not setup_path.is_file():
        return None

    pkg_raw = str(raw.get("package") or "").strip()
    package_name = (
        pkg_raw if _PACKAGE_NAME_RE.fullmatch(pkg_raw) else fallback_package
    )
    launch_raw = str(raw.get("launch") or "").strip()
    launch_file = (
        launch_raw if _LAUNCH_NAME_RE.fullmatch(launch_raw) else fallback_launch
    )
    launch_path = ws_resolved / "share" / package_name / "launch" / launch_file
    if not launch_path.is_file():
        return None

    one_shot = bool(raw.get("once", True))
    if consume and one_shot:
        try:
            path.unlink()
        except OSError:
            pass

    return RlSelection(
        source=WORKSPACE_ONCE_SOURCE if one_shot else "workspace",
        launch_file=launch_file,
        setup_path=setup_path,
        package_name=package_name,
        workspace_path=ws_resolved,
    )


def load_rl_selection(
    *,
    conf_path: Path | None = None,
    opt_root: Path | None = None,
    override_path: Path | None = None,
    consume_override: bool = False,
    default_launch: str = DEFAULT_LAUNCH_FILE,
    default_package: str | None = None,
) -> RlSelection:
    """Read optional /run/bxi/rl_override.json and /var/lib/bxi/bxi_rl_manager.conf."""
    resolved_opt = Path(
        opt_root or os.environ.get("BXI_OPT_ROOT", "").strip() or DEFAULT_OPT_ROOT
    )
    resolved_data = Path(os.environ.get("BXI_DATA_DIR", "").strip() or DEFAULT_DATA_DIR)
    resolved_conf = conf_path or (resolved_data / "bxi_rl_manager.conf")

    env_pkg = (default_package or os.environ.get("BXI_RL_CONTROLLER_PACKAGE", "")).strip()
    resolved_default_pkg = (
        env_pkg if _PACKAGE_NAME_RE.fullmatch(env_pkg) else DEFAULT_PACKAGE_NAME
    )
    package_name = resolved_default_pkg
    if not _LAUNCH_NAME_RE.fullmatch(default_launch):
        default_launch = DEFAULT_LAUNCH_FILE
    launch_file = default_launch

    if resolved_conf.is_file():
        try:
            for raw_line in resolved_conf.read_text(encoding="utf-8").splitlines():
                line = raw_line.strip()
                if not line or line.startswith("#"):
                    continue
                key, sep, value = line.partition("=")
                if not sep:
                    continue
                key = key.strip()
                value = value.strip()
                if key == "launch":
                    launch_file = value if _LAUNCH_NAME_RE.fullmatch(value) else default_launch
                elif key == "package":
                    package_name = (
                        value if _PACKAGE_NAME_RE.fullmatch(value) else resolved_default_pkg
                    )
        except (OSError, UnicodeError):
            launch_file, package_name = default_launch, resolved_default_pkg

    override = _try_load_workspace_override(
        override_path=override_path,
        fallback_package=package_name,
        fallback_launch=launch_file,
        consume=consume_override,
    )
    if override is not None:
        return override

    prod = Path(
        os.environ.get("BXI_RL_CONTROLLER_ROOT", "").strip()
        or (resolved_opt / "bxi_controller_ros2")
    )
    prod_setup = prod / "setup.bash"
    launch_path = Path("share") / package_name / "launch" / launch_file
    if not (prod / launch_path).is_file():
        launch_file = default_launch
        package_name = resolved_default_pkg
    return RlSelection(
        source=PRODUCTION_SOURCE,
        launch_file=launch_file,
        setup_path=prod_setup if prod_setup.is_file() else None,
        package_name=package_name,
        workspace_path=None,
    )


def _is_writable_log_file(path: Path) -> bool:
    if path.is_dir():
        return False
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "ab"):
            pass
        return True
    except OSError:
        return False


def _update_current_log_symlink(root: Path, day: str) -> None:
    tmp_link = root / f".current.tmp.{os.getpid()}"
    try:
        if tmp_link.is_symlink() or tmp_link.exists():
            tmp_link.unlink()
        os.symlink(day, tmp_link)
        os.replace(tmp_link, root / "current")
    except OSError:
        try:
            if tmp_link.is_symlink() or tmp_link.exists():
                tmp_link.unlink()
        except OSError:
            pass


def prepare_worker_log_paths(
    log_root: str | None = None,
    *,
    env: dict[str, str] | None = None,
    reuse_log_path: Path | None = None,
) -> tuple[Path | None, Path | None]:
    """Resolve unified control/rl-manager_<HH-MM-SS>.log and ros/ paths.

    Prefers the resident manager's exported BXI_LOG_FILE (when writable) so the
    manager and every supervised worker append to the same control/rl-manager_*.log.
    Falls back to a previously created manager-lifetime path or a new
    <log_root>/<YYYY-MM-DD>/control/rl-manager_<HH-MM-SS>.log when BXI_LOG_FILE is unset.
    """
    env_map = os.environ if env is None else env
    root_str = (
        (log_root or env_map.get("BXI_LOG_ROOT", "").strip()).rstrip("/")
        or DEFAULT_LOG_ROOT
    )
    root = Path(root_str)
    now = datetime.now()
    day = now.strftime("%Y-%m-%d")
    ts = now.strftime("%H-%M-%S")

    ros_env = env_map.get("ROS_LOG_DIR", "").strip()
    ros_dir: Path | None = Path(ros_env) if ros_env else None

    log_path: Path | None = None
    env_log_file = env_map.get("BXI_LOG_FILE", "").strip()
    if env_log_file:
        candidate = Path(env_log_file)
        if _is_writable_log_file(candidate):
            log_path = candidate

    if log_path is None and reuse_log_path is not None:
        if _is_writable_log_file(reuse_log_path):
            log_path = reuse_log_path

    if log_path is not None:
        if ros_dir is None:
            candidate_ros_dir = root / day / "ros"
            try:
                candidate_ros_dir.mkdir(parents=True, exist_ok=True)
                _update_current_log_symlink(root, day)
                ros_dir = candidate_ros_dir
            except OSError:
                ros_dir = None
        return log_path, ros_dir

    control_dir = root / day / "control"
    fallback_ros_dir = root / day / "ros"
    try:
        control_dir.mkdir(parents=True, exist_ok=True)
        fallback_ros_dir.mkdir(parents=True, exist_ok=True)
        _update_current_log_symlink(root, day)
        candidate = control_dir / f"rl-manager_{ts}.log"
        if not _is_writable_log_file(candidate):
            return None, ros_dir
        try:
            os.chmod(candidate, 0o644)
        except OSError:
            pass
        return candidate, ros_dir or fallback_ros_dir
    except OSError:
        return None, ros_dir


class ManagedWorker(Protocol):
    """Minimal process handle interface for testability."""

    @property
    def pid(self) -> int: ...

    def poll(self) -> int | None: ...

    def send_signal(self, sig: int) -> None: ...

    def wait(self, timeout: float | None = None) -> int: ...

    def close(self) -> None: ...


class SubprocessManagedWorker:
    """Own one RL worker process group (start_new_session=True) and its log file."""

    def __init__(
        self,
        argv: list[str],
        *,
        env: dict[str, str],
        log_path: Path | None = None,
    ) -> None:
        self.log_path: Path | None = log_path
        self._log_file = None
        stdout_target: Any = subprocess.DEVNULL
        stderr_target: Any = subprocess.STDOUT
        log_file = None
        if log_path is not None:
            try:
                log_file = open(log_path, "ab", buffering=0)
                stdout_target = log_file
            except OSError:
                log_file = None
                self.log_path = None
        try:
            self._proc = subprocess.Popen(
                argv,
                stdin=subprocess.DEVNULL,
                stdout=stdout_target,
                stderr=stderr_target,
                env=env,
                start_new_session=True,
            )
        finally:
            if log_file is not None:
                try:
                    # Child inherits the duplicated FD; close parent handle immediately.
                    log_file.close()
                except OSError:
                    pass

    @property
    def pid(self) -> int:
        return int(self._proc.pid)

    def poll(self) -> int | None:
        rc = self._proc.poll()
        if rc is not None:
            # A launch parent can exit before the worker finishes its reset RPC.
            try:
                os.killpg(self.pid, 0)
            except ProcessLookupError:
                return rc
        return None

    def send_signal(self, sig: int) -> None:
        try:
            os.killpg(self.pid, sig)
        except ProcessLookupError:
            pass

    def wait(self, timeout: float | None = None) -> int:
        deadline = None if timeout is None else time.monotonic() + timeout
        rc = self._proc.wait(timeout=timeout)
        while self.poll() is None:
            if deadline is not None and time.monotonic() >= deadline:
                raise subprocess.TimeoutExpired(self._proc.args, timeout)
            time.sleep(0.05)
        return rc

    def close(self) -> None:
        fh = self._log_file
        self._log_file = None
        if fh is not None:
            try:
                fh.close()
            except OSError:
                pass


def _resolve_direct_launch_argv(
    prefix: Path,
    package_name: str,
    launch_file: str,
) -> list[str] | None:
    """Resolve known single-node ELF3 hardware launches directly, bypassing ros2 launch."""
    if package_name != DEFAULT_PACKAGE_NAME:
        return None
    share_dir = prefix / "share" / package_name
    lib_dir = prefix / "lib" / package_name

    if launch_file == "example_demo_hw.launch.py":
        exe = lib_dir / "bxi_example_py_elf3_demo"
        sm_cfg = share_dir / "config" / "elf3_state_machine.yaml"
        if not (exe.is_file() and os.access(exe, os.X_OK) and sm_cfg.is_file()):
            return None
        return [
            str(exe),
            "--ros-args",
            "-r",
            "__node:=bxi_example_py_elf3_demo",
            "-p",
            "/topic_prefix:=hardware/",
            "-p",
            f"/state_machine_config:={sm_cfg}",
            "-p",
            "/imu_runtime_timeout_sec:=1.0",
        ]

    if launch_file == "example_factory_hw.launch.py":
        exe = lib_dir / "bxi_example_py_elf3_demo"
        sm_cfg = share_dir / "config" / "elf3_factory_state_machine.yaml"
        tests_cfg = share_dir / "config" / "suspended_tests.yaml"
        factory_mods = share_dir / "factory_mods"
        if not (
            exe.is_file()
            and os.access(exe, os.X_OK)
            and sm_cfg.is_file()
            and tests_cfg.is_file()
            and factory_mods.is_dir()
        ):
            return None
        return [
            str(exe),
            "--ros-args",
            "-r",
            "__node:=bxi_example_py_elf3_demo",
            "--params-file",
            str(tests_cfg),
            "-p",
            "/topic_prefix:=hardware/",
            "-p",
            f"/state_machine_config:={sm_cfg}",
            "-p",
            f"/extra_mod_paths:={factory_mods}",
            "-p",
            "/imu_runtime_timeout_sec:=1.0",
        ]

    if launch_file == "example_walk_hw.launch.py":
        exe = lib_dir / "bxi_example_py_elf3_mjlab"
        onnx_file = (
            share_dir
            / "mods"
            / "com.bxi.basic_actions"
            / "assets"
            / "model_normal.onnx"
        )
        if not (exe.is_file() and os.access(exe, os.X_OK) and onnx_file.is_file()):
            return None
        return [
            str(exe),
            "--ros-args",
            "-r",
            "__node:=bxi_example_py_elf3_mjlab",
            "-p",
            "/topic_prefix:=hardware/",
            "-p",
            f"/onnx_file:={onnx_file}",
        ]

    return None


def build_worker_launch_spec(
    selection: RlSelection,
    *,
    base_env: dict[str, str] | None = None,
    opt_root: str | None = None,
    log_root: str | None = None,
    reuse_log_path: Path | None = None,
) -> tuple[list[str], dict[str, str], Path | None]:
    """Build argv + env for launching the selected RL worker directly when supported."""
    env = dict(os.environ if base_env is None else base_env)
    log_path, ros_dir = prepare_worker_log_paths(
        log_root=log_root,
        env=env,
        reuse_log_path=reuse_log_path,
    )
    if log_path is not None:
        env["BXI_LOG_FILE"] = str(log_path)
    if ros_dir is not None:
        env["ROS_LOG_DIR"] = str(ros_dir)
    env.setdefault(
        "RCUTILS_CONSOLE_OUTPUT_FORMAT",
        "{date_time_with_ms} [{severity}] [{name}] {message}",
    )
    env.setdefault("RCUTILS_COLORIZED_OUTPUT", "0")
    env.setdefault("PYTHONUNBUFFERED", "1")

    resolved_opt = (
        (opt_root or env.get("BXI_OPT_ROOT", "").strip()).rstrip("/")
        or DEFAULT_OPT_ROOT
    )

    # Workspace branch needs its own overlay sourced without clobbering DDS env.
    if selection.source != PRODUCTION_SOURCE and selection.setup_path is not None:
        bxi_pkg_setup = f"{resolved_opt}/bxi_ros2_pkg/setup.bash"
        # Preserve DDS variables exactly as inherited (including unset ROS_DOMAIN_ID).
        saved = {k: env[k] for k in _DDS_ENV_KEYS if k in env}
        restore_lines = []
        for k in _DDS_ENV_KEYS:
            if k in saved:
                restore_lines.append(f"export {k}={shlex.quote(saved[k])}")
            else:
                restore_lines.append(f"unset {k}")
        direct_argv = _resolve_direct_launch_argv(
            selection.setup_path.parent,
            selection.package_name,
            selection.launch_file,
        )
        if direct_argv is not None:
            exec_cmd = "exec " + " ".join(shlex.quote(arg) for arg in direct_argv)
        else:
            exec_cmd = (
                f"exec ros2 launch {shlex.quote(selection.package_name)} "
                f"{shlex.quote(selection.launch_file)}"
            )
        # Clear inherited /opt/bxi/bxi_controller_ros2 prefix variables so the temporary
        # workspace overlay resolves packages and Python modules ahead of production.
        setup_cmd = (
            f"set +u; "
            f"unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; "
            f"[ -r {shlex.quote(DEFAULT_ROS_SETUP)} ] && source {shlex.quote(DEFAULT_ROS_SETUP)}; "
            f"[ -r {shlex.quote(bxi_pkg_setup)} ] && source {shlex.quote(bxi_pkg_setup)}; "
            f"source {shlex.quote(str(selection.setup_path))} || exit 1; "
            f"{'; '.join(restore_lines)}; "
            f"set -u; "
            f"{exec_cmd}"
        )
        return ["bash", "-c", setup_cmd], env, log_path

    # Production uses the already-sourced environment directly without extra bash/launch hop.
    if selection.setup_path is not None:
        prod_root = selection.setup_path.parent
    else:
        env_prod_root = env.get("BXI_RL_CONTROLLER_ROOT", "").strip()
        prod_root = (
            Path(env_prod_root)
            if env_prod_root
            else Path(resolved_opt) / "bxi_controller_ros2"
        )
    direct_argv = _resolve_direct_launch_argv(
        prod_root,
        selection.package_name,
        selection.launch_file,
    )
    if direct_argv is not None:
        return direct_argv, env, log_path

    return ["ros2", "launch", selection.package_name, selection.launch_file], env, log_path


class RlLifecycleController:
    """Thread-safe supervisor turning RL worker start/stop into an atomic RPC."""

    def __init__(
        self,
        *,
        spawn_worker: Callable[[RlSelection], ManagedWorker] | None = None,
        selection_loader: Callable[[], RlSelection] | None = None,
        ota_active_check: Callable[[], bool] | None = None,
        on_status_changed: Callable[[dict[str, Any]], None] | None = None,
        start_timeout_sec: float = 25.0,
        stop_grace_sec: float = 17.0,
        default_launch: str = DEFAULT_LAUNCH_FILE,
        default_package: str | None = None,
        log_info: Callable[[str], None] | None = None,
        log_warn: Callable[[str], None] | None = None,
        log_error: Callable[[str], None] | None = None,
    ) -> None:
        self._default_launch = default_launch
        self._default_package = default_package
        self._selection_loader = selection_loader or (
            lambda: load_rl_selection(
                consume_override=True,
                default_launch=self._default_launch,
                default_package=self._default_package,
            )
        )
        self._spawn_worker = spawn_worker or self._default_spawn_worker
        self._ota_active_check = ota_active_check
        self._runtime_lock = None
        self._on_status_changed = on_status_changed or (lambda _s: None)
        self._start_timeout_sec = max(3.0, float(start_timeout_sec))
        self._stop_grace_sec = max(0.5, float(stop_grace_sec))
        self._log_info = log_info or (lambda _m: None)
        self._log_warn = log_warn or (lambda _m: None)
        self._log_error = log_error or (lambda _m: None)

        self._lock = threading.Lock()
        self._owner_changed = threading.Condition(self._lock)
        self._state = "idle"
        self._code = "ok"
        self._message = "RL 控制器待机中"
        self._source = PRODUCTION_SOURCE
        self._launch = default_launch
        self._workspace = ""
        self._active_owner = ""
        self._fault: dict[str, Any] | None = None
        self._generation = 0
        self._worker: ManagedWorker | None = None
        self._log_path: Path | None = None
        env_log_file = os.environ.get("BXI_LOG_FILE", "").strip()
        if env_log_file:
            candidate = Path(env_log_file)
            if _is_writable_log_file(candidate):
                self._log_path = candidate
        self._start_started_ns = 0

        self._worker_id = ""
        self._ready_owner = ""
        self._cancel_start_event = threading.Event()
        self._start_done_event = threading.Event()
        self._start_done_event.set()
        self._shutdown_requested = False

    @property
    def worker_log_path(self) -> Path | None:
        with self._lock:
            return self._log_path

    def _default_spawn_worker(self, selection: RlSelection) -> ManagedWorker:
        with self._lock:
            reuse_path = self._log_path
            generation = self._generation
        argv, env, log_path = build_worker_launch_spec(
            selection,
            reuse_log_path=reuse_path,
        )
        with self._lock:
            self._log_path = log_path
        env["BXI_RL_WORKER_ID"] = self._worker_id
        ws_part = f" workspace={selection.workspace_path}" if selection.workspace_path else ""
        exec_mode = "ros2_launch" if (
            argv[:2] == ["ros2", "launch"]
            or (argv[:2] == ["bash", "-c"] and "exec ros2 launch " in argv[2])
        ) else "direct"
        self._log_info(
            f"[RL] -------- 启动受管 Worker gen={generation} "
            f"package={selection.package_name} launch={selection.launch_file} "
            f"source={selection.source} mode={exec_mode}{ws_part} log_path={log_path or 'none'} --------"
        )
        return SubprocessManagedWorker(argv, env=env, log_path=log_path)

    def status_snapshot(self) -> dict[str, Any]:
        with self._lock:
            return self._build_status_locked()

    def _build_status_locked(self) -> dict[str, Any]:
        return {
            "state": self._state,
            "running": self._state == "running",
            "busy": self._state in ("starting", "stopping"),
            "code": self._code,
            "message": self._message,
            "source": self._source,
            "launch": self._launch,
            "workspace": self._workspace,
            "active_owner": self._active_owner,
            "pid": self._worker.pid if self._worker is not None else 0,
            "log_path": str(self._log_path) if self._log_path is not None else "",
            "fault": self._fault,
            "generation": self._generation,
            "ts_ms": int(time.time() * 1000),
        }

    def _emit_status(self, snapshot: dict[str, Any]) -> None:
        try:
            self._on_status_changed(snapshot)
        except Exception as exc:
            self._log_warn(f"[RL] 发布运行状态回调异常 err={exc}")

    def on_control_owner(self, owner_id: str) -> None:
        cleaned = (owner_id or "").strip()
        snap = None
        with self._lock:
            if cleaned != self._active_owner:
                self._active_owner = cleaned
                self._owner_changed.notify_all()
                snap = self._build_status_locked()
        if snap is not None:
            self._emit_status(snap)

    def on_worker_ready(self, worker_id: str, owner: str) -> None:
        with self._lock:
            if self._state == "starting" and worker_id == self._worker_id:
                self._ready_owner = owner

    def _owner_held_locked(self) -> bool:
        # Step 1 acquires ownership before the first motor frame. Older workspace
        # workers may not include the launch id, so wait for explicit release too.
        if not self._active_owner:
            return False
        return (not self._ready_owner or self._active_owner == self._ready_owner
                or self._active_owner.endswith(":" + self._worker_id))

    def _clear_worker_locked(self) -> None:
        if self._worker is not None:
            self._worker.close()
            self._worker = None
        if self._runtime_lock is not None:
            self._runtime_lock.close()
            self._runtime_lock = None

    def on_diagnostic_event(self, fault: dict[str, Any], published_ns: int) -> None:
        code = fault.get("code")
        if not isinstance(code, int) or not is_blocking_diagnostic_code(code):
            return
        with self._lock:
            if self._state not in ("starting", "running"):
                return
            if self._start_started_ns and published_ns and published_ns < self._start_started_ns:
                return
            self._fault = dict(fault)
            if self._state == "running":
                self._runtime_diagnostic_fault = True

    def set_active(self, enable: bool) -> dict[str, Any]:
        if enable:
            return self._start()
        return self._stop(reason="service_request")

    def _start(self) -> dict[str, Any]:
        with self._lock:
            if self._shutdown_requested:
                return {
                    "success": False,
                    "code": "rl.shutting_down",
                    "state": self._state,
                    "message": "RL 管理服务正在退出",
                    "fault": None,
                    "generation": self._generation,
                }
            if self._state == "running" and self._worker is not None and self._worker.poll() is None:
                return {
                    "success": True,
                    "code": "ok",
                    "state": "running",
                    "message": "RL 控制器已在运行",
                    "source": self._source,
                    "launch": self._launch,
                    "pid": self._worker.pid,
                    "fault": None,
                    "generation": self._generation,
                }
            if self._state in ("starting", "stopping") or self._worker is not None:
                return {
                    "success": False,
                    "code": "rl.busy",
                    "state": self._state,
                    "message": f"RL 控制器当前正处于 {self._state} 状态，请稍后重试",
                    "fault": self._fault,
                    "generation": self._generation,
                }
            if self._active_owner and self._worker is None:
                owner = self._active_owner
                self._log_warn(
                    f"[RL] 拒绝启动 RL 控制器，硬件控制权已被外部程序占用 active_owner={owner}"
                )
                return {
                    "success": False,
                    "code": "rl.locked_by_other",
                    "state": "idle",
                    "active_owner": owner,
                    "message": f"硬件控制权已被其他程序占用 ({owner})",
                    "fault": None,
                    "generation": self._generation,
                }

            try:
                if self._ota_active_check is None:
                    self._runtime_lock = acquire_runtime_lock()
                elif self._ota_active_check():
                    raise BlockingIOError
            except OSError as exc:
                busy = isinstance(exc, BlockingIOError)
                self._log_warn(f"[RL] 无法获取 OTA 互斥锁，拒绝启动 err={exc}")
                return {
                    "success": False, "state": self._state, "generation": self._generation,
                    "code": "ota.task_running" if busy else "rl.lock_unavailable",
                    "message": "系统正在升级或准备重启" if busy else "无法检查 OTA 互斥锁",
                    "fault": None,
                }
            selection = self._selection_loader()
            self._generation += 1
            generation = self._generation
            self._state = "starting"
            self._code = "starting"
            self._message = "正在并行上电并加载 RL 控制器"
            self._source = selection.source
            self._launch = selection.launch_file
            self._workspace = str(selection.workspace_path) if selection.workspace_path else ""
            self._fault = None
            self._runtime_diagnostic_fault = False
            self._start_started_ns = time.time_ns()
            self._worker_id = uuid.uuid4().hex
            self._ready_owner = ""
            self._cancel_start_event.clear()
            self._start_done_event = threading.Event()
            snap = self._build_status_locked()

        self._emit_status(snap)
        self._log_info(
            f"[RL] 收到启动请求，拉起受管控制器 source={selection.source} "
            f"launch={selection.launch_file} gen={generation}"
        )

        worker = None
        rc = None
        try:
            if not self._cancel_start_event.is_set():
                worker = self._spawn_worker(selection)
            with self._lock:
                self._worker = worker
                snap = self._build_status_locked()
            self._emit_status(snap)
            deadline = time.monotonic() + self._start_timeout_sec
            while True:
                # Stop and readiness commit under the same lock. Never wait for process exit here.
                with self._lock:
                    rc = worker.poll() if worker is not None else None
                    if self._cancel_start_event.is_set() or self._shutdown_requested:
                        code, message = "rl.start_cancelled", "RL 启动已取消"
                    elif self._fault is not None:
                        code, message = "robot.startup.diagnostic", "硬件诊断阻断启动"
                    elif rc is not None:
                        code, message = "rl.worker_exited", f"RL 控制器提前退出 (exit_code={rc})"
                    elif time.monotonic() >= deadline:
                        code, message = "robot.startup.timeout", "机器人启动超时"
                    elif self._ready_owner and self._ready_owner == self._active_owner:
                        self._state = "running"
                        self._code = "ok"
                        self._message = "RL 控制器已就绪"
                        self._start_done_event.set()
                        snap = self._build_status_locked()
                        code = "ok"
                    else:
                        code = ""
                if code:
                    break
                self._cancel_start_event.wait(0.05)
        except Exception as exc:
            code, message = "robot.startup.cmd_failed", f"拉起 RL 控制器失败: {exc}"

        if code == "ok":
            self._emit_status(snap)
            return {"success": True, **snap}

        clean = worker is None or self._terminate_worker(worker, reason=code)
        with self._lock:
            clean = clean and (worker is None or not self._owner_held_locked())
            if clean:
                self._clear_worker_locked()
            else:
                code, message = "robot.stop.cmd_failed", "无法确认控制器退出并释锁，禁止重复启动"
            self._state = "idle" if code == "rl.start_cancelled" else "fault"
            self._code = code
            self._message = message
            self._start_done_event.set()
            snap = self._build_status_locked()
        self._emit_status(snap)
        self._log_warn(f"[RL] 启动中止 code={code} detail={message}")
        return {"success": False, **snap, "exit_code": rc}

    def _stop(self, *, reason: str) -> dict[str, Any]:
        wait_for_start = None
        worker: ManagedWorker | None = None
        with self._lock:
            if self._state == "starting":
                self._cancel_start_event.set()
                wait_for_start = self._start_done_event
            elif self._state == "idle" and self._worker is None:
                return {"success": True, **self._build_status_locked(), "code": "ok"}
            elif self._state == "stopping":
                return {
                    "success": False,
                    "code": "rl.busy",
                    "state": "stopping",
                    "message": "RL 控制器正在停止中",
                    "fault": None,
                    "generation": self._generation,
                }
            else:
                self._state = "stopping"
                self._code = "stopping"
                self._message = "正在优雅停止 RL 控制器并下电释锁"
                worker = self._worker
                snap = self._build_status_locked()

        if wait_for_start is not None:
            self._log_info(f"[RL] 正在取消启动 reason={reason}")
            wait_for_start.wait(timeout=self._stop_grace_sec + 5.0)
            snap = self.status_snapshot()
            if snap["state"] == "idle":
                return {**snap, "success": True, "code": "ok", "message": "已取消启动"}
            return {**snap, "success": False}

        self._emit_status(snap)
        clean = worker is None or self._terminate_worker(worker, reason=reason)
        with self._lock:
            clean = clean and (worker is None or not self._owner_held_locked())
            if clean:
                self._clear_worker_locked()
                self._state = "idle"
                self._code = "ok"
                self._message = "RL 控制器已停止"
                self._fault = None
            else:
                self._state = "fault"
                self._code = "robot.stop.cmd_failed"
                self._message = "未能确认控制器退出并释放硬件锁"
            snap = self._build_status_locked()
        self._emit_status(snap)
        return {"success": clean, **snap}

    def poll_health(self) -> None:
        """Detect unexpected worker crashes or runtime blocking diagnostics while running."""
        snap = None
        exited_rc = None
        exited_pid = 0
        runtime_fault = None
        with self._lock:
            if self._state == "running" and getattr(self, "_runtime_diagnostic_fault", False):
                self._runtime_diagnostic_fault = False
                runtime_fault = dict(self._fault) if self._fault is not None else {}
        if runtime_fault is not None:
            fault_code = runtime_fault.get("code")
            self._log_error(
                f"[RL] 运行期收到硬件致命阻断诊断，主动停止控制器并释锁 diag_code={fault_code}"
            )
            self._stop(reason="runtime_diagnostic_fault")
            with self._lock:
                self._fault = runtime_fault
                self._state = "fault"
                self._code = "robot.runtime.diagnostic"
                self._message = "运行期硬件诊断阻断，已安全停机"
                snap = self._build_status_locked()
            self._emit_status(snap)
            return

        with self._lock:
            if self._state in ("running", "fault") and self._worker is not None:
                rc = self._worker.poll()
                if rc is not None:
                    exited_rc = rc
                    exited_pid = self._worker.pid
                    if self._owner_held_locked():
                        if self._state == "fault":
                            return
                        self._state = "fault"
                        self._code = "rl.unexpected_exit"
                        self._message = "控制器已退出，等待硬件释锁"
                    else:
                        self._clear_worker_locked()
                        self._state = "fault" if rc != 0 else "idle"
                        self._code = "rl.unexpected_exit" if rc != 0 else "ok"
                        self._message = f"RL 控制器退出 (exit_code={rc})"
                    snap = self._build_status_locked()
        if snap is not None:
            if exited_rc or snap["state"] == "fault":
                self._log_error(
                    f"[RL] 受管控制器运行中意外退出 pid={exited_pid} rc={exited_rc}"
                )
            else:
                self._log_info(f"[RL] 受管控制器已正常退出 pid={exited_pid}")
            self._emit_status(snap)

    def shutdown(self) -> None:
        with self._lock:
            self._shutdown_requested = True
            self._cancel_start_event.set()
        self._stop(reason="manager_shutdown")

    def _terminate_worker(self, worker: ManagedWorker, *, reason: str) -> bool:
        if not self._stop_process(worker, reason):
            return False
        with self._owner_changed:
            return self._owner_changed.wait_for(
                lambda: not self._owner_held_locked(),
                timeout=0.5,
            )

    def _stop_process(self, worker: ManagedWorker, reason: str) -> bool:
        try:
            if worker.poll() is not None:
                return True
            worker.send_signal(signal.SIGINT)
            try:
                worker.wait(timeout=self._stop_grace_sec)
                return True
            except subprocess.TimeoutExpired:
                pass

            self._log_warn(
                f"[RL] 受管控制器 SIGINT 未退出，升级 SIGTERM pid={worker.pid} reason={reason}"
            )
            worker.send_signal(signal.SIGTERM)
            try:
                worker.wait(timeout=2.0)
                return True
            except subprocess.TimeoutExpired:
                pass

            self._log_error(
                f"[RL] 受管控制器 SIGTERM 未退出，兜底 SIGKILL pid={worker.pid} reason={reason}"
            )
            if hasattr(signal, "SIGKILL"):
                worker.send_signal(signal.SIGKILL)
            else:
                worker.send_signal(signal.SIGTERM)
            try:
                worker.wait(timeout=2.0)
                return True
            except subprocess.TimeoutExpired:
                return worker.poll() is not None
        except OSError as exc:
            self._log_error(f"[RL] 停止控制器失败 pid={worker.pid} err={exc}")
            return worker.poll() is not None


def encode_json_payload(payload: dict[str, Any]) -> str:
    return json.dumps(payload, ensure_ascii=False, separators=(",", ":"))


__all__ = [
    "DEFAULT_LAUNCH_FILE",
    "DEFAULT_OVERRIDE_FILE",
    "PRODUCTION_SOURCE",
    "WORKSPACE_ONCE_SOURCE",
    "ManagedWorker",
    "RlLifecycleController",
    "RlSelection",
    "SubprocessManagedWorker",
    "build_worker_launch_spec",
    "encode_json_payload",
    "is_blocking_diagnostic_code",
    "is_valid_diagnostic_code",
    "load_rl_selection",
    "prepare_worker_log_paths",
]
