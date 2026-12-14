"""Functional tests for Mod API 4.0 loader, placeholders, schema, profiles and requirements."""

from __future__ import annotations

import os
from pathlib import Path
import socket
import sys
from typing import Any

import pytest
import yaml

from bxi_example_py_elf3.framework.mod_api.mod import StateBuildContext
from bxi_example_py_elf3.framework.mod_api_version import MOD_API_VERSION
from bxi_example_py_elf3.framework.runtime import _schema
from bxi_example_py_elf3.framework.runtime import mod_placeholders
from bxi_example_py_elf3.framework.runtime.mod_loader import (
    load_mod_runtime,
    load_process_node_spec,
)
from bxi_example_py_elf3.framework.runtime.mod_placeholders import (
    PRESET_PLACEHOLDER_PROVIDERS,
    expand_mod_placeholders,
)
from bxi_example_py_elf3.framework.runtime.runtime_profiles import (
    ResolvedRuntime,
    RuntimeCandidate,
    read_runtime_profiles,
    resolve_runtime_profile,
)
from bxi_example_py_elf3.framework.runtime.runtime_requirements import (
    check_runtime_requirements,
    read_runtime_requirements,
    runtime_platform_tag,
    runtime_python_tag,
    vendor_library_paths,
    vendor_python_paths,
)


# ---------------------------------------------------------------------------
# Reusable temporary Mod factory helpers
# ---------------------------------------------------------------------------


def _default_manifest(mod_id: str, **overrides: Any) -> dict[str, Any]:
    manifest: dict[str, Any] = {
        "schema": 1,
        "id": mod_id,
        "name": f"Test {mod_id}",
        "version": "1.0.0",
        "api": f">={MOD_API_VERSION},<5.0",
        "enable": True,
        "entrypoint": None,
        "visibility": "public",
        "requires": [],
        "conflicts": [],
        "python_exports": [],
        "runtime_requirements": {"python": [], "ros": [], "system": []},
    }
    manifest.update(overrides)
    return manifest


def _write_mod(
    root: Path,
    mod_id: str,
    *,
    dirname: str | None = None,
    manifest_overrides: dict[str, Any] | None = None,
    raw_manifest: dict[str, Any] | None = None,
    files: dict[str, str | bytes] | None = None,
    executables: set[str] | None = None,
) -> Path:
    mod_dir = root / (dirname if dirname is not None else mod_id.replace(".", "_"))
    mod_dir.mkdir(parents=True, exist_ok=True)
    manifest = (
        raw_manifest
        if raw_manifest is not None
        else _default_manifest(mod_id, **(manifest_overrides or {}))
    )
    (mod_dir / "mod.yaml").write_text(
        yaml.safe_dump(manifest, sort_keys=False),
        encoding="utf-8",
    )
    executable_set = executables or set()
    for rel_path, content in (files or {}).items():
        target = mod_dir / rel_path
        target.parent.mkdir(parents=True, exist_ok=True)
        if isinstance(content, bytes):
            target.write_bytes(content)
        else:
            target.write_text(content, encoding="utf-8")
        if rel_path in executable_set:
            target.chmod(0o755)
    return mod_dir


_SIMPLE_STATE_MODULE = """
from dataclasses import dataclass
from bxi_example_py_elf3.framework.mod_api.state import RobotControlState


class SimpleState(RobotControlState):
    def on_update(self, ctx, dt):
        return None


class ParamState(RobotControlState):
    @dataclass
    class Params:
        gain: float = 1.5
        label_tag: str = "default"

    def __init__(self, name: str, state_id: int, params: Params):
        super().__init__(name, state_id)
        self.params = params

    def on_update(self, ctx, dt):
        return None
""".lstrip()


def _base_config(initial_state: str, **extra: Any) -> dict[str, Any]:
    cfg: dict[str, Any] = {
        "initial_state": initial_state,
        "mod_paths": ["/should/be/stripped"],
    }
    cfg.update(extra)
    return cfg


def _make_executable_python_wrapper(path: Path) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(f"#!/bin/sh\nexec {sys.executable} \"$@\"\n", encoding="utf-8")
    path.chmod(0o755)
    return path


# ---------------------------------------------------------------------------
# 1. _schema.py tests
# ---------------------------------------------------------------------------


class _FakeLogger:
    def __init__(self) -> None:
        self.records: list[tuple[str, str]] = []

    def debug(self, msg: str) -> None:
        self.records.append(("debug", msg))

    def info(self, msg: str) -> None:
        self.records.append(("info", msg))

    def warning(self, msg: str) -> None:
        self.records.append(("warning", msg))

    def error(self, msg: str) -> None:
        self.records.append(("error", msg))


def test_schema_as_mapping_and_as_string_list_and_log_at() -> None:
    assert _schema.as_mapping(None, "ctx") == {}
    assert _schema.as_mapping({"a": 1}, "ctx") == {"a": 1}

    with pytest.raises(ValueError, match="ctx must be a string-keyed map"):
        _schema.as_mapping(None, "ctx", allow_none=False)
    with pytest.raises(ValueError, match="ctx must be a string-keyed map"):
        _schema.as_mapping([1, 2], "ctx")
    with pytest.raises(ValueError, match="ctx must be a string-keyed map"):
        _schema.as_mapping({1: "bad"}, "ctx")

    assert _schema.as_string_list(["a", "b"], "items") == ("a", "b")
    with pytest.raises(ValueError, match="items must be a list"):
        _schema.as_string_list("not-a-list", "items")
    with pytest.raises(ValueError, match="items must be a list"):
        _schema.as_string_list(b"bytes", "items")
    with pytest.raises(ValueError, match=r"items\[1\] must be a string"):
        _schema.as_string_list(["ok", 42], "items")

    assert _schema.log_at(None, "info", "ignored") is False
    logger = _FakeLogger()
    assert _schema.log_at(logger, "debug", "dbg") is True
    assert _schema.log_at(logger, "info", "hello") is True
    assert _schema.log_at(logger, "warning", "warn") is True
    assert _schema.log_at(logger, "error", "err") is True
    assert _schema.log_at(logger, "trace", "unknown") is False
    assert logger.records == [
        ("debug", "dbg"),
        ("info", "hello"),
        ("warning", "warn"),
        ("error", "err"),
    ]


# ---------------------------------------------------------------------------
# 2. mod_placeholders.py tests
# ---------------------------------------------------------------------------


def test_expand_mod_placeholders_all_presets_escaping_and_non_bxi() -> None:
    payload = {
        "${bxi.system.name}": "keys-stay-literal",
        "system": "${bxi.system.name}/${bxi.system.release}/${bxi.system.machine}",
        "host": "${bxi.system.hostname}@${bxi.system.ip}",
        "runtime": "${bxi.python.version}|${bxi.runtime.platform}|${bxi.runtime.python_tag}",
        "repeated": "${bxi.runtime.platform}-${bxi.runtime.platform}",
        "escaped": "$${bxi.system.name}",
        "untouched": ["${HOME}", "$(uname)", 123, True, None],
    }
    expanded = expand_mod_placeholders(payload, context="test.yaml")
    assert isinstance(expanded, dict)
    assert "${bxi.system.name}" in expanded
    assert expanded["${bxi.system.name}"] == "keys-stay-literal"
    assert expanded["escaped"] == "${bxi.system.name}"
    assert expanded["untouched"] == ["${HOME}", "$(uname)", 123, True, None]
    assert runtime_platform_tag() in expanded["runtime"]
    assert runtime_python_tag() in expanded["runtime"]
    assert expanded["repeated"] == f"{runtime_platform_tag()}-{runtime_platform_tag()}"
    assert "@" in expanded["host"] and len(expanded["host"].split("@")[1]) >= 7


def test_expand_mod_placeholders_errors_and_ipv4_fallbacks(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    with pytest.raises(ValueError, match="unknown Mod placeholder"):
        expand_mod_placeholders({"bad": "${bxi.nonexistent}"}, context="bad.yaml")

    # Provider error & wrong return type exercised through public expand_mod_placeholders()
    def _boom() -> str:
        raise RuntimeError("boom")

    monkeypatch.setattr(
        mod_placeholders,
        "PRESET_PLACEHOLDER_PROVIDERS",
        {
            **dict(PRESET_PLACEHOLDER_PROVIDERS),
            "bxi.fail": _boom,
            "bxi.wrong": lambda: 123,
        },
    )
    with pytest.raises(ValueError, match="could not resolve Mod placeholder"):
        expand_mod_placeholders({"v": "${bxi.fail}"}, context="ctx")
    with pytest.raises(TypeError, match="expected str"):
        expand_mod_placeholders({"v": "${bxi.wrong}"}, context="ctx")

    # Fallback paths for ${bxi.system.ip} when UDP route probe fails
    class _FailingSocket:
        def __enter__(self) -> "_FailingSocket":
            return self

        def __exit__(self, *args: object) -> None:
            return None

        def connect(self, addr: object) -> None:
            raise OSError("no route")

    monkeypatch.setattr(socket, "socket", lambda *a, **kw: _FailingSocket())
    monkeypatch.setattr(
        socket,
        "getaddrinfo",
        lambda *a, **kw: [
            (socket.AF_INET, socket.SOCK_DGRAM, 0, "", ("127.0.0.1", 0)),
            (socket.AF_INET, socket.SOCK_DGRAM, 0, "", ("10.20.30.40", 0)),
        ],
    )
    assert expand_mod_placeholders({"ip": "${bxi.system.ip}"}, context="net") == {
        "ip": "10.20.30.40"
    }

    def _fail_addrinfo(*a: object, **kw: object) -> list[object]:
        raise OSError("dns failed")

    monkeypatch.setattr(socket, "getaddrinfo", _fail_addrinfo)
    assert expand_mod_placeholders({"ip": "${bxi.system.ip}"}, context="net") == {
        "ip": "127.0.0.1"
    }


# ---------------------------------------------------------------------------
# 3. runtime_profiles.py tests
# ---------------------------------------------------------------------------


def test_read_runtime_profiles_valid_and_invalid_schemas() -> None:
    parsed = read_runtime_profiles(
        {
            "host_only": {"mode": "host"},
            "vendor_iso": {"mode": "vendor", "isolated": True},
            "chain.v1": {
                "candidates": [
                    {
                        "mode": "portable",
                        "root": "runtimes/{platform}",
                        "python": "python/bin/python3",
                        "executable_paths": ["bin"],
                        "library_paths": ["lib"],
                        "isolated": True,
                    },
                    {"mode": "vendor"},
                    {"mode": "host"},
                ]
            },
        },
        "runtime_profiles",
    )
    assert parsed["host_only"].candidates == (RuntimeCandidate(mode="host"),)
    assert parsed["vendor_iso"].candidates == (
        RuntimeCandidate(mode="vendor", isolated=True),
    )
    assert len(parsed["chain.v1"].candidates) == 3

    bad_cases = [
        ({"1bad": {"mode": "host"}}, "invalid profile name"),
        (
            {"p": {"candidates": [{"mode": "host"}], "mode": "host"}},
            "cannot combine candidates",
        ),
        ({"p": {"candidates": "nope"}}, "candidates must be a list"),
        ({"p": {"candidates": []}}, "candidates must not be empty"),
        ({"p": {"mode": "host", "extra": 1}}, "unknown fields"),
        ({"p": {"mode": "docker"}}, "must be 'host', 'vendor' or 'portable'"),
        ({"p": {"mode": "portable"}}, "root is required"),
        ({"p": {"mode": "portable", "root": "rt", "python": ""}}, "non-empty relative"),
        ({"p": {"mode": "host", "root": "rt"}}, "only valid for portable"),
        (
            {"p": {"mode": "vendor", "executable_paths": ["bin"]}},
            "only valid for portable",
        ),
        ({"p": {"mode": "host", "isolated": "yes"}}, "isolated must be a boolean"),
        (
            {"p": {"mode": "portable", "root": "rt", "executable_paths": "bin"}},
            "must be a list",
        ),
        (
            {"p": {"mode": "portable", "root": "rt", "executable_paths": [""]}},
            "non-empty string",
        ),
        (
            {"p": {"mode": "portable", "root": "rt", "library_paths": ["../escape"]}},
            "safe relative path",
        ),
    ]
    for raw, pattern in bad_cases:
        with pytest.raises(ValueError, match=pattern):
            read_runtime_profiles(raw, "runtime_profiles")


def test_resolve_runtime_profile_fallback_portable_corruption_and_env(
    tmp_path: Path,
) -> None:
    mod_root = tmp_path / "mod_a"
    mod_root.mkdir()

    # profile_name=None -> host when no vendor, legacy-vendor when vendor exists
    sel_host = resolve_runtime_profile({}, None, mod_root, context="node")
    assert sel_host.runtime is not None and sel_host.runtime.mode == "host"

    (mod_root / "vendor" / "python" / "common").mkdir(parents=True)
    sel_legacy = resolve_runtime_profile({}, None, mod_root, context="node")
    assert sel_legacy.runtime is not None
    assert sel_legacy.runtime.name == "legacy-vendor"
    assert sel_legacy.runtime.mode == "vendor"

    with pytest.raises(ValueError, match="unknown runtime profile"):
        resolve_runtime_profile({}, "missing", mod_root, context="node")

    # Multi-candidate fallback: portable missing -> vendor present
    profiles = read_runtime_profiles(
        {
            "fallback": {
                "candidates": [
                    {"mode": "portable", "root": "runtimes/{platform}-{python_tag}"},
                    {"mode": "vendor", "isolated": False},
                    {"mode": "host"},
                ]
            },
            "portable_only": {
                "mode": "portable",
                "root": "runtimes/{platform}",
                "python": "python/bin/python3",
            },
            "host_fallback": {
                "candidates": [
                    {"mode": "vendor"},
                    {"mode": "host"},
                ]
            },
            "bad_template": {"mode": "portable", "root": "runtimes/{unknown_tag}"},
            "bad_root_path": {"mode": "portable", "root": "../outside"},
        },
        "runtime_profiles",
    )

    sel_fb = resolve_runtime_profile(profiles, "fallback", mod_root, context="node")
    assert sel_fb.runtime is not None and sel_fb.runtime.mode == "vendor"
    assert len(sel_fb.warnings) == 1

    # No vendor dirs -> vendor skipped -> host chosen
    empty_mod = tmp_path / "empty_mod"
    empty_mod.mkdir()
    sel_hf = resolve_runtime_profile(
        profiles, "host_fallback", empty_mod, context="node"
    )
    assert sel_hf.runtime is not None and sel_hf.runtime.mode == "host"
    assert "skipped vendor" in sel_hf.warnings[0]

    # All candidates unavailable
    sel_unavail = resolve_runtime_profile(
        profiles, "portable_only", empty_mod, context="node"
    )
    assert sel_unavail.runtime is None
    assert sel_unavail.error is not None and "unavailable" in sel_unavail.error

    # Invalid template and unsafe path
    with pytest.raises(ValueError, match="invalid runtime path template"):
        resolve_runtime_profile(profiles, "bad_template", empty_mod, context="node")
    with pytest.raises(ValueError, match="safe relative path"):
        resolve_runtime_profile(profiles, "bad_root_path", empty_mod, context="node")

    # Portable root exists as file (corruption -> hard error, no host fallback)
    file_mod = tmp_path / "file_mod"
    (file_mod / "runtimes").mkdir(parents=True)
    (file_mod / "runtimes" / runtime_platform_tag()).write_text("not a dir", encoding="utf-8")
    sel_file = resolve_runtime_profile(
        profiles, "portable_only", file_mod, context="node"
    )
    assert sel_file.runtime is None
    assert sel_file.error is not None and "not a directory" in sel_file.error

    # Valid portable root with executable python wrapper, default bin/lib and explicit dirs
    rt_root = empty_mod / "runtimes" / runtime_platform_tag()
    py_exe = _make_executable_python_wrapper(rt_root / "python" / "bin" / "python3")
    (rt_root / "bin").mkdir(parents=True)
    (rt_root / "lib").mkdir(parents=True)
    (rt_root / "python" / "lib").mkdir(parents=True)
    sel_ok = resolve_runtime_profile(
        profiles, "portable_only", empty_mod, context="node"
    )
    assert sel_ok.runtime is not None
    assert sel_ok.runtime.mode == "portable"
    assert sel_ok.runtime.python_executable == py_exe.resolve()
    assert sel_ok.runtime.python_home == (rt_root / "python").resolve()
    assert (rt_root / "bin").resolve() in sel_ok.runtime.executable_paths
    assert (rt_root / "lib").resolve() in sel_ok.runtime.library_paths

    # Apply environment (isolated=True and isolated=False)
    env: dict[str, str] = {
        "PYTHONHOME": "/old/home",
        "PYTHONPATH": "/old/path",
        "PYTHONEXECUTABLE": "/old/py",
        "__PYVENV_LAUNCHER__": "/old/launcher",
        "PATH": "/usr/bin",
        "LD_LIBRARY_PATH": "/usr/lib",
    }
    sel_ok.runtime.apply_environment(env)
    assert env["PYTHONNOUSERSITE"] == "1"
    assert "PYTHONEXECUTABLE" not in env
    assert "__PYVENV_LAUNCHER__" not in env
    assert env["BXI_RUNTIME_MODE"] == "portable"
    assert env["BXI_RUNTIME_ROOT"] == str(rt_root.resolve())
    assert env["BXI_PYTHON_EXECUTABLE"] == str(py_exe.resolve())
    assert env["PYTHONHOME"] == str((rt_root / "python").resolve())
    assert str((rt_root / "bin").resolve()) in env["PATH"]
    assert str((rt_root / "lib").resolve()) in env["LD_LIBRARY_PATH"]

    # Non-isolated host runtime clears BXI_RUNTIME_ROOT/BXI_PYTHON_EXECUTABLE
    host_rt = ResolvedRuntime(name="host", mode="host")
    host_rt.apply_environment(env)
    assert "BXI_RUNTIME_ROOT" not in env
    assert "BXI_PYTHON_EXECUTABLE" not in env

    # Non-executable python -> hard error
    py_exe.chmod(0o644)
    sel_nonexec = resolve_runtime_profile(
        profiles, "portable_only", empty_mod, context="node"
    )
    assert sel_nonexec.runtime is None
    assert sel_nonexec.error is not None and "not executable" in sel_nonexec.error

    # Explicit missing executable_paths directory & symlink escape
    explicit_profiles = read_runtime_profiles(
        {
            "missing_dir": {
                "mode": "portable",
                "root": f"runtimes/{runtime_platform_tag()}",
                "executable_paths": ["does_not_exist"],
            },
            "explicit_ok": {
                "mode": "portable",
                "root": f"runtimes/{runtime_platform_tag()}",
                "executable_paths": ["bin"],
                "library_paths": ["lib"],
            },
        },
        "runtime_profiles",
    )
    sel_missing_dir = resolve_runtime_profile(
        explicit_profiles, "missing_dir", empty_mod, context="node"
    )
    assert sel_missing_dir.runtime is None
    assert "directory does not exist" in (sel_missing_dir.error or "")

    sel_exp_ok = resolve_runtime_profile(
        explicit_profiles, "explicit_ok", empty_mod, context="node"
    )
    assert sel_exp_ok.runtime is not None
    assert sel_exp_ok.runtime.executable_paths == ((rt_root / "bin").resolve(),)

    # Symlink escaping mod root
    outside = tmp_path / "outside_dir"
    outside.mkdir()
    escape_link = empty_mod / "escape_rt"
    escape_link.symlink_to(outside)
    esc_profiles = read_runtime_profiles(
        {"esc": {"mode": "portable", "root": "escape_rt"}},
        "runtime_profiles",
    )
    with pytest.raises(ValueError, match="escapes its runtime root"):
        resolve_runtime_profile(esc_profiles, "esc", empty_mod, context="node")


# ---------------------------------------------------------------------------
# 4. runtime_requirements.py tests
# ---------------------------------------------------------------------------


def test_read_runtime_requirements_valid_and_errors() -> None:
    reqs = read_runtime_requirements(
        {
            "python": [{"import": "json"}, {"import": "pkg.sub"}],
            "ros": [{"package": "rclpy"}],
            "system": [{"library": "c"}],
        },
        "runtime_requirements",
    )
    assert len(reqs.python) == 2
    assert reqs.ros[0].package == "rclpy"
    assert reqs.system[0].library == "c"

    bad_cases = [
        ({"python": [], "ros": []}, "missing fields"),
        ({"python": [], "ros": [], "system": [], "gpu": []}, "unknown fields"),
        ({"python": "json", "ros": [], "system": []}, "must be a list"),
        (
            {"python": [{"import": "json", "extra": 1}], "ros": [], "system": []},
            "must contain only",
        ),
        ({"python": [{"import": "123bad"}], "ros": [], "system": []}, "is invalid"),
        (
            {"python": [{"import": "json"}, {"import": "json"}], "ros": [], "system": []},
            "contains duplicate",
        ),
        ({"python": [], "ros": [{"package": "BadPkg"}], "system": []}, "is invalid"),
        ({"python": [], "ros": [], "system": [{"library": "/abs"}]}, "is invalid"),
    ]
    for raw, pattern in bad_cases:
        with pytest.raises(ValueError, match=pattern):
            read_runtime_requirements(raw, "runtime_requirements")


def test_check_runtime_requirements_vendor_host_ros_and_system(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    mod_root = tmp_path / "req_mod"
    py_tag = runtime_python_tag()
    plat_tag = runtime_platform_tag()

    # Build real vendor/python/<tag> with a private shared lib beside extension,
    # vendor/python/common, incompatible python target, legacy flat vendor python,
    # vendor/lib/<platform> and incompatible vendor/lib target.
    tag_dir = mod_root / "vendor" / "python" / py_tag
    (tag_dir / "vpkg" / "nested").mkdir(parents=True)
    (tag_dir / "vpkg" / "__init__.py").write_text("VALUE = 42\n", encoding="utf-8")
    (tag_dir / "vpkg" / "nested" / "libpriv.so.1").write_bytes(b"ELF")

    common_dir = mod_root / "vendor" / "python" / "common"
    common_dir.mkdir(parents=True)
    (common_dir / "broken_vmod.py").write_text(
        "raise RuntimeError('broken vendor import')\n",
        encoding="utf-8",
    )

    incompat_py = mod_root / "vendor" / "python" / "fakeos_arm64-cpython-399"
    incompat_py.mkdir(parents=True)
    (incompat_py / "only_other_target.py").write_text("X = 1\n", encoding="utf-8")

    # Legacy flat vendor python module
    (mod_root / "vendor" / "python" / "only_other_target.py").write_text(
        "X = 2\n", encoding="utf-8"
    )

    # Vendor system libs (compatible + incompatible)
    lib_dir = mod_root / "vendor" / "lib" / plat_tag
    lib_dir.mkdir(parents=True)
    (lib_dir / "libcustom_vend.so.2").write_bytes(b"ELF")
    incompat_lib = mod_root / "vendor" / "lib" / "other_arch_xyz"
    incompat_lib.mkdir(parents=True)
    (incompat_lib / "libother_plat.so").write_bytes(b"ELF")

    # Verify vendor_python_paths & vendor_library_paths ordering (private libs first)
    vpy = vendor_python_paths(mod_root)
    assert vpy == (tag_dir.resolve(), common_dir.resolve())
    vlib = vendor_library_paths(mod_root)
    assert vlib[0] == (tag_dir / "vpkg" / "nested").resolve()
    assert vlib[-1] == lib_dir.resolve()

    # 1) All satisfied: bundled python + host python + real ROS pkg + vendor system lib + host LD_LIBRARY_PATH lib
    host_lib_dir = tmp_path / "host_ld"
    host_lib_dir.mkdir()
    (host_lib_dir / "libhost_extra.so").write_bytes(b"ELF")
    monkeypatch.setenv(
        "LD_LIBRARY_PATH",
        f"{host_lib_dir}{os.pathsep}{os.environ.get('LD_LIBRARY_PATH', '')}",
    )

    reqs_ok = read_runtime_requirements(
        {
            "python": [{"import": "vpkg"}, {"import": "json"}],
            "ros": [{"package": "rclpy"}],
            "system": [{"library": "custom_vend"}, {"library": "host_extra"}],
        },
        "reqs",
    )
    report_ok = check_runtime_requirements(reqs_ok, mod_root)
    assert report_ok.available is True
    assert report_ok.uses_vendor is True
    assert report_ok.vendor_python is True
    assert (lib_dir / "libcustom_vend.so.2").resolve() in report_ok.vendor_libraries

    # 2) Explicit python_executable mode (success + failure)
    report_exe = check_runtime_requirements(
        read_runtime_requirements(
            {
                "python": [{"import": "vpkg"}, {"import": "definitely_missing_xyz_99"}],
                "ros": [],
                "system": [],
            },
            "reqs",
        ),
        mod_root,
        python_executable=Path(sys.executable),
    )
    assert report_exe.available is False
    assert any("definitely_missing_xyz_99" in err for err in report_exe.errors)
    assert report_exe.vendor_python is True

    # 3) Missing / broken / incompatible target warnings
    reqs_bad = read_runtime_requirements(
        {
            "python": [
                {"import": "broken_vmod"},
                {"import": "only_other_target"},
            ],
            "ros": [{"package": "no_such_ros_pkg_xyz"}],
            "system": [{"library": "other_plat"}],
        },
        "reqs",
    )
    report_bad = check_runtime_requirements(reqs_bad, mod_root)
    assert report_bad.available is False
    assert any("bundled Python module 'broken_vmod'" in e for e in report_bad.errors)
    assert any("missing Python module 'only_other_target'" in e for e in report_bad.errors)
    assert any("missing ROS package 'no_such_ros_pkg_xyz'" in e for e in report_bad.errors)
    assert any("missing system library 'other_plat'" in e for e in report_bad.errors)
    assert any("incompatible targets" in w for w in report_bad.warnings)
    assert any("legacy flat vendor" in w for w in report_bad.warnings)
    assert any("ignored bundled system library 'other_plat'" in w for w in report_bad.warnings)


# ---------------------------------------------------------------------------
# 5. mod_loader.py end-to-end functional tests
# ---------------------------------------------------------------------------


def test_load_mod_runtime_end_to_end_convention_entrypoint_exports_and_composition(
    tmp_path: Path,
) -> None:
    built_in = tmp_path / "builtin"
    extra = tmp_path / "extra"
    missing_extra = tmp_path / "does_not_exist"

    # Base Mod (entrypoint + resource + transition plugin + python_exports + events/states/routes/actions)
    _write_mod(
        built_in,
        "acme.core",
        manifest_overrides={
            "version": "1.2.0",
            "entrypoint": "plugin:create_mod",
            "python_exports": ["acme_shared_lib"],
            "speed_profiles": {"slow": {"max_vx": 0.5}},
            "transition_profiles": {"smooth": {"type": "test_custom_trans", "duration": 0.5}},
            "events": {
                "go_walk": "btn_a",
                "go_idle": {"slot": "btn_b", "value": 1},
                "trigger_wave": {"slot": "btn_b", "value": 2},
            },
            "states": {
                "idle": {
                    "label": "Idle",
                    "index": 1,
                    "speed_profile": "slow",
                },
                "walk": {
                    "manifest": {"label": "Walk", "priority": 10},
                },
            },
            "routes": [
                {
                    "from": "idle",
                    "event": "go_walk",
                    "to": "walk",
                    "transition": "smooth",
                    "delay": 0.1,
                },
                {
                    "from": "walk",
                    "event": "go_idle",
                    "to": "idle",
                    "transition": {"profile": "smooth"},
                },
            ],
            "actions": [
                {
                    "from": "walk",
                    "event": "trigger_wave",
                    "action": "wave",
                    "manifest": {"label": "Wave Hand", "icon": "hand"},
                }
            ],
        },
        files={
            "acme_shared_lib/__init__.py": "SHARED_MAGIC = 'exported-ok'\n",
            "states_impl.py": _SIMPLE_STATE_MODULE,
            "plugin.py": """
from bxi_example_py_elf3.framework.mod_api.mod import ModDefinition
from bxi_example_py_elf3.framework.mod_api.resource import ResourceKey
from bxi_example_py_elf3.framework.mod_api.transition import TransitionPlugin
from .states_impl import SimpleState

RES_KEY = ResourceKey("acme.core/demo_res")


class CustomTransition(TransitionPlugin):
    type_name = "test_custom_trans"

    @classmethod
    def from_config(cls, raw, context):
        return cls()


def create_mod(ctx):
    ctx.register_resource(RES_KEY, lambda rctx: {"root": str(rctx.mod_root)}, policy="startup")
    return ModDefinition(
        state_factories={
            "idle": lambda sctx: SimpleState(sctx.name, sctx.state_id),
            "walk": lambda sctx: SimpleState(sctx.name, sctx.state_id),
        },
        transition_plugins={"test_custom_trans": CustomTransition},
    )
""".lstrip(),
        },
    )

    # Dependent extension Mod (convention definition, requires acme.core >=1.0, uses placeholders & exported pkg)
    _write_mod(
        extra,
        "acme.ext",
        manifest_overrides={
            "version": "2.0.0",
            "requires": [{"id": "acme.core", "version": ">=1.0.0,<2.0.0"}],
            "events": {"enter_ext": "btn_c"},
            "states": {
                "dance": {
                    "factory": "ext_state:DanceState",
                    "label": "Dance-${bxi.runtime.platform}",
                    "priority": 5,
                    "params": {"gain": 2.5},
                },
                "plain": {
                    "factory": "ext_state:PlainState",
                    "priority": 1,
                },
            },
            "conflicts": ["acme.not_installed"],
            "routes": [
                {
                    "from": "acme.core/idle",
                    "event": "enter_ext",
                    "to": "dance",
                }
            ],
        },
        files={
            "ext_state.py": """
from dataclasses import dataclass
import acme_shared_lib
from bxi_example_py_elf3.framework.mod_api.state import RobotControlState


class PlainState(RobotControlState):
    def on_update(self, ctx, dt):
        return None


class DanceState(RobotControlState):
    @dataclass
    class Params:
        gain: float = 1.0

    def __init__(self, name: str, state_id: int, params: Params):
        super().__init__(name, state_id)
        self.params = params
        self.magic = acme_shared_lib.SHARED_MAGIC

    def on_update(self, ctx, dt):
        return None
""".lstrip(),
        },
    )

    # Disabled Mod (isolated, even though it declares conflict with acme.core)
    _write_mod(
        extra,
        "acme.disabled",
        manifest_overrides={
            "enable": False,
            "conflicts": ["acme.core"],
        },
    )

    # Unavailable Mod (missing Python requirement -> gracefully degraded, does not crash runtime)
    _write_mod(
        extra,
        "acme.unavail",
        manifest_overrides={
            "runtime_requirements": {
                "python": [{"import": "no_such_ext_dep_98765"}],
                "ros": [],
                "system": [],
            }
        },
    )

    runtime = load_mod_runtime(
        _base_config("acme.core/idle"),
        built_in_root=built_in,
        extra_roots=(extra, missing_extra),
    )
    try:
        # Topological order: acme.core loaded before acme.ext
        assert [m.id for m in runtime.mods] == ["acme.core", "acme.ext"]
        assert [m.id for m in runtime.disabled_mods] == ["acme.disabled"]
        assert [m.id for m in runtime.unavailable_mods] == ["acme.unavail"]
        assert "no_such_ext_dep_98765" in (runtime.unavailable_mods[0].error or "")
        assert "mod_paths" not in runtime.config

        # State indexes: idle pinned to 1; walk priority 10 gets 0; dance priority 5 gets 2
        states = runtime.config["states"]
        assert isinstance(states, dict)
        assert states["acme.core/walk"]["manifest"]["index"] == 0
        assert states["acme.core/idle"]["manifest"]["index"] == 1
        assert states["acme.ext/dance"]["manifest"]["index"] == 2
        assert runtime_platform_tag() in states["acme.ext/dance"]["manifest"]["label"]
        assert states["acme.core/idle"]["speed_profile"] == "acme.core/slow"

        # Transition normalization
        idle_routes = states["acme.core/idle"]["transitions"]["on_event"]
        assert idle_routes["acme.core/go_walk"]["transition"] == "acme.core/smooth"
        assert idle_routes["acme.core/go_walk"]["delay"] == 0.1
        walk_routes = states["acme.core/walk"]["transitions"]["on_event"]
        assert walk_routes["acme.core/go_idle"]["transition"] == {
            "profile": "acme.core/smooth"
        }

        # Actions collected
        actions = runtime.config["actions"]
        assert isinstance(actions, list) and len(actions) == 1
        assert actions[0]["action"] == "wave"
        assert actions[0]["manifest"]["label"] == "Wave Hand"

        # Convention state factory works with Params dataclass, without Params, and exported python package
        dance_factory = runtime.state_factories["acme.ext/dance"]
        dance_state = dance_factory(
            StateBuildContext("acme.ext/dance", 2, {"gain": 3.25})
        )
        assert getattr(dance_state, "magic") == "exported-ok"
        assert getattr(dance_state, "params").gain == 3.25

        plain_factory = runtime.state_factories["acme.ext/plain"]
        plain_state = plain_factory(StateBuildContext("acme.ext/plain", 3, {}))
        assert plain_state.name == "acme.ext/plain"
    finally:
        runtime.close()

    # After close, exported package & dynamic modules are cleaned up and reloading succeeds
    assert "acme_shared_lib" not in sys.modules
    reloaded = load_mod_runtime(
        _base_config("acme.core/idle"),
        built_in_root=built_in,
        extra_roots=(extra,),
    )
    try:
        assert [m.id for m in reloaded.mods] == ["acme.core", "acme.ext"]
    finally:
        reloaded.close()


def test_load_mod_runtime_vendor_activation_and_corrupt_so_graceful_degradation(
    tmp_path: Path,
) -> None:
    root = tmp_path / "mods"
    plat = runtime_platform_tag()

    # Main Mod with valid vendor/python/common dependency
    mod_a = _write_mod(
        root,
        "vend.good",
        manifest_overrides={
            "runtime_requirements": {
                "python": [{"import": "vend_helper_ok"}],
                "ros": [],
                "system": [],
            },
            "states": {"s": {"factory": "s_mod:MyS"}},
        },
        files={
            "vendor/python/common/vend_helper_ok.py": "TAG = 'from-vendor'\n",
            "s_mod.py": """
import vend_helper_ok
from bxi_example_py_elf3.framework.mod_api.state import RobotControlState
class MyS(RobotControlState):
    tag = vend_helper_ok.TAG
    def on_update(self, ctx, dt):
        return None
""".lstrip(),
        },
    )

    # Extension Mod with a corrupted vendor .so -> ctypes.CDLL raises OSError -> degraded to unavailable
    _write_mod(
        root,
        "vend.badso",
        manifest_overrides={
            "runtime_requirements": {
                "python": [],
                "ros": [],
                "system": [{"library": "broken_native_xyz"}],
            }
        },
        files={
            f"vendor/lib/{plat}/libbroken_native_xyz.so": b"not-a-valid-elf-binary",
        },
    )

    runtime = load_mod_runtime(_base_config("vend.good/s"), built_in_root=root)
    try:
        assert [m.id for m in runtime.mods] == ["vend.good"]
        assert any("bundled dependencies in-process" in w for w in runtime.mods[0].warnings)
        assert [m.id for m in runtime.unavailable_mods] == ["vend.badso"]
        assert "cannot load bundled system library" in (
            runtime.unavailable_mods[0].error or ""
        )
        assert str((mod_a / "vendor" / "python" / "common").resolve()) in sys.path
    finally:
        runtime.close()
    assert str((mod_a / "vendor" / "python" / "common").resolve()) not in sys.path


def test_mod_discovery_and_header_validation_errors(tmp_path: Path) -> None:
    empty = tmp_path / "empty"
    empty.mkdir()
    with pytest.raises(ValueError, match="no Mods found"):
        load_mod_runtime(_base_config("a.b/s"), built_in_root=empty)

    # All mods disabled
    r_dis = tmp_path / "all_disabled"
    _write_mod(r_dis, "acme.off", manifest_overrides={"enable": False})
    with pytest.raises(ValueError, match="no enabled Mods found"):
        load_mod_runtime(_base_config("acme.off/s"), built_in_root=r_dis)

    # Header validation matrix
    bad_manifests: list[tuple[dict[str, Any], str]] = [
        ({"schema": 1}, "missing explicit Mod fields"),
        (_default_manifest("acme.a", bogus_top=1), "unknown Mod fields"),
        (_default_manifest("acme.a", schema=2), "unsupported Mod schema"),
        (_default_manifest("singleword"), "invalid namespaced Mod id"),
        (_default_manifest("acme.a", name="   "), "'name' must not be blank"),
        (_default_manifest("acme.a", version="v1-beta"), "numeric dot version"),
        (_default_manifest("acme.a", api=""), "non-empty version constraint"),
        (_default_manifest("acme.a", api="~=4.0"), "invalid Mod API constraint"),
        (_default_manifest("acme.a", api=">=99.0"), "requires Mod API"),
        (_default_manifest("acme.a", enable="yes"), "'enable' must be a boolean"),
        (_default_manifest("acme.a", entrypoint=""), "'entrypoint' must be null"),
        (_default_manifest("acme.a", visibility="private"), "'visibility' must be"),
        (_default_manifest("acme.a", conflicts=["acme.a"]), "cannot conflict with itself"),
        (_default_manifest("acme.a", conflicts="acme.b"), "conflicts must be a list"),
        (_default_manifest("acme.a", conflicts=["badid"]), "namespaced Mod id"),
        (
            _default_manifest("acme.a", conflicts=["acme.b", "acme.b"]),
            "duplicate conflicts",
        ),
        (_default_manifest("acme.a", python_exports=["1bad"]), "Python package name"),
        (_default_manifest("acme.a", requires="acme.b"), "requires must be a list"),
        (_default_manifest("acme.a", requires=[123]), "must be a string or map"),
        (_default_manifest("acme.a", requires=[{"id": ""}]), "requires\\[0\\]\\.id"),
        (
            _default_manifest("acme.a", requires=[{"id": "acme.b", "version": 1}]),
            "version must be a string",
        ),
        (
            _default_manifest("acme.a", requires=[{"id": "acme.b", "version": "bad"}]),
            "version is invalid",
        ),
    ]
    for idx, (manifest, pattern) in enumerate(bad_manifests):
        case_dir = tmp_path / f"hdr_{idx}"
        _write_mod(case_dir, "acme.a", raw_manifest=manifest)
        with pytest.raises(ValueError, match=pattern):
            load_mod_runtime(_base_config("acme.a/s"), built_in_root=case_dir)

    # Duplicate Mod id across two directories
    dup_root = tmp_path / "dup_mods"
    _write_mod(dup_root, "acme.dup", dirname="d1")
    _write_mod(dup_root, "acme.dup", dirname="d2")
    with pytest.raises(ValueError, match="duplicate Mod 'acme.dup'"):
        load_mod_runtime(_base_config("acme.dup/s"), built_in_root=dup_root)


def test_dependency_graph_conflicts_disabled_and_unavailable_errors(
    tmp_path: Path,
) -> None:
    # 1) Dependency cycle A -> B -> A
    r_cyc = tmp_path / "cycle"
    _write_mod(r_cyc, "acme.a", manifest_overrides={"requires": ["acme.b"]})
    _write_mod(r_cyc, "acme.b", manifest_overrides={"requires": ["acme.a"]})
    with pytest.raises(ValueError, match="Mod dependency cycle"):
        load_mod_runtime(_base_config("acme.a/s"), built_in_root=r_cyc)

    # 2) Missing dependency
    r_miss = tmp_path / "missing_dep"
    _write_mod(r_miss, "acme.a", manifest_overrides={"requires": ["acme.ghost"]})
    with pytest.raises(ValueError, match="requires missing Mod 'acme.ghost'"):
        load_mod_runtime(_base_config("acme.a/s"), built_in_root=r_miss)

    # 3) Version mismatch
    r_ver = tmp_path / "ver_mismatch"
    _write_mod(r_ver, "acme.base", manifest_overrides={"version": "1.0.0"})
    _write_mod(
        r_ver,
        "acme.top",
        manifest_overrides={"requires": [{"id": "acme.base", "version": ">=2.0"}]},
    )
    with pytest.raises(ValueError, match="requires 'acme.base' version '>=2.0'"):
        load_mod_runtime(_base_config("acme.base/s"), built_in_root=r_ver)

    # 4) Requiring disabled Mod
    r_dis = tmp_path / "req_disabled"
    _write_mod(r_dis, "acme.base", manifest_overrides={"enable": False})
    _write_mod(r_dis, "acme.top", manifest_overrides={"requires": ["acme.base"]})
    with pytest.raises(ValueError, match="requires disabled Mod 'acme.base'"):
        load_mod_runtime(_base_config("acme.top/s"), built_in_root=r_dis)

    # 5) Requiring unavailable Mod (missing dep)
    r_unavail = tmp_path / "req_unavail"
    _write_mod(
        r_unavail,
        "acme.base",
        manifest_overrides={
            "runtime_requirements": {
                "python": [{"import": "no_such_dep_abc123"}],
                "ros": [],
                "system": [],
            }
        },
    )
    _write_mod(r_unavail, "acme.top", manifest_overrides={"requires": ["acme.base"]})
    with pytest.raises(ValueError, match="requires unavailable Mod 'acme.base'"):
        load_mod_runtime(_base_config("acme.top/s"), built_in_root=r_unavail)

    # 6) Requiring Mod whose vendor .so fails during activation
    r_act = tmp_path / "req_act_fail"
    plat = runtime_platform_tag()
    _write_mod(
        r_act,
        "acme.base",
        manifest_overrides={
            "runtime_requirements": {
                "python": [],
                "ros": [],
                "system": [{"library": "bad_act_lib"}],
            }
        },
        files={f"vendor/lib/{plat}/libbad_act_lib.so": b"corrupt"},
    )
    _write_mod(r_act, "acme.top", manifest_overrides={"requires": ["acme.base"]})
    with pytest.raises(ValueError, match="requires unavailable Mod 'acme.base'"):
        load_mod_runtime(_base_config("acme.top/s"), built_in_root=r_act)

    # 7) Conflict between two enabled Mods
    r_conf = tmp_path / "conflict"
    _write_mod(r_conf, "acme.a", manifest_overrides={"conflicts": ["acme.b"]})
    _write_mod(r_conf, "acme.b")
    with pytest.raises(ValueError, match="enabled Mods conflict"):
        load_mod_runtime(_base_config("acme.a/s"), built_in_root=r_conf)


def test_python_exports_and_entrypoint_and_convention_errors(tmp_path: Path) -> None:
    # Missing exported package directory
    r1 = tmp_path / "exp_miss"
    _write_mod(r1, "acme.a", manifest_overrides={"python_exports": ["missing_pkg"]})
    with pytest.raises(FileNotFoundError, match="exported package is missing"):
        load_mod_runtime(_base_config("acme.a/s"), built_in_root=r1)

    # Duplicate export across two mods
    r2 = tmp_path / "exp_dup"
    _write_mod(
        r2,
        "acme.a",
        manifest_overrides={"python_exports": ["shared_dup"]},
        files={"shared_dup/__init__.py": ""},
    )
    _write_mod(
        r2,
        "acme.b",
        manifest_overrides={"python_exports": ["shared_dup"]},
        files={"shared_dup/__init__.py": ""},
    )
    with pytest.raises(ValueError, match="is exported by"):
        load_mod_runtime(_base_config("acme.a/s"), built_in_root=r2)

    # Cannot replace already imported stdlib package
    r3 = tmp_path / "exp_stdlib"
    _write_mod(
        r3,
        "acme.a",
        manifest_overrides={"python_exports": ["json"]},
        files={"json/__init__.py": ""},
    )
    with pytest.raises(ValueError, match="cannot replace already imported package"):
        load_mod_runtime(_base_config("acme.a/s"), built_in_root=r3)

    # Entrypoint format / non-callable / wrong return / missing module / transition key mismatch
    ep_cases: list[tuple[dict[str, Any], dict[str, str], type[Exception], str]] = [
        (
            {"entrypoint": "no_colon"},
            {},
            ValueError,
            "must look like 'plugin:create_mod'",
        ),
        (
            {"entrypoint": "1bad:fn"},
            {},
            ValueError,
            "invalid entrypoint",
        ),
        (
            {"entrypoint": "missing_mod:create_mod"},
            {},
            FileNotFoundError,
            "module does not exist",
        ),
        (
            {"entrypoint": "plugin:not_callable"},
            {"plugin.py": "not_callable = 42\n"},
            TypeError,
            "entrypoint is not callable",
        ),
        (
            {"entrypoint": "plugin:create_mod"},
            {"plugin.py": "def create_mod(ctx): return 'not-a-def'\n"},
            TypeError,
            "must return ModDefinition",
        ),
        (
            {"entrypoint": "plugin:create_mod"},
            {
                "plugin.py": (
                    "from bxi_example_py_elf3.framework.mod_api.mod import ModDefinition\n"
                    "from bxi_example_py_elf3.framework.mod_api.transition import TransitionPlugin\n"
                    "class T(TransitionPlugin):\n"
                    "    type_name = 'real_name'\n"
                    "def create_mod(ctx):\n"
                    "    return ModDefinition(transition_plugins={'wrong_key': T})\n"
                )
            },
            ValueError,
            "does not match plugin type_name",
        ),
        # Convention errors
        (
            {"states": {"s": {}}},
            {},
            ValueError,
            "needs factory: module:Class",
        ),
        (
            {"states": {"s": {"factory": "bad_ref"}}},
            {},
            ValueError,
            "must look like 'state:WaveState'",
        ),
        (
            {"states": {"s": {"factory": "smod:NotAState"}}},
            {"smod.py": "class NotAState: pass\n"},
            TypeError,
            "must name a RobotControlState class",
        ),
        # Package-based __init__.py module exec failure rollback
        (
            {"entrypoint": "pkgmod:create_mod"},
            {"pkgmod/__init__.py": "raise RuntimeError('import crash')\n"},
            RuntimeError,
            "import crash",
        ),
    ]
    for idx, (overrides, files, exc_type, pattern) in enumerate(ep_cases):
        case_dir = tmp_path / f"ep_{idx}"
        _write_mod(case_dir, f"acme.ep{idx}", manifest_overrides=overrides, files=files)
        with pytest.raises(exc_type, match=pattern):
            load_mod_runtime(_base_config(f"acme.ep{idx}/s"), built_in_root=case_dir)


def test_config_composition_validation_errors(tmp_path: Path) -> None:
    def _case(name: str, overrides: dict[str, Any], initial: str = "acme.c/s1") -> Path:
        root = tmp_path / f"comp_{name}"
        _write_mod(
            root,
            "acme.c",
            manifest_overrides=overrides,
            files={"st.py": _SIMPLE_STATE_MODULE},
        )
        return root

    s1 = {"factory": "st:SimpleState"}
    s2 = {"factory": "st:SimpleState"}

    cases: list[tuple[str, dict[str, Any], str, str]] = [
        (
            "factory_mismatch",
            {
                "entrypoint": "p:create_mod",
                "states": {"s1": {}},
            },
            "acme.c/s1",
            "state manifest/factory mismatch",
        ),
        (
            "bad_local_state_name",
            {"states": {"BadName": s1}},
            "acme.c/BadName",
            "invalid local state name",
        ),
        (
            "inline_transitions",
            {"states": {"s1": {**s1, "transitions": {"on_event": {"a": "b"}}}}},
            "acme.c/s1",
            "must declare edges in routes",
        ),
        (
            "shorthand_conflict",
            {
                "states": {
                    "s1": {**s1, "label": "A", "manifest": {"label": "B"}}
                }
            },
            "acme.c/s1",
            "declares conflicting 'label'",
        ),
        (
            "unknown_speed_profile",
            {"states": {"s1": {**s1, "speed_profile": "missing"}}},
            "acme.c/s1",
            "unknown speed profile",
        ),
        (
            "bad_initial_state",
            {"states": {"s1": s1}},
            "acme.c/missing",
            "initial_state references unavailable",
        ),
        (
            "routes_not_list",
            {"states": {"s1": s1}, "routes": "nope"},
            "acme.c/s1",
            "routes must be a list",
        ),
        (
            "actions_not_list",
            {"states": {"s1": s1}, "actions": "nope"},
            "acme.c/s1",
            "actions must be a list",
        ),
        (
            "route_unknown_field",
            {
                "states": {"s1": s1},
                "events": {"e1": "btn_a"},
                "routes": [{"from": "s1", "event": "e1", "to": "s1", "foo": 1}],
            },
            "acme.c/s1",
            "route has unknown fields",
        ),
        (
            "route_unknown_source",
            {
                "states": {"s1": s1},
                "events": {"e1": "btn_a"},
                "routes": [{"from": "ghost", "event": "e1", "to": "s1"}],
            },
            "acme.c/s1",
            "unknown source",
        ),
        (
            "route_unknown_event",
            {
                "states": {"s1": s1},
                "routes": [{"from": "s1", "event": "ghost", "to": "s1"}],
            },
            "acme.c/s1",
            "unknown event",
        ),
        (
            "route_unknown_target",
            {
                "states": {"s1": s1},
                "events": {"e1": "btn_a"},
                "routes": [{"from": "s1", "event": "e1", "to": "ghost"}],
            },
            "acme.c/s1",
            "targets unknown state",
        ),
        (
            "duplicate_route_event",
            {
                "states": {"s1": s1, "s2": s2},
                "events": {"e1": "btn_a"},
                "routes": [
                    {"from": "s1", "event": "e1", "to": "s2"},
                    {"from": "s1", "event": "e1", "to": "s1"},
                ],
            },
            "acme.c/s1",
            "duplicate route/action",
        ),
        (
            "action_missing_label",
            {
                "states": {"s1": s1},
                "events": {"e1": "btn_a"},
                "actions": [{"from": "s1", "event": "e1", "action": "act", "manifest": {}}],
            },
            "acme.c/s1",
            "manifest.label must be a non-empty string",
        ),
        (
            "action_reserved_manifest",
            {
                "states": {"s1": s1},
                "events": {"e1": "btn_a"},
                "actions": [
                    {
                        "from": "s1",
                        "event": "e1",
                        "action": "act",
                        "manifest": {"label": "Ok", "action": "bad"},
                    }
                ],
            },
            "acme.c/s1",
            "uses reserved fields",
        ),
        (
            "event_unknown_field",
            {
                "states": {"s1": s1},
                "events": {"e1": {"slot": "btn_a", "extra": 1}},
                "routes": [{"from": "s1", "event": "e1", "to": "s1"}],
            },
            "acme.c/s1",
            "has unknown fields",
        ),
        (
            "event_bad_type",
            {
                "states": {"s1": s1},
                "events": {"e1": 123},
                "routes": [{"from": "s1", "event": "e1", "to": "s1"}],
            },
            "acme.c/s1",
            "must be a slot string or map",
        ),
        (
            "event_bad_slot",
            {
                "states": {"s1": s1},
                "events": {"e1": "1bad"},
                "routes": [{"from": "s1", "event": "e1", "to": "s1"}],
            },
            "acme.c/s1",
            "valid slot name",
        ),
        (
            "event_bad_value",
            {
                "states": {"s1": s1},
                "events": {"e1": {"slot": "btn_a", "value": True}},
                "routes": [{"from": "s1", "event": "e1", "to": "s1"}],
            },
            "acme.c/s1",
            "value must be an integer",
        ),
        (
            "remote_input_conflict",
            {
                "states": {"s1": s1, "s2": s2},
                "events": {
                    "e_any": "btn_a",
                    "e_val": {"slot": "btn_a", "value": 1},
                },
                "routes": [
                    {"from": "s1", "event": "e_any", "to": "s2"},
                    {"from": "s1", "event": "e_val", "to": "s1"},
                ],
            },
            "acme.c/s1",
            "remote input conflict",
        ),
        (
            "unused_event",
            {
                "states": {"s1": s1},
                "events": {"e_unused": "btn_a"},
            },
            "acme.c/s1",
            "no routes or actions",
        ),
        (
            "bad_priority",
            {"states": {"s1": {**s1, "priority": True}}},
            "acme.c/s1",
            "manifest priority must be an integer",
        ),
        (
            "bad_index",
            {"states": {"s1": {**s1, "index": -1}}},
            "acme.c/s1",
            "manifest index must be a non-negative integer",
        ),
        (
            "dup_index",
            {
                "states": {
                    "s1": {**s1, "index": 0},
                    "s2": {**s2, "index": 0},
                }
            },
            "acme.c/s1",
            "duplicate explicit state manifest index 0",
        ),
    ]
    for name, overrides, initial, pattern in cases:
        if name == "factory_mismatch":
            root = tmp_path / f"comp_{name}"
            _write_mod(
                root,
                "acme.c",
                manifest_overrides=overrides,
                files={
                    "p.py": (
                        "from bxi_example_py_elf3.framework.mod_api.mod import ModDefinition\n"
                        "def create_mod(ctx): return ModDefinition(state_factories={})\n"
                    )
                },
            )
        else:
            root = _case(name, overrides, initial)
        with pytest.raises(ValueError, match=pattern):
            load_mod_runtime(_base_config(initial), built_in_root=root)


def test_mod_node_specs_parsing_all_runtimes_and_process_loader(
    tmp_path: Path,
) -> None:
    root = tmp_path / "node_mods"
    plat = runtime_platform_tag()

    # Create a mod with python (in_process + process), executable, ros (missing pkg),
    # command (with interpreter + environment edits + cwd + shutdown + restart + scheduling),
    # and portable runtime profile.
    mod_dir = _write_mod(
        root,
        "acme.nodes",
        manifest_overrides={
            "runtime_profiles": {
                "port_py": {
                    "mode": "portable",
                    "root": f"runtimes/{plat}",
                    "python": "python/bin/python3",
                },
                "port_nopy": {
                    "mode": "portable",
                    "root": f"runtimes/{plat}",
                },
            },
            "states": {"ready": {"factory": "st:SimpleState"}},
            "nodes": {
                "py_inproc": {
                    "entrypoint": "node_mod:make_node",
                    "runtime": "python",
                    "execution": "in_process",
                    "lifecycle": "state",
                    "states": ["ready"],
                    "params": {"rate": 50},
                    "arguments": ["--flag"],
                    "remappings": {"in": "/out"},
                    "namespace": "/robot/ns",
                    "manifest": {"label": "In-Process Python"},
                },
                "py_proc": {
                    "entrypoint": "node_mod:make_node",
                    "runtime": "python",
                    "execution": "process",
                    "lifecycle": "mod",
                    "runtime_profile": "port_py",
                    "scheduling": {"cpu_affinity": "shared"},
                    "restart": {
                        "max_attempts": 2,
                        "delay": 0.25,
                        "non_retryable_exit_codes": [2, 127],
                    },
                    "shutdown": {
                        "signal": "SIGINT",
                        "terminate_after": 0.2,
                        "kill_after": 0.5,
                    },
                    "manifest": {"label": "Process Python"},
                },
                "bin_exec": {
                    "entrypoint": "helper_bin",
                    "runtime": "executable",
                    "manifest": {"label": "Native Bin"},
                },
                "cmd_worker": {
                    "entrypoint": "scripts/worker.py",
                    "runtime": "command",
                    "interpreter": "bundled-python",
                    "runtime_profile": "port_py",
                    "cwd": "scripts",
                    "depends_on": ["py_proc"],
                    "environment": {
                        "SIMPLE_VAR": "abc",
                        "PATH_VAR": {
                            "set": "/base",
                            "prepend": ["/pre"],
                            "append": ["/post"],
                            "separator": ":",
                            "existing_only": False,
                        },
                        "DROP_ME": {"unset": True},
                    },
                    "manifest": {"label": "Command Worker"},
                },
                "ros_missing": {
                    "entrypoint": "no_such_ros_pkg_xyz:exe_bin",
                    "runtime": "ros",
                    "manifest": {"label": "Missing ROS"},
                },
                "py_nopy_unavail": {
                    "entrypoint": "node_mod:make_node",
                    "runtime": "python",
                    "execution": "process",
                    "runtime_profile": "port_nopy",
                    "runtime_requirements": {
                        "python": [{"import": "json"}],
                        "ros": [],
                        "system": [],
                    },
                    "manifest": {"label": "No Python Portable"},
                },
                "cmd_bundled_unavail": {
                    "entrypoint": "scripts/worker.py",
                    "runtime": "command",
                    "interpreter": "bundled-python",
                    "runtime_profile": "port_nopy",
                    "manifest": {"label": "No Bundled Python"},
                },
                "cmd_nonexec": {
                    "entrypoint": "scripts/nonexec.sh",
                    "runtime": "command",
                    "manifest": {"label": "Non-exec Command"},
                },
                "cmd_missing": {
                    "entrypoint": "scripts/does_not_exist.sh",
                    "runtime": "command",
                    "manifest": {"label": "Missing Command"},
                },
            },
        },
        files={
            "st.py": _SIMPLE_STATE_MODULE,
            "node_mod.py": "def make_node(ctx): return object()\n",
            f"bin/{plat}/helper_bin": "#!/bin/sh\nexit 0\n",
            "scripts/worker.py": "print('ok')\n",
            "scripts/nonexec.sh": "#!/bin/sh\nexit 0\n",
        },
        executables={f"bin/{plat}/helper_bin"},
    )
    _make_executable_python_wrapper(
        mod_dir / "runtimes" / plat / "python" / "bin" / "python3"
    )

    runtime = load_mod_runtime(_base_config("acme.nodes/ready"), built_in_root=root)
    try:
        by_local = {spec.local_name: spec for spec in runtime.node_specs}
        assert by_local["py_inproc"].factory is not None
        assert by_local["py_inproc"].states == ("acme.nodes/ready",)
        assert by_local["py_inproc"].namespace == "/robot/ns"
        assert by_local["py_proc"].factory is None  # process factory loaded in child
        assert by_local["py_proc"].restart_max_attempts == 2
        assert by_local["py_proc"].restart_non_retryable_exit_codes == (2, 127)
        assert by_local["py_proc"].shutdown_terminate_after == 0.2
        assert by_local["py_proc"].shutdown_kill_after == 0.5
        assert by_local["bin_exec"].unavailable_error is None
        assert by_local["bin_exec"].executable_path is not None
        assert by_local["cmd_worker"].unavailable_error is None
        assert by_local["cmd_worker"].depends_on == ("acme.nodes/py_proc",)
        assert by_local["cmd_worker"].cwd == (mod_dir / "scripts").resolve()
        assert by_local["cmd_worker"].environment["SIMPLE_VAR"].value == "abc"
        assert by_local["cmd_worker"].environment["DROP_ME"].unset is True
        assert "missing ROS package" in (by_local["ros_missing"].unavailable_error or "")
        assert "does not provide Python" in (
            by_local["py_nopy_unavail"].unavailable_error or ""
        )
        assert "bundled-python" in (
            by_local["cmd_bundled_unavail"].unavailable_error or ""
        )
        assert "not executable" in (by_local["cmd_nonexec"].unavailable_error or "")
        assert "missing command" in (by_local["cmd_missing"].unavailable_error or "")
    finally:
        runtime.close()

    # Dedicated child-process loader: load_process_node_spec
    spec, prefix = load_process_node_spec(mod_dir / "mod.yaml", "py_proc")
    try:
        assert spec.local_name == "py_proc"
        assert spec.factory is not None
    finally:
        for mod_name in list(sys.modules):
            if mod_name == prefix or mod_name.startswith(f"{prefix}."):
                sys.modules.pop(mod_name, None)

    with pytest.raises(ValueError, match="has no node 'ghost'"):
        load_process_node_spec(mod_dir / "mod.yaml", "ghost")
    with pytest.raises(RuntimeError, match="is unavailable"):
        load_process_node_spec(mod_dir / "mod.yaml", "ros_missing")
    with pytest.raises(RuntimeError, match="has no process factory"):
        load_process_node_spec(mod_dir / "mod.yaml", "bin_exec")


def test_mod_node_specs_validation_errors(tmp_path: Path) -> None:
    def _run_node(name: str, nodes: dict[str, Any], extra_manifest: dict[str, Any] | None = None) -> None:
        root = tmp_path / f"nerr_{name}"
        overrides: dict[str, Any] = {
            "states": {"s": {"factory": "st:SimpleState"}},
            "nodes": nodes,
            **(extra_manifest or {}),
        }
        mod_dir = _write_mod(
            root,
            "acme.n",
            manifest_overrides=overrides,
            files={
                "st.py": _SIMPLE_STATE_MODULE,
                "nmod.py": "not_fn = 1\ndef fn(ctx): return object()\n",
                "run.sh": "#!/bin/sh\nexit 0\n",
            },
            executables={"run.sh"},
        )
        # Prepare a portable runtime for portable+in_process rejection test
        if extra_manifest and "runtime_profiles" in extra_manifest:
            plat = runtime_platform_tag()
            _make_executable_python_wrapper(
                mod_dir / "runtimes" / plat / "python" / "bin" / "python3"
            )
        load_mod_runtime(_base_config("acme.n/s"), built_in_root=root)

    base_py = {
        "entrypoint": "nmod:fn",
        "manifest": {"label": "N"},
    }
    base_cmd = {
        "entrypoint": "run.sh",
        "runtime": "command",
        "manifest": {"label": "C"},
    }

    error_cases: list[tuple[str, dict[str, Any], dict[str, Any] | None, type[Exception], str]] = [
        ("unknown_field", {"n": {**base_py, "bogus": 1}}, None, ValueError, "unknown fields"),
        ("empty_ep", {"n": {"entrypoint": "", "manifest": {"label": "N"}}}, None, ValueError, "non-empty string"),
        ("bad_rt", {"n": {**base_py, "runtime": "wasm"}}, None, ValueError, "runtime must be"),
        ("bad_rp", {"n": {**base_py, "runtime_profile": ""}}, None, ValueError, "runtime_profile must be"),
        ("bad_interp_cmd", {"n": {**base_cmd, "interpreter": "   "}}, None, ValueError, "interpreter must be"),
        ("interp_on_py", {"n": {**base_py, "interpreter": "python3"}}, None, ValueError, "only valid for runtime 'command'"),
        ("bad_exec", {"n": {**base_py, "execution": "thread"}}, None, ValueError, "execution must be"),
        ("cmd_inproc", {"n": {**base_cmd, "execution": "in_process"}}, None, ValueError, "must be 'process'"),
        (
            "portable_inproc",
            {"n": {**base_py, "execution": "in_process", "runtime_profile": "p"}},
            {
                "runtime_profiles": {
                    "p": {
                        "mode": "portable",
                        "root": f"runtimes/{runtime_platform_tag()}",
                        "python": "python/bin/python3",
                    }
                }
            },
            ValueError,
            "requires execution: process",
        ),
        ("sched_unknown", {"n": {**base_cmd, "scheduling": {"foo": 1}}}, None, ValueError, "scheduling has unknown"),
        ("sched_inproc", {"n": {**base_py, "scheduling": {"cpu_affinity": "shared"}}}, None, ValueError, "only valid for process"),
        ("bad_lifecycle", {"n": {**base_py, "lifecycle": "forever"}}, None, ValueError, "lifecycle must be"),
        ("states_not_list", {"n": {**base_py, "states": "s"}}, None, ValueError, "states must be a list"),
        ("states_empty_entry", {"n": {**base_py, "lifecycle": "state", "states": [""]}}, None, ValueError, "non-empty strings"),
        ("state_lc_no_states", {"n": {**base_py, "lifecycle": "state"}}, None, ValueError, "states is required"),
        ("mod_lc_with_states", {"n": {**base_py, "lifecycle": "mod", "states": ["s"]}}, None, ValueError, "only valid for state lifecycle"),
        ("unknown_state_ref", {"n": {**base_py, "lifecycle": "state", "states": ["ghost"]}}, None, ValueError, "references unknown states"),
        ("noncallable_factory", {"n": {**base_py, "entrypoint": "nmod:not_fn"}}, None, TypeError, "not callable"),
        ("bad_ns_type", {"n": {**base_py, "namespace": 1}}, None, ValueError, "namespace must be a string"),
        ("bad_ns_fmt", {"n": {**base_py, "namespace": "rel/ns"}}, None, ValueError, "absolute ROS namespace"),
        ("cmd_params", {"n": {**base_cmd, "params": {"a": 1}}}, None, ValueError, "command nodes do not accept"),
        ("py_env", {"n": {**base_py, "environment": {"A": "1"}}}, None, ValueError, "environment is only valid"),
        ("py_cwd", {"n": {**base_py, "cwd": "."}}, None, ValueError, "cwd is only valid"),
        ("cmd_bad_cwd_esc", {"n": {**base_cmd, "cwd": "../outside"}}, None, ValueError, "safe path relative"),
        ("cmd_missing_cwd", {"n": {**base_cmd, "cwd": "no_such_dir"}}, None, ValueError, "directory does not exist"),
        ("cmd_bad_ep", {"n": {**base_cmd, "entrypoint": "../run.sh"}}, None, ValueError, "safe path relative"),
        ("exec_bad_ep", {"n": {"entrypoint": "/bin/sh", "runtime": "executable", "manifest": {"label": "E"}}}, None, ValueError, "safe relative executable"),
        ("ros_bad_ep", {"n": {"entrypoint": "bad_format", "runtime": "ros", "manifest": {"label": "R"}}}, None, ValueError, "must look like 'package:executable'"),
        ("missing_label", {"n": {"entrypoint": "nmod:fn", "manifest": {"label": "  "}}}, None, ValueError, "manifest.label must be"),
        ("reserved_manifest", {"n": {"entrypoint": "nmod:fn", "manifest": {"label": "Ok", "status": "x"}}}, None, ValueError, "uses reserved fields"),
        ("restart_inproc", {"n": {**base_py, "restart": {"max_attempts": 1}}}, None, ValueError, "restart is only valid"),
        ("restart_unknown", {"n": {**base_cmd, "restart": {"foo": 1}}}, None, ValueError, "restart has unknown"),
        ("restart_bad_max", {"n": {**base_cmd, "restart": {"max_attempts": -1}}}, None, ValueError, "non-negative integer"),
        ("restart_bad_delay", {"n": {**base_cmd, "restart": {"delay": -0.5}}}, None, ValueError, "non-negative number"),
        ("restart_bad_codes_type", {"n": {**base_cmd, "restart": {"non_retryable_exit_codes": "1"}}}, None, ValueError, "must be a list"),
        ("restart_bad_code_val", {"n": {**base_cmd, "restart": {"non_retryable_exit_codes": [0]}}}, None, ValueError, "integers from 1 to 255"),
        ("shutdown_inproc", {"n": {**base_py, "shutdown": {"kill_after": 1.0}}}, None, ValueError, "shutdown is only valid"),
        ("shutdown_unknown", {"n": {**base_cmd, "shutdown": {"foo": 1}}}, None, ValueError, "shutdown has unknown"),
        ("shutdown_bad_sig", {"n": {**base_cmd, "shutdown": {"signal": "SIGKILL"}}}, None, ValueError, "must be SIGHUP"),
        ("shutdown_term_ge_kill", {"n": {**base_cmd, "shutdown": {"terminate_after": 2.0, "kill_after": 2.0}}}, None, ValueError, "must be less than kill_after"),
        ("env_bad_name", {"n": {**base_cmd, "environment": {"1BAD": "x"}}}, None, ValueError, "invalid environment name"),
        ("env_unknown_field", {"n": {**base_cmd, "environment": {"A": {"foo": 1}}}}, None, ValueError, "has unknown fields"),
        ("env_bad_set", {"n": {**base_cmd, "environment": {"A": {"set": 1}}}}, None, ValueError, "set must be a string"),
        ("env_bad_sep", {"n": {**base_cmd, "environment": {"A": {"prepend": ["a"], "separator": ""}}}}, None, ValueError, "separator must be"),
        ("env_bad_exist", {"n": {**base_cmd, "environment": {"A": {"set": "x", "existing_only": "no"}}}}, None, ValueError, "existing_only must be"),
        ("env_bad_unset", {"n": {**base_cmd, "environment": {"A": {"unset": "yes"}}}}, None, ValueError, "unset must be a boolean"),
        ("env_unset_combo", {"n": {**base_cmd, "environment": {"A": {"unset": True, "set": "x"}}}}, None, ValueError, "cannot be combined"),
        ("env_empty_edit", {"n": {**base_cmd, "environment": {"A": {}}}}, None, ValueError, "must set, prepend, append or unset"),
        ("node_dep_unknown", {"n": {**base_cmd, "depends_on": ["ghost"]}}, None, ValueError, "depends on unknown node"),
        (
            "node_dep_cycle",
            {
                "a": {**base_cmd, "depends_on": ["b"]},
                "b": {**base_cmd, "depends_on": ["a"]},
            },
            None,
            ValueError,
            "Mod node dependency cycle",
        ),
        ("bad_remappings_val", {"n": {**base_py, "remappings": {"a": ""}}}, None, ValueError, "must be a non-empty string"),
        ("bad_args_item", {"n": {**base_py, "arguments": [123]}}, None, ValueError, "must be a string"),
        ("bad_py_ep_fmt", {"n": {**base_py, "entrypoint": "no_colon"}}, None, ValueError, "must look like 'module:function'"),
        ("bad_py_ep_ident", {"n": {**base_py, "entrypoint": "1bad:fn"}}, None, ValueError, "is invalid"),
        ("missing_py_mod", {"n": {**base_py, "entrypoint": "missing_nmod:fn"}}, None, FileNotFoundError, "module does not exist"),
    ]
    for name, nodes, extra_manifest, exc_type, pattern in error_cases:
        with pytest.raises(exc_type, match=pattern):
            _run_node(name, nodes, extra_manifest)


def test_mod_node_vendor_activation_ros_missing_exe_and_symlink_escapes(
    tmp_path: Path,
) -> None:
    plat = runtime_platform_tag()
    root = tmp_path / "node_edge"
    # Mod id starting with digit triggers node_ prefixing; also exercises node-level vendor activation,
    # real ROS package with missing executable, non-executable bin, and unavailable runtime profile
    mod_dir = _write_mod(
        root,
        "1mod.edge",
        manifest_overrides={
            "runtime_profiles": {
                "missing_port": {
                    "mode": "portable",
                    "root": "runtimes/does_not_exist",
                }
            },
            "states": {"s": {"factory": "st:SimpleState"}},
            "nodes": {
                "vend_inproc": {
                    "entrypoint": "vnode:make",
                    "runtime": "python",
                    "execution": "in_process",
                    "runtime_requirements": {
                        "python": [{"import": "node_vend_helper"}],
                        "ros": [],
                        "system": [],
                    },
                    "manifest": {"label": "Vendor Node"},
                },
                "ros_no_exe": {
                    "entrypoint": "rclpy:definitely_no_such_exe",
                    "runtime": "ros",
                    "manifest": {"label": "ROS Missing Exe"},
                },
                "bin_nonexec": {
                    "entrypoint": "plain_bin",
                    "runtime": "executable",
                    "manifest": {"label": "Non-exec Bin"},
                },
                "profile_unavail": {
                    "entrypoint": "vnode:make",
                    "runtime": "python",
                    "execution": "process",
                    "runtime_profile": "missing_port",
                    "manifest": {"label": "Unavail Profile"},
                },
            },
        },
        files={
            "st.py": _SIMPLE_STATE_MODULE,
            "vendor/python/common/node_vend_helper.py": "OK = True\n",
            "vnode.py": "import node_vend_helper\ndef make(ctx): return node_vend_helper.OK\n",
            f"bin/{plat}/plain_bin": "#!/bin/sh\nexit 0\n",
        },
    )

    runtime = load_mod_runtime(_base_config("1mod.edge/s"), built_in_root=root)
    try:
        by_local = {spec.local_name: spec for spec in runtime.node_specs}
        assert by_local["vend_inproc"].node_name.startswith("node_1mod_edge")
        assert by_local["vend_inproc"].factory is not None
        assert any("bundled dependencies in-process" in w for w in by_local["vend_inproc"].warnings)
        assert "missing executable" in (by_local["ros_no_exe"].unavailable_error or "")
        assert "not executable" in (by_local["bin_nonexec"].unavailable_error or "")
        assert "unavailable" in (by_local["profile_unavail"].unavailable_error or "")
    finally:
        runtime.close()
        runtime.close()  # double-close idempotent for _PythonExportSession/_VendorSession

    # Symlink escape checks for executable, command and cwd
    outside_dir = tmp_path / "outside"
    outside_dir.mkdir()
    outside_exe = outside_dir / "ext.sh"
    outside_exe.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
    outside_exe.chmod(0o755)

    for case_name, setup_link, node_cfg, err_match in [
        (
            "exec_escape",
            lambda d: (
                (d / "bin" / plat).mkdir(parents=True, exist_ok=True),
                (d / "bin" / plat / "link_bin").symlink_to(outside_exe),
            ),
            {"entrypoint": "link_bin", "runtime": "executable", "manifest": {"label": "X"}},
            "escapes the platform bin directory",
        ),
        (
            "cmd_escape",
            lambda d: (d / "link_cmd.sh").symlink_to(outside_exe),
            {"entrypoint": "link_cmd.sh", "runtime": "command", "manifest": {"label": "X"}},
            "escapes the Mod directory",
        ),
        (
            "cwd_escape",
            lambda d: (
                (d / "ok.sh").write_text("#!/bin/sh\nexit 0\n", encoding="utf-8"),
                (d / "ok.sh").chmod(0o755),
                (d / "link_cwd").symlink_to(outside_dir),
            ),
            {
                "entrypoint": "ok.sh",
                "runtime": "command",
                "cwd": "link_cwd",
                "manifest": {"label": "X"},
            },
            "escapes the Mod directory",
        ),
    ]:
        c_root = tmp_path / f"sym_{case_name}"
        c_mod = _write_mod(
            c_root,
            "acme.sym",
            manifest_overrides={
                "states": {"s": {"factory": "st:SimpleState"}},
                "nodes": {"n": node_cfg},
            },
            files={"st.py": _SIMPLE_STATE_MODULE},
        )
        setup_link(c_mod)
        with pytest.raises(ValueError, match=err_match):
            load_mod_runtime(_base_config("acme.sym/s"), built_in_root=c_root)

