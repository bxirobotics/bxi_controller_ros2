import json
import sys
from types import ModuleType

from bxi_example_py_elf3.framework import StateMachineInspector

BASE_CFG = {
    "initial_state": "com.example.demo/idle", "mod_paths": [],
    "graph": {"validate": True, "export": {"dot": "should-not-be-written.dot"}},
    "default_transition": "instant", "transition_profiles": {"instant": {"type": "instant"}},
}

MOD_CFG = {
    "schema": 1, "id": "com.example.demo", "name": "Inspector Test", "version": "1.0.0",
    "api": ">=4,<5", "enable": True, "entrypoint": "plugin:create_mod", "visibility": "public",
    "requires": [], "conflicts": [], "python_exports": [],
    "runtime_requirements": {
        "python": [{"import": "dependency_that_does_not_exist"}],
        "ros": [{"package": "ros_package_that_does_not_exist"}], "system": [],
    },
    "events": {"activate": {"slot": "btn_1", "value": 1}},
    "states": {
        "idle": {"inference_hz": 25, "manifest": {"label": "Idle", "priority": 10}},
        "active": {"manifest": {"label": "Active"}},
    },
    "nodes": {"helper": {
        "runtime": "command", "entrypoint": "missing-program", "execution": "process",
        "lifecycle": "state", "states": ["active"], "manifest": {"label": "Helper"},
    }},
    "routes": [{"from": "idle", "event": "activate", "to": "active"}], "actions": [],
}


def test_offline_inspector_is_static_json_safe_and_side_effect_free(tmp_path, monkeypatch):
    share = tmp_path / "share/bxi_example_py_elf3"
    (share / "config").mkdir(parents=True)
    mod = share / "mods/com.example.demo"
    mod.mkdir(parents=True)
    (share / "config/elf3_state_machine.yaml").write_text(json.dumps(BASE_CFG), encoding="utf-8")
    (mod / "mod.yaml").write_text(json.dumps(MOD_CFG), encoding="utf-8")
    (mod / "plugin.py").write_text("raise AssertionError('imported Mod code')\n", encoding="utf-8")
    ament, pkgs = ModuleType("ament_index_python"), ModuleType("ament_index_python.packages")
    pkgs.get_package_share_path = lambda _name: share
    ament.packages = pkgs
    monkeypatch.setitem(sys.modules, "ament_index_python", ament)
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", pkgs)
    inspector = StateMachineInspector.from_package()
    snap = inspector.snapshot(include_graph=True)
    assert snap["offline"] is True and snap["package"] == "bxi_example_py_elf3"
    assert snap["mods"][0]["status"] == "enabled" and snap["nodes"][0]["status"] == "declared"
    assert len(snap["graph"]["states"]) == 2 and snap["graph"]["states"][0]["inference_hz"] == 25.0
    assert snap["graph"]["states"][0]["behavior"] is None
    assert snap["graph"]["transitions"][0]["to"] == "com.example.demo/active"
    assert json.loads(json.dumps(snap)) == snap and not (tmp_path / "should-not-be-written.dot").exists()
    assert "graph" not in inspector.snapshot(include_graph=False) and "states" in inspector.graph()
