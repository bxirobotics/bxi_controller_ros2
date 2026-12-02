"""Exercise standalone downloaders' rollback against an isolated unit tree."""

from pathlib import Path
import subprocess

import pytest


@pytest.mark.parametrize("script", ["usr_pro.sh", "test_pro.sh"])
@pytest.mark.parametrize("active,enabled", [(True, False), (False, True), (True, True)])
def test_failed_deploy_restores_units_and_state(tmp_path, script, active, enabled):
    source = Path(__file__).with_name(script).read_text()
    functions = source[source.index("service_snapshot_ready=0"):source.index("workspace=")] + '\nunit_dirs=("$units")\n'
    snapshot = source[source.index("service_was_active=0"):source.index("BXI_AUTOSTART_MODE=prepare")]
    units = tmp_path / "units"
    service = "ros_elf_launch.service"
    unit, dropin, wants = units / service, units / f"{service}.d", units / "default.target.wants"
    dropin.mkdir(parents=True)
    wants.mkdir(parents=True)
    unit.write_text("original")
    (dropin / "local.conf").write_text("override")
    link = wants / service
    if enabled:
        link.symlink_to(unit)
    if active:
        (tmp_path / "running").touch()
    harness = (
        'service=ros_elf_launch.service; units=$PWD/units; stage=$PWD/stage; backup=$PWD/backup\n'
        'project=$PWD/project; robot_config=$PWD/config; script_name=test; mkdir "$stage" "$backup"\n'
        'sudo() { "$@"; }\n'
        'systemctl() { case "$1" in is-active) [[ -f running ]];; stop) rm -f running;; start) touch running;; daemon-reload) return 0;; *) return 1;; esac; }\n'
        + functions + snapshot +
        'mkdir "$backup/bxi_rl_controller_ros2_example" "$project"\n'
        'touch "$backup/bxi_rl_controller_ros2_example/original"\n'
        'switched=1; rm -rf "$units/$service.d"; echo candidate > "$units/$service"\n'
        'ln -sf "$units/$service" "$units/default.target.wants/$service"; touch running; exit 42\n'
    )
    run = subprocess.run(["bash", "-eu", "-o", "pipefail", "-c", harness], cwd=tmp_path, capture_output=True, text=True)
    assert run.returncode == 42, run.stderr
    assert "Rollback incomplete" not in run.stderr
    assert unit.read_text() == "original" and (dropin / "local.conf").read_text() == "override"
    assert link.is_symlink() == enabled and (tmp_path / "running").exists() == active
    assert (tmp_path / "project/original").exists()
