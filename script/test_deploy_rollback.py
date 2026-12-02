"""Exercise the standalone downloaders' rollback against an isolated unit tree."""
from pathlib import Path
import subprocess

import pytest


@pytest.mark.parametrize("script", ["usr_pro.sh", "test_pro.sh"])
@pytest.mark.parametrize("active,enabled", [(True, False), (False, True), (True, True)])
def test_failed_deploy_restores_units_and_state(tmp_path, script, active, enabled):
    source = Path(__file__).with_name(script).read_text()
    # Run the real snapshot, EXIT trap and rollback. Stop before the installer
    # would interact with the host and map systemd discovery to our fixture.
    functions = source[source.index("service_snapshot_ready=0"):source.index("workspace=")]
    functions += '\nunit_dirs=("$units")\n'
    snapshot = source[source.index("service_was_active=0"):source.index("BXI_AUTOSTART_MODE=prepare")]
    units = tmp_path / "units"
    units.mkdir()
    service = "ros_elf_launch.service"
    unit = units / service
    unit.write_text("original")
    dropin = units / (service + ".d")
    dropin.mkdir()
    (dropin / "local.conf").write_text("override")
    wants = units / "default.target.wants"
    wants.mkdir()
    link = wants / service
    if enabled:
        link.symlink_to(unit)
    if active:
        (tmp_path / "running").touch()
    run = subprocess.run(
        ["bash", "-eu", "-o", "pipefail", "-c", """
service=ros_elf_launch.service
units=$PWD/units
stage=$PWD/stage
backup=$PWD/backup
project=$PWD/project
robot_config=$PWD/config
script_name=test
mkdir "$stage" "$backup"
# The archived paths all refer to files below the temporary directory.
sudo() { "$@"; }
systemctl() {
    case "$1" in
        is-active) [[ -f running ]];;
        stop) rm -f running;;
        start) touch running;;
        daemon-reload) return 0;;
        *) return 1;;
    esac
}
""" + functions + snapshot + """
mkdir "$backup/bxi_rl_controller_ros2_example" "$project"
touch "$backup/bxi_rl_controller_ros2_example/original"
switched=1
rm -rf "$units/$service.d"
echo candidate > "$units/$service"
ln -sf "$units/$service" "$units/default.target.wants/$service"
touch running
exit 42
"""], cwd=tmp_path, capture_output=True, text=True,
    )
    assert run.returncode == 42, run.stderr
    assert "Rollback incomplete" not in run.stderr
    assert unit.read_text() == "original"
    assert (dropin / "local.conf").read_text() == "override"
    assert link.is_symlink() == enabled
    assert (tmp_path / "running").exists() == active
    assert (tmp_path / "project/original").exists()
