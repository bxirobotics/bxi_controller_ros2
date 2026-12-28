#!/usr/bin/env bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
target="${1:?missing install prefix}"
test -x "$target/lib/bxi_rl_framework/bxi_rl_manager"
install -d "$target/script" "$target/script/udev" "$target/tools/diagnostics"
install -m 0755 bxi_rl_manager_start.sh bxi_input_controller_start.sh bxi_camera_start.sh switch_test_pro.sh switch_usr_pro.sh bxi-imu-link bxi-battle-dragon-link "$target/script/"
install -m 0644 bxi-rl-manager.service bxi-input-controller.service bxi-camera.service bxi-imu-link.service "$target/script/"
install -m 0644 udev/70-bxi-imu.rules udev/70-bxi-bat.rules udev/70-bxi-remote.rules "$target/script/udev/"
if [[ -f ../tools/diagnostics/process_scheduling.py ]]; then
    install -m 0755 ../tools/diagnostics/process_scheduling.py "$target/tools/diagnostics/process_scheduling.py"
fi
