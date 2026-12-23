#!/usr/bin/env bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
target="${1:?missing install prefix}"
test -x "$target/lib/bxi_rl_framework/bxi_rl_manager"
install -d "$target/script" "$target/tools/diagnostics"
install -m 0755 bxi_rl_controller_start.sh ros_elf_launch_start.sh bxi_camera_start.sh switch_test_pro.sh switch_usr_pro.sh "$target/script/"
install -m 0644 bxi-rl-controller.service ros_elf_launch.service bxi-camera.service "$target/script/"
if [[ -f ../tools/diagnostics/process_scheduling.py ]]; then
    install -m 0755 ../tools/diagnostics/process_scheduling.py "$target/tools/diagnostics/process_scheduling.py"
fi
