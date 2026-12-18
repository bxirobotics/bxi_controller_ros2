#!/usr/bin/env bash
set -euo pipefail

target_dir=/opt/bxi/bxi_rl_controller_ros2_example
staging_dir="${target_dir}.staging.$$"
cleanup() {
    sudo rm -rf -- "$staging_dir"
}
trap cleanup EXIT

colcon build --merge-install --install-base "$staging_dir" --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=On \
    -DCMAKE_C_COMPILER_LAUNCHER=ccache \
    -DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
    -Wall -Wextra -Wpedantic

bash script/stage_runtime.sh "$staging_dir"

sudo rm -rf -- "$target_dir"
sudo mv -- "$staging_dir" "$target_dir"