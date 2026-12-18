#!/usr/bin/env bash
set -euo pipefail

export PASSWORD="${BXI_DEPLOY_PASSWORD:-Bxi12345go}"

sudo() {
    command sudo -S -p '' "$@" <<< "$PASSWORD"
}
export -f sudo

script_name="${BASH_SOURCE[0]##*/}"
printf '[进入脚本] %s\n' "$script_name" >&2
service_snapshot_ready=0
switched=0
deployed=0
# These download entry points can run against an older deploy_autostart.sh.
# Save the actual unit files, drop-ins and enablement links before prepare.
unit_dirs=(/etc/systemd/system /run/systemd/system /usr/local/lib/systemd/system /usr/lib/systemd/system /lib/systemd/system)
unit_paths() {
    local dir service
    local -A seen=()
    for dir in "${unit_dirs[@]}"; do
        [[ -d "$dir" ]] || continue
        dir=$(realpath "$dir") || return 1
        [[ -z "${seen[$dir]:-}" ]] || continue
        seen[$dir]=1
        for service in "${services[@]}"; do
            sudo find -H "$dir" \( -name "$service" -o -name "$service.d" -o -name "$service.wants" \
                -o -name "$service.requires" -o -lname "*/$service" -o -lname "$service" \) \
                -printf '%p\0' -prune || return 1
        done
    done
}

restore_deployment() {
    local path service
    for service in "${services[@]}"; do
        if systemctl is-active --quiet "$service"; then
            sudo systemctl stop "$service" || return 1
        fi
    done
    if (( runtime_switched )); then
        sudo mv -- "$runtime" "$runtime_stage/failed" || return 1
    fi
    if sudo test -e "$runtime_stage/previous" || sudo test -L "$runtime_stage/previous"; then
        sudo mv -- "$runtime_stage/previous" "$runtime" || return 1
    fi
    if [[ -d "$backup/bxi_rl_controller_ros2_example" ]]; then
        sudo rm -rf -- "$project" || return 1
        sudo mv -- "$backup/bxi_rl_controller_ros2_example" "$project" || return 1
    elif (( switched )); then
        sudo rm -rf -- "$project" || return 1
    fi
    if [[ -f "$backup/robot_config.yaml" ]]; then
        sudo install -m 0644 "$backup/robot_config.yaml" "$robot_config" || return 1
    elif (( config_installed )); then
        sudo rm -f -- "$robot_config" || return 1
    fi
    unit_paths > "$stage/current-units" || return 1
    while IFS= read -r -d '' path; do
        sudo rm -rf -- "$path" || return 1
    done < "$stage/current-units"
    sudo tar -xf "$backup/service.tar" -C / || return 1
    sudo systemctl daemon-reload || return 1
    for service in "${active_services[@]}"; do
        sudo systemctl start "$service" || return 1
    done
}
cleanup() {
    script_status=$?
    if (( script_status != 0 && service_snapshot_ready && !deployed )); then
        restore_deployment || echo "Rollback incomplete; inspect $backup" >&2
    fi
    if [[ -n "${stage:-}" ]]; then rm -rf -- "$stage" || true; fi
    printf "[离开脚本] %s (退出码=%s)\n" "$script_name" "$script_status" >&2
    exit "$script_status"
}
trap cleanup EXIT

workspace=/home/bxi/bxi_ws
project="$workspace/bxi_rl_controller_ros2_example"
repository_url="https://download.bxirobotics.cn/d/ELF3/bxi_rl_controller_ros2_example/robot_test/bxi_rl_controller_ros2_example.tar.gz"
services=(bxi-rl-controller.service ros_elf_launch.service)
runtime=/opt/bxi/bxi_rl_controller_ros2_example
runtime_switched=0

trap 'printf "\n已取消部署。\n" >&2; exit 130' INT
printf '\n========== 文件覆盖警告 ==========\n' >&2
printf '接下来将覆盖或替换现有工程、/opt/bxi/bxi_rl_controller_ros2_example、机器人配置、udev 规则和自启动服务配置。\n' >&2
printf '5 秒后自动继续；按 q 或 Ctrl+C 退出（q 无需回车）。\n\n' >&2
wait_until=$((SECONDS + 5))
while ((SECONDS < wait_until)); do
    if IFS= read -r -s -n 1 -t "$((wait_until - SECONDS))" cancel_key; then
        if [[ "$cancel_key" == q || "$cancel_key" == Q ]]; then
            printf '\n已取消部署。\n' >&2
            exit 0
        fi
    else
        remaining=$((wait_until - SECONDS))
        if ((remaining > 0)); then sleep "$remaining"; fi
    fi
done
trap - INT

for command_name in sudo timeout systemctl wget tar grep sed udevadm flock chmod hostname mkdir mktemp realpath bash systemd-analyze cp mv rm install dirname awk; do
    type -P "$command_name" >/dev/null || { echo "missing command: $command_name" >&2; exit 1; }
done
[[ -f /opt/bxi/bxi_ros2_pkg/setup.bash ]] || { echo 'missing bxi_ros2_pkg/setup.bash' >&2; exit 1; }

sudo -v
mkdir -p "$workspace" /home/bxi/.cache/bxi-build/deploy /home/bxi/bxi_archive
stage="$(mktemp -d /home/bxi/.cache/bxi-build/deploy/test-pro.XXXXXX)"
candidate="$stage/bxi_rl_controller_ros2_example"
download_source() {
    wget --timeout=30 --tries=2 -O "$stage/source.tar.gz" "$repository_url" &&
        tar -xzf "$stage/source.tar.gz" -C "$stage"
}
if ! download_source; then
    echo 'source download failed; retrying once without replacing the current project' >&2
    rm -rf -- "$candidate"
    download_source
fi
for name in build.sh script/stage_runtime.sh script/bxi-rl-controller.service script/bxi_rl_controller_start.sh script/ros_elf_launch.service script/udev/70-bxi-{bat,imu,remote}.rules script/bxi-battle-dragon-link script/bxi-imu-link script/bxi-imu-link.service; do
    [[ -f "$candidate/$name" ]] || { echo "repository lacks $name" >&2; exit 1; }
done

scripts="$candidate/script"
for name in deploy_autostart.sh deploy_device_links.sh generate_robot_config.sh; do
    [[ -f "$scripts/$name" ]] || { echo "missing $scripts/$name" >&2; exit 1; }
    bash -n "$scripts/$name"
done
robot_config=/opt/bxi/robot_config.yaml
BXI_ROBOT_CONFIG_FILE="$stage/robot_config.yaml" bash "$scripts/generate_robot_config.sh"
bash -n "$candidate/build.sh"
SYSTEMD_UNIT_PATH=/usr/lib/systemd/system:/lib/systemd/system systemd-analyze --generators=no verify "$scripts/ros_elf_launch.service"

backup="$(mktemp -d /home/bxi/bxi_archive/pre-deploy.XXXXXX)"
if [[ -e "$robot_config" || -L "$robot_config" ]]; then
    sudo cp -pL -- "$robot_config" "$backup/robot_config.yaml"
fi

active_services=()
for service in "${services[@]}"; do
    systemctl is-active --quiet "$service" && active_services+=("$service")
done
runtime_stage="$(sudo mktemp -d /opt/bxi/.rl-deploy.XXXXXX)"
config_installed=0
unit_paths | sed -z 's|^/||' | sort -zu > "$stage/previous-units"
sudo tar -cf "$backup/service.tar" -C / --null -T "$stage/previous-units"
service_snapshot_ready=1
BXI_AUTOSTART_MODE=prepare bash "$scripts/deploy_autostart.sh"
if [[ -e "$project" ]]; then
    sudo mv "$project" "$backup/"
    echo "previous project retained at $backup/bxi_rl_controller_ros2_example"
fi
mv "$candidate" "$project"
switched=1
scripts="$project/script"

bash "$scripts/deploy_device_links.sh"
cd "$project"
sudo rm -rf -- "$project/build" "$project/install" "$project/log"
bash -c '
    source /opt/ros/humble/setup.bash || exit $?
    source /opt/bxi/bxi_ros2_pkg/setup.bash || exit $?
    printf "[进入脚本] build.sh\n" >&2
    build_status=0
    bash build.sh || build_status=$?
    printf "[离开脚本] build.sh (退出码=%s)\n" "$build_status" >&2
    exit "$build_status"
'
[[ -f install/setup.bash ]] || { echo 'build did not produce install/setup.bash' >&2; exit 1; }
bash script/stage_runtime.sh "$project/install"
sudo cp -a --no-preserve=ownership "$project/install" "$runtime_stage/new"
if sudo test -e "$runtime" || sudo test -L "$runtime"; then
    sudo mv -- "$runtime" "$runtime_stage/previous"
fi
sudo mv -- "$runtime_stage/new" "$runtime"
runtime_switched=1
config_installed=1
sudo install -m 0644 "$stage/robot_config.yaml" "$robot_config"
echo "deployment backup: $backup"
BXI_AUTOSTART_MODE=start bash "$scripts/deploy_autostart.sh"
deployed=1
sudo mv -- "$runtime_stage" "$backup/runtime"
echo "test deployment complete: $project (service=$(systemctl is-active "$service"))"
