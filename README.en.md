# bxi_rl_controller_ros2_example

[中文](./README.md)

This repository provides the RL motion control framework and zero-GIL real-time I/O engine for BXI humanoid robots. It also includes ELF3 policies, Mods, a remote controller node, and a depth camera node.

Full-stack documentation lives in `bxi_rc_ros2`:
- Motion control lifecycle and Mod development: `bxi_rc_ros2/docs/05-motion-control-and-mods.md`
- Simulation and URDF reference: `bxi_rc_ros2/docs/09-simulation-and-urdf.md`
- GitHub Wiki: <https://github.com/bxirobotics/bxi_rl_controller_ros2_example/wiki>

## Quick Build and Run

Requirements: `Ubuntu 22.04`, ROS 2 `Humble`, and `libglfw3-dev` for MuJoCo simulation.

### 1. Source Dependencies and Build

Source ROS 2 and `/opt/bxi/bxi_ros2_pkg`, then build from the repository root. On ARM64/RK3588, the script validates and converts missing RKNN models automatically:

```bash
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
./build.sh
source ./install/setup.bash
```

### 2. Run in MuJoCo Simulation

Simulation topics use the `simulation/` prefix and include a virtual suspension plus a global `odm` topic. Release the suspension in the viewer before walking:

```bash
# Start MuJoCo simulator and ELF3 controller
ros2 launch bxi_example_py_elf3 example_launch_demo.py

# Start keyboard remote controller
ros2 launch remote_controller remote_controller_keyboard.launch.py
```

### 3. Install or Run on Hardware

> Launch files with the `hw` suffix target real hardware (`hardware/` prefix). Verify every change in simulation first.

For on-robot local development, run an atomic install to `/opt/bxi/bxi_rl_controller_ros2_example`. The script sets `.version` to `local-dev`, syncs systemd units, and restarts `bxi-rl-controller` and `ros_elf_launch`. Official OTA packages can overwrite this install anytime:

```bash
./build.sh --install
# Options: --no-restart / --version <tag> / --target <dir>
```

In resident deployment, `bxi-hardware.service` runs continuously. The manager toggles the controller worker via `/rl/runtime/set_active`. Launch the controller manually (`example_launch_demo_hw.py` points to `example_demo_hw.launch.py`):

```bash
ros2 launch bxi_example_py_elf3 example_demo_hw.launch.py \
  imu_runtime_timeout_sec:=1.0
```

`example_demo_hw.launch.py` accepts only `imu_runtime_timeout_sec` (default `1.0` s). Head motor options `robot_config_file` (default `/opt/bxi/robot_config.yaml`) and `enable_head` (`auto`/`true`/`false`) belong to `bxi_hardware_launch.py` in `bxi_ros2_pkg`:

```bash
ros2 launch bxi_hardware bxi_hardware_launch.py \
  robot_config_file:=/opt/bxi/robot_config.yaml \
  enable_head:=auto
```

## Architecture and Package Structure

### This Repository (`src/`, 6 ROS 2 packages)

| Package | Purpose |
| :--- | :--- |
| `bxi_rl_framework` | Generic RL control framework and resident lifecycle manager (`bxi_rl_manager`), toggling workers via `/rl/runtime/set_active` and reading `/var/lib/bxi/rl_controller.conf` |
| `bxi_fast_io` | C++ zero-GIL sensor receiver and real-time scheduler (Python extension module `bxi_rt_native`) |
| `bxi_example_py_elf3` | ELF3 control policies, state machine config (`config/elf3_state_machine.yaml`), built-in Mods, and factory Mods |
| `remote_controller` | Gamepad, CRSF, and keyboard remote controller node |
| `bxi_depth_camera` | Standalone C++ depth camera node supporting Intel RealSense and Orbbec Gemini 335 |
| `remote_py_test` | Python remote control and motion test utilities |

### Underlying Binary Packages (`bxi_ros2_pkg`, 7 ROS 2 packages)

Hardware drivers and the MuJoCo simulator live in [`bxi_ros2_pkg`](https://github.com/bxirobotics/bxi_ros2_pkg) (`/opt/bxi/bxi_ros2_pkg`). The package set includes `communication`, `bxi_hardware`, `bxi_hardware_head`, `hardware_canfd`, `bxi_imu`, `bxi_bms`, and `mujoco`.

ROS 2 simulation architecture: ![ROS2 structure simulation](docs/ROS2_structure_simulation.png)

ROS 2 hardware architecture: ![ROS2 structure hardware](docs/ROS2_structure_hardware.png)

### Description Files (URDF)

`resources/` provides 8 ELF3 robot descriptions:

| Directory | DoF & Variant | URDF File |
| :--- | :--- | :--- |
| `elf3_dof29` | 29 DoF base | `urdf/elf3.urdf` |
| `elf3_dof29_hand` | 29 DoF with hands | `urdf/elf3.urdf` |
| `elf3_dof31_head1` | 31 DoF (2 DoF Head1) | `urdf/elf3_dof31_head1.urdf` |
| `elf3_dof31_head1_gripper` | 31 DoF Head1 + dual grippers (with MuJoCo XML) | `urdf/elf3_dof31_head1_gripper.urdf` |
| `elf3_dof31_head1_modelhand` | 31 DoF Head1 + model hands | `urdf/elf3_dof31_head1_modelhand.urdf` |
| `elf3_dof31_head2` | 31 DoF (2 DoF Head2) | `urdf/elf3_dof31_head2.urdf` |
| `elf3_dof31_head2_gripper` | 31 DoF Head2 + dual grippers | `urdf/elf3_dof31_head2_gripper.urdf` |
| `elf3_dof31_head2_modelhand` | 31 DoF Head2 + model hands | `urdf/elf3_dof31_head2_modelhand.urdf` |

External USD/XML models: [unofficial models](https://github.com/MelodyAI/TienKung-Lab-bxi/tree/main/legged_lab/assets/elf3_lite).

## Key Configuration and Setup

### Device Aliases and udev Rules

The remote controller reads `/dev/input/jsBattleDragon`. IMU maps to `/dev/ttyIMU`, and battery maps to `/dev/ttyBAT`. Install rules and the boot scan service from the repository root (backs up legacy `bxi-dev.rules`):

```bash
bash ./script/deploy_device_links.sh
```

Without udev rules, change `sources.gamepad.device` in `src/remote_controller/config/xbox_default.yaml` to `/dev/input/js0` for local debugging.

### Resident Services and Mode Switching

The main control board runs `bxi-rl-controller.service` and `ros_elf_launch.service`. Both load `/etc/bxi/dds.env` (default ROS Domain 0 on `eth0`, no `ROS_DOMAIN_ID`) and `/etc/bxi/rt_pinning.env`:

```bash
bash ./script/deploy_autostart.sh
```

Switch the launch target in `/var/lib/bxi/rl_controller.conf`:

```bash
# Switch to factory mode (example_factory_hw.launch.py with factory_mods)
bash ./script/switch_test_pro.sh

# Switch back to standard user mode (example_demo_hw.launch.py)
bash ./script/switch_usr_pro.sh
```

See [`script/README.md`](script/README.md) for deployment script details.

## Operational Boundaries and Release

### Startup and Control Ownership

Motors start disabled. The controller generates a unique `owner_id` for `/hardware/robot_reset` and `ActuatorCmds`:

1. `reset_step=1`: enables position control (`pos`, `kp`, `kd`) and moves joints to zero.
2. `reset_step=2`: enables full control (`pos`, `vel`, `tor`, `kp`, `kd`).
3. On exit, the controller sends `reset_step=0` to power down and release ownership. On `ERROR_LOCKED_BY_OTHER`, it exits safely without taking control.

### Command Watchdog and Hardware Protection

1. **Command watchdog**: missing commands over **50 ms** raise a warning. Missing commands over **1000 ms** trigger power-off disablement requiring reinitialization.
2. **Error counter**: motors disable when the hardware error counter reaches **`1000`**. Overspeed adds **`+21`**, overtorque adds **`+29`**, and a normal frame subtracts **`-1`** (minimum `0`).
3. **Position limit**: blocks motion further past the limit without incrementing the error counter.

### Runtime Timing and Host CPU Telemetry

Default parameters live in `src/bxi_example_py_elf3/config/elf3_state_machine.yaml`:
- Wakeup jitter over `deadline_tolerance_sec` (`0.001` s) logs in INFO summaries. Cycle deadline overruns emit throttled warnings.
- The maintenance thread samples `/proc/stat` at `maintenance_hz` (`5.0` Hz). It logs normalized `0–100%` CPU min/max/avg every `statistics_interval_sec` (default **`15.0`** s).

### RKNN Deployment and OTA 2.0 Release

- **RK3588 / RKNN**: ARM64 tarballs bundle non-quantized RKNN models, `.rknn.build.json` contracts, RKNN Lite 2.3.2 wheel, and `librknnrt.so`. ONNX models remain for fallback. After extracting to `/opt/bxi/`, run:

```bash
sudo -H /opt/bxi/bxi_rl_controller_ros2_example/deploy_environment.sh
/opt/bxi/bxi_rl_controller_ros2_example/deploy_environment.sh --check
```

- **OTA 2.0 Zero-Copy Release**: `.github/workflows/auto_release.yml` runs on `[self-hosted, linux, x64, local-ota]`. It builds x86_64 and ARM64 (with RKNN) artifacts and calls `/usr/local/bin/bxi-local-ota-ingest.sh` for local zero-copy signing into `/OTA2/`.

## Verification and Safety

### Unit Tests

```bash
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
colcon test --packages-select bxi_fast_io
python3 -m pytest src/bxi_rl_framework/test src/bxi_example_py_elf3/test src/remote_py_test/test
```

### Safety Notice

Large humanoid robots carry high physical risk. Verify controllers in MuJoCo simulation before hardware tests, and press the emergency stop immediately on any fault.
