# bxi_controller_ros2

[中文](./README.md)

This repository provides the reinforcement learning (RL) motion control framework and zero-GIL (Global Interpreter Lock) C++ real-time engine for BXI ELF3 humanoid robots. It runs on the main control board (RK3588) or a simulation host (Ubuntu 22.04). All nodes communicate over ROS 2 default Domain 0 (`/etc/bxi/dds.env` bound to `eth0`).

Full-stack documentation lives in `bxi_rc_ros2`:
- Motion control lifecycle and Mod development: `bxi_rc_ros2/docs/05-motion-control-and-mods.md`
- Simulation and URDF reference: `bxi_rc_ros2/docs/09-simulation-and-urdf.md`
- GitHub Wiki: <https://github.com/bxirobotics/bxi_controller_ros2/wiki>

---

## Architecture and Data Flows

### 1. Resident Lifecycle and Parallel Power-On

The main control board runs `bxi-rl-manager.service` (`bxi_rl_manager`) continuously alongside hardware services. On an activation request from the App or gamepad, the manager launches an RL Worker that powers on motors and loads models in parallel.

```mermaid
sequenceDiagram
    participant Caller as App or Gamepad
    participant Mgr as bxi-rl-manager Standby
    participant Worker as RL Worker
    participant HW as bxi-hardware 1 kHz Resident

    Caller->>Mgr: Call /rl/runtime/set_active data=true
    Mgr->>Worker: Launch from conf or /run/bxi/rl_override.json
    par Branch A - Hardware Power-On
        Worker->>HW: Wait for first IMU, then call /hardware/robot_reset step=1 owner_id lease 15000 ms
        HW-->>Worker: Return success, full closed-loop control enabled directly
    and Branch B - Model Loading
        Worker->>Worker: Load Mod state machine and ONNX/RKNN policies
    end
    Worker->>HW: Publish first /hardware/actuators_cmds frame
    Worker->>Mgr: Publish /rl/runtime/worker_ready worker_id:owner_id
    Mgr-->>Caller: Return success and update /rl/runtime/status
```

### 2. Zero-GIL Real-Time Control Data Flow

`bxi_fast_io` (Python extension module `bxi_rt_native`) executes high-rate sensor I/O and control loops in C++ threads without Python GIL jitter. Standard policies run at `50 Hz`; suspended factory tests run at `200 Hz`.

```mermaid
flowchart LR
    IMU["/hardware/imu_data (IMU 200-500 Hz)"] --> FIO
    JS["/hardware/actuator_states (Joint States 1 kHz)"] --> FIO
    MC["/motion_commands (Remote and Velocity Cmds)"] --> FIO

    subgraph FastIO["bxi_fast_io (bxi_rt_native)"]
        FIO["C++ FastIoBridge RX Thread (CPU 5, BXI_FAST_IO_CPU=5)"]
        ENG["C++ RtControlEngine Loop (CPU 4, SCHED_FIFO 90, 50/200 Hz)"]
        FIO -->|"Lock-Free Triple-Buffer Snapshot"| ENG
    end

    ENG -->|"/hardware/actuators_cmds (with owner_id)"| HW["bxi_hardware 1 kHz Loop (CPU 7, SCHED_FIFO 85)"]
```

### 3. Build, One-Shot Test, and Atomic Install Flow

`./build.sh` supports local incremental builds, one-shot hardware trials (`--once`), and atomic system installs (`--install`).

```mermaid
flowchart TD
    SRC["Source Tree Changes"] --> BUILD["Run ./build.sh"]
    BUILD -->|"Default (no install flag)"| LOCAL["Build into ./install (/opt/bxi untouched)"]
    BUILD -->|"--once (with --no-build/--factory/--launch/--package)"| OVR["Write /run/bxi/rl_override.json"]
    OVR -->|"Next App or Gamepad Start"| TEST["Launch Worker from current ./install"]
    TEST -->|"Stop, reboot, or ./build.sh --clear"| RECOVER["Restore /opt/bxi/bxi_controller_ros2 automatically"]
    BUILD -->|"--install (requires stopped RL and no OTA lock)"| STAGE["Atomically replace /opt/bxi/bxi_controller_ros2 and .version"]
    STAGE --> SVC["Sync systemd units and restart bxi-rl-manager and bxi-input-controller"]
```

---

## Packages and Robot Descriptions

### Repository Packages (`src/`, 6 ROS 2 packages)

| Package | Host | Role |
| :--- | :--- | :--- |
| `bxi_rl_framework` | Main board / Dev PC | Generic RL framework and resident `bxi_rl_manager`; reads `/var/lib/bxi/bxi_rl_manager.conf` |
| `bxi_fast_io` | Main board / Dev PC | C++ zero-GIL sensor bridge and real-time scheduler (`bxi_rt_native`) |
| `bxi_example_py_elf3` | Main board / Dev PC | ELF3 policies, state machine config, built-in Mods, and factory Mods |
| `remote_controller` | Main board / Dev PC | Gamepad, CRSF (`921600 bps`), and keyboard input arbiter |
| `bxi_depth_camera` | Main board / Compute board | Standalone C++ depth camera node (RealSense and Orbbec Gemini 335, default `30 Hz`) |
| `remote_py_test` | Dev PC / Main board | Python motion test utility (`COLCON_IGNORE`; run via `tools/remote_motion_test.py`) |

### Built-In and Factory Mods (`src/bxi_example_py_elf3/`)

- **Built-in Mods (`mods/`, loaded in user mode)**:
  - `com.bxi.basic_actions`: walk (`normal`), `zero_torque`, `imu_protection`, `pd_brake`, `initial_pos`, `dance`, `recover`, `normal_run`, `amp_run`, `applause`, `hello`, `lie_down`.
  - `com.bxi.forward_flip`: forward flip (`visibility: public`).
  - `com.bxi.back_flip`: back flip (`visibility: protected`).
- **Factory Mods (`factory_mods/`, loaded in factory mode)**:
  - `com.bxi.suspended_tests`: automatic forward/backward walk and `200 Hz` suspended joint range, vibration sweep, running, and sequential tests.
  - `com.bxi.execution_suite`: CXK, SONIC 06, and SONIC 11 tracking evaluation with offline HTML/JSON/CSV reports.

### Underlying Binary Packages (`/opt/bxi/bxi_ros2_pkg`, 8 ROS 2 packages)

Hardware drivers and MuJoCo live in [`bxi_ros2_pkg`](https://github.com/bxirobotics/bxi_ros2_pkg): `communication`, `bxi_hardware`, `bxi_hardware_head`, `hardware_canfd`, `bxi_imu`, `bxi_bms`, `bxi_audio`, and `mujoco`.

ROS 2 simulation architecture: ![ROS2 structure simulation](docs/ROS2_structure_simulation.png)

ROS 2 hardware architecture: ![ROS2 structure hardware](docs/ROS2_structure_hardware.png)

### Robot Descriptions (`resources/`, 8 URDF Sets)

| Directory | DoF & Configuration | URDF File |
| :--- | :--- | :--- |
| `elf3_dof29` | 29 DoF base | `urdf/elf3.urdf` |
| `elf3_dof29_hand` | 29 DoF with hands | `urdf/elf3.urdf` |
| `elf3_dof31_head1` | 31 DoF (Head1) | `urdf/elf3_dof31_head1.urdf` |
| [`elf3_dof31_head1_gripper`](resources/elf3_dof31_head1_gripper/README.md) | 31 DoF Head1 + dual grippers | `urdf/elf3_dof31_head1_gripper.urdf` |
| `elf3_dof31_head1_modelhand` | 31 DoF Head1 + model hands | `urdf/elf3_dof31_head1_modelhand.urdf` |
| `elf3_dof31_head2` | 31 DoF (Head2) | `urdf/elf3_dof31_head2.urdf` |
| [`elf3_dof31_head2_gripper`](resources/elf3_dof31_head2_gripper/README.md) | 31 DoF Head2 + dual grippers | `urdf/elf3_dof31_head2_gripper.urdf` |
| `elf3_dof31_head2_modelhand` | 31 DoF Head2 + model hands | `urdf/elf3_dof31_head2_modelhand.urdf` |

External USD/XML reference: [unofficial models](https://github.com/MelodyAI/TienKung-Lab-bxi/tree/main/legged_lab/assets/elf3_lite).

---

## Quick Build and Simulation

Requirements: `Ubuntu 22.04`, ROS 2 `Humble`, and `libglfw3-dev` for MuJoCo simulation.

### 1. Incremental Build (Dev PC or Main Board, no sudo)

1. Source ROS 2 and `/opt/bxi/bxi_ros2_pkg`.
2. Run `./build.sh` in the repository root.
3. Source `./install/setup.bash`.

```bash
# Host: Dev PC or main board (no sudo)
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
./build.sh
source ./install/setup.bash
```

On RK3588 (ARM64), `./build.sh` checks and converts missing RKNN models automatically.

### 2. Run MuJoCo Simulation (Dev PC, no sudo)

Simulation topics use the `simulation/` prefix and follow the same first-IMU check and single-step `reset_step=1` activation flow as hardware, plus `simulation/odom` odometry.

1. Start the simulator and controller in Terminal 1 (`demo` sends `step=1, release=true` automatically to release the virtual suspension and enter `normal`).
2. Start the keyboard remote controller in Terminal 2 to walk.

```bash
# Host: Dev PC (Terminal 1, no sudo)
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
source ./install/setup.bash
ros2 launch bxi_example_py_elf3 example_launch_demo.py

# Host: Dev PC (Terminal 2, no sudo)
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
source ./install/setup.bash
ros2 launch remote_controller remote_controller_keyboard.launch.py
```

---

## Hardware Testing, Installation, and Services

> **WARNING**
> Large humanoid robots move with high kinetic energy. Test every code or policy change in MuJoCo simulation first. Keep the physical emergency stop within reach during all hardware tests.

### 1. One-Shot Hardware Trial (Main Board, sudo prompted if needed)

Use `--once` to run `./install` on the next activation without modifying `/opt/bxi/bxi_controller_ros2`.

```bash
# Host: Main board (script invokes sudo when writing /run/bxi/rl_override.json)
./build.sh --once

# Skip rebuild and select a custom launch file
./build.sh --once --no-build --package bxi_example_py_elf3 --launch example_demo_hw.launch.py

# Cancel a pending one-shot trial
./build.sh --clear
```

> **CAUTION**
> `--once` overrides only the on-demand RL Worker. Resident `bxi_rl_manager` and `remote_controller` still run from `/opt/bxi`; use `--install` after modifying either resident service.

### 2. Atomic System Install (Main Board, script invokes sudo)

> **WARNING**
> `./build.sh --install` replaces `/opt/bxi/bxi_controller_ros2` atomically and restarts resident control services. Stop any running controller via gamepad Back or the App before running `--install`.

```bash
# Host: Main board (script invokes sudo)
./build.sh --install

# Optional flags: skip restart / custom version tag / custom target directory
./build.sh --install --no-restart --version local-dev --target /opt/bxi/bxi_controller_ros2
```

### 3. Manual Hardware Launch (Main Board, no sudo)

Use resident `bxi-rl-manager.service` for normal operation. Launch manually only for debugging (`example_launch_demo_hw.py` points to `example_demo_hw.launch.py`):

```bash
# Host: Main board (manual debugging, no sudo)
ros2 launch bxi_example_py_elf3 example_demo_hw.launch.py \
  imu_runtime_timeout_sec:=1.0
```

`example_demo_hw.launch.py` accepts only `imu_runtime_timeout_sec` (default `1.0 s`). Head parameters belong to `bxi_hardware_launch.py`:

```bash
# Host: Main board (hardware debugging, no sudo)
ros2 launch bxi_hardware bxi_hardware_launch.py \
  robot_config_file:=/opt/bxi/robot_config.yaml \
  enable_head:=auto
```

### 4. Device Rules and Autostart Services (Main Board)

Services load `/etc/bxi/dds.env` (default Domain 0 on `eth0`, `wlan0` excluded). Never set `ROS_DOMAIN_ID`.

```bash
# Host: Main board (scripts invoke sudo internally)
bash ./script/deploy_device_links.sh
bash ./script/deploy_autostart.sh
```

See [`script/README.md`](script/README.md) for full script details.

---

## Real-Time Pinning, Safety, and Operations

### RK3588 Main Board CPU Affinity

Configured via `/etc/bxi/rt_pinning.env` and `src/bxi_example_py_elf3/config/elf3_state_machine.yaml`:
- `CPU 4` (A76): RL control and inference `bxi-control` (`BXI_RL_CONTROL_CPU=4`, `SCHED_FIFO 90`).
- `CPU 5` (A76): C++ zero-GIL sensor receiver `bxi-fast-io` (`BXI_FAST_IO_CPU=5`).
- `CPU 7` (A76): `1 kHz` hardware main loop (`BXI_HW_CONTROL_CPU=7`, `SCHED_FIFO 85`).
- `CPU 3` (A55): Dedicated IMU core (`irq/103` `SCHED_FIFO 85` + `bxi-imu-reader` `SCHED_FIFO 80`).
- `CPU 2` (A55): PCIe CAN-FD RX polling (`BXI_PCI_RX_CPU=2`).
- `CPU 0, 1, 6`: Shared non-RT pool (`BXI_EXAMPLE_BG_CPU=6`, gateway, voice, diagnostics).

### Ownership Lock and Hardware Protection

- **Ownership lock**: Each Worker creates a unique `owner_id` for `/hardware/robot_reset` and `ActuatorCmds`. On `ERROR_LOCKED_BY_OTHER`, the Worker exits without taking control. On exit, it sends `step=0` to power down and release the lock.
- **Command watchdog**: A `50 ms` gap logs a warning. A `1000 ms` gap disables motor power and requires reinitialization.
- **Error counter**: Motors disable when the counter exceeds `100000` (`ERROR_CNT_MAX`). Overspeed adds `+21`, overtorque adds `+29`, and a valid frame subtracts `-1` (floor `0`).
- **Position limit**: Hardware blocks motion further past limits without increasing the error counter.

### Runtime Timing and CPU Telemetry

Defaults in `src/bxi_example_py_elf3/config/elf3_state_machine.yaml`:
- Control period `period_sec: 0.02 s` (`50 Hz`), compute budget `compute_budget_sec: 0.005 s` (`5 ms`).
- Wakeup jitter over `deadline_tolerance_sec` (`0.001 s`) enters INFO summaries; deadline overruns log throttled warnings every `5.0 s`.
- The maintenance thread samples `/proc/stat` at `maintenance_hz` (`5.0 Hz`) and reports normalized `0–100%` CPU usage every `statistics_interval_sec` (`60.0 s`).

### RKNN Runtime Setup (Main Board)

ARM64 release packages bundle RKNN models, `.rknn.build.json` contracts, RKNN Lite 2.3.2, and `librknnrt.so` alongside ONNX fallbacks.

```bash
# Host: Main board (install requires sudo; check does not)
sudo -H /opt/bxi/bxi_controller_ros2/deploy_environment.sh
/opt/bxi/bxi_controller_ros2/deploy_environment.sh --check
```

Run `python3 tools/build_rknn_release.py --check` on a dev PC to verify model contracts offline.

### Unit Tests (Dev PC or Main Board, no sudo)

```bash
# Host: Dev PC or main board (no sudo)
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/setup.bash
colcon test --packages-select bxi_fast_io
python3 -m pytest src/bxi_rl_framework/test src/bxi_example_py_elf3/test src/remote_py_test/test
```

---

## Subdirectory Documentation

- Deployment scripts: [`script/README.md`](script/README.md)
- Depth camera node: [`src/bxi_depth_camera/README.md`](src/bxi_depth_camera/README.md)
- Remote controller and graceful shutdown: [`src/remote_controller/README.md`](src/remote_controller/README.md)
- Head1 / Head2 gripper models: [`resources/elf3_dof31_head1_gripper/README.md`](resources/elf3_dof31_head1_gripper/README.md), [`resources/elf3_dof31_head2_gripper/README.md`](resources/elf3_dof31_head2_gripper/README.md)
- MuJoCo universal test terrain: [`src/bxi_example_py_elf3/data/mujoco_simulation/terrains/universal_test/README.md`](src/bxi_example_py_elf3/data/mujoco_simulation/terrains/universal_test/README.md)
- Factory Mods: [`com.bxi.suspended_tests`](src/bxi_example_py_elf3/factory_mods/com.bxi.suspended_tests/README.zh-CN.md), [`com.bxi.execution_suite`](src/bxi_example_py_elf3/factory_mods/com.bxi.execution_suite/README.zh-CN.md)
- Release tools, benchmarks, and hardware profiling: [`tools/README.md`](tools/README.md), [`tools/benchmark/README.md`](tools/benchmark/README.md), [`tools/diagnostics/elf3_perf/README.md`](tools/diagnostics/elf3_perf/README.md)
