# AGENTS.md

- 单测验证：`colcon test --packages-select bxi_fast_io`、`python3 -m pytest src/bxi_rl_framework/test src/bxi_example_py_elf3/test src/remote_py_test/test`。
- **进程边界**：`bxi_hardware`/`bxi-imu`/`bxi-bms`/`bxi-audio`/`bxi-rl-manager`/`bxi-input-controller` 由主控 systemd 常驻托管（`bxi_imu` 已归属 `bxi_ros2_pkg_src`）；通用运控框架与常驻生命周期管理器已拆出独立通用包 `bxi_rl_framework`（`bxi_rl_manager`，支持 `/var/lib/bxi/bxi_rl_manager.conf` `package=` 托管任意机型包，并支持 `./build.sh --once` / `--clear` 通过 `/run/bxi/rl_override.json` 挂接一次性源码临时测试，停机或重启后自动恢复 `/opt/bxi`），底层零 GIL IO/RT 引擎包已更名为 `bxi_fast_io`；运控启停统一经 `/rl/runtime/set_active`（`std_srvs/srv/SetBool`）并行上电与加载（异常自动回滚 `reset_step=0` 下电）；`stop_robot.sh` 严禁误杀常驻服务；手柄断连仅下发单帧零速边沿并由运控有效期兜底保持站立，严禁触发下电；严禁设置 `ROS_DOMAIN_ID`。
- **硬件锁客户端**：启动生成唯一 `owner_id` 透传给 `/hardware/robot_reset` 与 `ActuatorCmds`；`reset_step=1` 超时 ≥10s；遇 `ERROR_LOCKED_BY_OTHER` 立即安全退出、严禁强抢；退出时发 `reset_step=0` 释锁。
- **实时与视觉约束**：复用 `ros_node._fast_io`（C++ 零 GIL），严禁在 Python 中重复订阅 1 kHz/500 Hz 话题；`com.bxi.normal_depth` 仅在视觉行走态按需订阅压缩深度，切出立即退订。
- **日志契约**：前缀 `[RL]`（IMU/BMS `[HW]`、脚本 `[Sys]`），高频异常 5s 单调时钟节流；保留 `ScopedLoggers` 名称映射与 `SubprocessLogRouter` 协议前缀。
- **未发版零兼容原则**：新架构/新版本在用户明确告知“已正式发布”之前，严禁编写任何向后兼容、旧格式迁移、双轨回退或开发期过渡代码，架构演进一律一步到位并直接删除旧代码。
