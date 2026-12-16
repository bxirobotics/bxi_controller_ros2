# AGENTS.md

- 停机脚本单测：`python3 -m pytest src/remote_controller/test/test_stop_robot.py`。
- **进程边界**：`hardware_elf3`/`bxi-imu`/`bxi-bms`/`bxi-voice` 由 systemd 常驻托管；本仓 launch 与 `stop_robot.sh` 仅启停 RL 控制器自身，严禁重复拉起或误杀常驻服务；严禁设置 `ROS_DOMAIN_ID`。
- **硬件锁客户端**：启动生成唯一 `owner_id` 透传给 `/hardware/robot_reset` 与 `ActuatorCmds`；`reset_step=1` 超时 ≥10s；遇 `ERROR_LOCKED_BY_OTHER` 立即安全退出、严禁强抢；退出时发 `reset_step=0` 释锁。
- **实时与视觉约束**：复用 `ros_node._fast_io`（C++ 零 GIL），严禁在 Python 中重复订阅 1 kHz/500 Hz 话题；`com.bxi.normal_depth` 仅在视觉行走态按需订阅压缩深度，切出立即退订。
- **日志契约**：前缀 `[RL]`（IMU/BMS `[HW]`、脚本 `[Sys]`），高频异常 5s 单调时钟节流；保留 `ScopedLoggers` 名称映射与 `SubprocessLogRouter` 协议前缀。
