# AGENTS.md

## 分支与双机架构（`dev-dual-architecture`）

- 本仓库在 `dev-dual-architecture` 分支承载双机极简架构改动；默认仅做本地 commit，严禁擅自 `git push` 或 `git reset --hard`。
- **中文提交规范**：所有 Git commit message（标题与正文）必须使用中文（可保留英文 Conventional Commits 类型前缀，如 `feat(elf3): 中文说明`）。
- **无 `ROS_DOMAIN_ID` 自由通信**：已移除 `script/generate_ros_config.sh` 等域号推导脚本；双机统一不设 `ROS_DOMAIN_ID`（默认 Domain 0），通过 `/etc/bxi/dds.env` 锁 `eth0`、屏蔽 `wlan0`。

## 进程职责边界

- 主控上的 `hardware_elf3`、`bxi-imu`、`bxi-bms` 已由 systemd 开机常驻托管。
- 本仓库的 `launch/example_*_hw.launch.py`、`src/remote_controller/config/xbox_default.yaml` 与 `src/remote_controller/scripts/stop_robot.sh` **只负责启停 RL 控制器自身**，不得在 launch 中重复拉起 `hardware_elf3`/IMU/BMS，也不得在 `stop_robot.sh` 中误杀常驻硬件、IMU、BMS 或语音服务。

## 独占式硬件 `robot_reset` 客户端约束

- RL 控制器启动时必须生成进程级唯一 `owner_id`（如 `<hostname>:<node>:<pid>:<rand>`），在调用 `/hardware/robot_reset` 与发布每一帧 `/hardware/actuators_cmds` 时携带；`reset_step=1` 客户端等待超时须 ≥ `10.0s`（兼容常驻 `hardware_elf3` 拉起 `hardware_elf3_worker` 子进程与原版 3s 上电探活）。
- 必须同步检查 `RobotReset` 响应的 `is_success`：遇 `ERROR_LOCKED_BY_OTHER`（已有其他控制器持锁）时立即打印 `active_owner_id` 并安全退出，禁止绕过或强抢。
- 控制器正常退出或收到 `SIGINT`/`SIGTERM` 时，应尽量发送 `reset_step=0`（附带自身 `owner_id`）显式释放硬件锁。

## 统一日志规范

- **域前缀与文案**：统一采用「简洁中文短句 + 英文 `key=val`」单行格式，严禁运行期裸 `print`、`====` 多行装饰 Banner 与 ANSI 颜色码落盘。一级域前缀固定为：`[RL]`（RL 控制器 / 状态机 / 推理 / Mod / 遥控器）、`[HW]`（`bxi_imu` / `bxi_example_bms`）、`[Sys]`（Shell 启动与停机脚本）。
- **分级与节流**：`ERROR` 仅用于功能失效（急停强退用 `FATAL` 并先释放硬件锁），`WARN` 用于降级/重试/被拒，`INFO` 仅记关键状态变化与任务起止，稳态周期统计（30s IMU 诊断、60s 性能统计、BMS 稳态快照等）默认下沉 `DEBUG`。50 Hz 回调、服务等待与传感器抖动一律采用 5s 单调时钟（`STEADY_TIME`/`time.monotonic`）节流并附 `suppressed=N` 或边沿触发；串口自动探测未插设备不报 `ERROR`。
- **契约保留**：保留 `ScopedLoggers` 名称映射（`fw.*`、`com.<mod>`、`com.<mod>.state.*`、`com.<mod>.node.*`）与 `SubprocessLogRouter` 协议前缀（`[<mod>/<node>:out|err] `、`dropped <N> excessive log lines`）。

## 验证命令

- 停机脚本单测：`python3 -m pytest src/remote_controller/test/test_stop_robot.py`
