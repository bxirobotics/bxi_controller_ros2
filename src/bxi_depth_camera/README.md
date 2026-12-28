# bxi_depth_camera

`bxi_depth_camera` 是独立的 C++ ROS 2 深度相机管理包，负责自动发现、打开与监控 Intel RealSense 及 Orbbec Gemini 335 相机。节点可运行在主控板或算力板（`bxi-camera.service`），不依赖 Python 或 NumPy。相机数据统一通过 ROS 2 默认 Domain 0（`/etc/bxi/dds.env`）发布在 `/hardware/<camera_name>/*` 话题下。

---

## 按需处理与异常熔断状态流

节点启动后按设备热插拔事件拉起各相机采集管线（SDK pipeline）。发布侧采用按订阅者惰性处理（无订阅跳过重计算）；发生 USB/UVC 故障或流超时后默认立即熔断停机，防止反复重试冲垮共享 USB 总线。

```mermaid
flowchart TD
    START["节点启动 / 设备热插拔事件"] --> DISC["枚举 RealSense 与 Orbbec 设备"]
    DISC --> BIND["按 cameras.逻辑名.serial_no 绑定 (未绑定命名 SN_序列号)"]
    BIND --> OPEN["启动 SDK 采集管线与看门狗 (device_timeout_sec=3.0 s)"]
    OPEN -->|"启动或运行异常 / 流超时"| FAULT{"halt_on_error=true 或 USB/UVC 硬件错?"}
    FAULT -->|"是 (默认)"| HALT["立即熔断停机 halted=true 并发布 /hardware/camera_status"]
    FAULT -->|"否 (halt_on_error=false 且非 USB 错)"| RETRY{"重试次数小于 5?"}
    RETRY -->|"是"| BACKOFF["指数退避等待 (2/4/8/16/32 s) 后重试"]
    BACKOFF --> OPEN
    RETRY -->|"否 (重试耗尽)"| HALT

    OPEN -->|"正常收帧"| SUB{"对应流话题是否有 ROS 订阅者?"}
    SUB -->|"无订阅者"| IDLE["仅刷新存活时间戳 (跳过滤波、去畸、对齐、点云与拷贝)"]
    SUB -->|"有订阅者"| PROC["按需执行滤波/去畸/对齐/点云并发布最新帧 (latest-only)"]
    IDLE --> OPEN
    PROC --> OPEN
```

---

## 快速构建与运行

### 1. 安装依赖（Ubuntu 22.04 / ROS 2 Humble，需 sudo）

```bash
# 运行位置：开发机、主控板或算力板（需 sudo）
sudo apt update
sudo apt install -y \
  build-essential cmake libopencv-dev libusb-1.0-0 libudev1 \
  ros-humble-ament-cmake \
  ros-humble-librealsense2 \
  ros-humble-rclcpp \
  ros-humble-rcl-interfaces \
  ros-humble-realsense2-camera-msgs \
  ros-humble-sensor-msgs
```

OrbbecSDK_v2 使用包内预编译目录（固定版本 `2.9.3`），部署机无需另装 Orbbec SDK。`librealsense` 优先链接系统 `ros-humble-librealsense2`（内核 V4L2 `uvcvideo` 后端），仅在缺系统包时回退 `vendor/cpp/<platform>`。

> **注意**
> ARM64 回退 bundle 若启用 `FORCE_RSUSB_BACKEND=ON`，CMake 会直接报错拦截，防止静默退化到用户态 USB。请安装 `ros-humble-librealsense2` 或以 `FORCE_RSUSB_BACKEND=OFF` 重建 bundle。

### 2. 安装 udev 规则（主控板或算力板，需 sudo）

1. 运行安装脚本部署 RealSense 与 Orbbec udev 规则。
2. 重新插拔全部已连接相机使规则生效。

```bash
# 运行位置：主控板或算力板（脚本内部调用 sudo）
# 构建后运行
source install/setup.bash
ros2 run bxi_depth_camera install-udev-rules

# 或直接从源码树运行
src/bxi_depth_camera/tools/install_udev_rules.sh
```

### 3. 编译并启动（开发机、主控板或算力板，无需 sudo）

```bash
# 运行位置：开发机、主控板或算力板（无需 sudo）
source /opt/ros/humble/setup.bash
colcon build --merge-install --packages-select bxi_depth_camera
source install/setup.bash
ros2 launch bxi_depth_camera cameras.launch.py
```

可执行文件内置相对 RPATH 并随安装空间打包 SDK 动态库，部署机 `source install/setup.bash` 即可运行，无需额外设置 `LD_LIBRARY_PATH`。

---

## 话题与逻辑命名规范

所有相机话题位于 `/hardware/<camera_name>/` 下：

```text
/hardware/<camera_name>/color/image_raw
/hardware/<camera_name>/color/camera_info
/hardware/<camera_name>/depth/image_rect_raw
/hardware/<camera_name>/depth/camera_info
/hardware/<camera_name>/aligned_depth_to_color/image_raw
/hardware/<camera_name>/aligned_depth_to_color/camera_info
/hardware/<camera_name>/depth/color/points
/hardware/<camera_name>/infra1/image_rect_raw
/hardware/<camera_name>/infra1/camera_info
/hardware/<camera_name>/infra2/image_rect_raw
/hardware/<camera_name>/infra2/camera_info
/hardware/<camera_name>/gyro/sample
/hardware/<camera_name>/accel/sample
/hardware/<camera_name>/imu
/hardware/<camera_name>/rgbd
```

健康与熔断状态统一发布在 `/hardware/camera_status`（`std_msgs/msg/String` JSON，`Reliable + TransientLocal`）。

逻辑命名规则严格以序列号绑定为准：
- 配置 `cameras.<logical_name>.serial_no`（如 `head_depth_camera`、`waist_depth_camera`）后，设备固定发布至 `/hardware/<logical_name>/*`。
- 未绑定序列号的相机一律发布至 `/hardware/SN_<serial>/*`，不会自动命名为 `head_depth_camera`。
- 插拔任意相机不影响其他已绑定相机的逻辑名称。

---

## 关键配置与动态调参

默认配置位于 `config/default.yaml`：
- 深度流默认开启：`depth_module.depth_profile: "848x480x30"`（`30 Hz`）。
- 彩色流默认开启：`rgb_camera.color_profile: "1920,1080,30"`（`30 Hz`）。
- 软件去畸默认关闭（`depth_module.rectification.enable: false`、`rgb_camera.rectification.enable: false`）。
- 异常熔断默认开启：`halt_on_error: true`，流超时阈值 `device_timeout_sec: 3.0 s`，退避初始值 `retry_interval_sec: 2.0 s`。

参数覆盖优先级：`config/default.yaml` < `config_file` < 命令行 launch 参数。绑定头/腰相机序列号必须通过部署配置文件或运行期 `ros2 param set` 设置（`cameras.launch.py` 不接受顶层 `serial_no:=` 参数）：

```yaml
/depth_camera_manager:
  ros__parameters:
    cameras:
      head_depth_camera:
        serial_no: "349422070502"
        depth_module:
          depth_profile: "640x480x30"
      waist_depth_camera:
        serial_no: "CP0F4630000L"
```

启动指定配置或覆写全局参数：

```bash
# 运行位置：主控板或算力板（无需 sudo）
ros2 launch bxi_depth_camera cameras.launch.py config_file:=/etc/bxi/cameras.yaml
ros2 launch bxi_depth_camera cameras.launch.py depth_module.depth_profile:=640x480x30 enable_color:=true
```

运行期动态修改或恢复继承（单相机修改仅重建该相机，全局修改重建全部相机）：

```bash
# 运行位置：主控板或算力板（无需 sudo）
ros2 param set /depth_camera_manager cameras.head_depth_camera.serial_no '"349422070502"'
ros2 param set /depth_camera_manager cameras.head_depth_camera.depth_module.depth_profile "640x480x30"
ros2 param delete /depth_camera_manager cameras.head_depth_camera.depth_module.depth_profile
```

### 深度对齐、点云、RGBD 与去畸

- **深度对齐到彩色图**：设 `align_depth.enable:=true` 后额外发布 `16UC1` 毫米对齐深度图，要求同时开启深度与彩色流。

> **注意**
> 对齐深度图分辨率等于彩色图分辨率。彩色设为 `1920x1080x30` 时，单路对齐深度产生 `119 MiB/s` 原始带宽。无高清彩色需求时请调低 `rgb_camera.color_profile`。

- **点云发布**：默认关闭，按深度分辨率在独立 latest-only 后台线程生成，话题 `depth/color/points`。常用参数为 `pointcloud.enable`、`pointcloud.ordered_pc`、`pointcloud.allow_no_texture_points` 与 `pointcloud.max_fps`（默认 `10.0 Hz`）。
- **RGBD 复合消息**：设 `enable_rgbd:=true` 依赖 `realsense2_camera_msgs`，且必须同时开启 `enable_sync:=true`、`align_depth.enable:=true`、`enable_color:=true` 与 `enable_depth:=true`。
- **软件去畸**：支持按深度、彩色、红外 1、红外 2 独立开关去畸，不改变主话题名称。
- **曝光与滤波**：`exposure/gain < 0` 且 `enable_auto_exposure: true` 时保留设备默认值；ROI 四项为 `-1` 时不写入。支持 decimation、spatial、temporal、hole filling、second hole filling 与 threshold 深度滤波。

---

## 探测与验证工具

本包提供 4 个原生 C++ 可执行命令（`cameras-validate` 与 `cameras-fps-test` 为 `cameras-inspect` 的符号链接分发入口）：

```bash
# 运行位置：主控板或算力板（无需 sudo）
# 1. 枚举序列号、支持 profile 与标定参数（不开流）
ros2 run bxi_depth_camera cameras-inspect
ros2 run bxi_depth_camera cameras-inspect --watch --interval 0.5

# 2. 逐项开流验证（运行前必须先停掉 bxi-camera.service 或其他占用进程）
ros2 run bxi_depth_camera cameras-validate --frame-timeout-ms 5000

# 3. 持续帧率与丢帧测试（建议用 --serial 指定单台相机）
ros2 run bxi_depth_camera cameras-fps-test \
  --serial 349422070502 \
  --measure-seconds 5 \
  --warmup-frames 5 \
  --fps-tolerance-percent 5 \
  --frame-timeout-ms 5000
```

`cameras-fps-test` 要求主机 FPS 与设备时间戳 FPS 均达到标称值 `95%` 以上且零丢帧才判 `PASS`。

---

## 维护：ARM64 生成 SDK Bundle

仅维护者在 ARM64 Ubuntu 22.04 机器上更新依赖时执行一次（目标目录 `vendor/cpp/linux-aarch64` 已存在时脚本自动退出防覆盖）：

```bash
# 运行位置：ARM64 构建机（安装构建依赖需 sudo，构建脚本无需 sudo）
sudo apt update
sudo apt install -y \
  build-essential cmake git pkg-config \
  libusb-1.0-0-dev libudev-dev libssl-dev

cd ~/bxi_controller_ros2
src/bxi_depth_camera/tools/build_sdk_bundle.sh
```
