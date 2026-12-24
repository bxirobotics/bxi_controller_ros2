# bxi_depth_camera

`bxi_depth_camera` 是独立的 C++ ROS 2 深度相机发布包。节点在运行期发现、打开并重连 Intel RealSense 与 Orbbec Gemini 335。包不包含策略专属裁剪。实现基于 `rclcpp`、librealsense2 与 OrbbecSDK_v2 的 C++ API。包不依赖 Python 或 NumPy。

## 快速构建与运行

### 1. 安装构建依赖（Ubuntu 22.04 / ROS 2 Humble）

```bash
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

OrbbecSDK_v2 使用包内预编译 bundle（固定 `2.9.3`）。部署机无需安装系统 Orbbec SDK。`librealsense` 优先链接系统 `ros-humble-librealsense2`（内核 V4L2 `uvcvideo` 后端）。仅在缺系统库时回退 `vendor/cpp/<platform>` bundle。

> ARM64 回退 bundle 若为 `FORCE_RSUSB_BACKEND=ON`，CMake 直接报错拦截。该检查防止静默退化到用户态 USB。请安装 `ros-humble-librealsense2`，或以 `FORCE_RSUSB_BACKEND=OFF` 重建 bundle。

包内置 `linux-x86_64` 与 `linux-aarch64` 两套产物。CMake 按 `CMAKE_SYSTEM_PROCESSOR` 自动选型，禁止跨架构混用。`libusb`、`libudev`、glibc 与 libstdc++ 使用系统库，不随包复制。

### 2. 安装 udev 规则

在工作空间或源码树运行安装脚本：

```bash
# 构建后运行
source install/setup.bash
ros2 run bxi_depth_camera install-udev-rules

# 或构建前直接从源码树运行
src/bxi_depth_camera/tools/install_udev_rules.sh
```

脚本按当前架构定位内置规则。脚本调用 `sudo` 安装并重载 udev，再触发已连 USB、IIO、HID 与 Video4Linux 设备。安装后重新插拔相机。手动安装命令：

```bash
case "$(uname -m)" in
  x86_64 | amd64) PLATFORM=linux-x86_64 ;;
  aarch64 | arm64) PLATFORM=linux-aarch64 ;;
  *) echo "unsupported architecture: $(uname -m)"; exit 1 ;;
esac
VENDOR=src/bxi_depth_camera/vendor/cpp/${PLATFORM}
sudo install -m 0644 \
  "${VENDOR}/orbbec_sdk_v2/shared/99-obsensor-libusb.rules" \
  /etc/udev/rules.d/99-obsensor-libusb.rules
sudo install -m 0644 \
  "${VENDOR}/realsense2/shared/60-librealsense2-udev-rules.rules" \
  /etc/udev/rules.d/60-librealsense2-udev-rules.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### 3. 编译并启动

```bash
source /opt/ros/humble/setup.bash
colcon build --merge-install --packages-select bxi_depth_camera
source install/setup.bash
ros2 launch bxi_depth_camera cameras.launch.py
```

构建会连同 `libOrbbecSDK.so`、`librealsense2.so`、Orbbec 扩展库与配置一起装入工作空间。可执行文件自带相对 RPATH。部署机复制完整安装空间并 `source` 即可，无需额外 `LD_LIBRARY_PATH`。

## 话题与逻辑命名规范

真机话题位于 `hardware` 命名空间下：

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

例如 MuJoCo 中 `<camera name="head_depth_camera">` 对应 `/hardware/head_depth_camera/depth/image_rect_raw`。序列号仅用于绑定物理设备，不进入策略话题。

逻辑名称**严格以序列号绑定为准**：
- 配置 `cameras.<logical_name>.serial_no`（如 `head_depth_camera`、`waist_depth_camera`）后，设备固定发布至 `/hardware/<logical_name>/*`。
- 未绑定序列号的相机，无论单台或多台，一律发布为 `/hardware/SN_<serial>/*`。系统不会把单台相机自动回退为 `head_depth_camera`，插拔任意相机不影响其他相机命名。

彩色流发 `color/image_raw`，深度与红外发 `image_rect_raw`，各流均配发 `camera_info`。每流只发一个主话题，去畸开关控制发布前是否软件校正，不产生重复图像。IMU 沿用 `gyro/sample` 与 `accel/sample`；当 `imu_sync_method` 非 `NONE` 且 gyro/accel 均开启时，额外发布 `/imu`。

### RGBD 复合消息与相机属性

- `enable_rgbd` 依赖可选包 `realsense2_camera_msgs`，发布 `realsense2_camera_msgs/msg/RGBD`。缺该包时基础相机节点仍可构建运行，仅启用 `enable_rgbd` 时报错。可通过 `-DBXI_DEPTH_CAMERA_USE_REALSENSE2_CAMERA_MSGS=OFF` 强制关闭。
- `enable_rgbd` 默认关闭，开启需同时设 `enable_sync=true`、`align_depth.enable=true`、`enable_color=true` 与 `enable_depth=true`。`enable_sync=false` 时 RealSense 走独立传感器轻量回调。
- 曝光、增益与 AE ROI 默认不覆写设备。当 `enable_auto_exposure=true` 且 `exposure/gain < 0` 时保留默认自动曝光。ROI 四项全 `-1` 时不写入。RealSense 走 `RS2_OPTION_*` 与 ROI extension。Orbbec 走 `OB_PROP_*` 与结构化 AE ROI。不支持的属性仅在显式配置时节流告警，不阻塞启动。
- 深度滤波支持 decimation、spatial 与 temporal。同时支持 hole filling、second hole filling 与 threshold。启动时以 debug 日志枚举 SDK 的 filter/options schema。

## 关键配置与高级特性

### 默认配置与动态调参

launch 自动加载 `config/default.yaml`。默认开启深度（`848x480x30`）与彩色流（`1920,1080,30`），关闭软件去畸（`depth_module.rectification.enable: false`、`rgb_camera.rectification.enable: false`）。profile 填 `0,0,0` 表示设备默认值。

参数覆盖优先级：`config/default.yaml` < `config_file` < 命令行参数。部署时先复制默认配置，再添加逻辑名与序列号映射，勿直接修改安装目录模板：

```yaml
/depth_camera_manager:
  ros__parameters:
    cameras:
      head_depth_camera:
        serial_no: "349422070502"
        depth_module:
          depth_profile: "640x480x30"
```

启动指定配置或单台相机：

```bash
ros2 launch bxi_depth_camera cameras.launch.py config_file:=/etc/bxi/cameras.yaml
ros2 launch bxi_depth_camera cameras.launch.py serial_no:=349422070502
ros2 launch bxi_depth_camera cameras.launch.py depth_module.depth_profile:=480x270x60 enable_color:=true
```

运行时动态修改与恢复继承（单机修改只重建目标相机，全局修改重建全部已连相机）：

```bash
ros2 param set /depth_camera_manager cameras.head_depth_camera.serial_no '"349422070502"'
ros2 param set /depth_camera_manager cameras.head_depth_camera.depth_module.depth_profile "640x480x30"
ros2 param set /depth_camera_manager cameras.rear_cam.depth_module.depth_profile "848x480x30"
ros2 param delete /depth_camera_manager cameras.head_depth_camera.depth_module.depth_profile
ros2 param set /depth_camera_manager depth_module.depth_profile "640x480x30"
```

### 深度对齐到彩色图

开启 `align_depth.enable` 后，节点额外发布投影到彩色平面的 `16UC1` 毫米深度图：

```bash
ros2 launch bxi_depth_camera cameras.launch.py align_depth.enable:=true
```

对齐图宽高、`frame_id` 和 `CameraInfo` 均采用彩色相机坐标系。原始 `depth/image_rect_raw` 照常发布，不影响依赖原尺寸的策略。开启对齐须同时启用深度与彩色流，缺任一流则拒绝更新。

按逻辑相机覆盖示例：

```yaml
/depth_camera_manager:
  ros__parameters:
    cameras:
      head_depth_camera:
        serial_no: "349422070502"
        align_depth:
          enable: true
```

RealSense 使用 Depth-to-Color 标定与 `align` 处理块；Orbbec 使用 `AlignFilter` 并启用帧同步。若彩色流启用去畸，对齐深度应用同一映射并用最近邻插值，保持逐像素对齐。

> 对齐深度分辨率等于彩色分辨率。彩色设为 `1920x1080x30` 时，单路 `16UC1` 对齐深度产生 119 MiB/s 原始像素带宽。无需高清彩色时请选更低的彩色 profile。

### 点云发布

点云默认关闭，话题为 `/hardware/<camera_name>/depth/color/points`（`sensor_msgs/msg/PointCloud2`）。点坐标 `x/y/z` 为 `float32` 米。彩色流可用时附带 packed `rgb`。消息 `frame_id` 为 `<camera_name>_depth_optical_frame`。

```bash
ros2 launch bxi_depth_camera cameras.launch.py pointcloud.enable:=true pointcloud.max_fps:=10.0
```

参数说明：
- `pointcloud.enable: false`：点云总开关。
- `pointcloud.ordered_pc: false`：`false` 剔除无效点输出紧凑点云（`height=1`）；`true` 保持宽高并以 NaN 填无效点。
- `pointcloud.allow_no_texture_points: false`：`true` 时保留彩色视场外的有效深度点并填零色。
- `pointcloud.max_fps: 10.0`：独立限频，不影响图像流帧率。

点云按深度分辨率生成，不随 `align_depth` 扩展至 1920x1080。仅当有订阅者且达到限频周期时才触发计算，并在独立 latest-only 后台线程执行。默认 `848x480` 深度上限为 40.7 万点，满载 XYZRGB 占 6.2 MiB/帧。跨机 DDS 传输请配合 decimation 或调低 `pointcloud.max_fps`。

按相机配置示例：

```yaml
/depth_camera_manager:
  ros__parameters:
    cameras:
      head_depth_camera:
        serial_no: "CP0F4630000L"
        pointcloud:
          enable: true
          ordered_pc: false
          max_fps: 5.0
```

### 按订阅者惰性处理与故障熔断

SDK pipeline 和设备看门狗持续运行，发布侧高开销处理按 ROS 订阅数惰性执行：
- 深度图及 `camera_info` 均无订阅时，跳过滤波、去畸和拷贝。
- 彩色图无订阅时，跳过 BGR 转换、MJPEG 解码、去畸和拷贝。
- 对齐深度及 `camera_info` 均无订阅时，跳过 Depth-to-Color 对齐。
- 红外图无订阅时，跳过转换、去畸和拷贝；IMU 无订阅时不构造 `Imu` 消息。
- 无订阅时 SDK 回调仅刷新设备存活时间，不搬运帧、不唤醒 ROS executor。已排队点云遇退订立即丢弃。

节点默认开启 `halt_on_error: true`。遇配置失败、USB/UVC 传输错（如 `errno=110` 超时、`errno=71` 协议错）或流超时，节点立即熔断停止该相机。故障经 `/hardware/camera_status`（`std_msgs/msg/String` JSON，`Reliable + TransientLocal`）上报。节点不再重试轰炸共享 USB 控制器，须排查后重启服务恢复。显式设 `halt_on_error: false` 时，非 USB 硬件错按 `retry_interval_sec`（2、4、8、16、32 秒）最多重试 5 次后熔断。

采集回调使用 latest-only 队列，慢订阅者不会导致采集线程积压旧帧。

### 按流软件去畸

深度、彩色和两路红外可独立开启去畸，主话题名不变。校正映射表按内参与分辨率缓存：深度用最近邻插值，彩色与红外用线性插值。遇到不支持的畸变模型时发布原始帧并告警。

```bash
ros2 launch bxi_depth_camera cameras.launch.py \
  depth_module.rectification.enable:=true \
  rgb_camera.rectification.enable:=true \
  infra1.rectification.enable:=false \
  infra2.rectification.enable:=false
```

按相机覆盖：

```yaml
/depth_camera_manager:
  ros__parameters:
    cameras:
      head_depth_camera:
        serial_no: "349422070502"
        depth_module:
          rectification:
            enable: true
        rgb_camera:
          rectification:
            enable: false
        infra1:
          rectification:
            enable: true
        infra2:
          rectification:
            enable: false
```

## 维护：ARM64 生成 SDK Bundle

仅需维护者在 ARM64 Ubuntu 22.04 机器上执行一次。脚本从两个官方仓库拉取固定版本原生编译，输出至 `vendor/cpp/linux-aarch64`（目标目录已存在时自动停止以防覆盖）：

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake git pkg-config \
  libusb-1.0-0-dev libudev-dev libssl-dev

cd ~/bxi_rl_controller_ros2_example
src/bxi_depth_camera/tools/build_sdk_bundle.sh
```

成功末行输出 `Created .../src/bxi_depth_camera/vendor/cpp/linux-aarch64`。交付须包含完整目录。内容含主 `.so`、`extensions/`、XML、头文件、SONAME 符号链接、udev 规则、许可证与 `MANIFEST.md`。

## 探测与验证工具

节点与工具均为原生 C++ 可执行文件：

```bash
ros2 run bxi_depth_camera cameras
ros2 run bxi_depth_camera cameras-inspect
ros2 run bxi_depth_camera cameras-validate --frame-timeout-ms 5000
ros2 run bxi_depth_camera cameras-fps-test --measure-seconds 5
```

### 1. 枚举序列号与 Profile（`cameras-inspect`）

工具只枚举不开流。报告输出排序后的 profile 表（`Pxxx`）与去重标定表（`Kxxx`）。字段含分辨率、帧率、格式、默认项、FOV、内参与畸变系数。相机被 ROS 节点占用时，只要 SDK 允许枚举仍可运行。

持续监听插拔以确认单机序列号：

```bash
ros2 run bxi_depth_camera cameras-inspect --watch
ros2 run bxi_depth_camera cameras-inspect --watch --serial 349422070502 --interval 0.5
```

### 2. 逐项开流验证（`cameras-validate`）

工具对每个 RGB 或 Depth profile 执行 `open/start → 读一帧校验 → stop/close`。同时输出深度原始值到米/毫米的比例。测试不枚举 RGB×Depth 笛卡尔组合。运行前须停止占用相机的节点。

终端下自动启用无依赖 ANSI TUI 显示进度与失败项，重定向时自动退化为逐行文本。默认单项等待 3000 ms，可用 `--frame-timeout-ms 5000` 延长。任一项失败即返回非零退出码。完整检查耗时数分钟。

### 3. 持续帧率与丢帧测试（`cameras-fps-test`）

工具默认预热 3 帧并连测 3 秒。报告统计主机 FPS、设备时间戳 FPS 与帧间隔 P95/最大值。同时输出采样帧数（`frames`）与丢帧数。主机 FPS 和设备 FPS 均须达标称值 95% 以上且零丢帧，才判 `PASS`。

```bash
ros2 run bxi_depth_camera cameras-fps-test \
  --measure-seconds 5 \
  --warmup-frames 5 \
  --fps-tolerance-percent 5 \
  --frame-timeout-ms 5000
```

程序串行测试全部 profile，总耗时等于 `profile 数 ×（预热时间 + 测量时间）`。数百个 profile 耗时数十分钟。建议用 `--serial` 指定单台相机，按 `Ctrl-C` 可在当前项结束后输出阶段报告。
