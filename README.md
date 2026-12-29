# windwiz-ros

[简体中文](#简体中文) | [English](#english)

## 简体中文

本项目采用 [Apache 许可证 2.0](LICENSE)。依赖项的许可信息见[第三方声明](THIRD_PARTY_NOTICES.md)。

`windwiz-ros` 是 WindWiz 双目相机的 ROS 2 Lyrical 驱动。它通过 `libwindwiz-cam` 采集左右目图像和 IMU 数据，使用 OpenCV 计算深度，并将图像、相机参数和点云发布到 ROS 2。

| 目标 | 从这里开始 |
| --- | --- |
| 首次安装 | [准备依赖](#依赖) → [构建驱动](#构建驱动) → [验证深度](#首次启动与深度验证) |
| 查看深度图、点云和 RGB-D | [RViz2 可视化](#rviz2-可视化) |
| 接入机器人 | [话题与服务](#话题与服务) · [参数](#参数) · [坐标系与标定](#坐标系与标定) |
| 没有相机 | [回放与测试](#回放与测试) |
| 没有图像或帧率过低 | [故障排查](#故障排查) |

| USB ID | 相机能力 |
| --- | --- |
| `0403:602E` | 双目、深度和 IMU。没有 RGB 接口，建议设置 `enable_color:=false`。 |
| `0403:6030` | 双目、深度和 IMU。识别到彩色接口并具备 RGB 标定后，还可生成对齐深度和 RGB-D。 |

## 构建 ROS 2 工作空间

### 依赖

**必须安装 OpenCV 4 和启用深度模块的 `libwindwiz-cam`。** 即使只订阅原始图像，驱动也会链接 `wwc::windwiz_cam_depth`。RViz2 用于查看 ROS 话题。独立的 `windwiz-cam-viewer` 直接打开相机，仅在构建该查看器时需要 GLFW 和 Dear ImGui。

**1. 准备源码目录。** 选用较短的工作空间路径。以下示例在 Windows 使用 `C:\ww`，在 Linux 使用 `$HOME/ww`。将 [SDK 源码](https://bitbucket.org/simmir-software/libwindwiz-cam/)和本仓库放在下列位置。已有源码可直接复用，按实际位置调整路径。

```text
ww/
  libwindwiz-cam/
    CMakeLists.txt
  src/
    windwiz-ros/
      windwiz_camera/
      windwiz_camera_msgs/
      windwiz_description/
      windwiz_rgbd_plugin/
```

**2. 安装对应平台的工具。** 按下面的 Windows 或 Ubuntu 步骤操作，然后完成第 3 步。

#### Windows x64 依赖

1. 在 Visual Studio Installer 中为 VS 2022 勾选 **使用 C++ 的桌面开发**，包括 MSVC x64、Windows SDK 和 CMake 工具。打开 **x64 Native Tools Command Prompt for VS 2022**。Windows 命令使用 `cmd.exe` 语法。
2. 按 [ROS 2 Lyrical 安装指南](https://docs.ros.org/en/lyrical/Installation.html)选择 Windows 二进制安装，准备 Pixi 环境和 ROS 2 桌面版。以下假设 `pixi.toml` 在 `C:\ros`，解压后可找到 `C:\ros\ros2-windows\local_setup.bat`。如果目录不同，请修改命令。
3. 从 [OpenCV 4.11.0 发布页](https://github.com/opencv/opencv/releases/tag/4.11.0)的 **Assets** 下载 `opencv-4.11.0-windows.exe`，运行并解压至 `C:\ww`。它会创建 `opencv` 子目录。Python 包 `opencv-python` 不提供这里需要的 C++ 开发文件。
4. 在开发者命令提示符中逐行运行以下命令。进入 Pixi shell 后继续执行。确认找到编译器、构建工具、OpenCV 配置文件和运行库。

```bat
cd /d C:\ros
pixi shell
call C:\ros\ros2-windows\local_setup.bat
cd /d C:\ww
set "PYTHONUTF8=1"
where cl
where cmake
where colcon
where ros2
dir opencv\build\OpenCVConfig.cmake
dir opencv\build\x64\vc16\bin\opencv_world4110.dll
```

#### Ubuntu 依赖

按 [ROS 2 Lyrical 安装指南](https://docs.ros.org/en/lyrical/Installation.html)为受支持的 Ubuntu 版本配置 ROS 软件源。在 Bash 中安装桌面版、开发工具和 OpenCV。最后一行应输出 4.x 版本号。

```bash
cd "$HOME/ww"
sudo apt update
sudo apt install ros-lyrical-desktop ros-dev-tools build-essential cmake pkg-config libopencv-dev
sudo apt install ros-lyrical-xacro ros-lyrical-joint-state-publisher-gui ros-lyrical-rviz-common ros-lyrical-pluginlib qt6-base-dev
source /opt/ros/lyrical/setup.bash
pkg-config --modversion opencv4
```

#### 消息包与可视化依赖

**3. 安装依赖。** 仓库已包含 `IMUInfo`。请将已有订阅端的消息类型改为 `windwiz_camera_msgs/msg/IMUInfo` 并重新构建。

在 Ubuntu 上继续安装各包声明的依赖。首次使用 rosdep 且系统尚未初始化时，先运行一次 `sudo rosdep init`。

```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

RViz2 的 RGB-D 插件需要 `rviz_common`、`pluginlib` 和 Qt6 Widgets。缺少任意一项时，构建会发出警告并跳过显示插件。其他包仍可构建。压缩图像话题需要 `compressed_image_transport` 和 `compressed_depth_image_transport`。

### 构建驱动

在上述终端中，先将 SDK 安装到工作空间的 `sdk` 目录，再用 colcon 构建 ROS 包。`colcon list` 应列出四个 WindWiz 包，以及手动添加的消息包（如有）。

#### Windows 构建

```bat
cd /d C:\ww
cmake -S libwindwiz-cam -B sdk-build -G "Visual Studio 17 2022" -A x64 -DWINDWIZ_CAM_BUILD_DEPTH=ON -DOpenCV_DIR=C:/ww/opencv/build
cmake --build sdk-build --config Release --parallel
cmake --install sdk-build --config Release --prefix C:/ww/sdk
set "CMAKE_PREFIX_PATH=C:\ww\sdk;%CMAKE_PREFIX_PATH%"
set "PATH=C:\ww\sdk\bin;C:\ww\opencv\build\x64\vc16\bin;%PATH%"
colcon list --base-paths src
colcon build --base-paths src --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR=C:/ww/opencv/build "-DCMAKE_CXX_FLAGS=/utf-8 /EHsc"
call install\local_setup.bat
```

#### Ubuntu 构建

```bash
cd "$HOME/ww"
cmake -S libwindwiz-cam -B sdk-build -DCMAKE_BUILD_TYPE=Release -DWINDWIZ_CAM_BUILD_DEPTH=ON
cmake --build sdk-build --parallel
cmake --install sdk-build --prefix "$PWD/sdk"
export CMAKE_PREFIX_PATH="$PWD/sdk:$CMAKE_PREFIX_PATH"
export LD_LIBRARY_PATH="$PWD/sdk/lib:$PWD/sdk/lib64:$LD_LIBRARY_PATH"
colcon list --base-paths src
colcon build --base-paths src --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
```

### 新终端环境

启动驱动、运行 RViz2 或检查话题时，每个新终端都要加载 ROS 2、SDK 运行库和工作空间。已完成构建的终端可以直接使用。

**Windows** · x64 Native Tools Command Prompt

```bat
cd /d C:\ros
pixi shell
call C:\ros\ros2-windows\local_setup.bat
cd /d C:\ww
set "PYTHONUTF8=1"
set "PATH=C:\ww\sdk\bin;C:\ww\opencv\build\x64\vc16\bin;%PATH%"
call install\local_setup.bat
```

**Ubuntu** · Bash

```bash
cd "$HOME/ww"
source /opt/ros/lyrical/setup.bash
export LD_LIBRARY_PATH="$PWD/sdk/lib:$PWD/sdk/lib64:$LD_LIBRARY_PATH"
source install/local_setup.bash
```

检查驱动是否可用。下面的命令会列出安装位置和启动参数，无需连接相机。

```sh
ros2 pkg prefix windwiz_camera
ros2 launch windwiz_camera windwiz_launch.py --show-args
```

## 首次启动与深度验证

**连接相机。** 使用 USB 3.x，关闭 `windwiz-cam-viewer`、`stereo_owner` 和其他占用同一相机的进程。Windows 必须为视频接口保留 UVC 驱动，读取 ROM 需同一设备上的独立 WinUSB 接口。Linux 请检查 `/dev/video*` 和对应 `/dev/bus/usb/` 设备的访问权限。

**终端 A。** 先用两种机型都能使用的双目配置。每只眼请求 640 × 400、25 fps，关闭 RGB，启用深度、IMU 和左目纹理点云。保持该终端运行。

```sh
ros2 launch windwiz_camera windwiz_launch.py enable_color:=false depth_module.left_profile:=640x400x25 enable_depth:=true enable_imu:=true pointcloud.enable:=true pointcloud.stream_filter:=left
```

**实机启动需要标定参数。** 默认从相机 ROM 读取。若读取失败，按 Ctrl+C 停止驱动，在上面的命令末尾添加 `profile:=C:/ww/profile.json` 或 `profile:=/home/user/ww/profile.json`，使用与设备匹配的实际文件路径。

**终端 B。** [加载环境](#新终端环境)后逐条检查。最后一条命令持续显示接收频率，按 Ctrl+C 结束测量。

```sh
ros2 node list
ros2 topic list
ros2 topic echo /camera/camera/depth/image_rect_raw --once --field encoding --qos-reliability best_effort
ros2 topic echo /camera/camera/imu --once --field header --qos-reliability best_effort
ros2 topic hz /camera/camera/depth/image_rect_raw
```

默认节点是 `/camera/camera`。应能看到 `16UC1`、IMU 消息头和持续更新的深度帧率。深度单位为毫米，`1500` 表示 1.5 米，`0` 表示无效。部分输出按订阅需求计算，话题存在并不能证明已收到图像。

## RViz2 可视化

在终端 B 运行 `rviz2`，保留终端 A 的驱动。以下步骤适用于两种相机。

1. 将 **Global Options → Fixed Frame** 设为 `camera_link`。如果修改过 `tf_prefix` 或相机名称，请使用对应的坐标系。
2. 点击 **Add → Image**，选择 `/camera/camera/depth/image_rect_raw`。将 **Reliability Policy** 设为 **Best Effort**。需要检查左目时，再添加一个 Image 并选择 `/camera/camera/left/image_rect_raw`。
3. 点击 **Add → PointCloud2**，选择 `/camera/camera/depth/color/points`，同样使用 **Best Effort**。即使点云使用左目纹理，话题名仍包含 `color`。

### RGB-D 显示插件

需要可用的 RGB 视频流和 RGB 标定。602E 请使用上面的深度图和点云。停止终端 A 的驱动，再用以下命令启动彩色、对齐深度和同步 RGB-D 输出。

```sh
ros2 launch windwiz_camera windwiz_launch.py enable_color:=true enable_depth:=true align_depth.enable:=true enable_rgbd:=true
```

在 RViz2 中点击 **Add**，选择 `windwiz_rgbd_plugin/RGBD`，将话题设为 `/camera/camera/rgbd`。也可在 Ubuntu 上直接加载[预设布局](windwiz_description/rviz/rgbd.rviz)。

```bash
rviz2 -d "$(ros2 pkg prefix windwiz_description)/share/windwiz_description/rviz/rgbd.rviz"
```

默认左侧显示 RGB，右侧用 Jet 色图显示 0.1–5 米的深度。`Show RGB` 和 `Show Depth` 控制两幅图，`Show Depth Overlay` 和 `Overlay Alpha`（0–1）控制叠加。`Rotate 180°` 适用于倒装相机。用 `Min Range (m)` 和 `Max Range (m)` 调整范围，关闭 `Use Jet Colormap` 可切换到灰度。无效深度显示为黑色，叠加时透明。连续 2 秒未收到消息时画面会清空。

## 话题与服务

下表路径相对于默认前缀 `/camera/camera/`。修改 `camera_namespace` 和 `camera_name` 会改变前缀。`{eye}` 代表 `left`（cam0）或 `right`（cam1）。`color` 是 cam2，深度以校正后的左目为基准。

| 相对话题 | 消息类型与含义 |
| --- | --- |
| `{eye}/image_raw`, `{eye}/image_rect_raw` | `sensor_msgs/msg/Image` · `mono8` |
| `{eye}/image_raw/camera_info`, `{eye}/camera_info` | `sensor_msgs/msg/CameraInfo`，分别对应原始图像和校正图像 |
| `color/image_raw` | `sensor_msgs/msg/Image` · `rgb8` |
| `depth/image_rect_raw`, `aligned_depth_to_color/image_raw` | `sensor_msgs/msg/Image` · `16UC1` · mm |
| `color/camera_info`, `depth/camera_info`, `aligned_depth_to_color/camera_info` | `sensor_msgs/msg/CameraInfo` |
| `depth/disparity` | `stereo_msgs/msg/DisparityImage` |
| `depth/color/points` | `sensor_msgs/msg/PointCloud2` |
| `imu`, `gyro/sample`, `accel/sample` | `sensor_msgs/msg/Imu` |
| `gyro/imu_info`, `accel/imu_info` | `windwiz_camera_msgs/msg/IMUInfo`。无实测内参，使用单位比例和零偏置占位。 |
| `timestamp_offsets` | `windwiz_camera_msgs/msg/TimestampOffsets` |
| `extrinsics/depth_to_color`, `extrinsics/depth_to_right` | `windwiz_camera_msgs/msg/Extrinsics` |
| `{stream}/metadata` | `windwiz_camera_msgs/msg/Metadata` |
| `rgbd` | `windwiz_camera_msgs/msg/RGBD` |

全局话题 `/tf_static` 和 `/diagnostics` 分别使用 `tf2_msgs/msg/TFMessage` 和 `diagnostic_msgs/msg/DiagnosticArray`。原始、校正双目图及彩色图可加 `/compressed` 订阅 JPEG，深度和对齐深度可加 `/compressedDepth` 订阅无损 PNG（`sensor_msgs/msg/CompressedImage`）。两路深度压缩的 `depth_max` 默认 100 米，可覆盖全部 16 位毫米值。

查询设备信息可运行以下命令。另一个服务 `/camera/camera/hw_reset`（`std_srvs/srv/Empty`）会重启已启用的数据流。SDK 不支持硬件复位，调用会暂时中断采集。

```sh
ros2 service call /camera/camera/device_info windwiz_camera_msgs/srv/DeviceInfo "{}"
```

## 参数

查看[默认配置](windwiz_camera/config/windwiz.yaml)和[启动参数](windwiz_camera/launch/windwiz_launch.py)。只有 `--show-args` 列出的选项才能通过 `参数名:=值` 传入。其他参数可复制默认 YAML 后修改，保留 `/**` 和 `ros__parameters` 层级，用 `config_file:=/absolute/path/windwiz.yaml` 加载。显式启动参数覆盖 YAML 中对应的值。

| 参数 | 用途与默认值 |
| --- | --- |
| `serial_no`, `usb_port_id`, `device_type` | 按出厂序列号（可加前导 `_`）、USB 端口和型号正则表达式联合筛选。不指定时选择第一台，重连时保持原设备。Windows 使用 USB 父设备实例 ID，Linux 示例为 `2-1.3`。 |
| `enable_left`, `enable_right`, `enable_color`, `enable_depth`, `enable_imu` | 默认均为 `true`。602E 建议关闭彩色。 |
| `depth_module.left_profile`, `rgb_camera.color_profile` | 每眼默认 `640x400x50`，RGB 默认 `960x540x25`，也支持 1920 × 1080。格式为宽x高x帧率。 |
| `depth_module.preset`, `depth_module.preset_file`, `depth_module.downscale` | 选择深度预设或预设文件。默认缩放因子 `2`，按半分辨率匹配。 |
| `align_depth.enable`, `enable_rgbd`, `pointcloud.enable` | 默认均关闭。`pointcloud.stream_filter` 可选 `color`（默认）、`left` 或 `none`。 |
| `unite_imu_method` | `0` 关闭合并话题，`1`（默认）和 `2` 发布 `imu`。加速度与角速度共享时间戳，无需插值。 |
| `diagnostics_period`, `publish_metadata`, `publish_tf`, `tf_prefix` | 默认每秒诊断，发布元数据和 TF，坐标系前缀为空。 |
| `initial_reset` | 默认关闭。开启后会提示不支持硬件复位并继续启动。 |

**曝光与增益。** `depth_module.exposure` 为 1–507，`depth_module.gain` 为 1–15。`rgb_camera.exposure` 为 8–2146，`rgb_camera.gain` 为 1–72。`-1` 保留当前值。设置有效手动值会切换到手动曝光，范围外的值会被拒绝。`enable_auto_exposure` 由各自模块控制，设备或驱动不支持时请求可能失败。

**深度滤波。** 在 `depth_module` 下使用 `wls_filter.enable`、`threshold_filter.enable`、`spatial_filter.enable`、`temporal_filter.enable` 和 `hole_filling_filter.enable`。默认全部关闭，例如 `depth_module.temporal_filter.enable: true` 开启时域滤波。

## 坐标系与标定

`camera_link` 原点位于左目 cam0，X 轴向前，Y 轴向左，Z 轴向上。默认传感器坐标系为 `camera_{left,right,color,depth}_frame` 及对应的 `_optical_frame`，另有 `camera_imu_optical_frame`。驱动根据 `tf_prefix` 和 `camera_name` 生成名称。机器人配置负责发布机身到 `camera_link` 的安装变换。

`profile` 指定的 JSON 必须与当前相机匹配。能读取出厂序列号时，核对文件的 `device_serial`。`T_cam0_imu` 将 IMU 坐标转换到未校正的左目坐标系。文件未提供该字段时保留 ROM 中的值。可在 YAML 中用 `imu_extrinsics: [x, y, z, roll, pitch, yaw]` 指定替代值。缺少有效变换时，驱动报告 IMU 未标定。

### 时间戳

Linux 使用 V4L2 单调时钟采集时间并转换到系统时间。Windows 视频使用主机到达时间。IMU 样本使用传感器时钟，并按所在缓冲区的主机采集时间对齐，以保留同一缓冲区内各样本的时间差。

`timeshift_cam_imu = t_imu - t_cam`，单位为秒。`timestamp_offsets` 给出每个相机的偏移及可用标志。元数据含 `timeshift_cam_imu` 和 `timeshift_cam_imu_available`。标定文件中的偏移优先于 ROM。默认不校正。设置 `apply_timeshift_cam_imu:=true` 后，左目、深度、视差和对齐深度加上 cam0 偏移，右目使用 cam1，彩色使用 cam2。无可用偏移时保留原时间戳。

### 相机三维模型

[相机模型](windwiz_description/urdf/_windwiz.urdf.xacro)使用 `vikit_triple_lens.stl`，宽 105 mm、高 30 mm、深 27.8 mm，碰撞体为包围盒。单独查看时可任选一条命令。第二条还会启动关节状态发布器界面。

```sh
ros2 launch windwiz_description view_model.launch.py
ros2 launch windwiz_description default.launch.py
```

与驱动一起使用时，设置 `use_nominal_extrinsics="false"`，避免 `robot_state_publisher` 和驱动重复发布传感器变换。请按实际安装位置修改下例的平移和旋转。

```xml
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="robot">
  <xacro:include filename="$(find windwiz_description)/urdf/_windwiz.urdf.xacro"/>
  <link name="base_link"/>
  <xacro:sensor_windwiz parent="base_link" name="camera" prefix=""
                        origin_xyz="0.1 0 0.2" origin_rpy="0 0 0"
                        use_nominal_extrinsics="false"/>
</robot>
```

`parent` 必填。`name`、`prefix` 分别对应 `camera_name` 和 `tf_prefix`。`origin_xyz` 和 `origin_rpy` 默认均为 `0 0 0`。`visual` 可用 `mesh`（默认）或 `box`。单独查看时默认启用名义外参，`baseline` 为 0.080 米，`color_xyz` 为 `0 -0.040 0`，`imu_xyz` 和 `imu_rpy` 控制 IMU 位姿。

## 多相机与生命周期

将示例序列号换成两台相机各自的出厂序列号。也可以用不同的 `usb_port_id1` 和 `usb_port_id2`。不指定筛选条件时两个节点都会选择第一台，第二个节点会报告设备已占用。

```sh
ros2 launch windwiz_camera windwiz_multiple_devices.launch.py serial_no1:=SERIAL_A serial_no2:=SERIAL_B enable_color1:=false enable_color2:=false
```

单相机启动参数可加后缀 `1` 或 `2`。默认节点为 `/camera1/camera1` 和 `/camera2/camera2`。单独启动时请分别设置 `camera_namespace` 和 `camera_name`。没有相机间硬件同步控制，也不支持 `inter_cam_sync_mode`。

**生命周期模式。** 先停止其他驱动，在终端 A 启动。节点初始为未配置状态，不占用相机。

```sh
ros2 launch windwiz_camera windwiz_launch.py use_lifecycle_node:=true enable_color:=false depth_module.left_profile:=640x400x25
```

在终端 B 逐条执行。`configure` 创建发布器，`activate` 打开相机。此时可检查图像和压缩话题。`deactivate` 停流并释放相机，`cleanup` 返回未配置状态。

```sh
ros2 lifecycle set /camera/camera configure
ros2 lifecycle set /camera/camera activate
ros2 lifecycle set /camera/camera deactivate
ros2 lifecycle set /camera/camera cleanup
```

### VSLAM 兼容输出

停止现有 `windwiz_vslam` 桥接进程，避免重复发布。使用以下启动文件，或给常规启动命令加上 `publish_vslam_compat:=true`。

```sh
ros2 launch windwiz_camera windwiz_vslam_compat.launch.py
```

兼容输出包括 `/visual/{stereo,preview,obstacles_input}/{left,right}/{image_rect,camera_info}` 和 `/visual/rgb/image_raw`（`bgr8`）。预览保留采集时间戳。驱动不会根据里程计或 IMU 数据的新鲜度筛选图像。若下游依赖从机身到 `visual_left_rect_optical` 的变换，请在机器人配置中根据 `T_base_camera` 发布。

## 回放与测试

**无相机回放。** 将 `windwiz_bag` 替换为已有的 rosbag2 路径。驱动按记录的接收时间间隔重发原话题。SDK 查看器的 `.wwc` 录像不能直接用于这里的 `rosbag_filename`。

```sh
ros2 launch windwiz_camera windwiz_launch.py rosbag_filename:=windwiz_bag
```

**软件测试。** 在工作空间根目录、加载环境后运行。检查测试汇总中的失败和错误数。

```sh
colcon test --base-paths src/windwiz-ros --merge-install
colcon test-result --verbose
```

**实机回归测试。** 关闭其他相机程序，使用能从 ROM 读取标定的双目和 IMU 相机。在独立终端选择未使用的 ROS 域，以下以 98 为例。

```bat
set ROS_DOMAIN_ID=98
set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python src\windwiz-ros\windwiz_camera\test\live_lifecycle.py
```

```bash
ROS_DOMAIN_ID=98 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 src/windwiz-ros/windwiz_camera/test/live_lifecycle.py
```

[测试脚本](windwiz_camera/test/live_lifecycle.py)关闭 RGB，以每眼 640 × 400、25 fps 请求采集，执行两轮完整生命周期，检查双目、相机信息、深度和 IMU 消息，以及停用后是否停止发布。它不保存图像，也不验证深度精度。

## 故障排查

| 现象 | 检查方法 |
| --- | --- |
| CMake 找不到 `windwiz_cam` 或深度目标 | 检查 SDK 是否用 `-DWINDWIZ_CAM_BUILD_DEPTH=ON` 重新构建并安装。确认 `CMAKE_PREFIX_PATH` 包含安装目录 `ww/sdk`。 |
| 找不到 ROS 包或 DLL | 重新加载当前终端环境。Windows 的 `PATH` 需包含 SDK 的 `bin` 和匹配的 OpenCV 运行库目录。 |
| 相机已占用或没有图像 | 关闭独立查看器和其他驱动。检查权限、标定和生命周期状态。检查订阅端与驱动的 `ROS_DOMAIN_ID` 是否一致。 |
| RViz2 看不到点云 | 检查 `pointcloud.enable`、Fixed Frame 和 Best Effort。无 RGB 时使用 `pointcloud.stream_filter:=left`。 |
| 缺少 RGB-D 插件或画面为空 | 检查构建时的 Qt6 和 RViz 依赖警告。确认 `enable_rgbd`、RGB 标定和时间配对，默认 `sync_tolerance_ms` 为 40 ms。 |
| 采集速度过低 | 查看 `/diagnostics`。双目速率低于请求值一半时，尝试将同一 USB 总线上的其他设备移至不同控制器。 |

### Fast DDS 大消息传输

如果驱动采集正常，但订阅端接收彩色图或点云较慢，可在驱动和订阅端启动前都加载[大消息配置](windwiz_camera/config/fastdds_large_messages.xml)。一幅 960 × 540 RGB 图像约占 1.56 MB。该配置将共享内存段设为 16 MiB。此前的台架测试中，订阅端接收速率从约 10–13 Hz 提升至约 34 Hz，与当时的采集速率接近。实际速率取决于设备和系统负载。

```bat
set "FASTDDS_DEFAULT_PROFILES_FILE=C:\ww\install\share\windwiz_camera\config\fastdds_large_messages.xml"
set "FASTDDS_BUILTIN_TRANSPORTS="
```

```bash
export FASTDDS_DEFAULT_PROFILES_FILE="$(ros2 pkg prefix windwiz_camera)/share/windwiz_camera/config/fastdds_large_messages.xml"
unset FASTDDS_BUILTIN_TRANSPORTS
```

## 源码导览

- [windwiz_camera](windwiz_camera/) · 驱动节点、可组合组件、启动文件、配置和测试。
- [windwiz_camera_msgs](windwiz_camera_msgs/) · `Extrinsics`, `Metadata`, `RGBD`, `TimestampOffsets`, `DeviceInfo`.
- [windwiz_description](windwiz_description/) · Xacro 模型、网格和 RViz2 布局。
- [windwiz_rgbd_plugin](windwiz_rgbd_plugin/) · RViz2 的同步 RGB-D 显示插件。

---

## English

WindWiz ROS is licensed under the [Apache License, Version 2.0](LICENSE). See [third-party notices](THIRD_PARTY_NOTICES.md) for dependency licenses.

`windwiz-ros` is the ROS 2 Lyrical driver for WindWiz stereo cameras. It uses `libwindwiz-cam` for stereo and IMU capture, computes depth with OpenCV and publishes images, camera information and point clouds to ROS 2.

| Goal | Start here |
| --- | --- |
| First installation | [Prepare dependencies](#dependencies) → [Build the driver](#build-the-driver) → [Verify depth](#first-launch-and-depth-check) |
| View depth, point clouds and RGB-D | [Visualize in RViz2](#visualize-in-rviz2) |
| Integrate a robot | [Topics and services](#topics-and-services) · [Parameters](#parameters) · [Frames and calibration](#frames-and-calibration) |
| Work without hardware | [Playback and tests](#playback-and-tests) |
| Missing images or low frame rate | [Troubleshooting](#troubleshooting) |

| USB ID | Camera capabilities |
| --- | --- |
| `0403:602E` | Stereo, depth and IMU. There is no RGB interface. Set `enable_color:=false`. |
| `0403:6030` | Stereo, depth and IMU. Aligned depth and RGB-D also require a visible color interface and RGB calibration. |

## Build the ROS 2 workspace

### Dependencies

**OpenCV 4 and a depth-enabled `libwindwiz-cam` installation are required.** The driver links `wwc::windwiz_cam_depth` even if you only subscribe to raw images. RViz2 displays ROS topics. The separate `windwiz-cam-viewer` opens the camera directly. Only that SDK viewer needs GLFW and Dear ImGui.

**1. Arrange the source trees.** Use a short workspace path. The examples use `C:\ww` on Windows and `$HOME/ww` on Linux. Place the [SDK source](https://bitbucket.org/simmir-software/libwindwiz-cam/) and this repository as shown. If you already have both, adjust the paths to your checkout.

```text
ww/
  libwindwiz-cam/
    CMakeLists.txt
  src/
    windwiz-ros/
      windwiz_camera/
      windwiz_camera_msgs/
      windwiz_description/
      windwiz_rgbd_plugin/
```

**2. Install the tools for your platform.** Follow either Windows or Ubuntu below, then complete step 3.

#### Windows x64 dependencies

1. In Visual Studio Installer, enable **Desktop development with C++** for VS 2022, including MSVC x64, the Windows SDK and CMake tools. Open **x64 Native Tools Command Prompt for VS 2022**. Windows commands use `cmd.exe` syntax.
2. Follow the Windows binary instructions in the [ROS 2 Lyrical installation guide](https://docs.ros.org/en/lyrical/Installation.html) to prepare Pixi and the ROS 2 desktop distribution. These commands assume `pixi.toml` is in `C:\ros` and the extracted archive contains `C:\ros\ros2-windows\local_setup.bat`. Adjust both paths if needed.
3. Download `opencv-4.11.0-windows.exe` from **Assets** on the [OpenCV 4.11.0 release page](https://github.com/opencv/opencv/releases/tag/4.11.0). Run it and extract to `C:\ww`. It creates the `opencv` subdirectory. The Python package `opencv-python` does not provide the C++ development files used here.
4. Run these lines in the developer prompt, continuing inside the Pixi shell. Check that the compiler, build tools, OpenCV configuration and runtime DLL are all found.

```bat
cd /d C:\ros
pixi shell
call C:\ros\ros2-windows\local_setup.bat
cd /d C:\ww
set "PYTHONUTF8=1"
where cl
where cmake
where colcon
where ros2
dir opencv\build\OpenCVConfig.cmake
dir opencv\build\x64\vc16\bin\opencv_world4110.dll
```

#### Ubuntu dependencies

Follow the [ROS 2 Lyrical installation guide](https://docs.ros.org/en/lyrical/Installation.html) to configure the ROS package repository on a supported Ubuntu release. Install the desktop distribution, build tools and OpenCV in Bash. The last command should print a 4.x version.

```bash
cd "$HOME/ww"
sudo apt update
sudo apt install ros-lyrical-desktop ros-dev-tools build-essential cmake pkg-config libopencv-dev
sudo apt install ros-lyrical-xacro ros-lyrical-joint-state-publisher-gui ros-lyrical-rviz-common ros-lyrical-pluginlib qt6-base-dev
source /opt/ros/lyrical/setup.bash
pkg-config --modversion opencv4
```

#### Message and visualization dependencies

**3. Install dependencies.** This repository includes `IMUInfo`. Update existing IMU info subscribers to `windwiz_camera_msgs/msg/IMUInfo` and rebuild them.

On Ubuntu, install the dependencies declared by the packages. If rosdep has never been initialized on this machine, run `sudo rosdep init` once first.

```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

The RViz2 RGB-D display needs `rviz_common`, `pluginlib` and Qt6 Widgets. If any are missing, the build warns and skips the display. The other packages can still build. Compressed topics need `compressed_image_transport` and `compressed_depth_image_transport`.

### Build the driver

In the same terminal, install the SDK into the workspace’s `sdk` directory, then build the ROS packages with colcon. Expect `colcon list` to show four WindWiz packages plus the message package if you added it locally.

#### Windows build

```bat
cd /d C:\ww
cmake -S libwindwiz-cam -B sdk-build -G "Visual Studio 17 2022" -A x64 -DWINDWIZ_CAM_BUILD_DEPTH=ON -DOpenCV_DIR=C:/ww/opencv/build
cmake --build sdk-build --config Release --parallel
cmake --install sdk-build --config Release --prefix C:/ww/sdk
set "CMAKE_PREFIX_PATH=C:\ww\sdk;%CMAKE_PREFIX_PATH%"
set "PATH=C:\ww\sdk\bin;C:\ww\opencv\build\x64\vc16\bin;%PATH%"
colcon list --base-paths src
colcon build --base-paths src --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR=C:/ww/opencv/build "-DCMAKE_CXX_FLAGS=/utf-8 /EHsc"
call install\local_setup.bat
```

#### Ubuntu build

```bash
cd "$HOME/ww"
cmake -S libwindwiz-cam -B sdk-build -DCMAKE_BUILD_TYPE=Release -DWINDWIZ_CAM_BUILD_DEPTH=ON
cmake --build sdk-build --parallel
cmake --install sdk-build --prefix "$PWD/sdk"
export CMAKE_PREFIX_PATH="$PWD/sdk:$CMAKE_PREFIX_PATH"
export LD_LIBRARY_PATH="$PWD/sdk/lib:$PWD/sdk/lib64:$LD_LIBRARY_PATH"
colcon list --base-paths src
colcon build --base-paths src --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
```

### New terminal setup

Load ROS 2, the SDK libraries and the workspace in each new terminal used for the driver, RViz2 or topic inspection. The build terminal is already set up.

**Windows** · x64 Native Tools Command Prompt

```bat
cd /d C:\ros
pixi shell
call C:\ros\ros2-windows\local_setup.bat
cd /d C:\ww
set "PYTHONUTF8=1"
set "PATH=C:\ww\sdk\bin;C:\ww\opencv\build\x64\vc16\bin;%PATH%"
call install\local_setup.bat
```

**Ubuntu** · Bash

```bash
cd "$HOME/ww"
source /opt/ros/lyrical/setup.bash
export LD_LIBRARY_PATH="$PWD/sdk/lib:$PWD/sdk/lib64:$LD_LIBRARY_PATH"
source install/local_setup.bash
```

Check driver discovery without a camera. These commands print the installation path and available launch arguments.

```sh
ros2 pkg prefix windwiz_camera
ros2 launch windwiz_camera windwiz_launch.py --show-args
```

## First launch and depth check

**Connect the camera.** Use USB 3.x and close `windwiz-cam-viewer`, `stereo_owner` and other clients using this camera. On Windows, keep UVC drivers on the video interfaces. ROM access requires a separate WinUSB interface on the same device. On Linux, check access to `/dev/video*` and the corresponding `/dev/bus/usb/` device.

**Terminal A.** Start with a stereo configuration that needs no RGB interface. It requests 640 × 400 at 25 fps per eye, enables depth and IMU, and uses the left image to texture the point cloud. Leave this terminal running.

```sh
ros2 launch windwiz_camera windwiz_launch.py enable_color:=false depth_module.left_profile:=640x400x25 enable_depth:=true enable_imu:=true pointcloud.enable:=true pointcloud.stream_filter:=left
```

**Live capture requires calibration.** The driver reads the camera ROM by default. If this fails, press Ctrl+C and append `profile:=C:/ww/profile.json` or `profile:=/home/user/ww/profile.json` to the command, substituting the actual path to a matching file.

**Terminal B.** [Load the environment](#new-terminal-setup) and run these checks individually. The final command measures the receive rate until you press Ctrl+C.

```sh
ros2 node list
ros2 topic list
ros2 topic echo /camera/camera/depth/image_rect_raw --once --field encoding --qos-reliability best_effort
ros2 topic echo /camera/camera/imu --once --field header --qos-reliability best_effort
ros2 topic hz /camera/camera/depth/image_rect_raw
```

Expect the default node `/camera/camera`, the encoding `16UC1`, an IMU header and recurring depth rate reports. Depth is in millimeters. A value of `1500` means 1.5 m and `0` is invalid. Some outputs are computed on demand, so a topic name alone does not confirm frame delivery.

## Visualize in RViz2

Run `rviz2` in terminal B while the driver stays active in terminal A. These steps work with either camera.

1. Set **Global Options → Fixed Frame** to `camera_link`. Adjust the frame if you changed `tf_prefix` or the camera name.
2. Choose **Add → Image**, select `/camera/camera/depth/image_rect_raw` and set **Reliability Policy** to **Best Effort**. Add another Image for `/camera/camera/left/image_rect_raw` to inspect the left eye.
3. Choose **Add → PointCloud2**, select `/camera/camera/depth/color/points` and use **Best Effort** again. The topic name still contains `color` when the texture comes from the left eye.

### RGB-D display plugin

This display requires RGB streaming and RGB calibration. For a 602E, use the depth and point cloud displays above. Stop the driver in terminal A before restarting with color, aligned depth and synchronized RGB-D enabled.

```sh
ros2 launch windwiz_camera windwiz_launch.py enable_color:=true enable_depth:=true align_depth.enable:=true enable_rgbd:=true
```

In RViz2, choose **Add**, select `windwiz_rgbd_plugin/RGBD` and set the topic to `/camera/camera/rgbd`. On Ubuntu you can also open the [supplied layout](windwiz_description/rviz/rgbd.rviz).

```bash
rviz2 -d "$(ros2 pkg prefix windwiz_description)/share/windwiz_description/rviz/rgbd.rviz"
```

By default RGB appears on the left and Jet-colored depth on the right over 0.1–5 m. Toggle `Show RGB` and `Show Depth` independently. Use `Show Depth Overlay` and `Overlay Alpha` (0–1) to blend them. Use `Rotate 180°` for an inverted mount. Adjust `Min Range (m)` and `Max Range (m)`, or disable `Use Jet Colormap` for grayscale. Invalid depth is black or transparent in the overlay. The display clears after two seconds without data.

## Topics and services

Paths below are relative to `/camera/camera/`. Change `camera_namespace` and `camera_name` to change this prefix. Replace `{eye}` with `left` (cam0) or `right` (cam1). Color is cam2. Depth refers to the rectified left camera.

| Relative topic | Message type and meaning |
| --- | --- |
| `{eye}/image_raw`, `{eye}/image_rect_raw` | `sensor_msgs/msg/Image` · `mono8` |
| `{eye}/image_raw/camera_info`, `{eye}/camera_info` | `sensor_msgs/msg/CameraInfo` for raw and rectified images respectively |
| `color/image_raw` | `sensor_msgs/msg/Image` · `rgb8` |
| `depth/image_rect_raw`, `aligned_depth_to_color/image_raw` | `sensor_msgs/msg/Image` · `16UC1` · mm |
| `color/camera_info`, `depth/camera_info`, `aligned_depth_to_color/camera_info` | `sensor_msgs/msg/CameraInfo` |
| `depth/disparity` | `stereo_msgs/msg/DisparityImage` |
| `depth/color/points` | `sensor_msgs/msg/PointCloud2` |
| `imu`, `gyro/sample`, `accel/sample` | `sensor_msgs/msg/Imu` |
| `gyro/imu_info`, `accel/imu_info` | `windwiz_camera_msgs/msg/IMUInfo`. Identity scale and zero bias are placeholders because IMU intrinsics are unavailable. |
| `timestamp_offsets` | `windwiz_camera_msgs/msg/TimestampOffsets` |
| `extrinsics/depth_to_color`, `extrinsics/depth_to_right` | `windwiz_camera_msgs/msg/Extrinsics` |
| `{stream}/metadata` | `windwiz_camera_msgs/msg/Metadata` |
| `rgbd` | `windwiz_camera_msgs/msg/RGBD` |

Global topics `/tf_static` and `/diagnostics` use `tf2_msgs/msg/TFMessage` and `diagnostic_msgs/msg/DiagnosticArray`. Append `/compressed` to raw or rectified stereo and color images for JPEG. Append `/compressedDepth` to depth or aligned depth for lossless PNG (`sensor_msgs/msg/CompressedImage`). Both depth transports default to a `depth_max` of 100 m, covering all 16-bit millimeter values.

Use the command below to query device information. The other service, `/camera/camera/hw_reset` (`std_srvs/srv/Empty`), restarts enabled streams and interrupts capture briefly. The SDK cannot perform a physical reset.

```sh
ros2 service call /camera/camera/device_info windwiz_camera_msgs/srv/DeviceInfo "{}"
```

## Parameters

See the [defaults](windwiz_camera/config/windwiz.yaml) and [launch arguments](windwiz_camera/launch/windwiz_launch.py). Only options listed by `--show-args` accept `name:=value` at launch. For other settings, copy the YAML, preserve the `/**` and `ros__parameters` nesting and pass `config_file:=/absolute/path/windwiz.yaml`. Explicit launch arguments override matching YAML values.

| Parameter | Purpose and defaults |
| --- | --- |
| `serial_no`, `usb_port_id`, `device_type` | Combine factory serial (optional leading `_`), USB port and model regex. With no filters the first camera is selected and retained for reconnection. Use the USB parent instance ID on Windows or a port such as `2-1.3` on Linux. |
| `enable_left`, `enable_right`, `enable_color`, `enable_depth`, `enable_imu` | All default to `true`. Disable color on a 602E. |
| `depth_module.left_profile`, `rgb_camera.color_profile` | Width x height x fps. Defaults are `640x400x50` per eye and `960x540x25` for RGB. RGB also supports 1920 × 1080. |
| `depth_module.preset`, `depth_module.preset_file`, `depth_module.downscale` | Choose a depth preset or preset file. Default factor `2` uses half-resolution matching. |
| `align_depth.enable`, `enable_rgbd`, `pointcloud.enable` | Off by default. `pointcloud.stream_filter` accepts `color` (default), `left` or `none`. |
| `unite_imu_method` | `0` disables combined IMU. `1` (default) and `2` publish `imu`. Acceleration and angular velocity share a timestamp, so interpolation is unnecessary. |
| `diagnostics_period`, `publish_metadata`, `publish_tf`, `tf_prefix` | Diagnostics every second, metadata and TF enabled, empty frame prefix. |
| `initial_reset` | Off by default. If requested, startup reports that hardware reset is unavailable and continues. |

**Exposure and gain.** `depth_module.exposure` accepts 1–507 and `depth_module.gain` accepts 1–15. `rgb_camera.exposure` accepts 8–2146 and `rgb_camera.gain` accepts 1–72. Use `-1` to leave a value unchanged. Setting a manual value selects manual exposure. Other out-of-range values are rejected. Each module has its own `enable_auto_exposure` setting. Unsupported devices or drivers can reject the request.

**Depth filters.** Under `depth_module`, use `wls_filter.enable`, `threshold_filter.enable`, `spatial_filter.enable`, `temporal_filter.enable` and `hole_filling_filter.enable`. All default to off. For example, `depth_module.temporal_filter.enable: true` enables temporal filtering.

## Frames and calibration

The origin of `camera_link` is the left lens (cam0), with X forward, Y left and Z up. Default frames are `camera_{left,right,color,depth}_frame`, their corresponding `_optical_frame` variants and `camera_imu_optical_frame`. The driver builds names from `tf_prefix` and `camera_name`. The robot configuration owns the transform from the body to `camera_link`.

The JSON passed to `profile` must match the camera. Check `device_serial` against the factory serial when available. `T_cam0_imu` maps IMU coordinates into the unrectified left camera frame. If the file omits this field, the ROM value is retained. Override it in YAML with `imu_extrinsics: [x, y, z, roll, pitch, yaw]`. The driver reports the IMU as uncalibrated when no transform is available.

### Timestamps

Linux converts V4L2 monotonic capture timestamps to system time. Windows video uses host arrival time. IMU sensor timestamps are aligned to the buffer’s host capture time, preserving the spacing between samples within that buffer.

`timeshift_cam_imu = t_imu - t_cam` in seconds. `timestamp_offsets` reports the offsets and availability per camera. Metadata includes `timeshift_cam_imu` and `timeshift_cam_imu_available`. Profile offsets override ROM values. Correction defaults to off. With `apply_timeshift_cam_imu:=true`, left, depth, disparity and aligned depth stamps add the cam0 offset. Right uses cam1 and color uses cam2. Missing offsets leave timestamps unchanged.

### Camera 3D model

The [camera model](windwiz_description/urdf/_windwiz.urdf.xacro) uses `vikit_triple_lens.stl` at 105 mm wide, 30 mm high and 27.8 mm deep, with a box for collision geometry. Choose one command for standalone viewing. The second also starts the joint state publisher GUI.

```sh
ros2 launch windwiz_description view_model.launch.py
ros2 launch windwiz_description default.launch.py
```

When using the driver, set `use_nominal_extrinsics="false"` to prevent `robot_state_publisher` from duplicating the calibrated sensor transforms. Replace the example translation and rotation with your measured mounting pose.

```xml
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="robot">
  <xacro:include filename="$(find windwiz_description)/urdf/_windwiz.urdf.xacro"/>
  <link name="base_link"/>
  <xacro:sensor_windwiz parent="base_link" name="camera" prefix=""
                        origin_xyz="0.1 0 0.2" origin_rpy="0 0 0"
                        use_nominal_extrinsics="false"/>
</robot>
```

`parent` is required. Match `name` and `prefix` to `camera_name` and `tf_prefix`. Both `origin_xyz` and `origin_rpy` default to `0 0 0`. Choose `mesh` (default) or `box` for `visual`. Standalone viewing defaults to nominal extrinsics with a `baseline` of 0.080 m and `color_xyz` of `0 -0.040 0`. Set `imu_xyz` and `imu_rpy` for the nominal IMU pose.

## Multiple cameras and lifecycle

Replace the example serials with distinct factory serials or set different `usb_port_id1` and `usb_port_id2` values. Without selectors both nodes choose the first camera and the second reports a busy device.

```sh
ros2 launch windwiz_camera windwiz_multiple_devices.launch.py serial_no1:=SERIAL_A serial_no2:=SERIAL_B enable_color1:=false enable_color2:=false
```

Append `1` or `2` to single-camera launch arguments. Default nodes are `/camera1/camera1` and `/camera2/camera2`. For separate launches, assign distinct `camera_namespace` and `camera_name` values. Inter-camera hardware synchronization and `inter_cam_sync_mode` are unavailable.

**Lifecycle mode.** Stop any other driver and start this in terminal A. The node begins unconfigured and leaves the camera available.

```sh
ros2 launch windwiz_camera windwiz_launch.py use_lifecycle_node:=true enable_color:=false depth_module.left_profile:=640x400x25
```

Run these individually in terminal B. `configure` creates publishers and `activate` opens the camera. Inspect images and compressed topics before continuing. `deactivate` stops streaming and releases the device. `cleanup` returns to the unconfigured state.

```sh
ros2 lifecycle set /camera/camera configure
ros2 lifecycle set /camera/camera activate
ros2 lifecycle set /camera/camera deactivate
ros2 lifecycle set /camera/camera cleanup
```

### VSLAM compatibility

Stop the existing `windwiz_vslam` bridge to avoid duplicate publishers. Use this launch file or append `publish_vslam_compat:=true` to the normal launch.

```sh
ros2 launch windwiz_camera windwiz_vslam_compat.launch.py
```

Compatibility outputs include `/visual/{stereo,preview,obstacles_input}/{left,right}/{image_rect,camera_info}` and `/visual/rgb/image_raw` (`bgr8`). Previews preserve capture timestamps. The driver does not gate images on odometry or IMU freshness. If consumers need a body-to-`visual_left_rect_optical` transform, publish it from the robot configuration using `T_base_camera`.

## Playback and tests

**Playback without a camera.** Replace `windwiz_bag` with an existing rosbag2 path. The driver republishes recorded topics at their original receive intervals. The SDK viewer’s `.wwc` files cannot be used directly with `rosbag_filename`.

```sh
ros2 launch windwiz_camera windwiz_launch.py rosbag_filename:=windwiz_bag
```

**Software tests.** Run from the workspace root after loading the environment. Check the failure and error counts in the summary.

```sh
colcon test --base-paths src/windwiz-ros --merge-install
colcon test-result --verbose
```

**Hardware regression.** Close other camera clients and connect a stereo and IMU camera with readable ROM calibration. Use an unused ROS domain in a dedicated terminal. The examples use 98.

```bat
set ROS_DOMAIN_ID=98
set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python src\windwiz-ros\windwiz_camera\test\live_lifecycle.py
```

```bash
ROS_DOMAIN_ID=98 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 src/windwiz-ros/windwiz_camera/test/live_lifecycle.py
```

The [test script](windwiz_camera/test/live_lifecycle.py) disables RGB and requests 640 × 400 at 25 fps per eye. It checks stereo, camera information, depth and IMU messages across two lifecycle cycles and verifies that publication stops when inactive. It neither saves images nor measures depth accuracy.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| CMake cannot find `windwiz_cam` or the depth target | Rebuild and install the SDK with `-DWINDWIZ_CAM_BUILD_DEPTH=ON`. Check that `CMAKE_PREFIX_PATH` includes the `ww/sdk` installation. |
| Missing ROS package or DLL | Reload the terminal environment. Windows needs the SDK `bin` and matching OpenCV runtime directories on `PATH`. |
| Busy device or no images | Close standalone viewers and other drivers. Check permissions, calibration and lifecycle state. Match `ROS_DOMAIN_ID` between subscribers and driver. |
| No point cloud in RViz2 | Check `pointcloud.enable`, Fixed Frame and Best Effort. Use `pointcloud.stream_filter:=left` without RGB. |
| RGB-D display missing or blank | Check for Qt6 and RViz warnings during the build. Verify `enable_rgbd`, RGB calibration and frame pairing. The default `sync_tolerance_ms` is 40 ms. |
| Slow capture | Check `/diagnostics`. If stereo falls below half the requested rate, try moving other devices on the USB bus to a different controller. |

### Large messages with Fast DDS

If capture is healthy but RGB or point clouds arrive slowly at subscribers, load the [large-message profile](windwiz_camera/config/fastdds_large_messages.xml) before starting both driver and subscribers. One 960 × 540 RGB image uses about 1.56 MB. This Fast DDS profile sets the shared-memory segment to 16 MiB. In a previous bench test, subscriber throughput rose from about 10–13 Hz to about 34 Hz, close to the capture rate on that setup. Actual rates depend on hardware and system load.

```bat
set "FASTDDS_DEFAULT_PROFILES_FILE=C:\ww\install\share\windwiz_camera\config\fastdds_large_messages.xml"
set "FASTDDS_BUILTIN_TRANSPORTS="
```

```bash
export FASTDDS_DEFAULT_PROFILES_FILE="$(ros2 pkg prefix windwiz_camera)/share/windwiz_camera/config/fastdds_large_messages.xml"
unset FASTDDS_BUILTIN_TRANSPORTS
```

## Package guide

- [windwiz_camera](windwiz_camera/) · Driver nodes, composable component, launch files, configuration and tests.
- [windwiz_camera_msgs](windwiz_camera_msgs/) · `Extrinsics`, `Metadata`, `RGBD`, `TimestampOffsets`, `DeviceInfo`.
- [windwiz_description](windwiz_description/) · Xacro model, meshes and RViz2 layouts.
- [windwiz_rgbd_plugin](windwiz_rgbd_plugin/) · RViz2 display for synchronized RGB-D.
