# FAST-LIO-SAM ROS 2 机载部署

本仓库根目录就是 ROS 2 工作区，支持 MID-360 在线建图、旧图定位、续建和 rosbag2 回放。默认配置面向宇树 G1。日常操作见 [建图与续建手册](USAGE.md)。

**新机首次运行前**，请核对点云字段、IMU 时间戳、雷达安装方向和腰部偏移。仓库不含地图、录包或传感器驱动。续建建议一并复制旧地图和同名的 `.pcd.sessions/` 目录。

## 1. 在机器人上拉取源码

准备好 Git 和仓库读取权限。在 GitHub 的 Code 菜单复制仓库地址，在机器人终端执行以下命令并按提示粘贴地址。私有仓库可使用已授权的 SSH 密钥或 Git 凭据管理器，避免把令牌写进地址。

```bash
mkdir -p ~/deploy_g1
read -r -p 'GitHub 仓库地址 ' repo
git clone "$repo" ~/deploy_g1/fast_lio_sam_ros2_ws
cd ~/deploy_g1/fast_lio_sam_ros2_ws
cat /etc/os-release
uname -m
ls /opt/ros
```

按系统选择下方一组命令。使用未加载 ROS 1 的新终端。以后更新时先停止任务并备份地图，在工作区执行 `git pull --ff-only` 后重新编译。

## 2. 检查依赖并在目标机编译

### Ubuntu 20.04 / Foxy

板端需预装 ROS 2 Foxy 和 GTSAM。已配置 ROS 软件源时，可用以下命令补齐常用依赖。若 CMake 找不到 GTSAM，请确认已安装开发库，必要时用 `./run_fastlio.sh build --cmake-args -DGTSAM_DIR=/实际路径` 指定包含 `GTSAMConfig.cmake` 的目录。

```bash
source /opt/ros/foxy/setup.bash
sudo apt install build-essential libpcl-dev libeigen3-dev libgeographic-dev \
  python3-colcon-common-extensions ros-foxy-pcl-conversions \
  ros-foxy-visualization-msgs ros-foxy-message-filters ros-foxy-rosbag2
cd ~/deploy_g1/fast_lio_sam_ros2_ws
FASTLIO_JOBS=2 ./run_fastlio.sh build
```

存在 `~/unitree_sdk2-main/thirdparty/lib/aarch64/libddsc.so` 时，Foxy 的启动脚本用这份 Cyclone DDS 库接入机载话题。可以通过 `FASTLIO_CYCLONEDDS_LIB` 指定库路径，或将该变量设为空以使用 Foxy 原有的中间件设置。

### Ubuntu 22.04 / Humble

在已经配置 Humble 软件源的 Ubuntu 22.04 上补齐编译依赖。

```bash
sudo apt install build-essential libpcl-dev libeigen3-dev libgeographic-dev \
  python3-colcon-common-extensions ros-humble-ros-base ros-humble-pcl-conversions \
  ros-humble-gtsam ros-humble-visualization-msgs ros-humble-message-filters \
  ros-humble-rosbag2

# 在需要图形显示的设备上安装
sudo apt install ros-humble-rviz2

cd ~/deploy_g1/fast_lio_sam_ros2_ws
source /opt/ros/humble/setup.bash
./run_fastlio.sh build
source install-fastlio/setup.bash
```

脚本通过 `colcon` 编译，产物默认写入 `build-fastlio/` 和 `install-fastlio/`。默认使用单任务构建，可设 `FASTLIO_JOBS=2`。脚本优先采用当前 ROS 2 环境。未加载 ROS 时优先选择已安装的 Humble，其次选择 Foxy。

### 验证安装

```bash
./run_fastlio.sh ros pkg executables fast_lio_sam_ros2
./run_fastlio.sh ros launch fast_lio_sam_ros2 unitree.launch.py --show-args
```

应列出 `fastlio_sam_mapping` 和 `fastlio_sam_localization`，并能显示启动参数。若修改了 [雷达配置](src/fast_lio_sam_ros2/config/mid360.yaml)，请重新编译以更新安装目录。

## 3. 接入传感器

启动发布点云和 IMU 的机载服务，然后在相同的 ROS 2 环境里检查话题。

```bash
ros2 topic list -t
ros2 topic info -v /utlidar/cloud_livox_mid360
ros2 topic info -v /utlidar/imu_livox_mid360
ros2 topic echo /utlidar/cloud_livox_mid360 --field fields --once --qos-reliability best_effort
```

默认接收 `/utlidar/cloud_livox_mid360` 的 `sensor_msgs/msg/PointCloud2` 和 `/utlidar/imu_livox_mid360` 的 `sensor_msgs/msg/Imu`。点云需要 `float32 x/y/z/intensity`，另需 `float32 time`（帧内纳秒偏移）或 `float64 timestamp`（绝对纳秒）。点云和内置 IMU 的消息头使用同一时基。话题名称可通过 `lid_topic` 和 `imu_topic` 覆盖，传感器订阅使用 Sensor Data QoS。

雷达直接接入时，可用 `livox_ros_driver2` 的 `xfer_format=0` 发布带逐点时间的 PointCloud2。若机载话题属于专有 DDS 类型，需先适配为上述 ROS 2 消息。 [Livox MID-360 驱动](https://github.com/Livox-SDK/livox_ros_driver2)

## 4. 启动和使用

```bash
# 首次建图，地图默认写入 ~/mid360_map_ros2/
./run_fastlio.sh map

# 后续启动定位
./run_fastlio.sh localize

# 自动在旧图中重定位并继续建图
./run_fastlio.sh localize extend_map:=true

# 在有显示环境的设备上开启 RViz 2，或指定其他地图
./run_fastlio.sh localize rviz:=true map_path:="$HOME/old_map/filterGlobalMap.pcd"

# 使用 rosbag2 建图，或用录包验证旧地图定位
./run_fastlio.sh replay bag_path:=/data/mid360_rosbag2
./run_fastlio.sh localize bag_path:=/data/mid360_rosbag2
```

- 初次启动时保持机器人静止，等 IMU 初始化完成。建图后按 Ctrl-C 并等待 PCD 保存；可用 `map_directory:=/实际路径` 选择其他目录。定位默认读取 `~/mid360_map_ros2/filterGlobalMap.pcd`。
- 普通定位从原起点附近启动时会自动尝试配准。换起点或朝向时，可以在 RViz 2 用 **2D Pose Estimate** 提供 `map` 下的初始位姿。默认 `map` 坐标对应建图时的 `waist_init`，原图目标点使用 `camera_init` 数值时设置 `map_coordinates:=camera_init`。
- 续建从已覆盖的区域启动。默认采用 2D-BBS 全图搜索、三维 NDT 和 ICP 配准，多层地图可设置 `global_search_engine:=bbs3d`。静止时相隔至少 2 秒的扫描可独立搜索，平移 0.5 米或转动 15° 可提前重试。程序检查候选歧义、连续搜索得到的旧图坐标变换和最新一帧配准，通过后才发布旧图坐标下的 `/Odometry` 并开始融合。跨次约束用 GTSAM 优化，保存时同时更新 PCD 和它旁边的 `.pcd.sessions` 目录。录包和回放见 [使用说明](USAGE.md#录包和回放)。
- 当前外参和虚拟腰部 TF 假定 MID-360 倒装、腰部偏移 0.4 m。安装不同的机器人应核对 `src/fast_lio_sam_ros2/config/mid360.yaml` 和 `head_to_waist`，或用 `publish_waist_tf:=false pose_frame:=真实坐标系` 接入现有 TF。
- ROS 2 的回放入口读取 rosbag2，建图结果默认写入 `~/mid360_map_ros2_replay/`。Foxy 回放按录包节奏播放，处理和输出使用传感器消息的时间戳。Humble 回放另启用 rosbag2 的仿真时钟。原 ROS 1 `.bag` 可以用 ROS 1 版回放，转换成 rosbag2 后可在 ROS 2 版播放。

运行中可调用保存服务。

```bash
./run_fastlio.sh ros service call /save_map fast_lio_sam_ros2/srv/SaveMap "{resolution: 0.0, destination: ''}"
```

## 5. 下游接口

| 话题 | ROS 2 类型 | 数据 |
| --- | --- | --- |
| `/localization/pose` | `geometry_msgs/msg/PoseStamped` | 普通定位的地图位姿，`header.frame_id=map`。默认定位参考点为虚拟腰部。 |
| `/localization/valid` | `std_msgs/msg/Bool` | `bool data`。默认两次一致匹配后为真，配准超时后为假。用 `transient_local` 订阅可立刻得到最近状态。 |
| `/Odometry` | `nav_msgs/msg/Odometry` | 续建时为旧图 `map → body` 下的机身位姿，从对齐成功后开始发布。普通建图和定位时为 `camera_init → body` 局部里程计。 |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 定位节点的输入，提供 `map` 下的近似初始位姿。 |

配准成功后，节点发布 `map → camera_init` TF。普通定位下游检查 `/localization/valid` 和位姿新鲜度。续建完成首次对齐后，`/Odometry` 按里程计在旧图坐标系下延伸，离开旧图覆盖区时可通过时间戳检查是否持续更新。

```bash
ros2 topic echo /localization/valid --qos-durability transient_local --once
ros2 topic echo /localization/pose --once
ros2 run tf2_ros tf2_echo map waist
```
