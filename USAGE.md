# 宇树 G1 建图与续建操作手册

## 登录 G1

首次部署请先完成 [安装与编译](README.md)。在笔记本执行下列命令，输入实际用户名和地址（格式为 `用户名@主机地址`）。需要显示板端 RViz2 时，使用 `ssh -Y "$robot"`。

```bash
read -r -p '机器人 SSH 地址 ' robot
ssh "$robot"
```

每次登录或重连后，先在 G1 上执行以下命令。下文除标注「笔记本」外，均在这个目录执行。

```bash
cd ~/deploy_g1/fast_lio_sam_ros2_ws
```

## 后台启动

**首次建图用 `mapping`，以后接着这张图续建用 `continue`。** 两种模式都通过 [`/Odometry`](#下游位姿接口) 连续输出位姿。每次只选一条启动命令。

### 首次建图

让 G1 保持静止。建图结束后，程序会将地图保存到 `~/mid360_map_ros2/filterGlobalMap.pcd`。如果该位置已有需要保留的地图，先[备份](#拷贝到笔记本)，重新建图会覆盖同名文件。

```bash
./start_fastlio.sh mapping
```

静止几秒，执行 `tail -n 60 .fastlio-background/fastlio.log` 查看日志。确认本次启动后出现 `IMU Initial Done` 且 [`/Odometry` 持续更新](#下游位姿接口)，再开始行走。走完后[停止并保存](#停止并保存)，下次即可续建。

### 续建

让 G1 静止在旧图覆盖的门洞或拐角附近。程序会自动加载上次保存的默认地图，结束时写回同一文件。若需要回放本次续建，启动前先[备份旧图](#在-g1-上回放)。

```bash
./start_fastlio.sh continue
```

看到「已后台启动 continue」后继续等待。看到 **「重定位成功，已开始续建」和首条 `/Odometry` 坐标**，核对起点后再出发。先沿旧图走一段，再进入新区。

等待 60 秒超时或按 Ctrl+C 退出等待后，后台任务仍在运行。用下面的命令继续查看进度，勿重复启动。

```bash
./start_fastlio.sh wait
```

### 拔线与录包

- **拔线**前先确认位姿持续更新，且操控和下游位姿传输均不依赖这根网线。断开 SSH 后，后台程序会继续运行。
- **录包**默认关闭。需要时在启动命令末尾加 `record:=true`。同一模式再次录包会覆盖上次的包，先[归档](#录包和回放)。

## 停止并保存

让 G1 站稳。如果已拔线，接回网线并重新[登录 G1、进入工作区](#登录-g1)。执行以下命令，等待保存结束再断电。

```bash
./stop_fastlio.sh
```

| 终端输出 | 含义 |
| --- | --- |
| `Saving map to pcd files completed` | 首次建图保存完成 |
| `Saved extended map to ...` | 续建已写入地图，核对输出路径 |
| `Map extension added no verified keyframes` | 本次未更新地图，原图保留 |

开启录包时，看到「数据包已保存至」后再[归档录包](#录包和回放)。

## 前台运行（实时查看 RViz2）

用 `ssh -Y` 登录并保持连接。前台和后台只选一种方式运行。初建和续建的起步条件同上，前台续建成功时会显示 `Map extension anchored to the reference` 和首条坐标。结束时在启动终端按 Ctrl+C，等待保存完成。

| 任务 | 前台启动命令 |
| --- | --- |
| 首次建图 | `./run_fastlio.sh map rviz:=true` |
| 续建默认地图 | `./run_fastlio.sh localize extend_map:=true rviz:=true` |

## 下游位姿接口

建图和续建统一订阅 **`/Odometry`（`nav_msgs/msg/Odometry`）**，读取 `pose.pose`。订阅端与 G1 使用相同的 `ROS_DOMAIN_ID`（默认 `0`）。

| 模式 | 开始输出的时机 | `header.frame_id` | `child_frame_id` |
| --- | --- | --- | --- |
| 首次建图 | 初始化完成后 | `camera_init`（本次启动的局部坐标系） | `body` |
| 续建 | 旧图重定位成功后 | `map`（旧地图坐标系） | `body` |

位置 `pose.pose.position` 的 `x、y、z` 单位为米，朝向 `pose.pose.orientation` 用四元数 `x、y、z、w` 表示。切换模式时请重新核对参考坐标系，避免把两段坐标直接拼接。

另开终端登录 G1 并进入工作区，执行以下命令。按 Ctrl+C 退出查看，建图或续建继续运行。

```bash
./run_fastlio.sh ros topic echo /Odometry nav_msgs/msg/Odometry
```

- 检查 `header.stamp` 是否持续更新。时间戳停止更新、位姿突跳或坐标系不符时，暂停使用该位姿，勿沿用最后一帧。
- 续建进入新区后，`/localization/valid` 可能变为 `false`，表示当前缺少旧图匹配。此时 `/Odometry` 仍可在 `map` 坐标系下连续输出，但可能累积漂移。

## 录包和回放

现场建图和续建均可加 `record:=true`。包内包含点云、IMU 和 `/Odometry`，续建另含 `/localization/valid`。**同一模式再次录包会覆盖上次留在工作区的包。**

按需选用以下命令。启动时只执行第二列，停止并确认录包保存后再执行第三列。

| 模式 | 后台启动并录包 | 停止后归档 |
| --- | --- | --- |
| 初建 | `./start_fastlio.sh mapping record:=true` | `mv -nT -- map_bag "map_bag_$(date +%Y%m%d_%H%M%S)"` |
| 续建 | `./start_fastlio.sh continue record:=true` | `mv -nT -- extend_bag "extend_bag_$(date +%Y%m%d_%H%M%S)"` |

只录一段时，另开板端终端执行以下命令。按 Ctrl+C 单独结束录包。

```bash
./run_fastlio.sh ros bag record -o "./manual_bag_$(date +%Y%m%d_%H%M%S)" \
  /utlidar/cloud_livox_mid360 /utlidar/imu_livox_mid360 /Odometry
```

### 在 G1 上回放

使用 `ssh -Y` 登录，确保回放域 `42` 与现场控制系统隔离。以下示例使用尚未归档的包。已归档时，将 `bag_path` 改为对应目录。回放会用点云和 IMU 重新计算位姿。

初建回放结果写入 `~/mid360_map_ros2_replay/`。

```bash
ROS_DOMAIN_ID=42 ./run_fastlio.sh replay "bag_path:=$PWD/map_bag" rviz:=true
```

续建回放需要本趟开始前的旧图。**在线续建前**执行以下备份，记下打印的目录。

```bash
prior="$PWD/extend_prior_$(date +%Y%m%d_%H%M%S)"
mkdir -- "$prior" && cp -a "$HOME/mid360_map_ros2"/filterGlobalMap.pcd* "$prior/" && echo "$prior"
```

续建结束后，先单独执行下行，在提示中粘贴本趟备份目录的完整路径并回车。

```bash
read -r -p '本趟备份目录 ' prior
```

再在同一终端执行回放。重算结果另存为备份目录下的 `replay.pcd`。

```bash
test -s "$prior/filterGlobalMap.pcd" &&
  ROS_DOMAIN_ID=42 ./run_fastlio.sh localize extend_map:=true rviz:=true \
    "bag_path:=$PWD/extend_bag" "map_path:=$prior/filterGlobalMap.pcd" \
    "extension_map_path:=$prior/replay.pcd"
```

## 拷贝到笔记本

保存完成后，在**笔记本**新建空目录并进入，按需执行对应命令。保留 PCD 和同级的 `filterGlobalMap.pcd.sessions/`，后续跨次优化需要其中的关键帧和位姿图。

```bash
read -r -p '机器人 SSH 地址 ' robot
# 默认地图和配套关键帧
scp -r "$robot:mid360_map_ros2/filterGlobalMap.pcd*" .

# 工作区内的录包，已归档时将目录名换成实际名称
remote="$robot:deploy_g1/fast_lio_sam_ros2_ws"
scp -r "$remote/map_bag" .
scp -r "$remote/extend_bag" .
```
