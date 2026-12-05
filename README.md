# 农机自主泊车

项目使用 ROS 2 Humble。仿真用 Gazebo Fortress、RTAB-Map 和 Nav2，已实现建图、导航和编号车位泊车。真机使用 Scout Mini、Jetson Orin NX 和 RealSense D435i，目前处于 SLAM 方案探索阶段。

## 仿真

### 编译和建图

依赖 `ros-humble-rtabmap-ros`、`ros-humble-ros-gz`、`ros-humble-rviz2`、`ros-humble-xacro` 和 `ros-humble-teleop-twist-keyboard`。导航另需 `ros-humble-navigation2` 与 `ros-humble-nav2-bringup`。

```bash
cd /home/jia/Robotic/Slam2
source /opt/ros/humble/setup.bash
cd ws
colcon build --symlink-install
cd ..
source ws/install/setup.bash
ros2 launch robot_slam mapping.launch.py
```

首次启动会打开 Gazebo 和 RViz。后台运行可加 `gui:=false rviz:=false`。复用已有仿真时加 `start_sim:=false`，并保持仿真轮式里程计 TF 关闭。需要检查 RGB-D 输入时运行 `ros2 run robot_slam check_rgbd.py`。

在另一个终端加载工作区后，用键盘驾驶。按 `i` 前进、`,` 后退、`k` 停车。

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.1
```

建图结束按 `Ctrl+C`，等待保存 `maps/garage_时间戳.db`。可用 `database_path:=/绝对路径/新地图.db` 指定新文件。

### 导航、泊车和障碍测试

先退出建图，再启动导航。默认加载 `maps/` 下最近的有效地图，也可用 `database_path:=/绝对路径/地图.db` 指定。终端显示 **READY** 后，可在 RViz 用 **Nav2 Goal** 选目标和朝向。

```bash
ros2 launch robot_navigation navigation.launch.py allow_reverse:=true
```

默认控制器为 RPP，`controller:=mppi` 选择 Ackermann MPPI。默认规划模型为 Dubins，`allow_reverse:=true` 切换到 Reeds–Shepp 并允许倒车。加 `record:=true` 将诊断 rosbag 保存到对应的 `navigation_runs/` 目录。

进入编号车位用下面的命令。编号为 1–8，`--list` 列出车位，`--bay 1 --dry-run` 查看目标位姿。更换地图原点时校准 [车位配置](ws/src/robot_navigation/config/parking_bays.yaml)。

```bash
ros2 run robot_navigation park.py --bay 1
```

测试避障时，使用空车库地图并留出目标车位。每个选中的车位会放置两辆障碍车。

```bash
ros2 run robot_sim parked_cars.py spawn --bays 2 3 6
ros2 run robot_sim parked_cars.py list
ros2 run robot_sim parked_cars.py delete --all
```

默认底盘模式为 `chassis_control:=independent`，换向时先停稳并等待轮角到位。可用 `chassis_control:=legacy` 切回原插件，切换时重启仿真和导航。单独测试前轮响应可运行 `ros2 launch robot_sim sim.launch.py steering_test:=true gui:=false`。

### 关键参数

| 参数 | 设置 |
|---|---|
| 前进、倒车速度上限 | 均为 1.5 m/s |
| 线加速度上限、减速度幅值 | 0.5、1.5 m/s² |
| 规划、底盘最小转弯半径 | 4.5、3 m |
| 规划倒车、转弯、高代价区域惩罚 | 2.0、1.5、5.0 |
| RPP 前视时间、距离范围 | 1 s、2–6 m |
| RPP 转弯减速阈值、碰撞预测上限 | 6 m、1 s |
| RPP 控制频率、导航到点容差 | 10 Hz、0.10 m / 15° |
| 车位停稳复核 | 0.10 m / 5°，超限向通道前移 2 m 后返回一次 |
| MPPI 控制频率、预测时域、候选轨迹数 | 20 Hz、4 s、1500 条 |
| 地图分辨率、代价膨胀半径、车身余量 | 0.10 m、3.5 m、0.10 m |

完整参数见 [Nav2](ws/src/robot_navigation/config/nav2.yaml)、[MPPI](ws/src/robot_navigation/config/mppi.yaml) 和 [独立底盘](ws/src/robot_sim/config/actuation.yaml)。导航 RViz 退出异常时，可用 `rviz_camera:=false`、`rviz_paths:=false` 分别排查图像和路径显示，或加 `debug_rviz:=true` 保存回溯。

## 真机

### 当前问题与下一步

现有 RealSense D435i 在真机测试中测得的深度持续波动，无法提供精确的深度数据，因此当前 RGB-D 方案无法完成精确的 SLAM。

下一步先了解 COLMAP 和 SfM，再探索如何实现真机 SLAM。具体方法待定，方案须独立于轮式里程计。

### 在 Jetson 建图

将 D435i 接入 Jetson 的 USB 3。在 Jetson **宿主终端**运行下面的命令。容器需安装 `ros-humble-realsense2-camera`，仓库挂载到 `/slam2`。

```bash
docker start slam2
/home/jetson/Slam2/deploy/jetson/attach_realsense.sh
docker exec -it --user jetson -e HOME=/home/jetson slam2 bash
```

在**容器终端**编译并启动。已经编译时可跳过 `colcon build`。

```bash
source /opt/ros/humble/setup.bash
cd /slam2/ws
colcon build --symlink-install --base-paths src/robot_slam
cd /slam2
source ws/install/setup.bash
ros2 launch robot_slam real_mapping.launch.py rviz:=false
```

Jetson 当前配置为 RGB 640×480、原始深度 848×480，均为 **30 FPS**。送给 SLAM 的有效深度上限为 **3 m**。空间滤波为 `alpha=0.25`、`magnitude=2`、`delta=30`，补洞和时间滤波关闭。默认相机外参为车体坐标系上方 0.50 m、水平朝前，可用 `camera_x/y/z`（米）和 `camera_roll/pitch/yaw`（弧度）填写实测值。

看到 `Camera TF ready; starting RTAB-Map` 后开始建图。结束按 `Ctrl+C`，等待 `maps/real_时间戳.db` 保存。相机重新插拔后，在宿主终端重跑挂载脚本再启动。遇到 `Device or resource busy` 时，先退出占用相机的建图、RealSense Viewer 或独立预览。

#### 笔记本直连 D435i

笔记本安装 ROS 2 Humble 和 `ros-humble-realsense2-camera`，完成仿真章节的工作区编译后，回到项目根目录加载环境，将启动命令换成 `ros2 launch robot_slam real_mapping.launch.py rviz:=false`。

### 单独启动 RViz

在 Jetson 桌面的**另一个宿主终端**，传入显示授权后在容器中启动 RViz：

```bash
xauth extract - "$DISPLAY" | docker exec -i --user jetson slam2 \
  sh -c 'umask 077; cat > /tmp/slam2-rviz.Xauthority'
docker exec -it --user jetson -e HOME=/home/jetson \
  -e DISPLAY="$DISPLAY" -e XAUTHORITY=/tmp/slam2-rviz.Xauthority slam2 bash
```

```bash
source /opt/ros/humble/setup.bash
cd /slam2
source ws/install/setup.bash
rviz2 -d ws/src/robot_slam/config/real_mapping.rviz
```

笔记本远程查看时，在本地项目目录加载 ROS 2 环境，再运行同一个 RViz 命令。两台机器使用同一局域网和 ROS 域。使用项目的 Fast DDS 配置时，建图端和查看端都应在启动前将 `FASTRTPS_DEFAULT_PROFILES_FILE` 指向各自工作区的 [fastdds_wifi.xml](deploy/jetson/fastdds_wifi.xml)。后打开 RViz 时如果累计地图为空，可在建图环境中请求重发：

```bash
ros2 service call /rtabmap/rtabmap/publish_map rtabmap_msgs/srv/PublishMap \
  '{global_map: true, optimized: true, graph_only: false}'
```

### 离线查看与录制

在有图形会话的终端，用 `rtabmap-databaseViewer maps/地图文件.db` 打开已保存的数据库。可在 **Graph view** 看轨迹和二维地图，用 **View 3D map…** 看累计点云。地图也可以复制到笔记本后查看。

要复查丢定位过程，在同一 Jetson 容器的第二个终端加载相同 ROS 环境，短时录制图像、位姿和有效匹配信息。30 FPS 的原始图像约占 2.8 GB/分钟。

```bash
cd /slam2
bag="maps/mapping_check_$(date +%Y%m%d_%H%M%S)"
ros2 bag record -o "$bag" \
  /camera/color/image_raw /camera/depth/image_raw \
  /camera/color/camera_info /camera/depth/camera_info \
  /tf /tf_static /odom /rtabmap/odom_info /rtabmap/mapGraph
```

录完先停 rosbag，运行 `ros2 bag info "$bag"` 确认各话题有消息，再退出建图保存同一趟的数据库。
