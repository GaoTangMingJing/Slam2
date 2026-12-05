# RGB-D SLAM

ROS 2 Humble + Gazebo Fortress + RTAB-Map，使用纯 RGB-D 建图。
相机保持 **1280×720、60 Hz**，位置、视场角和深度范围均保持原样。

## 1. 编译

```bash
cd /home/jia/Robotic/Slam2/ws
colcon build --symlink-install
```

依赖
`ros-humble-rtabmap-ros`、`ros-humble-ros-gz`、`ros-humble-rviz2`、`ros-humble-xacro` 和
`ros-humble-teleop-twist-keyboard`；导航另需 `ros-humble-navigation2`、`ros-humble-nav2-bringup`。

## 2. 启动建图

每个新终端先执行下面的环境初始化。

```bash
cd /home/jia/Robotic/Slam2
source ws/install/setup.bash
ros2 launch robot_slam mapping.launch.py
```

自动打开 Gazebo 和 RViz2，显示彩色点云、关键帧及二维占据地图。
只需要后台运行时，加 `gui:=false rviz:=false`。
如果仿真已启动，加 `start_sim:=false`，并确保轮式里程计 TF 关闭。
建图和导航默认只显示 RTAB-Map 的 ERROR；需要详细日志时加
`rtabmap_log_level:=info rtabmap_core_log_level:=--uinfo`。

手动驾驶时，在另一个已初始化的终端运行：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.1
```

在键盘终端按住 `i` 前进，`,` 后退，`k` 停车。导航运行时也可使用，先取消正在执行的目标。键盘指令超过 0.5 秒未更新即失效。

## 3. 检查输入与保存

另一个已初始化环境的终端可以检查相机：

```bash
ros2 run robot_slam check_rgbd.py
```

结束时先停车，再在建图终端按 **Ctrl+C**，等待数据库保存完成。
每次运行自动创建 `maps/garage_时间戳.db`；地图文件路径也会打印到终端。
指定文件名可加 `database_path:=/绝对路径/新地图.db`，已有文件会被拒绝覆盖。
数据库可用 `rtabmap-databaseViewer maps/你的地图.db` 查看、导出点云。

### 笔记本直连 D435i 建图

用 USB 3 将 D435i 接到笔记本。在笔记本桌面的终端启动，使用本机的 ROS 2 Humble 和 `ros-humble-realsense2-camera`。如果工作区还没编译，先看[编译步骤](#1-编译)。

```bash
cd /home/jia/Robotic/Slam2
source /opt/ros/humble/setup.bash
source ws/install/setup.bash
ros2 launch robot_slam real_mapping.launch.py
```

等终端显示 `Camera TF ready; starting RTAB-Map` 后，再缓慢移动相机。转弯时让画面持续看到一部分已经扫过的区域。建图输入的有效深度上限为 3 m。需要看彩色图像、累计点云和二维占据地图时，在另一个桌面终端运行 `rviz2 -d ws/src/robot_slam/config/real_mapping.rviz`。

结束时在启动终端按 `Ctrl+C`，等进程退出并保存数据库。文件位于 `maps/real_时间戳.db`，完整路径会打印在启动终端里。

如果启动报 `VIDIOC_S_FMT` 或 `Device or resource busy`，先退出已运行的建图、RealSense Viewer 或独立预览，再启动一套建图。建图期间用预览脚本的 `--use-running-camera` 订阅现有相机话题。

### Jetson 真机建图

#### 启动和进入容器

在 Jetson 宿主终端运行：

```bash
docker ps -a            # 查看容器
docker start slam2      # 启动容器
# 需要建图时接入 D435i，只看代码或编译时可跳过下一行
/home/jetson/Slam2/deploy/jetson/attach_realsense.sh
docker exec -it --user jetson -e HOME=/home/jetson slam2 bash
```

进入后，容器里的 `/slam2` 对应板子上的 `/home/jetson/Slam2`。相机重新插拔后，先停止建图，再在宿主终端重跑 `attach_realsense.sh`，然后重新启动建图。容器内需已安装 `ros-humble-realsense2-camera`。

#### 编译和建图

```bash
# 编译
source /opt/ros/humble/setup.bash
cd /slam2/ws
colcon build --symlink-install --base-paths src/robot_slam

# 建图
cd /slam2
source ws/install/setup.bash
ros2 launch robot_slam real_mapping.launch.py
```

默认相机在车体中心上方 `0.50 m`，镜头水平朝前。用 `camera_x/y/z`（米）和 `camera_roll/pitch/yaw`（弧度）启动参数填写实测外参，例如 `camera_z:=0.50`。数据库保存在 `maps/real_时间戳.db`。

真机彩色图为 `640×480 @ 30 FPS`，原生深度为 `848×480 @ 30 FPS`，对齐深度为 `640×480`。视觉里程计处理上限仍为 30 Hz。RViz 使用 RGB 原色、逐像素生成点云、1 cm 体素和 10 m 显示范围；这些显示参数会增加绘制负担。

真机建图和独立预览使用空间滤波 `alpha=0.25`、`magnitude=2`、`delta=30`。真机建图把 3 m 以外的深度标为无效，再将对齐深度送给 RTAB-Map。可用 `./test/realsense_preview.py --use-running-camera --max-depth 3` 查看建图输入，色标范围为 0–3 m。独立预览默认使用 4 m 限距和 0–4 m 色标。建图默认关闭补洞和时间滤波。可加 `depth_spatial_filter:=false` 对照关闭空间滤波的效果，或加 `depth_temporal_filter:=true` 试用轻度时间滤波（当前帧权重 0.75），观察移动时是否出现拖影。

终端显示 `Camera TF ready; starting RTAB-Map` 后才启动建图。真机建图默认只启动相机和 SLAM。需要看地图时，可[单独启动 RViz](#在-jetson-桌面查看-rviz)，也可在建图命令后加 `rviz:=true` 一起启动。彩色图、对齐深度图和内参沿用仿真的 `/camera/color/image_raw`、`/camera/depth/image_raw`、`/camera/color/camera_info` 和 `/camera/depth/camera_info`。建图结束后可在笔记本用 `rtabmap-databaseViewer` 打开复制过来的 `.db`。

#### 录制短路线，排查墙面变厚

用当前参数建图。选一面有清晰边界的墙或隔板，起步前静止约 10 秒，中间包含直行和转弯，最后回到起点，尽量朝同一方向停稳约 10 秒。跑完保留建图生成的 `.db` 和同一趟 rosbag。

在同一个 Jetson 容器的第二个终端运行。若建图终端设置了 ROS 域或 Fast DDS 配置，此处使用相同设置。当前图像话题按 30 FPS 估算约写入 2.8 GB/分钟，录制前检查本地磁盘空间，先录一趟短路线。

```bash
cd /slam2
source /opt/ros/humble/setup.bash
source ws/install/setup.bash
bag="maps/depth_check_$(date +%Y%m%d_%H%M%S)"
ros2 bag record -o "$bag" \
  /camera/color/image_raw /camera/depth/image_raw \
  /camera/color/camera_info /camera/depth/camera_info \
  /tf /tf_static /odom /rtabmap/mapGraph
```

确认录制终端已订阅这些话题后再开始走路线。结束时先按 `Ctrl+C` 停录，运行 `ros2 bag info "$bag"` 检查各话题有消息，再退出建图让数据库保存。如果容器的项目目录已有本地脚本 `test/measure_wall.py`，可在静止段从另一终端运行它，测中心区域的有效比例、帧间深度波动和单帧平整度。分析累计点云时，选取同一墙面，用同样的图像区域计算单帧和按位姿拼接后的点到拟合平面 P95。

2026-12-05 离线复查 12 月 3 日真机数据。对隔板中心取图像宽、高各 1/4 的矩形区域：

| RTAB-Map 数据库与帧 ID | 中心深度 | 单帧点到平面 P95 | 四帧按图优化位姿拼接后的 P95 |
|---|---:|---:|---:|
| `real_20261203_204420_190785.db`，1、44、106、132 | 1.71–1.79 m | 27–38 mm | 116 mm |
| `real_20261203_210213_743377.db`，1、27、29、31 | 1.17–1.51 m | 22–35 mm | 45 mm |

这两组样本拼接后都比单帧更厚。深度和估计位姿都会影响结果，历史数据缺少独立位姿参考。`real_20261203_212552_266261.db` 的 310 帧数据中，最大有效深度是 3.977 m，与当时的 4 m 限距一致。

#### 退出和停止容器

建图时先在建图终端按 `Ctrl+C`，等数据库保存完成。输入 `exit` 会回到 Jetson 宿主终端，容器仍在运行。需要停止整个容器时，在宿主终端运行：

```bash
docker stop slam2
```

#### 在 Jetson 桌面查看 RViz
启动建图后，在 Jetson 桌面的另一个终端把显示授权传给容器，再进入容器：

```bash
xauth extract - "$DISPLAY" | docker exec -i --user jetson slam2 \
  sh -c 'umask 077; cat > /tmp/slam2-rviz.Xauthority'

docker exec -it --user jetson -e HOME=/home/jetson \
  -e DISPLAY="$DISPLAY" -e XAUTHORITY=/tmp/slam2-rviz.Xauthority slam2 bash
```

在这个容器终端单独启动 RViz：

```bash
cd /slam2
source /opt/ros/humble/setup.bash
source ws/install/setup.bash
rviz2 -d ws/src/robot_slam/config/real_mapping.rviz
```

如果建图终端设置了 `FASTRTPS_DEFAULT_PROFILES_FILE`，在运行 RViz 前也设置同一个值。

#### 在笔记本实时查看

`slam2` 使用 Docker 主机网络。Jetson 和笔记本连到同一个局域网，使用相同的 ROS 域。用手机热点时，在容器里运行建图命令**之前**设置：

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/slam2/deploy/jetson/fastdds_wifi.xml
```

把 Jetson 上的配置通过 Git 同步到笔记本后，在笔记本本地终端运行：

```bash
cd /home/jia/Robotic/Slam2
source /opt/ros/humble/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/deploy/jetson/fastdds_wifi.xml"
rviz2 -d ws/src/robot_slam/config/real_mapping.rviz
```

真机 RViz 配置显示彩色图、二维地图、RTAB-Map 彩色点云和关键帧。如果静止时打开 RViz 后地图仍为空，在另一容器终端加载 ROS 2 环境和相同的 Fast DDS 配置，请求重发已有地图：

```bash
ros2 service call /rtabmap/rtabmap/publish_map rtabmap_msgs/srv/PublishMap   '{global_map: true, optimized: true, graph_only: false}'
```

## 4. 使用地图导航

先正常退出建图，再启动导航（同样先初始化环境）：

```bash
source ws/install/setup.bash
ros2 launch robot_navigation navigation.launch.py allow_reverse:=true

ros2 launch robot_navigation navigation.launch.py allow_reverse:=true record:=true

ros2 launch robot_navigation navigation.launch.py controller:=mppi allow_reverse:=true record:=true
```

示例中的 `record:=true` 会保存诊断数据，`allow_reverse:=true` 允许普通 Nav2 Goal 规划倒车；不加后者时只规划前进。

默认选择 `maps/` 下最近一份有效地图；可用 `database_path:=/绝对路径/地图.db` 指定。
等待终端显示 **READY**，在 RViz 工具栏选择 **Nav2 Goal**，点击并拖动设置目标位置和朝向。
左下角 **Camera RGB** 显示实时图像，右侧 **Navigation 2** 显示导航反馈并可取消目标。
地图白色为空闲、黑色为障碍、灰色为未知；蓝紫色边缘是导航代价地图。
查看视角时切回 **Move Camera**：左键拖动旋转，中键平移，滚轮缩放。
导航默认采用 Nav2 官方 **Smac Hybrid-A* + RPP**，以后轴中心跟踪路径；RPP 外层仅筛选当前方向段。试用 Ackermann MPPI：

默认 `controller:=rpp`；切换控制器需要重启导航。MPPI 模式下，红线为全局路径、蓝线为参考路径、青绿色标记为优化后的预测轨迹，RPP 黄点和预测弧关闭。

底盘默认 `chassis_control:=independent`：独立控制驱动轮速度和前轮转角，首次起步及前后换向时先停稳、等轮角到位再起步。切回原插件加 `chassis_control:=legacy`；切换必须完整重启仿真与导航，`start_sim:=false` 时由已启动的仿真决定底盘模式。建图也支持同一选项。


关键参数（官方 RPP；修改配置时同步更新）：

| 参数 | 设置 |
|---|---:|
| 期望速度 / 倒车速度上限 | 1.5 / 1.5 m/s |
| 转弯减速阈值半径 | 6 m |
| 规划 / 底盘最小转弯半径 | 4.5 / 3 m |
| 全局规划倒车代价倍率 `GridBased.reverse_penalty` | 2.0，启用 `allow_reverse:=true` 后规划优先前进 |
| 全局规划转弯惩罚倍率 `GridBased.non_straight_penalty` | 1.5，前进和倒车的弯道共用 |
| 内侧前轮最大转角 | 约 0.8176 rad（46.85°） |
| RPP 前视时间 / 距离范围 | 1 s / 2–6 m |
| 路径最近点搜索范围 | 当前方向段内 10 m |
| RPP 碰撞预测时间上限 | 1 s（同时受前视点距离限制） |
| 预测碰撞处理 / 控制异常容忍时间 | 立即下发停止并强制重规划 / 0 s；无恢复等待，最多重试一次 |
| 终点减速距离 / 最低接近指令速度 | 2.5 m / 0.3 m/s |
| 线加速度上限 / 减速度幅值 | 0.5 / 1.5 m/s² |
| 导航到点容差（位置 / 朝向） | 0.10 m / 15°（约 0.2618 rad），前进、倒车和编号车位共用 |
| 停车误差复核与修正 | 停稳后实测位置 ≤0.10 m、朝向 ≤5°。任一超限，向通道前移 2.0 m 再返回，两段均用普通导航到点容差。最多修正一次 |
| 控制频率 / 地图分辨率 | 10 Hz / 0.1 m |
| RViz 收到 Ctrl+C 后的退出等待上限 | 10 s，超时再发送 SIGTERM |
| RViz 相机图像显示 | 默认开启；`rviz_camera:=false` 跳过加载图像显示插件，供退出崩溃排查 |
| RViz 路径显示 | 默认开启；`rviz_paths:=false` 跳过加载全局路径、参考路径、前视点和预测轨迹显示，供退出崩溃排查 |
| RViz 崩溃诊断 | 默认关闭；`debug_rviz:=true` 保存 `rviz_backtrace.txt` 到本次导航目录 |
| 全局规划高代价区域惩罚权重 `GridBased.cost_penalty` | 5.0 |
| 软代价膨胀半径 | 3.5 m |
| 车身轮廓额外余量 `footprint_padding` | 0.10 m（全局、局部代价地图共用） |
| 独立底盘停稳阈值 / 轮角到位容差 | 0.03 m/s / 左右轮误差同时 ≤3° 即到位 |
| 独立底盘停稳及转向等待上限 | 5 s；超时停车，需取消/零指令后再试 |
| 独立底盘轮角指令变化速度上限 | 0.8 rad/s（约 45.8°/s） |
| 独立底盘转向 PID（P / I / D）及力矩上限 | 18000 / 12000 / 800。积分项限幅 ±1000 N·m，总力矩限幅 ±3000 N·m |
| 独立底盘控制周期 / 指令与反馈超时 | 0.02 s / 均 0.5 s |

以上独立底盘参数仅 `chassis_control:=independent` 生效，配置在 `robot_sim/config/actuation.yaml`；导航启动会把速度上限、最小半径和加减速度从导航配置传给底盘，前后共用。`legacy` 保持原插件固定转向增益 1，没有换向等待。

退出正在运行的仿真后，可单独原地测试前轮响应。后轮保持零速，测试结束后自动退出。

```bash
ros2 launch robot_sim sim.launch.py steering_test:=true gui:=false
```

最低接近速度为终点调速参数，仍受曲率、障碍调速及速度平滑限制；实际到点停车效果需仿真验证。

普通导航的规划模型由 `allow_reverse` 选择：默认 Dubins，只前进；`true` 时为 Reeds–Shepp，可倒车。车位目标使用同一个规划器。膨胀半径是软代价范围，不代表障碍实体扩大 3.5 m。配置见 [Nav2 参数](ws/src/robot_navigation/config/nav2.yaml)。
蓝线是 RPP 参考路径，绿线为预测弧，黄点为前视点；弯道及终点附近会减速。
红色全局路径保持完整；RPP 每次仅接收当前方向段，到换向点满足现有位置和朝向容差后开放下一段。不增加停稳检查。蓝线为当前段参考路径。RPP 首次预测碰撞或其他控制计算异常时，立即下发停止、保留障碍地图并强制重新规划，不等待控制器超时或固定恢复延时；最多恢复重试一次，新路径仍不可执行则停止并报告失败。实际刹停仍受速度平滑和底盘响应影响。
地图副本和导航用二维地图保存在 `navigation_runs/`。
`record:=true` 的数据保存在本次目录的 `rosbag/`。
独立底盘另录制 `/chassis/steering_target`、`/chassis/status` 和四个执行器指令；可与 `/joint_states` 对比。`/sim/cmd_vel` 表示底盘实际下发的等效速度指令，并非实测速度。
详细操作及验证见 [docs/navigation.md](docs/navigation.md)。

实现与实测记录见 [docs/mapping.md](docs/mapping.md)。

## 5. 导航到编号车位

用 `controller:=rpp allow_reverse:=true` 启动导航并等待 READY，另一个已初始化环境的终端执行：

```bash
source ws/install/setup.bash
ros2 run robot_navigation park.py --bay 1
```

`--bay` 可选 1–8，`--list` 查看目标，`--bay 1 --dry-run` 打印停车终点。首次停车、前移和返回均使用普通导航的 0.10 m / 15° 容差。停稳后打印位置和朝向误差，超限时前移一次并返回，最后打印复测结果。
在普通导航与车位导航之间切换时，先取消正在执行的目标。
橙色方框表示目标车身位置，停车后轴目标位于世界坐标 y=±5.6 m。更换地图原点时需校准。详见 [车位目标说明](docs/parking.md)。

## 6. 待解决
1.可以增加重规划的频率。
目前只有异常会重规划。

2.智能停车。从一号车位到八号。

3.
报错
[rviz2-23] [INFO] [1795427084.335709309] [navigation_rviz]: Message Filter dropping message: frame 'camera_optical_frame' at time 0.545 for reason 'the timestamp on the message is earlier than all the data in the transform cache'

现在我想测试在不同光照条件下，导航的效果。是否还能定位。

4.增加转弯响应速度
提高导航速度


MPPI 关键参数（`controller:=mppi`）：

| 参数 | 当前值 |
|---|---:|
| 前进 / 倒车速度上限 | 均为 1.5 m/s |
| 底盘最小转弯半径 / 规划最小半径 | 3 m / 4.5 m |
| 控制频率 / 预测时域 | 20 Hz / 4 s（80 × 0.05 s） |
| 候选轨迹数 / 参考路径范围 | 1500 / 8 m |
| 线加速度 / 减速度幅值 | 0.5 / 1.5 m/s²，共用平滑器 |
| 路径对齐门槛 / 角度评分门槛 | 3 个路径点 / 0.2 rad |
| 强制换向裁剪 / 轨迹可视化 | 关闭 / 开启 |

MPPI 使用自己的跟踪参数，以完整车身做碰撞评分并跟踪规划姿态。前进偏好由共用的全局规划器设置。配置见 [mppi.yaml](ws/src/robot_navigation/config/mppi.yaml)，显示与验证见 [MPPI 说明](docs/mppi.md)。

## 静态障碍车辆

使用原来的空车库地图。启动导航并等待 READY，在另一个终端按编号布置障碍车。每个选中的车位并排放两辆车，车头朝通道。留出要驶入的目标车位。

```bash
source ws/install/setup.bash
ros2 run robot_sim parked_cars.py spawn --bays 2 3 6
ros2 run robot_sim parked_cars.py list
ros2 run robot_sim parked_cars.py delete --bays 2 6
ros2 run robot_sim parked_cars.py delete --all
```

`list` 显示各车位已放置的车辆数，`delete` 按车位移除两辆车。如果运行中的车位已有旧版单车，先用 `delete --bays` 清理相应车位。单车加载方式见 [模型和加载说明](docs/static_car.md)。


