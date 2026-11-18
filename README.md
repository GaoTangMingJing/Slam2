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

## 3. 检查输入与保存

另一个已初始化环境的终端可以检查相机：

```bash
ros2 run robot_slam check_rgbd.py
```

结束时先停车，再在建图终端按 **Ctrl+C**，等待数据库保存完成。
每次运行自动创建 `maps/garage_时间戳.db`；地图文件路径也会打印到终端。
指定文件名可加 `database_path:=/绝对路径/新地图.db`，已有文件会被拒绝覆盖。
数据库可用 `rtabmap-databaseViewer maps/你的地图.db` 查看、导出点云。

## 4. 使用地图导航

先正常退出建图，再启动导航（同样先初始化环境）：

```bash
source ws/install/setup.bash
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

```bash
ros2 launch robot_navigation navigation.launch.py controller:=mppi allow_reverse:=true record:=true
```

默认 `controller:=rpp`；切换控制器需要重启导航。MPPI 模式下，红线为全局路径、蓝线为参考路径、青绿色标记为优化后的预测轨迹，RPP 黄点和预测弧关闭。


关键参数（官方 RPP；修改配置时同步更新）：

| 参数 | 普通导航 | 倒车入库 |
|---|---:|---:|
| 期望速度 | 1.5 m/s | 1.5 m/s |
| 倒车速度上限 | 1.5 m/s | 1.5 m/s |
| 转弯减速阈值半径 | 4.5 m | 4.5 m |
| 规划最小转弯半径 | 4.5 m | 准备段 4.5 m；末段直线 |
| 内侧前轮最大转角 | 约 0.8176 rad（46.85°） | 同左 |
| 底盘转弯半径限制 | 3 m | 3 m |
| RPP 前视模式 | 速度相关缩放 | 速度相关缩放 |
| RPP 前视时间 | 1 s | 1 s |
| RPP 前视距离 | 速度绝对值 × 1 s，限制 2–6 m | 速度绝对值 × 1 s，限制 0.6–6 m |
| 路径最近点搜索范围 | 当前方向段内 10 m | 当前方向段内 10 m |
| RPP 路径输入 | 仅当前前进/倒车段，切段沿用现有到点容差 | 同左 |
| 终点减速距离 | 2.5 m | 2.5 m |
| 线加速度上限 / 减速度幅值 | 0.5 / 1.5 m/s² | 0.5 / 1.5 m/s² |
| 末段最低接近指令速度 | 0.3 m/s | 0.3 m/s |
| 到点容差（位置 / 朝向） | 0.10 m / 0.15 rad | 0.12 m / 0.06 rad |
| 控制更新频率 | 10 Hz | 10 Hz |
| 代价地图分辨率 / 软代价膨胀半径 | 0.1 m / 3.5 m | 0.1 m / 3.5 m |

最低接近速度为终点调速参数，仍受曲率、障碍调速及速度平滑限制；实际到点停车效果需仿真验证。

普通导航的规划模型由 `allow_reverse` 选择：默认 Dubins，只前进；`true` 时为 Reeds–Shepp，可倒车。入库准备段始终使用独立的 Reeds–Shepp 规划器。膨胀半径是软代价范围，不代表障碍实体扩大 3.5 m。配置见 [Nav2 参数](ws/src/robot_navigation/config/nav2.yaml) 和 [入库规划参数](ws/src/robot_navigation/config/parking_planner.yaml)。
蓝线是 RPP 参考路径，绿线为预测弧，黄点为前视点；弯道及终点附近会减速。
红色全局路径保持完整；RPP 每次仅接收当前方向段，到换向点满足现有位置和朝向容差后开放下一段。不增加停稳检查，不修改现有重规划和行为树恢复策略。蓝线为当前段参考路径。
地图副本和导航用二维地图保存在 `navigation_runs/`。
`record:=true` 的数据保存在本次目录的 `rosbag/`。
详细操作及验证见 [docs/navigation.md](docs/navigation.md)。

实现与实测记录见 [docs/mapping.md](docs/mapping.md)。

## 5. 按编号倒车入库

导航显示 READY 后，另一个已初始化环境的终端运行：

```bash
source ws/install/setup.bash
ros2 run robot_navigation park.py --bay 1
```

RViz 橙色方框表示预计停车后的车身位置；准备位已前移 1 m，停车点再向库内加深 0.8 m，最后倒车距离为 5.5 m。
`--bay` 可选 1–8；`--list` 查看全部车位，`--bay 1 --dry-run` 只查看目标。
程序先按普通导航速度到车位前方并调整姿态（期望 1.5 m/s），再停车倒入（期望 1.5 m/s）；Ctrl+C 取消。
规划器自动切换：普通 Nav2 Goal 按启动选项规划，`park.py` 使用独立的倒车规划器；开始入库时会先取消未完成的普通目标。
前视相机无法观测新出现在车后的障碍，运行前确认车后和车位为空。
车位坐标按默认出生点建图设置；换地图原点时需要校准。见 [倒车入库说明](docs/parking.md)。

## 6. 待解决
1.容差角度增大
2.再次规划
3.规划不是一段的问题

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

MPPI 不使用 RPP 前视时间、最低接近速度和终点减速距离参数。两组控制槽共用同一 MPPI 配置；使用完整车身碰撞评分和规划姿态，无前进偏好。配置见 [mppi.yaml](ws/src/robot_navigation/config/mppi.yaml)，显示与验证见 [MPPI 说明](docs/mppi.md)。
