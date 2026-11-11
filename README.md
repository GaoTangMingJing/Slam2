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
ros2 launch robot_navigation navigation.launch.py record:=true
```

需要记录跟踪过程时，加 `record:=true`。

默认选择 `maps/` 下最近一份有效地图；可用 `database_path:=/绝对路径/地图.db` 指定。
等待终端显示 **READY**，在 RViz 工具栏选择 **Nav2 Goal**，点击并拖动设置目标位置和朝向。
左下角 **Camera RGB** 显示实时图像，右侧 **Navigation 2** 显示导航反馈并可取消目标。
地图白色为空闲、黑色为障碍、灰色为未知；蓝紫色边缘是导航代价地图。
查看视角时切回 **Move Camera**：左键拖动旋转，中键平移，滚轮缩放。
当前期望速度 **1.5 m/s**；规划最小半径 **4.3 m**，底盘物理极限约 **4.11 m**。目标要留出转弯空间。
接近终点时，在剩余路径约 **5 m** 内逐渐减速。
导航采用 Nav2 官方 **Smac Hybrid-A* + RPP**，以后轴中心跟踪路径。
蓝线是 RPP 参考路径，绿线为预测弧，黄点为前视点；弯道及终点附近会减速。
首次规划失败后最多恢复重试一次。
地图副本和导航用二维地图保存在 `navigation_runs/`。
需要记录转弯过程时，启动导航加 `record:=true`，数据保存在本次目录的 `rosbag/`。
详细操作及验证见 [docs/navigation.md](docs/navigation.md)。

实现与实测记录见 [docs/mapping.md](docs/mapping.md)。
