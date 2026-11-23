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

| 参数 | 普通导航与车位导航共用值 |
|---|---:|
| 期望速度 / 倒车速度上限 | 1.5 / 1.5 m/s |
| 转弯减速阈值半径 | 6 m |
| 规划 / 底盘最小转弯半径 | 4.5 / 3 m |
| 内侧前轮最大转角 | 约 0.8176 rad（46.85°） |
| RPP 前视时间 / 距离范围 | 1 s / 2–6 m |
| 路径最近点搜索范围 | 当前方向段内 10 m |
| RPP 碰撞预测时间上限 | 1 s（同时受前视点距离限制） |
| 预测碰撞处理 / 控制异常容忍时间 | 立即下发停止并强制重规划 / 0 s；无恢复等待，最多重试一次 |
| 终点减速距离 / 最低接近指令速度 | 2.5 m / 0.3 m/s |
| 线加速度上限 / 减速度幅值 | 0.5 / 1.5 m/s² |
| 到点容差（位置 / 朝向） | 0.10 m / 15°（约 0.2618 rad） |
| RPP 倒车最终终点容差（位置 / 朝向） | 0.10 m / 5°（约 0.08727 rad）；按规划最后一段方向判定，中间换向点仍为 15° |
| 控制频率 / 地图分辨率 | 10 Hz / 0.1 m |
| RViz 收到 Ctrl+C 后的退出等待上限 | 10 s，超时再发送 SIGTERM |
| RViz 相机图像显示 | 默认开启；`rviz_camera:=false` 跳过加载图像显示插件，供退出崩溃排查 |
| RViz 路径显示 | 默认开启；`rviz_paths:=false` 跳过加载全局路径、参考路径、前视点和预测轨迹显示，供退出崩溃排查 |
| RViz 崩溃诊断 | 默认关闭；`debug_rviz:=true` 保存 `rviz_backtrace.txt` 到本次导航目录 |
| 软代价膨胀半径 | 3.5 m |
| 车身轮廓额外余量 `footprint_padding` | 0.10 m（全局、局部代价地图共用） |
| 独立底盘停稳阈值 / 轮角到位容差 | 0.03 m/s / 左右轮均 ≤3°，持续 0.2 s |
| 独立底盘停稳及转向等待上限 | 5 s；超时停车，需取消/零指令后再试 |
| 独立底盘轮角指令变化速度上限 | 0.8 rad/s（约 45.8°/s） |
| 独立底盘转向 PID（P / I / D）及力矩上限 | 8000 / 2000 / 800；积分项限幅 ±1000 N·m，总力矩限幅 ±3000 N·m，待仿真验证 |
| 独立底盘控制周期 / 指令与反馈超时 | 0.02 s / 均 0.5 s |

以上独立底盘参数仅 `chassis_control:=independent` 生效，配置在 `robot_sim/config/actuation.yaml`；导航启动会把速度上限、最小半径和加减速度从导航配置传给底盘，前后共用。`legacy` 保持原插件固定转向增益 1，没有换向等待。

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

`--bay` 可选 1–8；`--list` 查看目标，`--bay 1 --dry-run` 只打印位姿。该命令等同于把普通 Nav2 Goal 设置为车位内的目标位置和车头朝向，全程共用导航规划器、RPP、速度和到点容差。RPP 最后一段为倒车时使用 5° 终点朝向容差，普通导航倒车结束也适用；前进结束及中间换向点保持 15°。没有单独准备位或倒车路径；是否倒车及换向位置由普通规划器决定，不保证最后一段一定倒车。可选 `controller:=mppi` 仍使用原来的共用 15° 容差。
橙色方框表示目标车身位置。车位坐标按默认地图原点设置，换原点时需校准，详见 [车位目标说明](docs/parking.md)。

## 6. 待解决
1.可以增加重规划的频率。
目前只有异常会重规划。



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

## 静态障碍车辆

已提供独立乘用车模型（约4.31 × 1.87 × 1.50 m），不改空车库地图。保持仿真/导航运行（不要先 Ctrl+C 退出），等待 READY 后，另一个终端运行：

```bash
ros2 launch robot_sim spawn_parked_car.launch.py
```

默认在1号车位放入一辆静态车；测试时选择其他空位。支持单车加载及按编号批量放置、删除。详见 [模型和加载说明](docs/static_car.md)。

仿真保持运行时，可按车位批量管理静态测试车：

```bash
source ws/install/setup.bash
ros2 run robot_sim parked_cars.py spawn --bays 2 3 6
ros2 run robot_sim parked_cars.py list
ros2 run robot_sim parked_cars.py delete --bays 2 6
ros2 run robot_sim parked_cars.py delete --all
```

已存在的测试车会跳过；清空仅删除 parked_car_1 至 parked_car_8，不影响机器人和车库。目标车位应保持空闲。
