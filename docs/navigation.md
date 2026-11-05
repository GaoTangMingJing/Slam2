# RGB-D 地图导航

使用已有 `.db` 地图定位，Nav2 使用二维占据地图规划路径，实时 RGB-D 点云提供障碍观测。
原来的相机、仿真世界和建图参数保持不变。

## 操作

先在建图终端 Ctrl+C，等待地图保存完成。每个导航相关终端初始化环境：

```bash
cd /home/jia/Robotic/Slam2
source ws/install/setup.bash
```

启动：

```bash
ros2 launch robot_navigation navigation.launch.py
```

- 默认选取 `maps/` 下最近且至少有两个有效关键帧的数据库，跳过只有静止首帧的记录。
- 指定地图：加 `database_path:=/home/jia/Robotic/Slam2/maps/你的地图.db`。
- 后台运行：加 `gui:=false rviz:=false`。
- 已有同一套仿真运行：加 `start_sim:=false`，确保原建图和轮式里程计 TF 已关闭。
- 等待终端出现 `READY: use Nav2 Goal or navigate_to.py`，然后使用 RViz 的 **Nav2 Goal** 指定位置及朝向。
- 目标坐标对应车辆**后轮轴中心**。车身需要向前行驶才能调整朝向，请在空闲区域留出转弯空间。

### 鼠标控制与视角

自动导航：选择工具栏 **Nav2 Goal**，在空闲区域按下左键，拖动箭头指定车头朝向，松开下发目标。
观察画面：切回 **Move Camera**，左键拖动旋转、中键拖动平移、滚轮缩放。
默认使用可旋转的 `Orbit` 视角；已打开的旧窗口可在 **Panels → Views** 中将 **Type** 从 `TopDownOrtho` 改成 `Orbit`。
视角设置只影响显示，不改变地图或导航。修改后的默认视角在下次打开导航 RViz 时生效，无需重新编译。

手动驾驶：先退出导航，单独启动仿真或建图，再在已初始化环境的另一个终端运行：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.4 -p turn:=0.08
```

保持键盘终端焦点，长按 `i` 前进、`,` 倒车、`u/o` 前进左/右转，`k` 停车；松键后约 0.5 秒停车。
前轮转向车辆需要边行驶边转弯。导航运行时不要同时运行键盘遥控。

也可以在另一个已初始化环境的终端下发目标，等待成功或失败反馈：

```bash
ros2 run robot_navigation navigate_to.py --x 13 --y 0 --yaw 0
```

坐标属于 `map`，角度单位为弧度。默认出生点下，后轮轴初始位置约为 `(-0.8, 0)`；
`base_footprint` 起点约为 `(0, 0)`，与 Gazebo 世界坐标 `(-8, 0)` 不同。
上面的示例适用于本车库从默认出生点开始建立的地图，其他地图请按 RViz 选择实际目标。

若仿真出生位置不同，可传 `x:=... y:=... yaw:=...`（Gazebo 世界坐标），并通过
`initial_pose:="x y z roll pitch yaw"` 指定 `base_footprint` 在地图中的初始估计。
RViz 的 **2D Pose Estimate** 也可发送初始估计；只有视觉匹配确认后才会启用导航。

## 实现

### 界面修复与回归（2026-11-05）

- 地图默认配色为白色空闲、黑色障碍、灰色未知。蓝紫色膨胀区属于代价地图，颜色不表示通信状态。
- 修正未知区导出阈值：PGM 灰度 205 的占据概率约为 0.196078，原 `free_thresh=0.25` 会把它误读为空闲；现改为 `0.196`，验证了 ROS 地图的 63934 个未知格与原始 PGM 一致。旧导航会话文件不覆盖，重新启动会生成修正地图。
- 修正了旧 RealSense 图像/点云话题，彩色预览订阅 `/camera/color/image_raw`，深度点云订阅 `/camera/cloud`。
- 将图像显示移到顶层，并保存可见的停靠布局，避免 Humble 中图像嵌套在分组内启动时被可见性回调关闭。
- 恢复 **Navigation 2** 面板。Humble 的 **Nav2 Goal** 工具通过这个面板发送动作请求，单独保留工具按钮无法导航。
- Nav2 生命周期服务器自动初始化；运动仍需视觉定位确认。guard 同步面板的启动/暂停状态，避免重复启动和暂停后继续输出运动。
- 可用 `ros2 topic echo /navigation/status --once` 查看定位、点云或 Nav2 尚未就绪的具体原因。
- 在最终修正地图上实际鼠标下发目标，动作状态由执行变为成功；收到 1846 帧 1280×720 RGB 图像，并确认 RViz 是图像订阅者。
- 图像面板、动作面板及状态同步的回归测试通过，当前共 16 项单元测试。

证据：[界面截图](validation/ui_fix/rviz_camera_and_goal.png)、[实际界面链路报告](validation/ui_fix/report.json)。

下面是实现结构。

新增 `robot_navigation` 包：

```text
原始地图 .db → SQLite 一致性副本 → RTAB-Map 只读定位
                        └→ RGB-D 关键帧 + 已优化位姿 → 车辆净空二维地图 → Nav2
实时深度 → point_cloud_xyz → obstacles_detection → 全局/局部障碍层
Nav2 → 速度平滑 → 定位/数据检查及转弯半径限制 → /cmd_vel → 原有底盘看门狗
```

- 源地图不添加节点，也不改写；每次导航的副本、二维地图、配置和生成日志保存在 `navigation_runs/nav_时间戳/`。
- 定位复用已验证的原 RGB-D 里程计配置，不使用轮速、IMU、激光或仿真真值。
- Nav2 服务器可先初始化，但车辆运动需两次有效视觉地图匹配。深度断流、视觉跟踪丢失或命令超时会停止输出运动命令。
- 跟踪丢失后，即使里程计短暂恢复，也需两次新的视觉地图匹配才允许继续；更改初始位姿同样需要重新确认。
- `map → odom` 由 RTAB-Map 发布，`odom → base_footprint` 由 RGB-D 里程计发布。
- 新增静态 TF：`base_footprint → rear_axle_link`，平移 `(-0.8,0,0)`；规划和控制使用后轮轴中心。
- 车身碰撞轮廓为后轮轴坐标下 `x=[-0.45,2.10]`、`y=[-1.80,1.80]`，另加 0.05 m 余量。
- 内侧前轮转角上限 0.55 rad，轴距 1.6 m、转向轮距 3.0 m；最小后轮轴转弯半径约
  `1.6/tan(0.55) + 3/2 = 4.11 m`，规划与命令限制使用 4.3 m。
- 全局规划：Smac Hybrid-A*（Dubins，前进）；控制：Regulated Pure Pursuit。
- 路径有效时保持当前路径；目标更新或实时障碍使路径失效时再规划，减少临近目标时不可执行的短距离掉头请求。
- 到点位置容差 0.20 m、朝向容差 0.15 rad，二者同时满足；规划器目标容差 0.10 m。
- 期望/最大指令速度 1.5 m/s；速度平滑器角速度上限为 ±0.35 rad/s，命令检查进一步限制为 `|ω| ≤ v/4.3`，满速时约 ±0.349 rad/s。加速度 0.3 m/s²、减速度 0.5 m/s² 保持原设置。
- 关闭原地旋转、自动倒车及相应恢复动作。规划失败时停车、清理代价地图并等待重试。

## 转弯半径与控制

车辆参数来自 `robot_sim_compact.urdf.xacro`：轴距 `L=1.6 m`，前轮转向轴间距
`W=3.0 m`，左右前轮关节各限制在 `±0.55 rad`。以后轴中心为参考，阿克曼几何满足
`tan(δ内)=L/(R-W/2)`，所以关节极限对应 `R最小=L/tan(0.55)+W/2≈4.11 m`。
规划和输出命令使用 `4.3 m`，此时内侧前轮约 `0.519 rad`、外侧约 `0.269 rad`，都在关节限制内。
这里的半径不是车身外缘扫过的半径；碰撞检查另使用完整车身轮廓。

Smac Hybrid-A* 使用 Dubins 前进运动模型，以 4.3 m 为最小半径搜索到目标位置和朝向的路径，
再按障碍物代价、路径长度等选择和优化；没有一个全程固定的“期望转弯半径”。
RPP 控制器每次选取前方约 1.8 m 的路径跟踪点。跟踪点在后轴坐标下为 `(x,y)` 时，
曲率 `κ=2y/(x²+y²)`，指令为 `ω=vκ`；弯道、障碍物附近和接近目标时会降低线速度。
速度平滑后，命令检查将曲率限制在 `|ω/v|≤1/4.3`，再交由仿真底盘执行。
跟踪误差、速度平滑和曲率限幅会影响实际轨迹；这些参数不等于实际轨迹半径的测量结果。

Gazebo Fortress 6.18.0 的官方 AckermannSteering 插件把 `v/ω` 转成左右前轮目标转角，
并按转角误差控制转向关节速度，同时计算左右后轮转速。
该插件内部还使用 `L/sin(steering_limit)≈3.06 m` 进行半径限幅；这个数没有计入前轮关节的
内外轮角度差，不能代替本模型由关节限制算出的 4.11 m。导航输出仍按 4.3 m 限制。
插件源码见 [Fortress 6.18.0 AckermannSteering](https://github.com/gazebosim/gz-sim/blob/ignition-gazebo6_6.18.0/src/systems/ackermann_steering/AckermannSteering.cc#L679)，
控制公式见 [Humble RPP](https://github.com/ros-navigation/navigation2/blob/humble/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp#L298)。

2026-11-05：将期望速度及命令上限从 0.45 调整到 1.5 m/s，并将平滑器角速度上限从
0.105 调整到 0.35 rad/s；原有低速到点、绕障记录仅代表当时配置。
本次检查配置、车辆几何和命令限幅，不启动仿真；1.5 m/s 下的实际路径跟踪由用户运行确认。

## 导航用地图的高度处理

原建图参数的障碍高度上限为 3 m，车库门楣下沿约为 2.9 m。
因此三维地图正常，但原二维投影会把门楣标在入口处，地面规划器看到的入口是封闭的。

导航启动时使用 `prepare_navigation_map` 从保存的原始深度和优化后关键帧位姿重新生成二维栅格：
地面阈值 0.15 m，障碍高度上限 2.4 m，分辨率 0.1 m，使用深度射线更新空闲区域。
这使高于车辆净空的门楣不再封堵入口，墙体和低障碍仍保留。原数据库、位姿图及三维点云均不改变。

## 当前边界

- 当前阶段使用前视 RGB-D，相机后方和贴近车身的区域有观测盲区；导航仅执行前进。
- 目标必须位于已知可通行区域，并满足完整车身轮廓、目标朝向和转弯半径要求。
- 这套配置用于当前静态车库仿真；真实相机噪声、拥挤动态场景和自动泊车尚未验证。
- 近距离面对无纹理墙面可能使纯视觉里程计丢失跟踪；此时导航保持停车，等待重新定位，不能保证自动恢复。
- 导航期间不要同时运行键盘遥控，以免多个发布者争用 `/cmd_vel`。
- 本次验证结束、停止仿真时，`ros_gz_bridge` 曾出现退出码 `-11`；发生在退出阶段，到点和绕行验证已完成。该第三方退出问题尚未修复。

开发检查：

```bash
cd ws
colcon test --packages-select robot_navigation
colcon test-result --verbose
```

集成验证工具：`tools/validate_navigation.py`，会执行明确指定的目标并记录到点误差、真值轨迹、跟踪状态和运动约束。
它仅用于独立测试仿真，真值不进入定位或控制链路。

## 仿真到点实测（2026-11-04）

使用用户已保存的 `garage_20261104_175101_994185.db`，从默认出生点开始，依次导航到后轮轴地图坐标
`(13,0,0)`、`(21,1.5,0)`（第三项是朝向弧度）。两次均返回 `SUCCEEDED`。

| 检查项 | 结果 |
|---|---|
| 两个目标的定位位置误差 | 0.1595 / 0.1423 m |
| 两个目标的真值位置误差 | 0.1295 / 0.1709 m |
| 两个目标的朝向误差 | 0.0022 / 0.0754 rad |
| 真值行驶路程 | 21.8126 m |
| 定位 XY RMSE / 最大误差 | 0.0365 / 0.0949 m |
| 跟踪丢失 | 0 |
| 超速、转弯半径违规、倒车、原地旋转指令 | 均为 0 |
| 全局路径 | 2 条，各目标的有效路径持续保留 |
| 原数据库节点、权重、位姿校验 | 与只读定位副本一致，源文件修改时间未变化 |

默认 GUI、RViz 和后台模式均已运行。输入、控制门控和地图选择的 12 项单元测试通过。
测试使用独立通信域 76，仅用于开发隔离；正常操作无需设置通信域变量。
这些精度是理想仿真、本次地图与路线的结果。

产物：[导航预览](validation/navigation/navigation_preview.png)、
[验证报告](validation/navigation/report.json)、[轨迹](validation/navigation/trajectory.csv)、
[导航二维地图](validation/navigation/map.pgm)及[配置](validation/navigation/map.yaml)。

## 新增障碍物绕行实测

在另一轮默认出生点仿真中，临时加入地图中没有的 `1×1×1.4 m` 箱体，中心位于地图 `(16,0)`，
目标为 `(22,0,0)`。箱体由实时深度观测进入全局障碍层，规划器将初始路径替换为绕行路径。

| 检查项 | 结果 |
|---|---|
| 导航结果 | `SUCCEEDED` |
| 定位 / 真值到点误差 | 0.1800 / 0.1244 m |
| 真值行驶路程 | 24.1079 m |
| 车身完整矩形与箱体最小间距 | 0.3524 m |
| 车身与箱体重叠采样 | 0 |
| 最大横向绕行距离 | 2.8267 m |
| 跟踪丢失及运动约束违规 | 均为 0 |

测试后已移除临时箱体。产物：[绕行预览](validation/navigation_obstacle/obstacle_preview.png)、
[导航报告](validation/navigation_obstacle/report.json)、[障碍间距报告](validation/navigation_obstacle/obstacle_report.json)。
开发脚本为 `tools/validate_navigation_obstacle.py`，仅可在独立、默认出生点的测试仿真使用。

另外，将目标放到更靠近库尾无纹理墙面的位置时，曾触发视觉跟踪丢失和停车，未能自动恢复。
现已增加“跟踪丢失后需两次新的视觉地图匹配”的恢复门控；该限制仍然存在，不能把这次成功绕行理解为所有位置都可稳定定位。

参考：[RTAB-Map 定位模式](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_slam/doc/rtabmap.md)、
[Nav2 Smac Hybrid-A*](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/planners_plugins/smac/smac_hybrid/configuring_smac_hybrid/)、
[Humble Pure Pursuit 控制器](https://github.com/ros-navigation/navigation2/tree/humble/nav2_regulated_pure_pursuit_controller)。
