# Historical navigation implementation (superseded)

This record predates the official Nav2 Hybrid-A* + RPP configuration. Parameter values and code links below may be obsolete.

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
- 静态 TF：`base_footprint → rear_axle_link` 平移 `(-0.8,0,0)`，`base_footprint → front_axle_link` 平移 `(0.8,0,0)`。规划、碰撞轮廓和底盘命令以后轴为参考；跟踪误差以前轴中心为参考。
- 车身碰撞轮廓为后轮轴坐标下 `x=[-0.45,2.10]`、`y=[-1.80,1.80]`，另加 0.05 m 余量。
- 内侧前轮转角上限 0.55 rad，轴距 1.6 m、转向轮距 3.0 m；最小后轮轴转弯半径约
  `1.6/tan(0.55) + 3/2 = 4.1097 m`。规划使用 4.3 m，控制指令可达 4.10 m，
  使满转向指令略微触及前轮机械限位，实际关节角仍被限制在 0.55 rad。
- 全局规划：Smac Hybrid-A*（Dubins，前进）；控制：本包 Nav2 前轴 Stanley 风格控制插件。
- 路径有效时保持当前路径；目标更新或实时障碍使路径失效时再规划，减少临近目标时不可执行的短距离掉头请求。
- 到点位置容差 0.20 m、朝向容差 0.15 rad，二者同时满足；规划器目标容差 0.10 m。
- 期望/最大指令速度 1.5 m/s；速度平滑器角速度上限为 ±0.37 rad/s，命令检查进一步限制为 `|ω| ≤ v/4.10`，满速时约 ±0.366 rad/s。线性加速度 0.3 m/s²、减速度 0.5 m/s²；角加速度上限 0.6 rad/s²、角减速度幅值 0.8 rad/s²。
- 关闭原地旋转、自动倒车及相应恢复动作。规划失败时停车，清理代价地图并等待一次重试；再次失败则结束该目标。

## 转弯半径与控制

车辆参数来自 `robot_sim_compact.urdf.xacro`：轴距 `L=1.6 m`，前轮转向轴间距
`W=3.0 m`，左右前轮关节各限制在 `±0.55 rad`。以后轴中心为参考，阿克曼几何满足
`tan(δ内)=L/(R-W/2)`，所以关节极限对应 `R最小=L/tan(0.55)+W/2≈4.11 m`。
规划使用 `4.3 m`，其内侧前轮约 `0.519 rad`。控制器和最后一道命令限幅允许
`4.10 m`，其内侧前轮目标约 `0.552 rad`，由仿真关节的 `0.55 rad` 限位截断。
这给规划的 4.3 m 弯道留下约 0.19 m 的半径纠偏余量，实际轨迹仍受转向滞后影响。
这里的半径不是车身外缘扫过的半径；碰撞检查另使用完整车身轮廓。

Smac Hybrid-A* 使用 Dubins 前进运动模型，以 4.3 m 为最小半径搜索到目标位置和朝向的路径，
再按障碍物代价、路径长度等选择和优化；没有一个全程固定的“期望转弯半径”。
控制器先将全局后轴路径的每个点按该点朝向前移 `L=1.6 m`，得到蓝色前轴参考路径。
在前轴中心求最近路径点和有符号横向误差 `e`（车辆在路径左侧为正），再按
`δ=atan(Lκ规划)+(ψ规划−ψ车身)−atan(k e/(max(v实测,v目标)+v软化))` 求目标转角。
默认 `k=0.5`、`v软化=0.5 m/s`；规划曲率来自最近点前后各 1 m 的路径朝向变化。
转成后轴曲率 `κ命令=tan(δ)/L` 并限制到 `|κ命令|≤1/4.10`，输出 `ω=vκ命令`。
大横向误差会增加修正转角，同时按 `max(0.4, 1/(1+|e|/1m))` 降低目标速度；
急弯和终点前 5 m 内也会减速。预测轨迹逐点检查原有完整车身轮廓和局部代价地图。
速度平滑后，命令检查将曲率限制在 `|ω/v|≤1/4.10`，再交由仿真底盘执行。
跟踪误差、速度平滑和曲率限幅会影响实际轨迹；这些参数不等于实际轨迹半径的测量结果。

Gazebo Fortress 6.18.0 的官方 AckermannSteering 插件把 `v/ω` 转成左右前轮目标转角，
并按转角误差控制转向关节速度，同时计算左右后轮转速。
该插件内部还使用 `L/sin(steering_limit)≈3.06 m` 进行半径限幅；这个数没有计入前轮关节的
内外轮角度差，不能代替本模型由关节限制算出的 4.1097 m。导航输出可请求到 4.10 m。
插件源码见 [Fortress 6.18.0 AckermannSteering](https://github.com/gazebosim/gz-sim/blob/ignition-gazebo6_6.18.0/src/systems/ackermann_steering/AckermannSteering.cc#L679)，
前轴控制插件源码见 [front_axle_controller.cpp](../ws/src/robot_navigation/src/front_axle_controller.cpp)。

2026-11-05：将期望速度及命令上限从 0.45 调整到 1.5 m/s，并将平滑器角速度上限从
0.105 调整到 0.35 rad/s；原有低速到点、绕障记录仅代表当时配置。
本次检查配置、车辆几何和命令限幅，不启动仿真；1.5 m/s 下的实际路径跟踪由用户运行确认。

## 终点减速与终端日志（2026-11-05）

用户反馈满速正常，接近终点会越过一小段后才停住。检查发现提速后仍保留
`approach_velocity_scaling_dist=1.0 m`。按平滑器允许的 `0.5 m/s²` 减速度，
`1.5 m/s` 的理想制动距离为 `v²/(2a)=2.25 m`，未包含处理、平滑及底盘响应延迟，
旧配置的减速范围不足。

此前将官方 RPP 参数 `approach_velocity_scaling_dist` 改为 `5.0 m`，不改变巡航速度、
加减速度、定位及到点容差。RPP 根据剩余路径触发终点减速，范围内按末端直线距离缩放速度；
在直线路径、无其他限速条件下，距离约 3/1/0.5 m 时指令分别约为 0.9/0.3/0.15 m/s，
最低接近速度仍为 0.08 m/s。速度平滑器会影响实际指令响应。
线性减速轮廓入口处要求的减速度为 `v²/D`；`D=5 m` 时约 `0.45 m/s²`，
小于配置的 `0.5 m/s²`，并留有一部分延迟余量。

建图及导航的 `rgbd_sync`、`rgbd_odometry`、`rtabmap` 节点默认使用 ROS 日志级别
`error`，RTAB-Map 自身日志也设为 `--uerror`。这样不会在终端显示重复的
`Dropping image/scan data` 和 `Rejected loop closure`。这三个节点的其他 WARN
也会一起隐藏；启动器地图路径、导航 READY、Nav2 生命周期及动作结果等其他节点的信息仍保留。
需要排查时，启动参数 `rtabmap_log_level:=warn rtabmap_core_log_level:=--uwarn`
恢复这些警告；用 `info` 和 `--uinfo` 恢复详细输出。

自动验证：导航现有测试及新增减速范围检查共 31 项通过；新增检查同时约束巡航速度、
线性减速距离、平滑器减速度及控制周期，防止再次只提速而不调整终点减速范围。
这里只验证配置一致性与制动预算，没有启动仿真，也没有测得新的停车误差。
用户重启导航后，在空旷直线选择前方 8–10 m、朝向一致的目标，检查是否提前减速、
是否停在目标附近并报告成功；必要时再根据实测响应调整。
当时的参考：[Nav2 1.1.20 的 RPP 终点速度缩放](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp#L555)。

## 转弯跟踪、显示与运行记录（2026-11-05）

控制参考点是 `rear_axle_link`，位于车身几何中心 `base_footprint` 后方 0.8 m，
规划器、局部/全局代价地图及行为节点均使用同一参考点。阿克曼单轨模型常使用后轴中心；
不应要求车身几何中心也与同一条参考路径重合。整体碰撞轮廓仍覆盖全车。
RViz 新增 `Tracking Origin (Rear Axle)` 坐标轴，便于直接查看跟踪点。

针对“实际转弯不及规划”检查出以下可能影响项，尚无本次实测轨迹用于确定各项贡献：

- 原角加速度限制为 0.15 rad/s²，从零升到最大角速度约需 2.33 s。
- Fortress 6.18.0 的官方转向插件使用 `关节转速=目标转角-实际转角` 的比例控制，增益固定为 1；
  理想关节模型下，阶跃转角响应约为 1 s 时间常数，3 s 才达到约 95%。
- 原 RPP 弯道速度调节半径阈值为 5 m，4.3 m 弯道仍可能给出约 1.29 m/s，
  较 0.45 m/s 阶段更容易暴露转向响应滞后。

此前保留官方 Nav2 和仿真插件，将角加速度上限改为 0.6 rad/s²、角减速度幅值改为
0.8 rad/s²，线性加减速度不变；将 RPP 的 `regulated_linear_scaling_min_radius`
从 5 改为 12 m。该参数仅控制弯道减速，不是最小转弯半径：在没有其他限速时，
半径 4.3/5/8 m 的名义曲率限速分别约为 0.54/0.63/1.0 m/s，直线仍可达到 1.5 m/s。
当时规划和最终命令的最小半径都仍为 4.3 m。此时的调整减少转向响应滞后期间前进的距离，
不等于已经验证跟踪误差消失，也不保证极限半径时有足够的纠偏余量。

用户后续反馈直线小幅摆动、弯道偏差且过慢。当时将 RPP 改为速度相关前视距离：
`clamp(2v, 2, 3) m`，直线在 1.5 m/s 时看前方 3 m，较慢弯道看前方至少 2 m。
曲率限速阈值由 12 改为 8 m；在无其他限速时，半径 4.3/5/8 m 的名义限速
分别约为 0.81/0.94/1.5 m/s。实际速度仍受障碍、终点减速和加速度限制。
当时的控制器、规划器及仿真 Ackermann 插件继续以后轴中心为参考。前轴中心位于后轴前方
1.6 m，前轴处的速度方向与后轴的速度方向不同；直接把 `robot_base_frame` 改为前轴
会让控制器输出和仿真插件解释的 `Twist` 不一致，不能仅通过 TF 替换获得更准确控制。
随后按用户要求更换了前轴误差控制插件；新算法的仿真跟踪效果仍需验证。

同次将两种导航行为树的计算路径内部恢复次数改为 0，外层恢复次数改为 1。
首次规划失败后只清理一次局部/全局代价地图、等待 2 s 再规划一次；再失败便返回失败。
用户给出的 `(18.74,-0.43)` 到 `(34.13,-0.95)` 在最近两次导航的静态地图中，
起点和目标周围 3 m 内均为空闲格。此失败无法仅用静态地图的目标格解释；
目标朝向、仅前进转弯约束及当时实时障碍代价仍可能影响可达性。

原 RViz 的 `Local Plan` 订阅 `/local_plan`，当前控制插件不发布该话题。
改为显示以下控制器诊断输出：

| 显示 | 话题 | 含义 |
|---|---|---|
| 红色 Path | `/plan` | 全局规划路径 |
| 蓝色 Front Axle Reference Path | `/received_global_plan` | 后轴规划路径前移一个轴距后得到的前轴参考路径 |
| 绿色 Predicted Rear Axle Arc | `/lookahead_collision_arc` | 新控制器原始指令的短时碰撞检查预测弧；不是平滑、限幅后的真实运动轨迹 |
| 黄色 Front Axle Target | `/lookahead_point` | 当前前轴路径投影目标点 |

预测弧受预测时间、剩余路径长度和速度限制，只有控制器计算指令时更新。
本插件直接计算转向指令，没有 DWB 那样独立采样优化的 `/local_plan`。

默认每次运行在 `navigation_runs/nav_时间戳/` 保存 `localization.db`、`map.pgm`、
`map.yaml`、实际使用的 `nav2.yaml` 和地图生成 `export.log`。ROS 的文字日志位于
`~/.ros/log/`。默认不保存运动轨迹、控制曲线或完整话题回放。

需要诊断转弯时，启动：

```bash
ros2 launch robot_navigation navigation.launch.py record:=true
```

可选记录使用官方 rosbag2，保存到本次运行目录的 `rosbag/`，包括时钟、TF、全局/参考路径、
预测弧、前视点、RGB-D 里程计、转向关节角、各级速度指令、导航状态及动作反馈。
`/sim/ground_truth` 也仅作为诊断数据记录，不提供给定位或控制使用；不录制 RGB/深度图像。
结束时按 Ctrl+C，等待记录器退出，以便完整写入 `metadata.yaml` 和 `.db3`。
用 `ros2 bag info navigation_runs/nav_时间戳/rosbag` 查看记录内容。

对用户提供的启动日志：Nav2 各节点激活且视觉确认后出现 READY，说明本次启动完成。
初始 `map` 不存在/历史 TF 外推告警随后恢复；QML 弃用、Stereo 不支持及 EGL 警告未阻止
该次启动和相机数据到达。RTAB-Map 从第一关键帧初始化及等待第二次定位确认与当前设置相符。
运行期 RGB-D 主动丢帧告警和 RViz 队列满反映时序/处理调度压力；偶发不等同于断联，
若频繁出现或伴随跟踪丢失，应结合实际处理频率、TF 时间和记录的数据继续排查。
没有通过关闭 WARN 或更改已验证的相机/里程计参数掩盖这些告警。

另读到同次本地 `launch.log`：Ctrl+C 后 RViz 退出码为 -11，这是退出阶段崩溃，尚未修复；
不能把本次启动正常理解为退出也无问题。

本次离线验证：导航与模型现有测试共 33 项通过，另确认 RViz 话题和官方发布名一致、
launch 参数能解析、rosbag2 命令选项在当前 Humble 中可用。未启动 GUI、未移动车辆，
尚未验证新参数的实际弯道误差和 rosbag 实际录制。
源码参考：[RPP 原生显示话题](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp#L189)、
[Fortress 转向关节比例控制](https://github.com/gazebosim/gz-sim/blob/ignition-gazebo6_6.18.0/src/systems/ackermann_steering/AckermannSteering.cc#L728)。

## 用户停车与规划失败记录分析（2026-11-05）

对用户提供的两次已完成 rosbag 进行只读离线分析，没有启动节点或发布运动指令：

- `nav_20261105_163443_584872`：全局规划生成了两条到 `(13.13,0.87)` 的路径；
  后轴最终停在约 `(5.03,0.06)`。导航门控在 2.177 s 后持续 READY，
  排除了这次由门控失去定位/输入触发停车。控制器报告预测碰撞，随后多次重试失败。
  对抽样预测弧终点的车体轮廓与静态地图比较，未发现静态占据栅格；原记录没有实时代价地图，
  无法证明是哪一格实时障碍或哪一段运动预测导致触发，更不能据此直接判定为误报。
- `nav_20261105_163709_937040`：先成功到达 `(15.63,-0.33)` 附近，动作状态为 SUCCEEDED。
  用户日志中第二次失败对应约 70.113 s，当前后轴 `(17.13,-0.21)`，朝向约 0.147 rad，
  新目标 `(15.70,0)` 在后方约 1.4 m。当前 Dubins 只前进、不原地旋转；
  需要能容纳完整车辆及目标朝向的前进绕行路径，短距离目标并不必然可达。
  没有放宽车辆轮廓、转弯半径或关闭碰撞检测以强行通过。

`Rejected loop closure ... Not enough inliers 0/20 (matches=N)` 表示外观候选匹配未通过
几何验证：`matches` 是初始特征匹配数，`0/20` 表示只有 0 个有效几何内点，要求至少 20 个。
定位模式也使用这类约束作地图匹配。拒绝可以防止错误定位，本身不等于视觉里程计已经丢失；
持续拒绝会使新的地图定位约束缺失，应结合视觉里程计状态、定位确认和漂移评估。

`Dropping image/scan data ... always_process_most_recent_frame` 表示最新帧策略在注册处理繁忙、
回调成批到达时主动丢弃帧，日志中的 0.005/0.016 s 分别为接收间隔和图像时间戳间隔。
32 ms 延迟的这条信息本身不能证明通信中断；按用户要求，当前默认隐藏 RTAB-Map 的
WARN 级别日志，可通过上述启动参数恢复，不改变图像处理策略。

补充 `record:=true` 的诊断话题：全局/局部完整代价地图、当前车体轮廓、实时障碍点云、
`/rtabmap/odom_info` 及定位确认位姿。下次停车记录可以对齐预测弧与当时真正使用的障碍栅格，
区分实时障碍、投影问题和路径跟踪偏差。默认记录开关仍为 false，不录制相机 RGB/深度图像。

产物：[停车报告](validation/user_navigation_stop/report.json)、
[停车路径图](validation/user_navigation_stop/paths.png)、
[规划/动作报告](validation/user_navigation_planning/report.json)、
[规划路径图](validation/user_navigation_planning/paths.png)。
离线分析工具为 `tools/analyze_navigation_recording.py`；导航现有 31 项测试通过。
第一次停车的具体触发障碍仍待补充实时代价地图后的复测，不宣称已修复。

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

## 前轴控制器门口碰撞误判修正（2026-11-06）

用户报告从 `(2.64,-1.16)` 到 `(16.17,-0.08)` 规划成功，但控制器两次报
`predicted collision ahead` 后目标失败。该次运行没有 rosbag；会话静态地图中，
起点、终点及沿途中心线附近的车身矩形均未覆盖静态占据格，无法从现有记录确认
实时局部代价地图中的具体触发格。

检查发现插件把 `INSCRIBED_INFLATED_OBSTACLE=253` 当成碰撞阈值；当前检查已经
使用完整车身轮廓，再把膨胀带 253 判为碰撞会在狭窄通道重复计算车身尺寸。
现改为仅将 254（实际致命占据）、255（未知）或轮廓越出代价地图视为阻挡。
恒定曲率预测还从满速最多 4.5 m 限为 3 m，以免远处弯道的预测弧偏离规划路径；
3 m 大于满速、0.5 m/s² 减速度下约 2.25 m 的理想制动距离，另有一部分延迟余量。
预测碰撞时仍停车、返回失败；错误文字会给出代价值、从当前后轴起的预测距离和
碰撞位姿，并在失败前发布绿色预测弧的末端，便于下次对照局部代价地图。
与已安装的 [Nav2 Humble RPP 轮廓碰撞阈值](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp#L704) 保持一致。
