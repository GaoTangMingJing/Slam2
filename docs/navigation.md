# 导航：Nav2 Hybrid-A* + RPP

当前使用 ROS 2 Humble、Gazebo Fortress 和 Nav2 官方插件。

## 操作

```bash
cd /home/jia/Robotic/Slam2
source ws/install/setup.bash
ros2 launch robot_navigation navigation.launch.py
```

如需普通 Nav2 Goal 也允许倒车，改用：

```bash
ros2 launch robot_navigation navigation.launch.py allow_reverse:=true
```

等待 READY，在 RViz 用 Nav2 Goal 设置目标位置和朝向。
可加 `record:=true` 录制诊断；指定地图使用 `database_path:=/绝对路径/地图.db`。`allow_reverse` 默认为 `false`。
停止后重新启动导航才能应用新配置。

## 实现

- 定位：RTAB-Map 纯 RGB-D 里程计与地图匹配；导航使用数据库副本，源地图保留。
- 地图：从保存的关键帧生成 0.1 m 二维栅格；深度相机实时点云进入障碍层。
- 全局规划：官方 `nav2_smac_planner/SmacPlannerHybrid`，Hybrid-A*；普通导航默认 Dubins 前进模型，`allow_reverse:=true` 改为 Reeds–Shepp，最小半径均为 4.5 m；启用规划器自身的路径平滑。
- 路径跟踪：官方 `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`，以后轴中心为控制参考。速度相关前视，距离为速度绝对值 × 1 s，限制 2–6 m。
- 最近点搜索：普通导航和入库 RPP 沿尚未裁剪的路径向前搜索最多 10 m，选择最近路径点。
- 速度：巡航期望 1.5 m/s；曲率、障碍代价和终点剩余距离都会调节速度。终点减速距离 2.5 m，末段最低接近指令速度 0.3 m/s；其他调速下限仍为 0.5 m/s。
- 碰撞：由官方 RPP 按当前速度、角速度和完整车身轮廓预测，最长 1 s，并以当前前视点限制预测范围。
- 运动约束：禁止原地旋转，普通 Dubins 规划不生成倒车段；启用倒车后负速度限为 1.5 m/s。最后一道命令门控按车轮极限将曲率限制到约 1/3 m，给 4.5 m 的规划弯道留出纠偏余量。
- 任务：Nav2 行为树检查路径有效性，单目标路径仍有效时继续沿用；RPP 首次预测碰撞或其他控制计算异常即下发停止并进入强制重规划（failure_tolerance=0，无固定恢复等待），保留障碍地图，最多恢复重试一次。规划失败或新路径仍不可执行则报告失败，不自动盲目后退。实际刹停仍受速度平滑和底盘响应影响。
- 输出：Nav2 RPP → 官方速度平滑器 → 定位/数据门控 → 独立底盘控制节点 → Gazebo 官方关节控制插件。可用 `chassis_control:=legacy` 切回原看门狗与 AckermannSteering。

控制更新 10 Hz，速度平滑 20 Hz；线加速度 0.5 m/s²、减速度 1.5 m/s²。
到点要求后轴位置误差不超过 0.10 m、朝向误差不超过 15°（约 0.2618 rad），两者同时满足。
导航门控仅检查定位、输入新鲜度与物理速度边界，不计算路径跟踪或自定义碰撞预测。

## RViz 与记录

- 红线 `/plan`：全局规划的后轴路径。
- 蓝线 `/received_global_plan`：RPP 转换并裁剪后的参考路径，可能与红线重合。
- 黄点 `/lookahead_point`：RPP 前视点。
- 绿线 `/lookahead_collision_arc`：RPP 原始速度指令的预测弧，并非实测轨迹。

RPP 不发布独立的 `/local_plan`。深度相机有盲区，视觉跟踪丢失时车辆停止。
当前方案尚需用户在仿真中验证转弯、窄门和终点停车。

每次运行的数据库副本、二维地图和实际配置位于 `navigation_runs/`；
`record:=true` 时附加 `rosbag/`。ROS 日志在 `~/.ros/log/`。
旧实现记录见 [历史文档](history/navigation_before_nav2_rpp.md)。

本次离线验证：编译通过；31 项导航检查与 2 项官方插件加载检查通过；启动参数能正常解析。未启动仿真、未发送运动指令。

## 门口停车诊断（2026-11-11）

读取 `navigation_runs/nav_20261111_161322_615514/rosbag/rosbag_0.db3`；虽然缺少
metadata.yaml，数据库中有完整的路径、代价地图和运动诊断。定位门控始终 READY，
后轴最终约 `(5.407,0.454)`，方向约 0.015 rad。原规划在相同 x 附近约
`y=0.336`、方向约 0.034 rad；地图中的门框向通道内突出，规划完整轮廓只有
几厘米的栅格余量。实际横向偏差约 0.12 m 后，局部地图在车身前角附近
`odom≈(7.34,2.34)` 有真实占据代价 254，而不是单纯膨胀代价 253。
该处静态地图同样有占据格，不能只归因于实时深度层。

调整官方 Nav2 参数：全局/局部 inflation_radius 从 2.1 改为 3.5 m，
cost_scaling_factor 从 3 改为 1，Smac cost_penalty 从 2 改为 3.5。
目的是让自由区域内的软代价更加连续，使路径偏向门中央；不改变占据阈值或车身尺寸。
RPP cost_scaling_dist 同步改为 3.5 m，inflation_cost_scaling_factor 同步为 1，
使门口速度逐渐下降；开阔区域巡航期望仍为 1.5 m/s。
未增加失败容忍时间或关闭碰撞检查。需要重启导航后由用户验证同一目标。

本次配置修改后，31 项导航检查通过，YAML 与差异检查通过。配置和 RViz 文件为安装软链接，重启导航生效；尚未验证调整后的门口实际通行。

## 倒车入库

车位编号只转换为普通导航目标；是否允许倒车由 allow_reverse 启动选项决定。
运行 `ros2 run robot_navigation park.py --bay 1` 可选择 1–8 号车位。
负线速度在速度平滑器与定位门控中限为 -1.5 m/s。详见 [倒车入库说明](parking.md)。

## 转弯半径调整与实测（2026-11-11）

普通与入库规划器的 minimum_turning_radius 均改为 4.4 m。物理命令限幅仍为
4.109666 m。只读分析 nav_20261111_165604_764241 的仿真真值位姿，将车身中心
后移 0.8 m 还原后轴；29–30、30–31、31–32 s 的稳定满转向段，用弦长和
航向变化估计半径分别为 4.1140、4.1113、4.1103 m。该低速稳定段能接近几何
极限，不代表转向建立瞬间或所有速度下都能达到。新规划相对物理极限约有 7%
曲率纠偏余量；46 项检查通过，尚待用户验证新的实际跟踪误差。

当前混合路径直接交给官方 RPP 跟踪，不再使用换向分段节点。普通与入库 RPP 前视时间均为 2 s，最低接近指令速度均为 0.3 m/s。前视距离范围仍为普通 2–6 m、入库 0.6–6 m。

前进、倒车共用线加速上限 0.5 m/s² 和减速幅值 1.5 m/s²；普通与入库终点减速距离统一为 2.5 m。

普通与入库 RPP 的转弯减速阈值半径统一为 6 m（regulated_linear_scaling_min_radius）；跟踪半径不小于 6 m 时不因曲率降低目标速度，障碍和终点调速仍有效。

当前两组 RPP 均关闭速度相关前视，lookahead_dist=2 m；lookahead_time=2 s 仅作为未启用的备用参数，实际不参与计算。换向点和路径末端可能缩短实际前视距离。

当前规划最小转弯半径统一 4.5 m，底盘设计最小半径 4 m。按轴距 1.6 m、轮距 3 m，内侧前轮限角 atan(1.6/(4-1.5))≈0.5693 rad；命令门控最小半径 4 m，速度平滑器角速度上限为 ±0.375 rad/s。历史 4.11 m 实测仅对应旧转角限制，当前模型需重新验证。

当前恢复速度相关前视，前视时间为 1 s；距离按速度绝对值乘以 1 s 计算，普通/准备段限制 2–6 m，最终入库限制 0.6–6 m。固定 2 m 为此前配置。

底盘设计最小半径现改为 3 m，内侧前轮限角 atan(1.6/(3-1.5))≈0.8176 rad（46.85°）；门控半径 3 m，角速度上限 ±0.5 rad/s。规划最小半径保留 4.5 m。需完整重启仿真与导航，实际转弯能力待验证。

## Ackermann MPPI

启动添加 `controller:=mppi` 可使用官方 MPPI，默认仍为 `rpp`。MPPI 下全局路径保持红色，参考路径复用蓝色 `/received_global_plan` 显示，优化轨迹以青绿色标记显示；RPP 黄点和预测弧关闭。切换需重启导航，详见 [MPPI 操作与显示](mppi.md)。

## RPP 当前方向段筛选

默认 FollowPath 的插件入口为 robot_navigation::DirectionRPP，它只管理交给官方 RPP 的路径，不计算速度或碰撞。整条全局路径仍由原 planner_server 发布；路径回折点分隔相邻方向段，重复坐标点先去除，换向点为两段共享端点。RPP 只看到当前段，10 m 最近点搜索不会跨入下一方向段。

当前后轴位姿在路径坐标系中满足换向点的位置和朝向容差时，下一段才交给 RPP。换向点共用普通导航参数 0.10 m / 15°。同一条路径内段索引只递增，新规划由既有 setPlan 流程替换路径并重新筛选。可选 MPPI 直接跟踪全局路径。

这只阻止同一路径内最近点搜索提前跨方向段，不保证车在换向点停稳，也不解决重规划改变换向点或执行器滞后。需重启导航验证。

最新前视设置：普通与入库的 min_lookahead_dist 均为 0，保留速度缩放和 1 s 前视时间，上限均为 6 m。低速时前视距离可接近零；此前固定距离和正值下限记录仅为历史。

最新普通与入库最小前视距离统一为 0.5 m；前视时间 1 s、最大距离 6 m，速度相关缩放保持开启。

最新普通与入库 RPP 最小前视距离恢复为 2 m，前视时间仍为 1 s、最大距离仍为 6 m。

## 车位目标使用普通导航

park.py 现只把车位编号转换为目标位姿，调用普通 navigate_to 客户端；无独立入库规划器、ParkingPath、专用目标检查、准备位、曲线生成和停稳复核。全程共用正常导航配置，allow_reverse:=true 允许规划倒车，但不强制最终行驶方向。

RPP 碰撞预测时间上限由 3 s 缩短为 1 s（max_allowed_time_to_collision_up_to_carrot=1.0），仍受前视点距离限制；车身轮廓、碰撞阈值和碰撞检查开关不变。此项不改变 RPP 的 1 s 前视时间参数，两者作用不同。

导航 RViz 仍使用系统 rviz2；收到 Ctrl+C 后的退出宽限时间由默认 5 s 延长为 10 s，超时仍按 launch 机制发送 SIGTERM。此修改仅用于验证退出清理是否需要更长时间，不修改显示配置或信号处理实现。

退出崩溃诊断：2026-11-20 16:37 的 parameter_bridge core 显示 Fast DDS DataWriterImpl::get_topic → delete_datawriter → destroy_publisher → rcl_logging_fini，发生在信号关闭线程。sim_bridge 添加 --disable-rosout-logs，规避该日志发布器释放路径，终端和文件日志保留；尚待复测，不能据此宣称整个桥接退出问题已解决。

现有 RViz core 来自 11:16，显示 CallbackGroup 析构 → NodeBase/Node 析构 → VisualizerApp 析构，不能替代最近一次崩溃的证据。用 debug_rviz:=true 启动后，先手动关闭 RViz 窗口，再 Ctrl+C 退出导航；本次目录 rviz_backtrace.txt 保存 GDB 输出，用于定位最新退出崩溃。默认不开启调试；调试期间的退出返回码可能属于 GDB，应查看调用栈而非只看 launch 的进程状态。

2026-11-23 复测使用 `rviz_camera:=false debug_rviz:=true`。手动关闭窗口后仍触发 SIGSEGV，调用栈为 `VisualizerApp::~VisualizerApp` → `rclcpp::Node::~Node` → `rclcpp::CallbackGroup::~CallbackGroup`，与 11:16 的 core 一致。移除图像插件未解决这条退出路径。单次调用栈只能定位崩溃位置，尚不足以确定资源生命周期问题的来源。此前同样移除图像插件的运行中，桥接、Nav2、RTAB-Map 和 Gazebo 在 Ctrl+C 后正常退出。

同日 15:00 在上述设置上增加 `rviz_paths:=false`。生成的配置已移除图像、全局路径、参考路径、预测弧、前视点及 MPPI 轨迹显示。关窗仍在 `CallbackGroup::~CallbackGroup` 同一指令地址触发 SIGSEGV，说明加载这些路径显示并非复现这条崩溃路径的必要条件。

## 独立底盘与换向等待（2026-11-20）

仿真、建图、导航启动默认 chassis_control:=independent；legacy 为原 AckermannSteering 插件。需完整重启仿真切换。新模式移除 AckermannSteering，分别使用两个官方 JointPositionController（力矩 PID）控制前轮转向、两个 JointController 控制后轮转速，每个关节只有一个控制者。相机、几何、视觉里程计和导航算法保持原样；新模式不再产生旧插件的 /sim/wheel_odom 与 wheel_tf，定位继续使用纯 RGB-D。

independent_ackermann.py 接收门控后的 /cmd_vel，/navigation/cmd_vel_raw 仅提供换向意图，不能绕过门控授权移动。进入导航意图模式后，原始意图失效也停车；独立建图遥控无该话题时直接使用 /cmd_vel。取消/零意图撤销待起步请求，停车时保持轮角而非自动回正。

首次起步或方向改变：BRAKING（保持原轮角制动）→ ALIGNING（后轮为零，设置下一方向轮角）→ DRIVING。停稳阈值为 0.03 m/s。左右前轮实测角度和下发角度同时进入各自目标的 ±3°，且速度指令已经切到新方向时，在当前控制周期放行。等待期间新有效意图会更新目标，取消立即撤销待起步请求。停稳及转向最多等待 5 s，超时锁定停车直至零意图或取消。Nav2 使用进展检查处理持续停车。

指令与关节反馈使用 0.5 s 墙钟看门狗；状态机计时、限加速度与转角斜坡使用仿真时间。两轮按同一曲率插值，维持 Ackermann 几何，各侧角度指令变化不超过 0.8 rad/s。放行后重新按 0.5 m/s² 加速，制动上限 1.5 m/s²，均前后共用。导航启动把 guard 的速度/半径和 smoother 的加减速度传入底盘；基础与等待/PID 参数在 robot_sim/config/actuation.yaml。

诊断：/chassis/status 为 IDLE/BRAKING/ALIGNING/DRIVING 或停止原因；/chassis/steering_target 是送给位置 PID 的左右目标轮角；/joint_states 是实际值；/sim/cmd_vel 是等效下发指令，不是真实车速。record:=true 自动录制这些话题及四个执行器通道。

已完成离线状态机、取消/超时/数据中断、几何与限速、两种模式 SDF 转换及桥接检查；尚未运行实际仿真。建议先测试简单前进转弯，再测试同一车位任务，观察换向时车是否停住后转轮再起步。力矩 PID 的实际响应和最终停车精度需要仿真复测，不能用离线检查替代。

16:17 用户日志显示 ALIGNING 超时后日志级别切换触发 Humble RcutilsLogger 的 ValueError，导致底盘节点退出。已将 ERROR/INFO 拆成独立调用位置，并用真实 Humble logger 回归检查 IDLE→ALIGNING→ALIGNMENT_TIMEOUT→SHUTDOWN 不抛异常。超时日志新增目标轮角、实际轮角和轮速，方便无录制情况下定位。

辅助分析使用的是较早的 nav_20261120_161543_755144 录制，并非用户此次未录制的运行：目标约 -12.03°/-19.55°，实际稳定约 -7.27°/-14.66°。I=0 时存在约 5° 的稳态差，符合静摩擦负载下比例控制残差；当前只读关节反馈也约为 -7.28°/-14.66°。转向 I 改为 2000，积分输出限幅 ±1000 N·m，总力矩仍限幅 ±3000 N·m；P=8000、D=800、3° 放行条件及 5 s 保护不变。简化摩擦负载模型中 5 s 残差由约 4.75° 降至 1.39°，这只是选参检查，修复后的真实 Gazebo 起步需完整重启后复测。

2026-11-23 在 Fortress 用 `steering_test:=true` 实测原地转向。测试用正常的 Ackermann 轮角斜坡，后轮保持零速，统计两轮持续进入 ±3° 的时间、超调和最后 0.5 s 的最大误差。原 PID 8000 / 2000 / 800 的小幅反打和打满反打在 3.5 s 内都没有稳定进入容差。改为 18000 / 12000 / 800 后，从中位小幅左转用 0.14 s，小幅反打用 0.50 s，从中位打满用 0.98 s，打满反打用 2.02 s，打满回正用 1.04 s。最大超调 0.09°，末尾最大轮角误差 0.53°。车库外和车位内的候选与默认配置测试均通过。所有时间为仿真时间，行驶中的跟踪效果待复测。
