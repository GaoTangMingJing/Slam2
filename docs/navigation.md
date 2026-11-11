# 导航：Nav2 Hybrid-A* + RPP

当前使用 ROS 2 Humble、Gazebo Fortress 和 Nav2 官方插件。

## 操作

```bash
cd /home/jia/Robotic/Slam2
source ws/install/setup.bash
ros2 launch robot_navigation navigation.launch.py
```

等待 READY，在 RViz 用 Nav2 Goal 设置目标位置和朝向。
可加 `record:=true` 录制诊断；指定地图使用 `database_path:=/绝对路径/地图.db`。
停止后重新启动导航才能应用新配置。

## 实现

- 定位：RTAB-Map 纯 RGB-D 里程计与地图匹配；导航使用数据库副本，源地图保留。
- 地图：从保存的关键帧生成 0.1 m 二维栅格；深度相机实时点云进入障碍层。
- 全局规划：官方 `nav2_smac_planner/SmacPlannerHybrid`，Hybrid-A*，Dubins 前进模型，最小半径 4.3 m；启用规划器自身的路径平滑。
- 路径跟踪：官方 `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`，以后轴中心为控制参考。速度相关前视距离 2–3 m，前视时间 2 s。
- 速度：巡航期望 1.5 m/s；曲率、障碍代价和终点剩余距离都会调节速度。终点减速距离 5 m，最低接近速度 0.08 m/s。
- 碰撞：由官方 RPP 按当前速度、角速度和完整车身轮廓预测，最长 3 s，并以当前前视点限制预测范围。
- 运动约束：禁止原地旋转和倒车；最后一道命令门控按车轮极限将曲率限制到约 1/4.1097 m，给 4.3 m 的规划弯道留出纠偏余量。
- 任务：Nav2 行为树检查路径有效性，单目标路径仍有效时继续沿用；失败后清图、等待 2 s，最多恢复重试一次。
- 输出：Nav2 RPP → 官方速度平滑器 → 定位/数据门控 → 原底盘看门狗 → Gazebo 官方 AckermannSteering。

控制更新 10 Hz，速度平滑 20 Hz；线加速度 0.3 m/s²、减速度 0.5 m/s²。
到点要求后轴位置误差小于 0.20 m、朝向误差小于 0.15 rad。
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
