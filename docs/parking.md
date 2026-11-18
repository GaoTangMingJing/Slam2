# 使用普通导航到车位

```bash
source ws/install/setup.bash
ros2 launch robot_navigation navigation.launch.py controller:=rpp allow_reverse:=true record:=true
```

等待 READY，另一个已初始化环境的终端执行：

```bash
ros2 run robot_navigation park.py --bay 1
```

支持 1–8 号车位，--list 列出目标，--bay 1 --dry-run 仅打印位姿。此命令调用与 navigate_to.py 相同的普通 NavigateToPose 动作，默认行为树、FollowPath 和 goal_checker，无独立入库速度或容差。没有准备位目标、停车曲线、分阶段控制或额外停稳检查。

允许倒车时，普通 Smac Hybrid-A*（Reeds–Shepp）决定前进/倒车路线；目标车头朝通道，但不强制最后一段必须倒车。到点成功只表示满足普通 Nav2 到点条件。橙色目标车身方框在 `/navigation/goal_footprint` 显示。

`parking_bays.yaml` 只包含车位目标坐标和世界到地图的变换。1–4 号为世界 +Y 侧，5–8 为 -Y 侧；后轴目标世界 y=±6 m，四列 x=2.8、7.6、12.4、17.2 m。默认 world_in_map=[8,0,0]。可用 --world-in-map X Y YAW 覆盖地图原点变换。

删除了原停车专用配置与执行逻辑；尚需用户在仿真中测试普通规划是否能到达车位。前视相机不能实时观察车后新障碍，运行前确认通道为空。
