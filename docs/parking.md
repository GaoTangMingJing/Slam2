# 使用普通导航到车位

```bash
source ws/install/setup.bash
ros2 launch robot_navigation navigation.launch.py controller:=rpp allow_reverse:=true record:=true
```

等待 READY，另一个已初始化环境的终端执行：

```bash
ros2 run robot_navigation park.py --bay 1
```

支持 1–8 号车位，`--list` 列出目标，`--bay 1 --dry-run` 打印停车终点。首次直接导航到车位，使用普通导航的 0.10 m / 15° 到点容差。收到到达结果后，等待新的仿真里程计样本显示车已停稳，以同一时刻的 `map → rear_axle_link` 位姿对照原始目标，打印后轴距离和最小朝向差。

实测距离大于 0.10 m 或朝向差大于 5° 时，从实测停车位置沿车位轴线朝通道前移 2 m，然后重新导航到原停车目标。前移和返回均使用普通导航的 0.10 m / 15° 到点容差。最多做一轮修正，返回后打印复测误差，动作结果沿用普通导航。各阶段共用规划器、控制器和速度，计入同一个 `--timeout`。

允许倒车时，普通 Smac Hybrid-A*（Reeds–Shepp）决定前进和倒车路线，目标车头朝通道。橙色目标车身方框在 `/navigation/goal_footprint` 显示。

`parking_bays.yaml` 包含车位目标坐标和世界到地图的变换。1–4 号为世界 +Y 侧，5–8 为 −Y 侧。停车后轴目标世界坐标为 y=±5.6 m，四列 x=2.8、7.6、12.4、17.2 m。默认变换为 `world_in_map=[8,0,0]`，可用 `--world-in-map X Y YAW` 覆盖。

前视相机不能实时观察车后新障碍，运行前确认通道为空。
