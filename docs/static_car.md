# 静态障碍车辆

模型：`ws/src/robot_sim/models/parked_car/model.sdf`，无外部网格或纹理依赖。
普通蓝色乘用车外观，车身、车舱、保险杠、四个轮子、轮毂、灯和不透明车窗。
外观包围尺寸约 4.31 × 1.87 × 1.50 m；主要车身长4.2 m、宽1.8 m，轮胎外缘宽1.85 m。
碰撞采用车身、车舱及保险杠的盒子和四个轮胎圆柱，与对应外观匹配；没有运动关节、驱动插件或传感器。

坐标原点为地面投影中心，z=0落地，+X指向车头，+Y为左侧。位置使用 Gazebo 世界坐标，区别于 SLAM 地图坐标和导航后轴坐标。

## 单车加载

先按原方式启动仿真/导航，继续使用原空车库地图；保持该终端及 Gazebo 运行，不要先按 Ctrl+C 退出。等待 READY 后，在另一个终端执行：

```bash
cd /home/jia/Robotic/Slam2
source ws/install/setup.bash
ros2 launch robot_sim spawn_parked_car.launch.py
```

默认创建 `parked_car_1`，中心世界坐标 x=2.8、y=4.65、z=0，车头朝向通道（yaw=-π/2），放在1号车位内。这只是单车加载示例，不自动占用其他车位。测试入库时应选择其他空位。

可指定世界坐标与唯一实例名，例如：

```bash
ros2 launch robot_sim spawn_parked_car.launch.py name:=parked_car_2 x:=7.6 y:=4.65 yaw:=-1.5707963267948966
```

同名实例不会自动重命名，避免重复执行后出现重叠障碍。重启仿真后显式加载的车辆消失，空车库世界文件和 maps 原始地图保持原样。
模型只在本次仿真中作为新增障碍，通过相机观测进入局部/全局障碍层；不保证始终可见，尤其不能替代车后感知。

## 当前验证范围

SDF语法校验、静态属性、碰撞与外观几何匹配、地面接触和默认车位范围检查通过。尚未启动仿真验证渲染、RGB-D输出或实际碰撞。按编号批量管理命令见下文。

加载命令先等待 /world/single_garage/create 服务，并检查实际创建回应。只有收到确认才打印 CONFIRMED；超时或失败以非零状态退出。Humble 原 create 工具可能在错误后仍打印 OK，该无条件提示不再作为成功依据。布尔选项使用 -allow_renaming=false，避免 gflags 把单独的 false 忽略。若世界正在运行仍找不到服务，核对两个终端 IGN_PARTITION 是否相同；不需要额外设置隔离值。

外观修正：车舱整体深色表面作为不透明玻璃，移除后来外移的独立玻璃面板；窗框与车舱有小量重叠，不悬空。车舱上表面为1.44 m，恰好接到车顶下表面，车顶上表面为1.50 m，消除原来的上表面重合。门把手贴合车身。前后保险杠保持已确认的外移位置，碰撞体一致。修改后需删除旧实例再加载，或重启仿真后重新加载。

## 按车位批量管理

保持仿真/导航运行，在已 source 环境的另一个终端使用：

```bash
# 在2、3、6号车位各放两辆车
ros2 run robot_sim parked_cars.py spawn --bays 2 3 6
# 查看各车位内的车辆数量
ros2 run robot_sim parked_cars.py list
# 删除2、6号车位的两组车
ros2 run robot_sim parked_cars.py delete --bays 2 6
# 清除全部车位的固定命名测试车
ros2 run robot_sim parked_cars.py delete --all
```

`spawn --all` 在 8 个车位共放 16 辆车。`spawn --bays 2 3 --dry-run` 打印两组车的实例名和世界坐标。

每个车位宽 4.8 m。两辆车沿世界 X 轴分别偏移车位中心 −1.2 m 和 +1.2 m，车身外侧之间留约 0.53 m。前四位 y=4.65 m，后四位 y=−4.65 m，车头都朝通道。

例如 2 号的两辆车为 `parked_car_2_a`、`parked_car_2_b`。重复生成只补齐缺失的车；若已有旧版居中单车 `parked_car_2`，先用 `delete --bays 2` 清理，再生成。每次创建或删除后查询世界场景确认结果。中途失败时可用 `list` 检查已完成的操作。

删除仿真车辆后，相机需要重新观察才能清除代价地图中的旧障碍。测试使用原空车库地图。
