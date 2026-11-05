# 建图实现与验证记录

## 范围与运行链路

2026-11-04：新增 `robot_slam` 包，保留 `robot_sim` 的机器人、世界及相机配置。
运行环境：Ubuntu 22.04、ROS 2 Humble、Gazebo Fortress 6.18.0、RTAB-Map 0.23.13。

```text
RGB + Depth + CameraInfo
  → rgbd_sync（精确同步）
  → rgbd_odometry（Frame-to-Map 视觉里程计）
  → rtabmap（视觉回环、图优化、彩色点云及二维占据地图）
```

- 相机：1280×720，配置频率 60 Hz，水平视场角 1.211 rad，裁剪范围 0.01–100 m；均未修改。
- RGB：`/camera/color/image_raw`；深度：`/camera/depth/image_raw`；内参：`/camera/color/camera_info`。
- 彩色和深度由同一个 Gazebo `rgbd_camera` 生成，共用视点与内参，不需要另做深度配准。
- 图像及内参坐标系为 `camera_optical_frame`；深度为米制 `32FC1`，同步节点 `depth_scale=1.0`。
- 内参：fx=fy≈924.532675，cx=640，cy=360，畸变系数为零。
- TF：`map → odom → base_footprint → base_link → camera_link → camera_optical_frame`。
- `rgbd_odometry` 独占 `odom → base_footprint`；`rtabmap` 发布 `map → odom`，轮式里程计 TF 关闭。
- 未向 SLAM 输入轮速、真值、激光或 IMU。真值仅供验证脚本评估；数据库中没有真值位姿。

## 参数与保存

配置在 `ws/src/robot_slam/config/mapping.yaml`，启动入口为 `mapping.launch.py`。

- 所有 SLAM 节点使用仿真时间，图像采用精确时间同步。
- 图像链路采用 RELIABLE QoS，与现有桥接器一致。初次 BEST_EFFORT 采样出现传输丢帧，调整后改善。
- 相机输出不降分辨率、不降频；里程计 `max_update_rate=30`，忙时处理最新帧，地图检测频率 1 Hz。
- 里程计使用完整六自由度视觉估计，没有平面运动锁定，也没有自动重置掩盖跟踪失败。
- 占据地图分辨率 0.1 m，深度使用范围 30 m；以底盘高度分割地面，0.15 m 以下视作地面，障碍最高取 3 m。
- 上述范围和高度限制用于占据地图。RViz 彩色点云显示范围为 30 m，可包含屋顶。
- 后续导航会从已保存的 RGB-D 和优化位姿另行生成 2.4 m 净空高度的二维地图，避免原 3 m 投影将门楣标为入口障碍；详见 [导航记录](navigation.md)。
- 数据库深度采用 PNG 保存 32 位数据，避免转换成 16 位深度；原始相机深度范围保持不变。
- 每次运行使用新的时间戳数据库，拒绝覆盖已有路径。Ctrl+C 后等待 RTAB-Map 完成写入。
- `map` 的原点位于视觉里程计启动位置，和 Gazebo 世界原点不同。

## 输入质量实测

检测工具：`ros2 run robot_slam check_rgbd.py --output /tmp/rgbd_check`。
默认采样 8 秒墙钟时间，检查编码、缓冲区、内参、畸变、时间戳、深度、纹理和相机 TF。

| 检查项 | 建图运行时的结果 |
|---|---|
| 分辨率与编码 | RGB 1280×720 `rgb8`；深度 1280×720 `32FC1` |
| RGB/深度/内参精确同步 | 250 组，接收样本匹配率约 99.6% |
| 接收时间间隔 | 三路均为 16 ms 仿真时间；采样期间未见图像间隔丢帧 |
| 实际墙钟接收频率 | 约 31.3 Hz；本次仿真实时因子约 0.5 |
| 有效深度像素 | 约 99.9814% |
| 深度 P1 / P50 / P99 | 4.02 / 6.39 / 26.60 m |
| ORB 特征点 | 1501 个（检测上限设为约 1500） |
| 光学 TF、相机内参 | 通过 |

配置仍为 60 Hz；本机 Fortress 在此场景中的时间戳量化为 16 ms，折合 62.5 Hz 仿真频率。
不要把墙钟接收速度直接当作传感器仿真频率。匹配率也包含采样窗口起止处尚未凑齐的消息。

原始报告与画面：
[输入报告](validation/rgbd/report.json)、[RGB](validation/rgbd/rgb.png)、[深度预览](validation/rgbd/depth.png)。

## 移动建图验证

测试在独立 `ROS_DOMAIN_ID=74`、`IGN_PARTITION=slam2_mapping_validation` 中运行，避免其他工程干扰。
路线从默认出生点出发：前进 20 s × 0.6 m/s，缓弯前进 8 s × 0.5 m/s，停 2 s，沿反向控制倒车返回，最后停 4 s。

| 检查项 | 结果 |
|---|---|
| 真值累计路程 | 31.9865 m |
| 视觉里程计样本 | 1306 |
| 测试期间跟踪丢失 | 0 |
| 匹配内点最小 / 中位 / 最大 | 242 / 333 / 927 |
| 里程计位置 RMSE / 最大误差 | 0.01944 / 0.03419 m |
| 优化后关键帧位置 RMSE / 最大误差 | 0.01636 / 0.02698 m |
| 有效关键帧 | 57 |
| 在线全局 / 邻近回环事件 | 15 / 25 |
| 在线点云规模 | 约 7.6 万点 |
| 占据地图 | 445×283，分辨率 0.1 m，已知 28930 格，障碍 1277 格 |
| `map → camera_optical_frame` | 可查询 |
| SQLite 完整性检查 | `ok` |

里程计误差只对齐初始位姿，不做尺度校正或整段轨迹拟合；真值按时间插值。
优化后关键帧误差在相同坐标系和重叠时间段评估。
在线回环事件统计可能包含后来合并的节点，不等同于最终数据库中的回环边数量。
重复车位和条纹会产生错误回环候选；日志中可见几何验证拒绝这些候选，未放宽拒绝阈值。
这些误差只代表当前静态、理想深度仿真及本次路线，尚未验证真实相机噪声、快速运动和完整车库覆盖。

验证脚本在 `tools/validate_mapping.py`。它默认只检查输出，`--drive` 才会移动车辆；只可在默认出生点、无其他控制发布者的测试仿真运行。
开发验证另需 `python3-scipy`。原有机器人测试通过，默认整套 GUI 启动及输入检查也已实际运行。

产物：
- [测试数据库](../maps/garage_validation.db)：已正常退出保存，约 117 MB。
- [验证指标](validation/mapping/report.json) 与 [轨迹 CSV](validation/mapping/trajectory.csv)。
- [地图与轨迹预览](validation/mapping/map_preview.png)。
- [导出彩色点云](validation/mapping/garage_cloud.ply)：0.1 m 体素后约 7.2 万点。
- [二维地图](validation/mapping/garage.pgm) 及 [地图配置](validation/mapping/garage.yaml)。
- [优化后的关键帧位姿](validation/mapping/garage_poses.txt)。

导出命令（先停止建图，再执行）：

```bash
mkdir -p /tmp/garage_export
rtabmap-export --cloud --poses --map --opt 2 \
  --output garage --output_dir /tmp/garage_export \
  --decimation 4 --max_range 30 --voxel 0.10 maps/garage_validation.db
```

参考：[RTAB-Map ROS 2](https://github.com/introlab/rtabmap_ros/tree/ros2)、
[里程计频率参数实现](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_odom/src/OdometryROS.cpp)。
