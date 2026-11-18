# 官方 Ackermann MPPI

启动时加 `controller:=mppi`，默认 `rpp`。全局仍使用 Smac Hybrid-A*，局部为已安装的 Nav2 Humble 1.1.20 MPPI；本次不修改 Gazebo 插件。

## RViz 显示

- 红色 `/plan`：完整全局规划路径。
- 蓝色 `/received_global_plan`：MPPI 转换、截取后的参考路径。启动文件将其原生 `transformed_global_plan` 发布重映射到该话题，复用现有蓝线显示。
- 青绿色标记 `/trajectories`、命名空间 `Optimal Trajectory`：未来 4 s 的优化轨迹，以离散标记显示，并非实测车身轨迹。
- 候选轨迹默认隐藏；需要时在 MarkerArray 的 Namespaces 中启用 Candidate Trajectories。标记采样间隔 50 条轨迹、5 个时间步。
- RPP 黄点和绿色预测弧在 MPPI 模式关闭。原始 RViz 配置不被运行时改写；默认配置生成本次会话副本，自定义 rviz_config 保留原样。

可视化仅在控制器工作且完成一次计算后发布；没有导航目标时可能暂时没有蓝线和预测轨迹。record:=true 保存参考路径、轨迹标记、全局路径和运动数据。

## 版本和约束

使用本机 1.1.20 的 PathAngleCritic.forward_preference=false，不使用新版本 mode 参数。前后速度 ±1.5 m/s、底盘半径 3 m；完整车身碰撞评分；控制周期 0.05 s。预测时域 4 s，最大位移 6 m 小于 8 m 参考范围。启动校验半径、速度和参考范围，防止与下游限幅冲突。

路径对齐推进门槛 3 个点、角度评分门槛 0.2 rad，强制换向裁剪关闭，不增加自定义分段停稳节点。不保证严格在全局换向点换向。Gazebo 的转向执行滞后仍存在，MPPI 配置未显式建模。

## 验证

离线检查覆盖模式切换、共享约束、无效配置拒绝和两种控制器的 RViz 显示选择；插件加载检查确认官方动态库可创建。尚需用户启动仿真确认路径显示、转弯、倒车和停车实际表现。没有运行仿真或发送运动指令。
