# 激光避障与车体净距

本模块将 `/scan` 激光回波写入 Nav2 障碍层，并为障碍周围的栅格设置通行代价。`config.txt` 的 `costmap` 部分由代价地图配置代码读取，`vehicle` 部分在组装时合入 `config/vehicle.yaml`。[模块参数](config.txt) · [障碍层实现](pharmacy_ros2/obstacle_layers.py)

| 参数 | 当前值 | 用途 |
| --- | --- | --- |
| `obstacle_max_range` / `raytrace_max_range` | 3.0 m / 3.5 m | 用回波标记障碍的范围，以及沿射线清理已消失障碍的范围 |
| `inflation_radius` / `cost_scaling_factor` | 0.4 m / 4.0 | 障碍周围产生额外通行代价的范围及代价衰减系数 |
| `footprint_padding` | 0.03 m | 在配置的车体轮廓外增加余量 |
| `collision_time_horizon` | 0.85 s | 跟踪器沿当前运动指令向前预测碰撞的时间上限 |
| `minimum_scan_clearance` | 0.03 m | 任务层判断特定避障停车能否算作到站时要求的最低实测净距 |

## 排查靠墙停车

先在车端运行 `ros2 topic hz /scan` 检查雷达输入，再在 RViz 的 `map` 坐标系中叠加扫描点、车体轮廓和代价地图。扫描点整体偏移时，核对 `planning_base` 中的 `laser_pose`。若车头或车尾显示的位置不符，核对以**后轴中心**为原点的 `footprint`。[车体参数](../planning_base/config.txt)

任务层将激光点变换到车体坐标后，计算点到轮廓边缘的最近距离。当前启用规划倒车的阿克曼模式，C 点到达按路径终点和停稳反馈验收。排查 C 点停车时可对照任务日志中的动作状态。[净距计算](../ruting/pharmacy_ros2/goal_approach.py) · [任务验收](../../../runtime/pharmacy_ros2/pharmacy_ros2/task_state_node.py)
