# R3 PLUS 参考车辆

本仓库当前的软件基线来自实际使用的 R3 PLUS 比赛车。

该车型的现有实现保留在：

```text
runtime/pharmacy_ros2/launch/c30d.launch.py
runtime/pharmacy_ros2/launch/lidar.launch.py
runtime/pharmacy_ros2/launch/autonomous.launch.py
runtime/pharmacy_ros2/pharmacy_ros2/c30d_driver_node.py
modules/planning/planning_base/config.txt
```

这些文件用于：

- 保存当前比赛车已经调试过的行为。
- 给其他硬件适配者展示一个完整参考。
- 作为通用软件接口的实例实现。

这些内容**不是其他车辆的默认硬件要求**。

新设备应优先使用：

```text
generic_autonomous.launch.py
```

并由使用者自行提供符合 `docs/HARDWARE_INTERFACE.md` 的底层 ROS 接口。
