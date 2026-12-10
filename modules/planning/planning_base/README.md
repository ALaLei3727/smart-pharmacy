# 底盘与导航参数

R3 PLUS 的车体几何、速度上限、转弯半径和到站容差集中在这里。组装项目时，这些字段与避障模块的 `vehicle` 设置一起写入 `config/vehicle.yaml`。[查看参数](config.txt)

## 按问题找参数

| 观察到的现象 | 先核对的参数 | 当前配置 |
| --- | --- | --- |
| 路径上的弯太紧 | `minimum_turning_radius` 是底盘模型下限，`planning_turning_radius` 是搜索路径时使用的半径 | 0.35 m、0.68 m |
| 巡航提速后急弯容易冲过头 | `max_speed` 是前进指令上限，`regulated_turn_radius` 决定跟踪器在哪些弯道限速，不改变规划半径 | 0.3533 m/s（仿真地速峰值 0.450 m/s）、2.329 m |
| 转弯指令与前轮角度对应不上 | `wheelbase` 参与角速度到转向角的换算，`max_steering_angle` 限制下发角度 | 0.1433 m、0.4014 rad（约 23°） |
| 实际路径偏离后纠正过早或过晚 | `tracking_min_lookahead`、`tracking_max_lookahead` 限定普通跟踪器前视距离 | 0.36 至 0.52 m |
| 靠站后位置或朝向有偏差 | `station_xy_tolerance` 和 `station_yaw_tolerance` 定义到站容差 | 0.08 m、0.28 rad |

`base_link` 位于后轴中点，车头方向为 x 正向，车身左侧为 y 正向。测量雷达安装位置或修改车体轮廓时都使用这个原点。`footprint` 的顶点以米为单位，`laser_pose` 的前三项用米，后三项用弧度。

## 代码与验证

- `build_parameters()` 将车体设置传给 Nav2 的全局规划器和路径跟踪器。可从这里核对转弯半径、倒车开关与前视参数最终传给了谁。[导航参数生成](pharmacy_ros2/navigation_config.py)
- 底盘静止时采样估算陀螺零偏。起步回正逻辑根据时间和车速放行，前轮实际角度需要单独测量。[航向反馈](pharmacy_ros2/heading_feedback.py) · [起步回正](pharmacy_ros2/startup_centering.py)
- 在电脑的 `smart_pharmacy` 根目录执行 `python -B tests/test_station_motion.py -v`，可离线检查换向和停车判定。[回归用例](../../../tests/test_station_motion.py)
