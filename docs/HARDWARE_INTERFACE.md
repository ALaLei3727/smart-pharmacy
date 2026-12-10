# 硬件接口规范

本项目的 GitHub 通用版只负责智慧药房应用层、导航、任务调度、地图、路径、Dreamview+ 和日志。

底盘、电机、舵机、雷达、相机及其厂商驱动由设备使用者负责。只要硬件层满足本文件定义的 ROS 2 接口，并完成车辆参数标定，就可以接入本项目，不需要修改智慧药房核心代码。

## 最小运行接口

导航正式运行前必须提供以下接口：

| 类型 | 名称 | 要求 |
| --- | --- | --- |
| 激光 | `/scan` | `sensor_msgs/msg/LaserScan`，持续更新 |
| 里程计 | `/odom` | `nav_msgs/msg/Odometry`，持续更新 |
| 速度指令 | `/cmd_vel` | 硬件层订阅 `geometry_msgs/msg/Twist` |
| TF | `odom -> base_link` | 连续有效 |
| 定位 TF | `map -> base_link` | 使用地图导航时必须有效 |

项目统一采用 REP-103 方向约定：

- `x` 正方向：车头前方。
- `y` 正方向：车体左侧。
- `z` 正方向：上方。
- 角速度 `angular.z > 0` 表示逆时针，也就是左转。
- 前进线速度为 `linear.x > 0`。
- 倒车线速度为 `linear.x < 0`。

如果你的底盘协议正负号相反，应在你自己的硬件适配层修正，不要修改规划器的坐标语义。

## base_link 原点

本项目的阿克曼车型默认以**后轴中心**作为 `base_link`。

如果你的设备使用其他原点，有两种做法：

1. 推荐：让硬件或 TF 层发布一个符合本项目约定的 `base_link`。
2. 或者完整重新标定车体轮廓、雷达外参、轴距和所有相关车辆参数。

不要一部分模块使用车身中心，另一部分使用后轴中心。

## /cmd_vel 到底盘的责任边界

软件层输出的是期望车体速度：

```text
linear.x  = 期望前后速度，单位 m/s
angular.z = 期望车体偏航角速度，单位 rad/s
```

使用者自己的底盘适配器负责：

- 将车体速度换算成舵机、电机或厂商协议。
- 正确处理阿克曼几何。
- 限制实际硬件允许的最大转角、最大速度、加速度和减速度。
- 在命令超时后主动停车。
- 在硬件失联、串口断开或控制器异常时停车。
- 发布真实 `/odom`，不能把“下发的速度”直接当成“实际已经移动的速度”。

推荐底盘命令超时时间不大于 `0.3 s`。

## 雷达要求

雷达驱动只需要最终提供 `/scan`。

雷达本体型号、串口、波特率均不属于通用软件层。

必须正确发布或配置：

- `LaserScan.header.frame_id`，建议为 `laser`。
- `base_link -> laser` 静态 TF。
- 雷达安装的 x、y、z、roll、pitch、yaw。

错误的雷达外参会直接导致地图、障碍物和实际车体位置无法对齐。

## 相机要求

视觉模块是可选接口。

默认图像接口：

```text
/camera/image_raw
sensor_msgs/msg/Image
```

如果暂时不使用视觉，可以只运行导航和任务基础功能。

## 必须由使用者测量的车辆参数

复制参考配置后，至少重新填写：

- `model`
- `wheelbase`
- `footprint`
- `minimum_turning_radius`
- `planning_turning_radius`
- `max_steering_angle`
- `max_speed`
- `max_reverse_speed`
- `linear_acceleration`
- `linear_deceleration`
- `max_angular_speed`
- `laser_pose`
- `base_frame`
- `odom_frame`

不要直接把 R3 PLUS 参数套到其他底盘。

## 接口自检

硬件驱动启动后执行：

```bash
ros2 run pharmacy_ros2 interface_check
```

如果地图定位已经启动，再执行：

```bash
ros2 run pharmacy_ros2 interface_check --require-localization
```

所有项目显示 `PASS` 后，才进入预览导航和实车低速验收。

接口自检不会向真实 `/cmd_vel` 发布运动指令。
