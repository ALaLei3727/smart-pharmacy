# 路线与路径跟踪

本模块把任务站点转换成 Nav2 可以规划和跟踪的目标。`config.txt` 保存 `START`、`QR1`、`C/A/B`、`QR2` 和 `LAB1` 至 `LAB4` 的 `[x, y, yaw]`，单位为米、米、弧度。当前点位沿用旧车身中心坐标，`assemble.py` 会按各点朝向换算到新车后轴中心。[点位配置](config.txt) · [导出逻辑](../../../assemble.py)

## 一段路线如何执行

1. 从 START 首次前往 QR1 时，直线跟踪器根据横向偏差和航向偏差修正指令，接近目标后减速。任务节点在停稳后复核地图位置和朝向。[直线进站](pharmacy_ros2/straight_approach.py)
2. 后续路段根据实测起始位姿生成进站目标。QR1 到 C 会评估多个进站朝向，同时检查 C 到下一站的出口，再将选中的路径交给 `FollowPath`。[进站几何](pharmacy_ros2/goal_approach.py) · [任务调度](../../../runtime/pharmacy_ros2/pharmacy_ros2/task_state_node.py)
3. 跟踪器给出线速度和偏航角速度，底盘侧据此限制曲率、加减速并计算前轮指令。前进与倒车切换时使用零速后的底盘反馈确认停车。[阿克曼控制](pharmacy_ros2/ackermann_control.py)

## 标点与复盘

R3 PLUS 每站停车后，任务节点用 `map → base_link` 的定位估计复核本次下发的终点。首次从 START 到 QR1 要求连续停稳 0.6 秒，后续 Nav2 路段要求 0.35 秒。验收容差取自 `planning_base/config.txt`。通过后开始该站作业，日志中的 `position_error_cm` 和 `yaw_error_deg` 分别记录平面距离误差和朝向误差的绝对值。超差、定位失效或停稳超时会记录失败原因并结束当前任务。

- 在已导出的车端项目用 `bash ~/pharmacy_ros2/tools/record_route.sh` 分站采集点位。将车停稳、摆正后再确认保存。[批量标点入口](tools/record_route.sh)
- 检查地图上各站能否连通，可使用静态规划工具。需要预览路线时，先导出规划结果，再用绘图工具读取报告。[静态检查](tools/check_static_plans.py) · [导出规划](tools/export_mission_global_plan.py) · [绘制规划](tools/plot_mission_global_plan.py)
- 排查实车跑偏时，用同一次运行记录的 `/pharmacy/commanded_path` 和 `map` 下定位轨迹作对照。地图位置代表后轴中心。[实测轨迹绘图](../../../runtime/pharmacy_ros2/tools/plot_live_navigation.py)
