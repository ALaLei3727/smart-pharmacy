# 智慧药房

日常修改集中在 `modules/planning/`。每个模块的 `config.txt` 使用 YAML 格式。

## 项目定位

当前代码基线就是我们 R3 PLUS 比赛车上实际使用的软件版本。为了后续放到 GitHub 给其他机器人使用，项目现在分成两层：

- **通用软件层**：智慧药房任务、Nav2 规划与跟踪、地图、路线、避障、视觉、Dreamview+、日志。
- **硬件适配层**：底盘、电机、舵机、雷达、相机及厂商协议，由设备使用者自行接入。

其他车辆不需要使用 C30D、指定串口或指定雷达。只要提供项目约定的 `/scan`、`/odom`、`/cmd_vel` 和 TF，并完成自身车辆参数标定，就可以使用通用软件层。

[完整部署教程](docs/DEPLOYMENT.md) · [硬件接口规范](docs/HARDWARE_INTERFACE.md) · [R3 PLUS 参考实现](docs/R3PLUS_REFERENCE.md)

| 模块 | 参数和文件 |
| --- | --- |
| [planning_base](modules/planning/planning_base/README.md) | 底盘几何尺寸、速度、转向、定位与导航全局参数，以及导航配置生成代码。 |
| [planning_map](modules/planning/planning_map/README.md) | 地图图像、分辨率、原点、占用阈值，以及已有的地图导入和对齐检查工具。 |
| [ruting](modules/planning/ruting/README.md) | 路线点位、路径规划与跟踪、行为树和标点工具。 |
| [visual](modules/planning/visual/README.md) | 二维码、OCR 识别代码，相机和识别节点的默认参数。 |
| [obstacle](modules/planning/obstacle/README.md) | 激光障碍层、地图膨胀层、碰撞预测及净空参数。 |

`runtime/pharmacy_ros2/` 放任务调度、语音、启动和 ROS2 打包文件。其中 C30D 底盘代码保留为当前 R3 PLUS 的参考适配器；`runtime/drivers/` 中的雷达和激光里程计同样属于参考硬件实现，不是通用软件的强制依赖。

[Dreamview+ 工作台](modules/dreamview_plus/README.md)提供地图、规划路径、实际轨迹、相机、地图录制和点选导航。[日志](log/README.md)包含 Python 的 `ainfo`、`aerror` 和 `adebug` 用法。

在项目根目录执行 `py -3 assemble.py ..\pharmacy_ros2_export`，可将当前五个模块组装为车端工具使用的标准 ROS2 包。组装需要 Python 3.9 或更高版本及 PyYAML，输出目录须为新目录。后续修改请编辑模块，再导出新版本。导出采用原包名 `pharmacy_ros2`。

## 两种启动方式

当前比赛车继续使用原入口，行为不变：

```bash
ros2 launch pharmacy_ros2 autonomous.launch.py
```

GitHub 通用部署使用硬件无关入口：

```bash
ros2 launch pharmacy_ros2 generic_autonomous.launch.py preview:=true
```

正式接入外部底盘前先执行：

```bash
ros2 run pharmacy_ros2 interface_check
```

该检查不会控制车辆运动。全部通过以后，再按部署教程进行低速实车验收。
