# 从零部署教程

这份教程面向一台已经安装 Ubuntu、ROS 2 Humble，并且由设备使用者自行接好底盘、雷达和可选相机的机器人。

当前项目中的 R3 PLUS 参数和 C30D 驱动是我们这台比赛车的**参考实现**。通用部署不要求别人使用相同硬件。

## 第一步：准备系统

推荐环境：

```text
Ubuntu 22.04
ROS 2 Humble
Python 3.10+
```

安装基础工具：

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-yaml \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-nav2-smac-planner \
  ros-humble-nav2-regulated-pure-pursuit-controller \
  ros-humble-nav2-velocity-smoother \
  ros-humble-slam-toolbox
```

视觉功能需要时再安装相机、OpenCV、二维码和 OCR 相关依赖。

## 第二步：获取项目

GitHub 版本建议放到自己的 ROS 2 工作空间：

```bash
mkdir -p ~/pharmacy_ws/src
cd ~/pharmacy_ws/src
git clone https://github.com/ALaLei3727/smart-pharmacy.git smart_pharmacy
```

源码目录不是直接运行包，需要先组装：

```bash
cd ~/pharmacy_ws/src/smart_pharmacy
python3 assemble.py ~/pharmacy_ws/src/pharmacy_ros2
```

然后编译：

```bash
cd ~/pharmacy_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 第三步：接好你自己的硬件层

先不要启动智慧药房任务。

启动你自己的：

- 底盘驱动。
- 雷达驱动。
- 里程计或状态估计。
- 必要 TF。

最终必须满足：

```text
/scan
/odom
/cmd_vel
odom -> base_link
```

完整定义见：

```text
docs/HARDWARE_INTERFACE.md
```

## 第四步：制作车辆配置

不要直接使用 R3 PLUS 的参数作为新车参数。

参考：

```text
modules/planning/planning_base/config.txt
```

至少重新测量轴距、车体轮廓、最大实际转角、最小转弯半径、前后速度、加减速度和雷达安装位置。

参数填写完成后重新运行：

```bash
python3 assemble.py <新的空输出目录>
```

如果使用 Git 管理配置，建议为每种车型单独保存 profile，而不是修改算法代码。

## 第五步：先做接口验收

加载 ROS 环境：

```bash
source /opt/ros/humble/setup.bash
source ~/pharmacy_ws/install/setup.bash
```

执行：

```bash
ros2 run pharmacy_ros2 interface_check
```

必须全部显示 `PASS`。

重点检查：

```bash
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic echo /odom --once
ros2 run tf2_ros tf2_echo odom base_link
```

如果这里不通过，不进入导航调试。

## 第六步：建立或选择地图

已有地图时，将地图图像和 YAML 放入 `planning_map` 模块，并更新：

```text
modules/planning/planning_map/config.txt
```

需要重新建图时，先启动硬件，再使用 SLAM 模式。建图过程中可以使用你自己的键盘遥控节点控制车辆。

建图完成后必须检查：

- 地图比例是否正确。
- 地图原点是否正确。
- 雷达点云是否与墙体重合。
- 车体轮廓是否处于正确位置。

## 第七步：标定车辆与规划器

这一步决定“规划路线”和“实车路线”能否对齐。

依次完成：

1. 确认前进和倒车符号。
2. 确认左转和右转符号。
3. 测量实际最大前轮转角。
4. 测量最小稳定转弯半径。
5. 测量低、中、高速下的实际车速。
6. 测量转向响应延迟和回正延迟。
7. 测量加速和制动响应。
8. 确认 `/odom` 描述的是实际运动，而不是控制指令。

把结果填写到 `planning_base/config.txt`。

修改后先执行本地回归测试：

```bash
python3 -B tests/test_station_motion.py -v
```

## 第八步：预览模式

通用版预览启动不会连接任何指定品牌硬件：

```bash
ros2 launch pharmacy_ros2 generic_autonomous.launch.py preview:=true
```

预览速度输出到：

```text
/pharmacy/preview/cmd_vel
```

先确认：

- 地图正常。
- 定位正常。
- 规划路径合理。
- 路径不穿墙。
- 曲率没有超过实车能力。
- 倒车段方向正确。

## 第九步：低速实车验收

硬件层订阅 `/cmd_vel` 后：

```bash
ros2 launch pharmacy_ros2 generic_autonomous.launch.py \
  preview:=false \
  command_topic:=/cmd_vel
```

首次实车必须在空旷区域低速进行。

验证顺序：

1. 直线 1 至 2 米。
2. 左转。
3. 右转。
4. 停车。
5. 倒车。
6. 倒车左转。
7. 倒车右转。
8. 单个地图目标点。
9. 两个连续目标点。
10. 完整任务路线。

每一步正常后再进入下一步。

## 第十步：标点

地图和定位稳定后，再记录任务点。

现有批量标点工具：

```bash
bash ~/pharmacy_ros2/tools/record_route.sh
```

记录点位时车辆必须停稳，并确认 `map -> base_link` 有效。

## 第十一步：正式任务

正式启动通用软件层：

```bash
ros2 launch pharmacy_ros2 generic_autonomous.launch.py \
  preview:=false \
  command_topic:=/cmd_vel \
  laps:=3
```

启动任务：

```bash
ros2 service call /pharmacy/start std_srvs/srv/Trigger '{}'
```

停止任务：

```bash
ros2 service call /pharmacy/stop std_srvs/srv/Trigger '{}'
```

查看任务状态：

```bash
ros2 topic echo /pharmacy/state
```

## 第十二步：接入 Dreamview+

Dreamview+ 属于应用层，不要求使用指定底盘。

它依赖相同的地图、定位、规划和任务状态。

在底层 ROS 接口通过验收后再启动 Dreamview+，避免把硬件问题误认为界面问题。

## 新设备验收标准

只有同时满足以下条件，才认为“这台设备已经适配本软件”：

- `interface_check` 全部通过。
- 地图与雷达对齐。
- `map -> base_link` 稳定。
- `/odom` 与真实运动方向一致。
- 最大转角和规划参数一致。
- 速度、加速度和制动参数与实测一致。
- 单点导航可重复通过。
- 多点导航不会持续振荡或反复重规划。
- 急停和通信失联能够停车。
- 完整任务路线至少连续通过多次。

硬件适配完成以后，正常换车不需要修改任务调度、路径规划、Dreamview+ 或智慧药房业务代码。
