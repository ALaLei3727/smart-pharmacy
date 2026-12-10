# Dreamview+ 工作台

界面参考 Apollo 10.0 Dreamview Plus 的车辆可视化、路线编辑、相机和控制台面板。导航使用项目的 ROS 2 Humble、Nav2 Smac 和 RPP 配置，地图录制使用 SLAM Toolbox。

参考源码 [Apollo 10.0 Dreamview Plus](https://github.com/ApolloAuto/apollo/tree/v10.0.0/modules/dreamview_plus) 和 [Cyber 日志接口](https://github.com/ApolloAuto/apollo/blob/v10.0.0/cyber/common/log.h)。

## Windows 本地预览

```powershell
python H:\linghangbei\smart_pharmacy\modules\dreamview_plus\preview.py
```

在浏览器打开 `http://127.0.0.1:8888`。页面载入竞赛地图和历史仿真位姿，选点和地图录制按钮用于演示。需要 Python、Pillow 和 PyYAML。

## 车端启动

使用项目的 `assemble.py` 导出到新目录并执行一次 `colcon build --symlink-install --packages-select pharmacy_ros2`。车端建图依赖 `ros-humble-slam-toolbox`。进入已经编译的导出目录，按用途运行其中一条。

```bash
bash run.sh dreamview
bash run.sh dreamview --managed
bash run.sh dreamview --live
```

- 默认模式监看已经运行的 ROS 节点。
- `--managed` 启动雷达、相机、激光里程计和 Nav2，可验证定位和规划。
- `--live` 启动车端底盘和导航，开启页面上的路线跟踪按钮。先退出已有的导航启动进程，避免共用底盘和地图话题。

如果移动了相机或 USB 口，检查项目的 `config/dreamview.yaml` 及 `modules/planning/visual/config.txt`。工作台绑定车端本地地址，从电脑连接时使用端口转发。

```powershell
ssh -N -L 8888:127.0.0.1:8888 sunrise@<车端IP>
```

## 导航与建图

1. 加载地图，在页面填写车辆实际朝向并点击「初始位姿」，再在地图上点车辆后轴中心所在的位置。地图正 X 方向为 0°，朝向逆时针为正。
2. 定位就绪后，填写目标朝向，点击「目标点」后选择目标。青色为全局规划、绿色为控制器局部路径、橙色为定位轨迹。点击「开始跟踪」，现有 Nav2 控制器执行页面已经显示的那条全局规划。
3. 在实车模式点击「开始建图」，在地图下方启用「键盘驾驶」，用 `WASD` 控制车绕行。等地图更新，输入名称并保存。返回导航后从地图列表选用它，再重新设初始位姿。保存文件位于 `maps/recorded/<地图名称>/`。

## 比赛标点

载入地图后，在「比赛标点」选择 `START → QR1 → C → A → B → QR2 → 1 → 2 → 3 → 4` 中要更新的点位。

- 「地图标点」使用「车头朝向」中的角度以及你在地图上点击的坐标。
- 「记录车位」使用当前定位的后轴中心坐标和车头朝向。先设置初始位姿，启用「键盘驾驶」开到点位，松键停稳后直接记录。

`W/S` 前进或倒车，配合 `A/D` 控制前轮向左或向右。松键或按 `空格/X` 停车，`Esc` 退出键盘驾驶。浏览器失焦或断线会撤销键盘控制。要开始 Nav2 跟踪，先退出键盘驾驶。

竞赛地图的点位写入车端 `config/route.yaml`，下次开始比赛任务时读取。自录地图的点位写入对应的 `maps/recorded/<地图名称>/route.yaml`。更新旧点位时会生成 `.bak` 备份，并将路线标为待校验。Windows 演示的标点保存在预览进程中。

`config.txt` 配置相机话题、传输帧率、串口、遥测超时和工作台端口。日志放在导出目录的 `log/`。

## 任务中断记录

在车端 `log/dreamview_navigation.jsonl` 查看规划与跟踪结果、定位或传感器超时、导航进程退出和 `/api/state` 响应耗时。文件包含 Unix 时间和单调时钟时间，可按 `session` 和 `action` 对齐同一段导航。

跟踪期间每 0.5 秒采样一次，记录地图位姿、雷达和里程计的数据年龄，以及 Nav2 请求、Dreamview 转发和底盘应用的速度。速度样本格式是 `[单调时间, 线速度, 角速度]`。底盘反馈还包含电压、陀螺仪偏航角速度和下发的舵机目标角。

若页面掉线，先检查同一时刻是否仍有 `tracking_sample` 和 `action_result`，再看 `http_state` 的响应耗时和请求间隔。车端只记录到达 HTTP 服务的请求，结合电脑端的超时记录可进一步排查网络。诊断文件自动轮转，旧记录在 `.1` 和 `.2`。
