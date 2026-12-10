# 贡献说明

## 修改范围

通用应用逻辑放在 `modules/` 和 `runtime/pharmacy_ros2/`。

当前 R3 PLUS 的 C30D 和雷达驱动保留在 `runtime/`，用于参考和当前车辆部署。新硬件应通过 `docs/HARDWARE_INTERFACE.md` 规定的 ROS 接口接入。

## 本地检查

在提交前执行：

```bash
python3 -m py_compile \
  runtime/pharmacy_ros2/launch/generic_autonomous.launch.py \
  runtime/pharmacy_ros2/pharmacy_ros2/interface_check.py

python3 -B tests/test_station_motion.py -v
```

需要检查导出包时执行：

```bash
python3 assemble.py /tmp/pharmacy_ros2_export
```

输出目录必须是一个不存在的新目录。

## 配置原则

- 不要把密码、私钥、个人 IP 或临时串口路径提交到仓库。
- 不要把 `test_reports/`、ROS 构建产物和 Python 缓存提交到仓库。
- 新车型修改参数文件，并按教程重新完成接口验收。
- 修改 ROS 接口时同步修改 `docs/HARDWARE_INTERFACE.md` 和 `docs/DEPLOYMENT.md`。

