# 二维码与化验区识别

相机默认从 `/camera/image_raw` 提供 `1280 × 720` 图像，采集格式为 `YUYV`，ROS 输出编码为 `rgb8`。更换相机时先检查 `camera_device`，变更图像话题时同步检查 `image_topic`。[相机与识别配置](config.txt)

| 环节 | 输入 | 输出 |
| --- | --- | --- |
| QR1 样本识别 | 相机图像中的二维码内容，四码版面还可按位置推断窗口编号 | `/pharmacy/qr_task`，包含样本组合、化验区编号、有效性和干扰标记 |
| QR2 化验区状态识别 | 相机图像、`/pharmacy/state` 中的任务阶段 | `/pharmacy/lab_wait`，包含 `wait_seconds` |

二维码节点负责解码和版面排序，`cooldown` 控制重复结果的发布间隔。纯解析函数负责校验样本与化验区编号。例如，文本 `ABC3` 对应样本 A、B、C 和 3 号化验区。取样顺序由任务层确定。[二维码节点](pharmacy_ros2/qr_task_node.py) · [识别结果解析](pharmacy_ros2/perception_core.py)

OCR 节点在正常任务中按 QR2 阶段启用，读取“空闲”或带等待秒数的忙碌提示。`diagnostic_mode` 可用于单独调试识别。[化验区 OCR](pharmacy_ros2/lab_ocr_node.py)

## 查看识别结果

在已加载 ROS 2 环境、相应节点运行时，可在终端分别查看图像频率和两个识别结果话题。

```bash
ros2 topic hz /camera/image_raw
ros2 topic echo /pharmacy/qr_task
ros2 topic echo /pharmacy/lab_wait
```
