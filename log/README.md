# 日志

Python 代码可以用 `from pharmacy_ros2.alog import ainfo, aerror, adebug`。

```python
ainfo("Nav2 accepted goal %s", goal_id)
aerror("Camera frame unavailable")
adebug("Tracking error %.3f m", tracking_error)
```

`ainfo` 写入 `INFO.log`。`aerror` 同时写入 `ERROR.log` 和 `DEBUG.log`。`adebug` 写入 `DEBUG.log`。运行时三个级别都会输出到控制台。Dreamview 汇总 ROS `/rosout` 和自身事件，日志目录位于车端项目的 `log/`，文件按大小轮转。
