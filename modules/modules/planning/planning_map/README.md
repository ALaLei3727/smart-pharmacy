# 比赛地图

比赛场地由一张栅格图和一份地图配置共同描述。组装时，`assemble.py` 把图像复制为 `maps/competition.pgm`，把本模块配置导出为 `maps/competition.yaml`，供 ROS 2 地图服务读取。[地图图像](competition.pgm) · [地图配置](config.txt)

| 字段 | 当前值 | 含义 |
| --- | --- | --- |
| `resolution` | 0.02 | 每个像素对应 2 cm |
| `origin` | `[-2.314235, -0.786458, 0.0]` | 栅格原点在地图坐标系中的 x、y（米）及偏航角（弧度） |
| `occupied_thresh`、`free_thresh` | 0.65、0.196 | 地图服务判定占用和空闲的阈值 |

## 地图与点位如何核对

1. **确认图像版本。** 在本模块目录的 PowerShell 执行 `Get-FileHash .\competition.pgm -Algorithm SHA256`，与路线配置的 `map_file_sha256` 对照。图像哈希只涵盖 PGM 文件，分辨率和原点需要另行核对。[路线配置](../ruting/config.txt)
2. **检查现场定位。** 车停在已知位置且雷达有数据时，用对齐诊断工具比较扫描点与地图障碍的距离。整条路线同时偏移时，先检查地图原点、起始定位和雷达安装位姿。[地图对齐诊断](tools/diagnose_map_alignment.py)
3. **迁移历史地图。** 导入工具按项目约定读取历史地图及路线，并校验来源哈希。处理新来源前可在脚本中核对输入路径。[历史地图导入](tools/import_existing_map.py)
