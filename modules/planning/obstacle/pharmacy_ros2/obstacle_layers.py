from .module_settings import COSTMAP


def configure_obstacles(params):
    # 将激光观测范围和膨胀参数写入代价地图，供 Nav2 计算障碍周围的通行代价。
    params["obstacle_layer"] = {
        "plugin": "nav2_costmap_2d::ObstacleLayer", "enabled": True,
        "observation_sources": "scan",
        "scan": {"topic": "/scan", "data_type": "LaserScan", "marking": True,
                 "clearing": True, **{key: COSTMAP[key] for key in
                    ("obstacle_max_range", "raytrace_max_range", "max_obstacle_height")}},
    }
    params["inflation_layer"] = {
        "plugin": "nav2_costmap_2d::InflationLayer",
        "inflation_radius": COSTMAP["inflation_radius"],
        "cost_scaling_factor": COSTMAP["cost_scaling_factor"],
    }
