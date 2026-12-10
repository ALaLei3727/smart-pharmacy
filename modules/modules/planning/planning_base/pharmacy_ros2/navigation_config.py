"""Build Humble parameters from installed Nav2 defaults and measured hardware."""
import ast
import math
from pathlib import Path

import yaml
from .obstacle_layers import configure_obstacles
from .module_settings import COSTMAP


def build_parameters(defaults, vehicle, share, preview=True):
    if vehicle.get("model") not in ("differential", "ackermann"):
        raise ValueError("vehicle.model must be differential or ackermann")
    # The competition launcher may use the operator-approved reference
    # configuration before the calibration flags are updated.  Hardware-level
    # serial exclusivity remains enforced by c30d_driver_node.
    for key in ("minimum_turning_radius", "max_speed", "max_angular_speed",
                "linear_acceleration", "angular_acceleration"):
        value = vehicle[key]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError("Invalid vehicle limit: " + key)
    for key in ("linear_deceleration", "angular_deceleration",
                "approach_velocity_scaling_dist"):
        value = vehicle.get(key, 1.)
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError("Invalid vehicle limit: " + key)
    planning_radius = vehicle.get("planning_turning_radius", vehicle["minimum_turning_radius"])
    # 若搜索半径小于底盘最小半径，规划器会给出前轮打满也跟不上的弯。
    if (type(planning_radius) not in (int, float) or not math.isfinite(planning_radius)
            or planning_radius < vehicle["minimum_turning_radius"]):
        raise ValueError("Planning radius must be at least the vehicle turning radius")
    regulation_radius = float(vehicle.get("regulated_turn_radius", max(.40, planning_radius)))
    if not math.isfinite(regulation_radius) or regulation_radius < planning_radius:
        raise ValueError("Curvature regulation radius must cover the planning radius")
    footprint = ast.literal_eval(vehicle["footprint"])
    if not isinstance(footprint, list) or len(footprint) < 3 or any(
        not isinstance(point, list) or len(point) != 2 or any(
            type(v) not in (float, int) or not math.isfinite(v) for v in point
        ) for point in footprint
    ):
        raise ValueError("Invalid vehicle footprint")
    data = yaml.safe_load(Path(defaults).read_text())
    base, odom = vehicle["base_frame"], vehicle["odom_frame"]
    car = vehicle["model"] == "ackermann"
    reversing = car and vehicle.get("planner_allow_reversing", False)
    if type(vehicle.get("planner_allow_reversing", False)) is not bool:
        raise ValueError("planner_allow_reversing must be boolean")
    lookahead_min = float(vehicle.get("tracking_min_lookahead", .55))
    lookahead_max = float(vehicle.get("tracking_max_lookahead", .90))
    lookahead_time = float(vehicle.get("tracking_lookahead_time", 1.6))
    collision_horizon = float(vehicle.get("collision_time_horizon", .65))
    footprint_padding = float(vehicle.get("footprint_padding", .02))
    if (not all(math.isfinite(value) for value in (
            lookahead_min, lookahead_max, lookahead_time,
            collision_horizon, footprint_padding))
            or not 0. < lookahead_min <= lookahead_max or lookahead_time <= 0.
            or collision_horizon <= 0. or footprint_padding < 0.):
        raise ValueError("Invalid path tracking lookahead")

    def params(name):
        return data.setdefault(name, {}).setdefault("ros__parameters", {})

    params("amcl").update(
        base_frame_id=base, odom_frame_id=odom, global_frame_id="map",
        min_particles=300, max_particles=1000,
        # Refresh map->odom from every scan, including while stationary at START.
        update_min_d=0.0, update_min_a=0.0,
        scan_topic="/scan", set_initial_pose=False,
        resample_interval=1, transform_tolerance=0.3,
    )
    if car:
        params("amcl").update(sigma_hit=.05, max_beams=120, resample_interval=3)
    # DifferentialMotionModel is a localization noise model, not a drive command.
    params("bt_navigator").update(
        robot_base_frame=base, global_frame="map", odom_topic="/odom",
        bt_loop_duration=50, default_server_timeout=1000,
        default_nav_to_pose_bt_xml=str(Path(share) / "config/navigate.xml"),
        default_nav_through_poses_bt_xml=str(Path(share) / "config/navigate_through.xml"),
    )
    params("planner_server").update(
        expected_planner_frequency=2.0, planner_plugins=["GridBased"],
        GridBased={
            "plugin": "nav2_smac_planner/SmacPlannerHybrid" if car else "nav2_smac_planner/SmacPlanner2D",
            "tolerance": min(.12, float(vehicle.get("station_xy_tolerance", .08)) / 2) if car else .12,
            "allow_unknown": False, "max_planning_time": 1.0,
            "motion_model_for_search": "REEDS_SHEPP" if reversing else "DUBIN",
            # Keep forward travel preferred, but do not let a short safe
            # reverse maneuver lose to a much longer forward-only detour.
            "reverse_penalty": 1.2 if reversing else 2.0,
            "change_penalty": 0.2,
            "cost_penalty": COSTMAP["smac_cost_penalty"],
            "minimum_turning_radius": float(planning_radius),
            # Keep the search's constrained arcs and direction-change points.
            "angle_quantization_bins": 72, "smooth_path": not car,
            "downsample_costmap": False, "lookup_table_size": 5.0,
        },
    )
    params("controller_server").update(
        controller_frequency=20.0, failure_tolerance=0.0,
        goal_checker_plugins=["general_goal_checker"],
        general_goal_checker={
            "plugin": "nav2_controller::SimpleGoalChecker",
            # An Ackermann car cannot finish alignment by rotating in place.
            # Keep the heading check meaningful, but never let the controller
            # solve a terminal heading error by reversing in a tight circle.
            # A reversible plan can establish the required heading by moving,
            # without asking an Ackermann chassis to rotate in place.
            "xy_goal_tolerance": min(float(vehicle.get("station_xy_tolerance", .08)),
                                     float(vehicle.get("tracking_goal_tolerance", vehicle.get("station_xy_tolerance", .08)))),
            # R3 Plus cannot rotate in place. Physical C->A telemetry reached
            # the target position with a 0.64 rad heading residual; making the
            # controller chase that terminal yaw triggered collision prediction
            # in the constrained station approach. Station goals are spatial;
            # the next plan starts from the measured pose and handles its yaw.
            "yaw_goal_tolerance": float(vehicle.get("station_yaw_tolerance", .70)) * .72 if car else 1.00,
            # 阿克曼车调朝向时还会移动，必须同时满足位置与朝向。
            "stateful": not car,
        },
        progress_checker={
            "plugin": "nav2_controller::SimpleProgressChecker",
            "required_movement_radius": 0.10, "movement_time_allowance": 15.0,
        },
        FollowPath={
            "plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
            "desired_linear_vel": float(vehicle["max_speed"]),
            "lookahead_dist": lookahead_min,
            "min_lookahead_dist": lookahead_min,
            "max_lookahead_dist": lookahead_max,
            "lookahead_time": lookahead_time,
            "use_velocity_scaled_lookahead_dist": True,
            "use_regulated_linear_velocity_scaling": True,
            # Leave steering response time on tight curves while retaining
            # cruise speed on broad curves and straights.
            "regulated_linear_scaling_min_radius": regulation_radius,
            "regulated_linear_scaling_min_speed": float(
                vehicle.get("regulated_min_speed", min(0.18, vehicle["max_speed"]))),
            "approach_velocity_scaling_dist": float(
                vehicle.get("approach_velocity_scaling_dist", .40)),
            "min_approach_linear_velocity": float(
                vehicle.get("min_approach_linear_velocity", .10)),
            "use_cost_regulated_linear_velocity_scaling": True,
            # The 0.60 m default slows almost the whole narrow competition
            # corridor; retain proximity regulation within 0.30 m.
            "cost_scaling_dist": 0.30,
            "cost_scaling_gain": 1.0,
            "inflation_cost_scaling_factor": 4.0,
            "use_rotate_to_heading": not car,
            # 路径折返点要求切换前进和倒车，跟踪器与全局搜索共用倒车开关。
            "allow_reversing": reversing if car else True,
            "rotate_to_heading_angular_vel": float(vehicle["max_angular_speed"]),
            "max_angular_accel": float(vehicle["angular_acceleration"]),
            "use_collision_detection": True,
            # Cruise braking takes 0.50 s at 0.90 m/s^2; allow 0.15 s
            # response margin without projecting a fixed arc past the bend.
            "max_allowed_time_to_collision_up_to_carrot": collision_horizon,
            "transform_tolerance": 0.3,
        },
    )
    if car and vehicle.get("tracking_controller", "rpp") == "rpp" and vehicle.get("steering_release_horizon", 0.) > 0:
        controller = params("controller_server")
        controller["controller_plugins"] = ["FollowPath", "ForwardRelease"]
        controller["ForwardRelease"] = dict(
            controller["FollowPath"], lookahead_time=vehicle["release_lookahead_time"],
            max_lookahead_dist=vehicle["release_max_lookahead"])
        if vehicle.get("station_chain_transit_targets"):
            for profile in ("FollowPath", "ForwardRelease"):
                name = profile + "Transit"
                controller["controller_plugins"].append(name)
                controller[name] = dict(controller[profile],
                    approach_velocity_scaling_dist=float(vehicle["transit_approach_distance"]),
                    regulated_linear_scaling_min_radius=float(vehicle["transit_regulation_radius"]))
    if car and vehicle.get("tracking_controller") == "mppi":
        params("controller_server")["FollowPath"] = {
            "plugin": "nav2_mppi_controller::MPPIController", "motion_model": "Ackermann",
            "AckermannConstraints": {"min_turning_r": float(planning_radius)},
            "time_steps": 40, "model_dt": .05, "batch_size": 800, "iteration_count": 1,
            "vx_max": float(vehicle["max_speed"]), "vx_min": -float(vehicle["max_reverse_speed"]),
            "wz_max": float(vehicle["max_angular_speed"]), "vx_std": .20, "wz_std": .45,
            "temperature": .20, "prune_distance": 1.5, "transform_tolerance": .3,
            "critics": ["ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic",
                        "PathAlignCritic", "PathFollowCritic", "PathAngleCritic"],
            "CostCritic": {"consider_footprint": True},
            "GoalCritic": {"cost_weight": 5., "threshold_to_consider": .8},
            "GoalAngleCritic": {"cost_weight": 3., "threshold_to_consider": .45},
            "PathFollowCritic": {"cost_weight": 8., "offset_from_furthest": 5},
            "PathAlignCritic": {"use_path_orientations": True, "offset_from_furthest": 4,
                                "threshold_to_consider": .25},
            "PathAngleCritic": {"mode": 2, "offset_from_furthest": 4, "threshold_to_consider": .25},
        }
    for name, frame, hz in (("local_costmap", odom, 8.0), ("global_costmap", "map", 2.0)):
        p = data[name][name]["ros__parameters"]
        p.update(global_frame=frame, robot_base_frame=base, resolution=0.02,
                 update_frequency=hz, publish_frequency=2.0,
                 footprint=vehicle["footprint"], footprint_padding=footprint_padding,
                 transform_tolerance=0.3, track_unknown_space=True)
        if car and name == "global_costmap":
            p["footprint_padding"] = max(footprint_padding, float(vehicle.get(
                "planning_footprint_padding", footprint_padding)))
        p.pop("robot_radius", None)
        p["plugins"] = ["static_layer", "obstacle_layer", "inflation_layer"]
        p["static_layer"] = {
            "plugin": "nav2_costmap_2d::StaticLayer",
            "enabled": True,
            "map_subscribe_transient_local": True,
            "map_topic": "/pharmacy/planning_map",
        }
        configure_obstacles(p)
    speed, omega = float(vehicle["max_speed"]), float(vehicle["max_angular_speed"])
    accel, angular = float(vehicle["linear_acceleration"]), float(vehicle["angular_acceleration"])
    params("velocity_smoother").update(
        smoothing_frequency=50.0, feedback="OPEN_LOOP", scale_velocities=True,
        max_velocity=[speed, 0.0, omega], min_velocity=[-min(speed, .15) if car else 0.0, 0.0, -omega],
        max_accel=[accel, 0.0, angular],
        max_decel=[-float(vehicle.get("linear_deceleration", accel)), 0.0,
                   -float(vehicle.get("angular_deceleration", angular))],
        velocity_timeout=0.3, odom_topic="/odom",
    )
    # Humble's bundled example enables simulated time; this physical robot has no /clock.
    for name, node in data.items():
        parameters = node.get("ros__parameters", node.get(name, {}).get("ros__parameters"))
        if parameters is not None:
            parameters["use_sim_time"] = False
    return data
