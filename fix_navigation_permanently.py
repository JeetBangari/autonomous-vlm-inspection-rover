import os
import shutil
import yaml

PARAMS_PATH = os.path.expanduser("~/rover_ws/src/rover_sim/config/nav2_params.yaml")
shutil.copy2(PARAMS_PATH, PARAMS_PATH + ".pre_rpp.bak")

with open(PARAMS_PATH, "r") as f:
    data = yaml.safe_load(f)

# 1. Global Costmap: push paths into the dead center of doorways & hallways
gc = data.get("global_costmap", {}).get("global_costmap", {}).get("ros__parameters", {})
if gc:
    gc["robot_radius"] = 0.22
    gc["plugins"] = ["static_layer", "inflation_layer"]
    gc.setdefault("inflation_layer", {})
    gc["inflation_layer"]["plugin"] = "nav2_costmap_2d::InflationLayer"
    gc["inflation_layer"]["inflation_radius"] = 0.65
    gc["inflation_layer"]["cost_scaling_factor"] = 2.5

# 2. Local Costmap: safe buffer around body without blocking 2.4m doorways
lc = data.get("local_costmap", {}).get("local_costmap", {}).get("ros__parameters", {})
if lc:
    lc["robot_radius"] = 0.22
    lc["width"] = 3
    lc["height"] = 3
    lc.setdefault("inflation_layer", {})
    lc["inflation_layer"]["plugin"] = "nav2_costmap_2d::InflationLayer"
    lc["inflation_layer"]["inflation_radius"] = 0.45
    lc["inflation_layer"]["cost_scaling_factor"] = 3.0

# 3. Switch FollowPath from MPPI to Regulated Pure Pursuit (rotate-to-heading first)
cs = data.get("controller_server", {}).get("ros__parameters", {})
if cs:
    cs["controller_frequency"] = 10.0
    cs["FollowPath"] = {
        "plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
        "desired_linear_vel": 0.4,
        "lookahead_dist": 0.6,
        "min_lookahead_dist": 0.3,
        "max_lookahead_dist": 0.9,
        "lookahead_time": 1.5,
        "rotate_to_heading_angular_vel": 1.0,
        "transform_tolerance": 0.2,
        "use_velocity_scaled_lookahead_dist": True,
        "min_approach_linear_velocity": 0.05,
        "approach_velocity_scaling_dist": 0.6,
        "use_collision_detection": True,
        "max_allowed_time_to_collision_up_to_carrot": 1.0,
        "use_regulated_linear_velocity_scaling": True,
        "use_cost_regulated_linear_velocity_scaling": True,
        "regulated_linear_scaling_min_radius": 0.9,
        "regulated_linear_scaling_min_speed": 0.15,
        "use_rotate_to_heading": True,
        "allow_reversing": False,
        "rotate_to_heading_min_angle": 0.5,
        "max_angular_accel": 2.5,
        "max_robot_pose_search_dist": 10.0,
    }

with open(PARAMS_PATH, "w") as f:
    yaml.safe_dump(data, f, sort_keys=False)

print("SUCCESS: Centered-path costmap + Regulated Pure Pursuit (rotate-first) applied.")
