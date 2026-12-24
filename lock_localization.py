import os
import yaml

PARAMS_PATH = os.path.expanduser("~/rover_ws/src/rover_sim/config/nav2_params.yaml")
with open(PARAMS_PATH, "r") as f:
    data = yaml.safe_load(f)

# 1. Force AMCL to trust LiDAR walls over wheel odometry during turns
amcl = data.get("amcl", {}).get("ros__parameters", {})
if amcl:
    amcl["alpha1"] = 0.8          # High rotation-from-rotation noise -> trust LiDAR
    amcl["alpha2"] = 0.8          # High rotation-from-translation noise
    amcl["alpha3"] = 0.4
    amcl["alpha4"] = 0.4
    amcl["update_min_d"] = 0.05
    amcl["update_min_a"] = 0.05
    amcl["min_particles"] = 1000
    amcl["max_particles"] = 3000
    amcl["resample_interval"] = 1
    amcl["laser_model_type"] = "likelihood_field"
    amcl["set_initial_pose"] = True
    amcl["initial_pose"] = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}

# 2. Slow down rotation acceleration so Gazebo wheels don't skid
cs = data.get("controller_server", {}).get("ros__parameters", {})
if cs and "FollowPath" in cs:
    cs["FollowPath"]["desired_linear_vel"] = 0.35
    cs["FollowPath"]["rotate_to_heading_angular_vel"] = 0.5
    cs["FollowPath"]["max_angular_accel"] = 1.0

with open(PARAMS_PATH, "w") as f:
    yaml.safe_dump(data, f, sort_keys=False)

print("SUCCESS: AMCL wall-lock and slip-free turning applied.")
