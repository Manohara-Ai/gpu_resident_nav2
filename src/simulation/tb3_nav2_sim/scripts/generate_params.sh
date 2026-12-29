#!/usr/bin/env bash
# Generate CPU and GPU Nav2 parameter files from the stock Jazzy nav2_bringup parameters.

set -euo pipefail

SRC="$(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/params/nav2_params.yaml"
CFG="$(cd "$(dirname "$0")/.." && pwd)/config"
DST="$CFG/nav2_params.yaml"
DST_GPU="$CFG/nav2_params_gpu.yaml"

cp "$SRC" "$DST"

python3 - "$DST" "$DST_GPU" << 'PY'
import copy, sys, yaml
path, gpu_path = sys.argv[1], sys.argv[2]
with open(path) as f:
    cfg = yaml.safe_load(f)

amcl = cfg['amcl']['ros__parameters']
amcl['set_initial_pose'] = True
amcl['always_reset_initial_pose'] = True
amcl['initial_pose'] = {'x': -2.0, 'y': -0.5, 'z': 0.0, 'yaw': 0.0}

# Velocity chain: controller -> smoother -> collision monitor -> bridge
for node in ('controller_server', 'velocity_smoother', 'collision_monitor',
             'behavior_server', 'docking_server'):
    if node in cfg:
        cfg[node]['ros__parameters']['enable_stamped_cmd_vel'] = True
    else:
        print('warning: no section for', node)

# TurtleBot3 Burger footprint.
for cm in ('local_costmap', 'global_costmap'):
    try:
        cfg[cm][cm]['ros__parameters']['robot_radius'] = 0.105
    except KeyError:
        print('warning: could not set robot_radius for', cm)

with open(path, 'w') as f:
    yaml.safe_dump(cfg, f, sort_keys=False)
print('Wrote', path)

# GPU variant: replaces only the controller and local costmap layers.
gpu = copy.deepcopy(cfg)
gpu['controller_server']['ros__parameters']['FollowPath'] = {
    'plugin': 'gpu_mppi_controller::GpuMPPI',
    # Names shared with nav2_mppi_controller.
    'batch_size': 1536,
    'time_steps': 40,
    'model_dt': 0.05,                  # = 1 / controller_frequency (warm start shifts 1 step/cycle)
    'vx_max': 0.5,
    'wz_max': 1.2,
    'transform_tolerance': 0.1,
    # GPU MPPI cost and sampling.
    'min_v': 0.0,
    'sigma_v': 0.35,
    'sigma_w': 0.65,
    'lambda': 4.0,
    'smooth_window': 3,
    'w_goal_dist': 45.0,
    'w_goal_angle': 8.0,
    'w_costmap': 1.5,
    'w_collision': 10000.0,
    'w_dv': 0.2,
    'w_dw': 0.2,
    'seed': 42,
    # Nav2 integration.
    'lookahead_dist': 1.0,
    'rotate_to_goal_heading': True,
    'rotate_max_wz': 1.0,
    'rotate_gain': 2.0,
    'publish_trajectory': True,
}
lc = gpu['local_costmap']['local_costmap']['ros__parameters']
lc['plugins'] = ['gpu_layer']
lc['gpu_layer'] = {
    'plugin': 'gpu_costmap::GpuCostmapLayer',
    'scan_topic': '/scan',
    'inflation_radius': 0.0,     # lethal + inscribed band only
    'cost_scaling_factor': 3.0,
    'robot_radius': -1.0,        # <0: footprint's inscribed radius (robot_radius 0.105)
    'mirror_to_cpu': True,       # keep costmap_raw / RViz / behaviors working
    'max_scan_age': 0.5,
    'transform_tolerance': 0.3,
}
with open(gpu_path, 'w') as f:
    yaml.safe_dump(gpu, f, sort_keys=False)
print('Wrote', gpu_path)
PY

echo "Rebuild tb3_nav2_sim (or use --symlink-install) so the installed copies match."
