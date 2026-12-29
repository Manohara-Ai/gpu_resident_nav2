# GPU local planning for Nav2

- `gpu_costmap`: costmap layer (`gpu_costmap::GpuCostmapLayer`) that marks and inflates scans in CUDA.
- `gpu_mppi_controller`: MPPI controller (`gpu_mppi_controller::GpuMPPI`).

Both run inside `controller_server`, so the controller reads the costmap on the GPU without copying it.

    /scan -> GpuCostmapLayer (5 Hz)  : mark -> jump flood -> inflate -> triple buffer
    plan  -> GpuMPPI (20 Hz)         : rollouts -> weights -> update -> (v, w)

Without the GPU layer, GpuMPPI uploads the CPU costmap each cycle.

## Build and run
From the workspace root:

    source /opt/ros/jazzy/setup.bash
    src/simulation/tb3_nav2_sim/scripts/generate_params.sh
    colcon build --symlink-install
    source install/setup.bash
    ros2 launch tb3_nav2_sim sim.launch.py gpu:=true

If CUDA isn't found, set `CUDAToolkit_ROOT`. To build for another GPU, add
`--cmake-args -DCMAKE_CUDA_ARCHITECTURES=87` (Orin) or `86` (RTX 30xx).

## Debug topics
Under `/controller_server/gpu_mppi/`:

- `trajectory`: nominal rollout
- `carrot`: goal point given to MPPI
- `samples`: sampled rollouts (needs `FollowPath.viz_samples > 0`)

## Differences from stock Nav2
- The GPU layer uses only the newest scan (no persistence or raytrace clearing). Use it as the only local costmap layer.
- MPPI tracks a carrot point on the plan (no path-follow critics) and rotates in place to the goal heading.
- Scans must cover 360°.
