# gpu_nav2

GPU-resident local planning for Nav2: a CUDA MPPI controller and local costmap layer,
benchmarked against stock CPU MPPI on TurtleBot3 in Gazebo.

## Setup and run

**Requirements:** Ubuntu 24.04, ROS 2 Jazzy, an NVIDIA GPU and the CUDA toolkit.

From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
src/simulation/tb3_nav2_sim/scripts/generate_params.sh
colcon build --symlink-install
source install/setup.bash
```

Launch the simulation, then send a goal with **Nav2 Goal** in RViz:

```bash
ros2 launch tb3_nav2_sim sim.launch.py gpu:=true   # GPU stack
ros2 launch tb3_nav2_sim sim.launch.py             # stock CPU stack
```

## Architecture

![Architecture](resources/gpu_nav2_architecture.png)

## Benchmark

Each run drives the goals A to E twice. Both controllers use a 56-step horizon.

```bash
src/benchmark/nav2_controller_benchmark/scripts/run_baseline.sh --loops 2 --time-steps 56
```

![Goal sequence](resources/path_overlay.png)

| Rollouts | CPU rate | GPU rate | CPU load (CPU / GPU stack) |
|---:|---:|---:|---:|
| 2,000 | 20 Hz | 20 Hz | 22% / 13% |
| 20,000 | 20 Hz | 20 Hz | 142% / 14% |
| 30,000 | 14.3 Hz | 20 Hz | 156% / 16% |
| 100,000 | 4.2 Hz | 20 Hz | 156% / 16% |

CPU load is for `controller_server`, as a percentage of one core.

| | |
|---|---|
| ![Control frequency](resources/compare/mppi_control_frequency.png) | ![CPU load](resources/compare/mppi_cpu_load.png) |
| ![Missed deadlines](resources/compare/mppi_late_cycles.png) | ![Mission time](resources/compare/mppi_mission_time.png) |

The two controllers use different cost functions, so mission times reflect behaviour as well as speed.

## Standalone kernel tests

Measured on an RTX 4050 Laptop GPU, outside ROS. The prototype code is not included in this repository.

| Kernel | CPU | CUDA |
|---|---:|---:|
| Costmap, 60×60 ([CPU](resources/cpu/metrics.txt), [GPU](resources/gpu/metrics.txt)) | 1.42 ms (1 thread) | 0.030 ms |
| MPPI, 1536×40 ([CPU](resources/cpu/mppi_metrics.txt), [GPU](resources/gpu/mppi_metrics.txt)) | 2.74 ms (16 threads) | 0.051 ms |

![Costmap comparison](resources/compare/costmap_comparison.png)
![Trajectory comparison](resources/compare/mppi_trajectory_comparison.png)

## More

- [Workspace layout](src/README.md)
- [GPU plugins](src/local/README.md)
- [Simulation options](src/simulation/tb3_nav2_sim/README.md)
- [Benchmark options](src/benchmark/nav2_controller_benchmark/README.md)