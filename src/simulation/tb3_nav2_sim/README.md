# tb3_nav2_sim

TurtleBot3 in Gazebo (`turtlebot3_world`, ROS 2 Jazzy) with Nav2 and RViz.

## Run
From the workspace root:

    source /opt/ros/jazzy/setup.bash
    src/simulation/tb3_nav2_sim/scripts/generate_params.sh
    colcon build --symlink-install
    source install/setup.bash
    ros2 launch tb3_nav2_sim sim.launch.py

| Argument | Default | Meaning |
|---|---|---|
| `gpu` | `false` | use the GPU parameters |
| `model` | `burger` | TurtleBot3 model (`waffle` needs `robot_radius` of about 0.22) |
| `gui` | `true` | Gazebo window |
| `rviz` | `true` | start RViz |
| `params_file` | follows `gpu` | Nav2 parameter file (overrides `gpu`) |
| `composition` | `False` | run Nav2 in one container (off to measure controller CPU) |

`generate_params.sh` makes Nav2 publish `TwistStamped`, which the TurtleBot3 bridge requires.
Without it the robot doesn't move.
