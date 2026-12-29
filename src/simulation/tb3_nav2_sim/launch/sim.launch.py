"""Launch TurtleBot3 in Gazebo with Nav2 and RViz (set gpu:=true for the GPU stack)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Spawn pose; must match the AMCL initial pose in generate_params.sh.
SPAWN_X, SPAWN_Y = '-2.0', '-0.5'


def generate_launch_description():
    tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')
    tb3_nav = get_package_share_directory('turtlebot3_navigation2')
    nav2_bringup = get_package_share_directory('nav2_bringup')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    mine = get_package_share_directory('tb3_nav2_sim')

    default_params = os.path.join(mine, 'config', 'nav2_params.yaml')
    gpu_params = os.path.join(mine, 'config', 'nav2_params_gpu.yaml')
    if not os.path.exists(default_params):
        raise RuntimeError(
            'config/nav2_params.yaml not found. Run '
            'src/simulation/tb3_nav2_sim/scripts/generate_params.sh first, '
            'then rebuild.')

    world_file = os.path.join(tb3_gazebo, 'worlds', 'turtlebot3_world.world')
    gui_config = os.path.join(mine, 'config', 'gz_gui_minimal.config')
    gz_launch = os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')

    args = [
        DeclareLaunchArgument('model', default_value='burger',
                              description='TurtleBot3 model: burger | waffle'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Show the minimal Gazebo GUI (false = headless)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(nav2_bringup, 'rviz',
                                                         'nav2_default_view.rviz'),
                              description='RViz config file'),
        DeclareLaunchArgument('gpu', default_value='false',
                              description='GPU costmap layer + GPU MPPI (nav2_params_gpu.yaml)'),
        DeclareLaunchArgument('params_file', default_value=PythonExpression([
                                  "'", gpu_params, "' if '", LaunchConfiguration('gpu'),
                                  "'.lower() == 'true' else '", default_params, "'"]),
                              description='Nav2 params file'),
        DeclareLaunchArgument('composition', default_value='False',
                              description='Run Nav2 nodes in a single container'),
    ]

    env = [
        SetEnvironmentVariable('TURTLEBOT3_MODEL', LaunchConfiguration('model')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(tb3_gazebo, 'models')),
    ]

    # Gazebo server (headless).
    gz_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': f'-r -s -v2 {world_file}',
                          'on_exit_shutdown': 'true'}.items())

    # Gazebo GUI (3D view only).
    gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': f'-g -v2 --gui-config {gui_config}'}.items(),
        condition=IfCondition(LaunchConfiguration('gui')))

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo, 'launch', 'robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': 'True'}.items())

    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo, 'launch', 'spawn_turtlebot3.launch.py')),
        launch_arguments={'x_pose': SPAWN_X, 'y_pose': SPAWN_Y}.items())

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': os.path.join(tb3_nav, 'map', 'map.yaml'),
            'params_file': LaunchConfiguration('params_file'),
            'use_sim_time': 'True',
            'use_composition': LaunchConfiguration('composition'),
        }.items())

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription(
        args + env + [gz_server, gz_gui, robot_state_publisher, spawn_robot, nav2, rviz])
