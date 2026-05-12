import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Get URDF via xacro
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare("experiment_pkg"), "urdf", "diff_bot.urdf.xacro"]
            ),
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    # Launch Arguments
    controller_config_arg = DeclareLaunchArgument(
        "controller_config",
        default_value="low_omega.yaml",
        description="Controller configuration file to use (low_omega.yaml or high_omega.yaml)",
    )

    controller_config_file = PathJoinSubstitution(
        [
            FindPackageShare("experiment_pkg"),
            "config",
            LaunchConfiguration("controller_config"),
        ]
    )

    # Gazebo Sim
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])]
        ),
        launch_arguments={"gz_args": "-r empty.sdf"}.items(),
    )

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )

    # Spawn Robot
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", "diff_bot",
            "-topic", "robot_description",
            "-z", "0.1",
        ],
        output="screen",
    )

    # Controller Manager (ROS 2 Control) - Gazebo loads the plugin, but we need to spawn controllers
    # The controller manager is running inside Gazebo via the plugin.
    
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller", "--controller-manager", "/controller_manager", "--param-file", controller_config_file],
    )

    # Bridge
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        ],
        output="screen",
    )

    # RViz
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("experiment_pkg"), "rviz", "diff_bot.rviz"]
    )
    
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
    )

    # Velocity Command Publisher
    # Publish constant velocity for 10 seconds
    # linear.x = 0.5, angular.z = 0.0
    # We use a simple bash loop or a python script. ExecuteProcess is easiest for a quick hack.
    # But we want it to start after the controller is active.
    
    vel_cmd = ExecuteProcess(
        cmd=[
            "ros2", "topic", "pub", "/diff_drive_controller/cmd_vel_unstamped", 
            "geometry_msgs/msg/Twist", 
            "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}",
            "-r", "10"
        ],
        output="screen"
    )
    
    # Delay velocity command until controller is ready? 
    # We can just let it run. The controller might miss the first few, but that's fine for this demo.
    # Better: Register event handler to start it after diff_drive_controller_spawner exits (it exits after spawning).
    
    delayed_vel_cmd = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=diff_drive_controller_spawner,
            on_exit=[vel_cmd],
        )
    )

    return LaunchDescription(
        [
            controller_config_arg,
            gazebo,
            robot_state_publisher_node,
            spawn_robot,
            joint_state_broadcaster_spawner,
            diff_drive_controller_spawner,
            bridge,
            rviz_node,
            delayed_vel_cmd,
        ]
    )
