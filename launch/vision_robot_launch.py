import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory("vision_robot_sim")
    worlds_dir = os.path.join(pkg_share, "worlds")
    models_dir = os.path.join(pkg_share, "models")

    gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH", value=models_dir)

    gz_launch_file = os.path.join(
        get_package_share_directory("ros_gz_sim"),
        "launch", "gz_sim.launch.py")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch_file),
        launch_arguments={
            "gz_args": os.path.join(worlds_dir, "color_world.sdf") + " -r",
            "on_exit_shutdown": "true",
        }.items(),
    )

    bridge = TimerAction(period=3.0, actions=[Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        output="screen",
        arguments=[
            "/camera/image_raw@sensor_msgs/msg/Image@gz.msgs.Image",
            "/model/vision_robot/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist",
            "/model/vision_robot/odometry@nav_msgs/msg/Odometry@gz.msgs.Odometry",
            "/ultrasonic/range@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan",
        ],
        remappings=[
            ("/model/vision_robot/cmd_vel", "/cmd_vel"),
        ],
    )])

    vision_node = TimerAction(period=5.0, actions=[Node(
        package="vision_robot_sim",
        executable="vision_node",
        name="vision_node",
        output="screen",
        parameters=[{
            "pixel_threshold": 800,
            "camera_topic": "/camera/image_raw",
            "detection_topic": "/color_detection",
            "publish_debug_image": True,
        }],
    )])

    control_node = TimerAction(period=5.0, actions=[Node(
        package="vision_robot_sim",
        executable="control_node",
        name="control_node",
        output="screen",
        parameters=[{
            "forward_speed": 0.3,
            "turn_speed": 0.6,
            "watchdog_timeout": 1.0,
            "cmd_vel_rate": 10.0,
            "detection_topic": "/color_detection",
            "cmd_vel_topic": "/cmd_vel",
            "ultrasonic_topic": "/ultrasonic/range",
            "collision_distance": 0.5,
            "color_act_distance": 1.5,
        }],
    )])

    return LaunchDescription([
        gz_resource_path, gazebo, bridge, vision_node, control_node])
