import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("robotpipe_skills")
    default_world = os.path.join(pkg_share, "worlds", "visual_servoing_world.sdf")
    default_yaml = os.path.join(pkg_share, "config", "yolo_visual_servoing_skill.yaml")

    use_gazebo = LaunchConfiguration("use_gazebo")
    skill_yaml = LaunchConfiguration("skill_yaml")

    declare_use_gazebo = DeclareLaunchArgument(
        "use_gazebo",
        default_value="true",
        description="Launch Gazebo Sim and ros_gz_bridge",
    )
    declare_skill_yaml = DeclareLaunchArgument(
        "skill_yaml",
        default_value=default_yaml,
        description="Path to the RobotPipe skill YAML definition",
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"),
                "launch",
                "gz_sim.launch.py",
            )
        ),
        launch_arguments={"gz_args": f"-r {default_world}"}.items(),
        condition=IfCondition(use_gazebo),
    )

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/camera/image_raw@sensor_msgs/msg/Image@gz.msgs.Image",
            "/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist",
        ],
        output="screen",
        condition=IfCondition(use_gazebo),
    )

    visual_servoing_node = Node(
        package="robotpipe_skills",
        executable="visual_servoing_node",
        name="visual_servoing_skill",
        parameters=[
            {
                "skill_yaml_path": skill_yaml,
                "image_topic": "/camera/image_raw",
                "cmd_vel_topic": "/cmd_vel",
                "num_worker_threads": 2,
                "sink_spin_rate_hz": 50.0,
            }
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            declare_use_gazebo,
            declare_skill_yaml,
            gz_sim,
            gz_bridge,
            visual_servoing_node,
        ]
    )
