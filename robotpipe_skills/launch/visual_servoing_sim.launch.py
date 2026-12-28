"""Visual servoing in Gazebo: the robot drives up to the red cylinder.

ros2 launch robotpipe_skills visual_servoing_sim.launch.py [headless:=true]
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = os.path.join(
        get_package_share_directory("robotpipe_skills"), "worlds", "visual_servoing_world.sdf"
    )
    use_gazebo = LaunchConfiguration("use_gazebo")

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            # Resolved only when used: use_gazebo:=false does not need ros_gz_sim
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={
            "gz_args": [
                IfElseSubstitution(
                    LaunchConfiguration("headless"), "-r -s --headless-rendering ", "-r "
                ),
                world,
            ],
            "on_exit_shutdown": "true",
        }.items(),
        condition=IfCondition(use_gazebo),
    )

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",  # Gazebo -> ROS
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",  # ROS -> Gazebo
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        ],
        output="screen",
        condition=IfCondition(use_gazebo),
    )

    # The skill gives up after 10 s without images, and Gazebo can take longer to start
    wait_for_camera = ExecuteProcess(
        cmd=[
            "ros2", "topic", "echo", "--once", "--field", "header",
            "--qos-reliability", "best_effort",
            "/camera/image_raw", "sensor_msgs/msg/Image",
        ],
        name="wait_for_camera",
        output="log",
    )
    skill = Node(
        package="robotpipe",
        executable="robotpipe_skill_runner",
        name="visual_servoing_skill",
        parameters=[
            {
                "skill_yaml_path": LaunchConfiguration("skill_yaml"),
                # Images carry the time of the simulation
                "use_sim_time": ParameterValue(use_gazebo, value_type=bool),
            }
        ],
        output="screen",
    )

    def start_skill(event, context):
        return skill if event.returncode == 0 and not context.is_shutdown else None

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_gazebo",
                default_value="true",
                description="Launch Gazebo Sim and ros_gz_bridge",
            ),
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                description="Run Gazebo without a window",
            ),
            DeclareLaunchArgument(
                "skill_yaml",
                default_value="robotpipe_skills/visual_servoing",
                description="Skill to run: <package>/<skill> or path to a skill.yaml",
            ),
            gz_sim,
            gz_bridge,
            LogInfo(msg="Waiting for images on /camera/image_raw..."),
            RegisterEventHandler(OnProcessExit(target_action=wait_for_camera, on_exit=start_skill)),
            wait_for_camera,
        ]
    )
