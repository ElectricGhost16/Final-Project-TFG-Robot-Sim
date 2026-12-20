from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ros_gz_bridge.actions import RosGzBridge


def generate_launch_description():
    package_name = "projecte_final"
    urdf_path = PathJoinSubstitution(
        [FindPackageShare(package_name), "urdf", "projecte_final.urdf.xacro"]
    )
    bridge_config_path = PathJoinSubstitution(
        [FindPackageShare(package_name), "config", "ros2_gz_bridge.yaml"]
    )
    rviz_config_path = PathJoinSubstitution(
        [FindPackageShare(package_name), "rviz", "projecte_final.rviz"]
    )
    world_path = PathJoinSubstitution(
        [FindPackageShare(package_name), "world", "warehouse.sdf"]
    )
    gz_sim_launch_path = PathJoinSubstitution(
        [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
    )
    gz_spawn_launch_path = PathJoinSubstitution(
        [FindPackageShare("ros_gz_sim"), "launch", "gz_spawn_model.launch.py"]
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable(
                name="GZ_PARTITION",
                value="projecte_final",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("urdf", default_value=urdf_path),
            DeclareLaunchArgument("start_robot_state_publisher", default_value="true"),
            DeclareLaunchArgument(
                "start_rviz",
                default_value="true",
                description="Start the standard robot RViz view",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                condition=IfCondition(LaunchConfiguration("start_robot_state_publisher")),
                output="screen",
                parameters=[
                    {
                        "robot_description": ParameterValue(
                            Command(["xacro ", LaunchConfiguration("urdf")]),
                            value_type=str,
                        ),
                        "use_sim_time": LaunchConfiguration("use_sim_time"),
                        "publish_frequency": 100.0,
                    }
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config_path],
                output="screen",
                condition=IfCondition(LaunchConfiguration("start_rviz")),
                parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
            ),
            Node(
                package=package_name,
                executable="scan_merger",
                name="scan_merger",
                output="screen",
                parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
            ),
            Node(
                package=package_name,
                executable="odometry",
                name="odometry",
                output="screen",
                parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
            ),
            Node(
                package=package_name,
                executable="aruco_detector",
                name="aruco_detector",
                output="screen",
                parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
            ),
            SetEnvironmentVariable(
                name="GZ_SIM_RESOURCE_PATH",
                value=[
                    EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value=""),
                    ":",
                    PathJoinSubstitution([FindPackageShare(package_name), ".."]),
                ],
            ),
            RosGzBridge(
                bridge_name="ros_gz_bridge",
                config_file=bridge_config_path,
                container_name="ros_gz_container",
                create_own_container=True,
                use_composition=True,
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gz_sim_launch_path),
                launch_arguments={
                    "gz_args": ["-r ", world_path]
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gz_spawn_launch_path),
                launch_arguments={
                    # <world name> de warehouse.sdf: el robot es crea a /world/my_world/create.
                    "world": "my_world",
                    "topic": "/robot_description",
                    "entity_name": "projecte_final_robot",
                    # World spawn height to avoid collisions with the ground plane.
                    "z": "0.1",
                }.items(),
            ),
        ]
    )
