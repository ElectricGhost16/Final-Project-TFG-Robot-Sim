from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_name = "projecte_final"
    slam_params_path = PathJoinSubstitution(
        [FindPackageShare(package_name), "config", "slam_toolbox.yaml"]
    )
    rviz_config_path = PathJoinSubstitution(
        [FindPackageShare(package_name), "rviz", "slam.rviz"]
    )
    slam_launch_path = PathJoinSubstitution(
        [FindPackageShare("slam_toolbox"), "launch", "online_async_launch.py"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use the Gazebo simulation clock when true",
            ),
            DeclareLaunchArgument(
                "slam_params_file",
                default_value=slam_params_path,
                description="Path to the slam_toolbox parameters file",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=rviz_config_path,
                description="Path to the RViz configuration",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(slam_launch_path),
                launch_arguments={
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "slam_params_file": LaunchConfiguration("slam_params_file"),
                }.items(),
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="slam_rviz",
                arguments=["-d", LaunchConfiguration("rviz_config")],
                output="screen",
                parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
            ),
        ]
    )