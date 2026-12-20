import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Gazebo + mapa guardat (map_server + AMCL) + Nav2 + RViz + càmera, tot d'una vegada."""
    pkg = get_package_share_directory("projecte_final")
    use_sim_time = LaunchConfiguration("use_sim_time")

    def include(name, args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, "launch", name)), launch_arguments=args.items())

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("map", default_value=os.path.join(pkg, "maps", "my_map.yaml")),
        DeclareLaunchArgument("aruco", default_value="true"),
        DeclareLaunchArgument("camera_view", default_value="true"),

        include("simulation.launch.py", {"use_sim_time": use_sim_time, "start_rviz": "false"}),
        include("localization.launch.py", {"use_sim_time": use_sim_time, "map": LaunchConfiguration("map"),
                                           "aruco": LaunchConfiguration("aruco")}),
        include("navigation.launch.py", {"use_sim_time": use_sim_time}),

        # Finestra a part: un display Image dins de navigation.rviz fa petar RViz.
        Node(package="rqt_image_view", executable="rqt_image_view", arguments=["/aruco/image"],
             condition=IfCondition(LaunchConfiguration("camera_view"))),
    ])
