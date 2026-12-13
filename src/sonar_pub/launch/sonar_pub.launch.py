import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    ld = LaunchDescription()

    config = os.path.join(
        get_package_share_directory("sonar_pub"), "config", "sonar.yaml"
    )

    sonar_pub_node = Node(
        package="sonar_pub",
        executable="sonar_pub",
        name="sonar_pub",
        parameters=[config],
        output="screen",
    )

    ld.add_action(sonar_pub_node)

    return ld
