import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    sonar_config = os.path.join(
        get_package_share_directory("sensor_pub"), "config", "sonar.yaml"
    )
    moos_config = os.path.join(
        get_package_share_directory("sensor_pub"), "config", "moos_param.yaml"
    )
        
    imu_dvl_node = Node(
        package='sensor_pub',
        executable='moos_sensor_pub',
        name='moos_sensor_pub',
        output='screen',
        parameters=[moos_config]
    )

    oculus_sonar_node = Node(
        package="sonar_pub",
        executable="sonar_pub",
        name="sonar_pub",
        parameters=[sonar_config],
        output="screen",
    )

    return LaunchDescription([
        imu_dvl_node,
        oculus_sonar_node
    ])