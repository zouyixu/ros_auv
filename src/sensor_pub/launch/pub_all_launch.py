import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    sonar_config = os.path.join(
        get_package_share_directory("oculus_ros2"), "cfg", "sonar.yaml"
    )
    moos_config = os.path.join(
        get_package_share_directory("sensor_pub"), "cfg", "moos_param.yaml"
    )
        
    imu_dvl_node = Node(
        package='sensor_pub',
        executable='moos_sensor_pub',
        name='moos_sensor_pub',
        output='screen',
        parameters=[moos_config]
    )

    oculus_sonar_node = Node(
        package="oculus_ros2",
        executable="oculus_sonar_node",
        name="oculus_sonar",
        parameters=[sonar_config],
        namespace="sonar",
        remappings=[
            ("status", "status"),
            ("ping", "ping"),
            ("temperature", "temperature"),
            ("pressure", "pressure"),
        ],
        output="screen",
    )

    return LaunchDescription([
        imu_dvl_node,
        oculus_sonar_node
    ])