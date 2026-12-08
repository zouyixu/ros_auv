import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

sonar_config = os.path.join(
        get_package_share_directory("sensor_pub"), "cfg", "sonar.yaml"
    )
sensor_config = os.path.join(
        get_package_share_directory("sensor_pub"), "cfg", "moos_param.yaml"
    )

def generate_launch_description():
        
    imu_dvl_node = Node(
        package='sensor_pub',
        executable='csv_sensor_pub',
        name='csv_sensor_pub',
        output='screen',
        parameters=[sensor_config]
    )

    oculus_sonar_node = Node(
        package="sensor_pub",
        executable="sonar_sim",
        name="sonar_sim",
        namespace="sonar",
        remappings=[
            ("status", "status"),
            ("ping", "ping"),
            ("temperature", "temperature"),
            ("pressure", "pressure"),
        ],
        output="screen",
        parameters=[sonar_config]
    )

    return LaunchDescription([
        imu_dvl_node,
        oculus_sonar_node
    ])