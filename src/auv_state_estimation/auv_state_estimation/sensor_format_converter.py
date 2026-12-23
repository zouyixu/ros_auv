import math

import numpy as np


def rotate_vector(v):
    """
    原始 IMU 坐标系 -> ROS REP-103

    R = [[1, 0,  0],
         [0, 0, -1],
         [0, 1,  0]]
    """
    return [
        v[0],
        -v[2],
        v[1]
    ]


def convert_imu_axis(angular_velocity, linear_acceleration):

    return (
        rotate_vector(angular_velocity),
        rotate_vector(linear_acceleration)
    )




def wrap_angle(angle):
    """归一化到 [-pi, pi)"""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi

def convert_imu_orientation(angles):
    """输入 [roll, pitch, yaw]，返回仅修正 yaw 后的角度数组"""
    roll, pitch, yaw = angles

    yaw_new = wrap_angle(np.pi / 2.0 - yaw)

    return [roll, pitch, yaw_new]


def rectify_dvl(velocity):
    """交换速度 x/y 分量，输入输出均为长度为 3 的数组"""
    return [
        velocity[1],
        velocity[0],
        velocity[2]
    ]