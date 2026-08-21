"""kinematic_ackermann_mpc_node 데모 실행.

vehicle_* 파라미터는 docs/차량 재원 값.txt (SoT) 를 그대로 --params-file 로 로드한다.
이 노드만을 위한 별도 yaml 로 값을 복제하지 않는다 (원본 파일 주석 참조).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    default_params_file = os.path.join(
        get_package_share_directory("kinematic_ackermann_mpc"),
        "config",
        "vehicle_params.yaml",
    )

    return LaunchDescription([
        Node(
            package="kinematic_ackermann_mpc",
            executable="kinematic_ackermann_mpc_node",
            name="kinematic_ackermann_mpc_node",
            output="screen",
            parameters=[default_params_file],
        ),
    ])
