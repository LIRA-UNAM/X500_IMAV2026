import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction, ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('takeoff')
    rviz_config_path = os.path.join(pkg_dir, 'rviz', 'x500_config.rviz')

    # MicroXRCEAgent
    micro_ros_agent = ExecuteProcess(
        cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
        output='screen'
    )

    # Terminal externa llamada "orbbec" para la cámara Gemini 330
    orbbec_terminal = ExecuteProcess(
        cmd=[
            'gnome-terminal',
            '--title=orbbec',
            '--',
            'bash',
            '-ic',
            (
                'conda deactivate 2>/dev/null || true; '
                'cd ~/X500_IMAV2026/imav_mission_ws/ && '
                'source install/setup.bash && '
                'source vision_env/bin/activate && '
                'ros2 launch orbbec_camera gemini_330_series.launch.py; '
                'exec bash'
            )
        ],
        output='screen'
    )

    # Node 1: Hardware / Odometría a TF
    node_hardware = Node(
        package='takeoff',
        executable='odom_to_tf',
        name='hw'
    )

    # Node 2: RViz2
    node_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        output='screen'
    )

    # Node 3: Delta
    node_delta = Node(
        package='particle_filter',
        executable='delta',
        name='delta'
    )

    # Node 4: Aruco MCL (paquete vision)
    node_aruco = Node(
        package='vision',
        executable='aruco_mcl',
        name='aruco_mcl',
        output='screen'
    )

    return LaunchDescription([
        micro_ros_agent,
        orbbec_terminal,
        TimerAction(period=7.0, actions=[node_hardware]),
        TimerAction(period=9.0, actions=[node_rviz]),
        TimerAction(period=10.5, actions=[node_delta]),
        TimerAction(period=12.0, actions=[node_aruco])
    ])