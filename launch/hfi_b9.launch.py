import launch
import launch_ros.actions


def generate_launch_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='taobotics_imu',
            executable='hfi_b9_node',
            output='screen',
            parameters=[
                {'port': '/dev/ttyUSB0'},
                {'baudrate': 921600},
                {'frame_id': 'imu'}
            ]
        )
    ])