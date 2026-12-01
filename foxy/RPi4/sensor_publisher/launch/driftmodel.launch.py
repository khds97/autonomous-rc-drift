from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Starts the vehicle sensor publisher. The pigpio daemon must be running.
    return LaunchDescription([
        Node(
            package='sensor_publisher',
            executable='driftmodel_node',
            name='driftmodel_node',
            output='screen',
            parameters=[{
                'publish_rate_hz': 60.0,
                'speed_window_s': 0.1,
                'motor_counts_per_rev': 6.0,
                'magnets_per_wheel': 8.0,
                'rpm_timeout_s': 0.5,
            }],
        ),
    ])
