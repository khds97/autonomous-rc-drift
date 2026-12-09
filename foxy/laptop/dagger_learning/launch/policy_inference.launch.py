from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "checkpoint",
            description="Absolute path to best_policy.pt from train_policy.py"),
        Node(
            package="dagger_data_collection",
            executable="policy_input_bridge_node",
            name="dagger_policy_input_bridge",
            output="screen",
        ),
        Node(
            package="dagger_learning",
            executable="policy_inference_node.py",
            name="dagger_policy_inference",
            output="screen",
            parameters=[{
                "checkpoint": LaunchConfiguration("checkpoint"),
            }],
        ),
    ])
