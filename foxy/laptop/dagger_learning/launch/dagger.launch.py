from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def mode_is(mode, expected):
    return IfCondition(PythonExpression([
        "'", mode, "' == '", expected, "'"
    ]))


def mode_is_recording(mode):
    return IfCondition(PythonExpression([
        "'", mode, "' == 'record' or '", mode, "' == 'both'"
    ]))


VALID_MODES = ("record", "infer", "both")


def check_arguments(context, *args, **kwargs):
    """Stop early with a clear message instead of launching nothing."""
    mode = context.perform_substitution(LaunchConfiguration("mode"))
    checkpoint = context.perform_substitution(LaunchConfiguration("checkpoint"))
    if mode not in VALID_MODES:
        raise RuntimeError("mode must be one of {}, got '{}'".format(
            ", ".join(VALID_MODES), mode))
    if mode in ("infer", "both") and not checkpoint:
        raise RuntimeError("mode:={} needs checkpoint:=/path/to/best_policy.pt".format(mode))
    return []


def session_manager_process(mode, output_dir, serial_port, ready_timeout):
    arguments = dict(
        cmd=[
            "ros2", "run", "dagger_learning", "session_manager.py",
            "--mode", mode,
            "--output-dir", output_dir,
            "--serial-port", serial_port,
            "--ready-timeout", ready_timeout,
        ],
        output="screen",
        condition=mode_is_recording(mode),
    )
    # Stopping takes a while: both recorders drain their queues and the dataset
    # is built. The default 5 s + 5 s would kill the session manager part way
    # through, so allow much more time. Older launch versions may not accept
    # these options; then the defaults stay in place.
    try:
        return ExecuteProcess(
            sigterm_timeout="300", sigkill_timeout="10", **arguments)
    except TypeError:
        return ExecuteProcess(**arguments)


def generate_launch_description():
    mode = LaunchConfiguration("mode")
    checkpoint = LaunchConfiguration("checkpoint")
    output_dir = LaunchConfiguration("output_dir")
    serial_port = LaunchConfiguration("serial_port")
    ready_timeout = LaunchConfiguration("ready_timeout")

    return LaunchDescription([
        DeclareLaunchArgument(
            "mode",
            default_value="record",
            description="record: save data; infer: live inference; both: save and infer"),
        DeclareLaunchArgument(
            "checkpoint",
            default_value="",
            description="Trained best_policy.pt checkpoint required for infer/both"),
        DeclareLaunchArgument(
            "output_dir", default_value="dagger_data",
            description="Root directory for recorded sessions"),
        DeclareLaunchArgument(
            "serial_port", default_value="/dev/ACMSTM32",
            description="STM32 USB serial device used for expert labels"),
        DeclareLaunchArgument(
            "ready_timeout", default_value="30.0",
            description="Seconds to wait for all sensor and STM32 streams"),

        # Must come after the argument declarations so their values exist.
        OpaqueFunction(function=check_arguments),

        # Recording modes use session_manager so the STM32 expert recorder,
        # shared START signal, shutdown, and dataset builder remain coordinated.
        session_manager_process(mode, output_dir, serial_port, ready_timeout),

        # In infer-only mode there is no session manager or writer. The same
        # C++ sensor node receives raw topics and publishes compact policy input.
        Node(
            package="dagger_data_collection",
            executable="dagger_data_collection_node",
            name="dagger_sensor_input",
            output="screen",
            parameters=[{
                "enable_recording": False,
                "enable_inference": True,
            }],
            condition=mode_is(mode, "infer"),
        ),

        Node(
            package="dagger_learning",
            executable="policy_inference_node.py",
            name="dagger_policy_inference",
            output="screen",
            parameters=[{"checkpoint": checkpoint}],
            condition=IfCondition(PythonExpression([
                "'", mode, "' == 'infer' or '", mode, "' == 'both'"
            ])),
        ),
    ])
