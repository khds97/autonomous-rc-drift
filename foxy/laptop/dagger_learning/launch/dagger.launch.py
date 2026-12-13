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

# Full STM32 DAC range defaults; every bound remains configurable as a launch argument.
BRIDGE_LIMITS = (
    ("steer_min_v", "0.0", "lowest allowed steering voltage (V)"),
    ("steer_max_v", "3.3", "highest allowed steering voltage (V)"),
    ("throttle_min_v", "0.0", "lowest allowed throttle voltage (V)"),
    ("throttle_max_v", "3.3", "highest allowed throttle voltage (V)"),
    ("max_steer_step_v", "0.0", "largest steering change per command, 0 = no limit"),
    ("max_throttle_step_v", "0.0", "largest throttle change per command, 0 = no limit"),
    ("max_input_age_s", "0.2", "maximum camera-frame-to-bridge age in seconds"),
)


def bridge_limit_pieces(prefix):
    """prefix + name:=value for each bridge limit; float() makes '2' arrive as 2.0."""
    return [
        [prefix + name + ":=", PythonExpression(["float('", LaunchConfiguration(name), "')"])]
        for name, _, _ in BRIDGE_LIMITS
    ]


def check_arguments(context, *args, **kwargs):
    """Stop early with a clear message instead of launching nothing."""
    mode = context.perform_substitution(LaunchConfiguration("mode"))
    checkpoint = context.perform_substitution(LaunchConfiguration("checkpoint"))
    if mode not in VALID_MODES:
        raise RuntimeError("mode must be one of {}, got '{}'".format(
            ", ".join(VALID_MODES), mode))
    if mode in ("infer", "both") and not checkpoint:
        raise RuntimeError("mode:={} needs checkpoint:=/path/to/best_policy.pt".format(mode))
    drive = context.perform_substitution(LaunchConfiguration("drive"))
    if drive not in ("true", "false"):
        raise RuntimeError("drive must be true or false, got '{}'".format(drive))
    if drive == "true" and mode == "record":
        raise RuntimeError("drive:=true needs mode:=infer or mode:=both so a policy is running")
    bridge_values = {}
    for name, _, _ in BRIDGE_LIMITS:
        value = context.perform_substitution(LaunchConfiguration(name))
        try:
            bridge_values[name] = float(value)
        except ValueError:
            raise RuntimeError("{} must be a number, got '{}'".format(name, value))
    if drive == "true":
        if bridge_values["max_input_age_s"] <= 0.0:
            raise RuntimeError("max_input_age_s must be positive when drive:=true")
        for axis in ("steer", "throttle"):
            low = bridge_values[axis + "_min_v"]
            high = bridge_values[axis + "_max_v"]
            if not (0.0 <= low < high <= 3.3):
                raise RuntimeError(
                    "drive:=true requires calibrated {}_min_v and {}_max_v "
                    "with 0 <= min < max <= 3.3 V".format(axis, axis))
    return []


def session_manager_process(mode, output_dir, serial_port, ready_timeout, drive):
    command = [
        "ros2", "run", "dagger_learning", "session_manager.py",
        "--mode", mode,
        "--output-dir", output_dir,
        "--serial-port", serial_port,
        "--ready-timeout", ready_timeout,
    ]
    if drive:
        command.append("--drive")
        command.extend(bridge_limit_pieces("--bridge-param="))
    arguments = dict(
        cmd=command,
        output="screen",
        # One variant runs without --drive, the other with it.
        condition=IfCondition(PythonExpression([
            "('", mode, "' == 'record' or '", mode, "' == 'both') and '",
            LaunchConfiguration("drive"), "' == '", "true" if drive else "false", "'"
        ])),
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


def telemetry_bridge_process(mode, serial_port):
    """Infer-only driving: a telemetry-only rc_interface owns the STM32 port."""
    command = [
        "ros2", "run", "rc_interface", "interface_node.py",
        "--ros-args",
        "-p", "record:=false",
        "-p", "enable_policy_output:=true",
        "-p", ["serial_port:=", serial_port],
    ]
    for piece in bridge_limit_pieces(""):
        command.extend(["-p", piece])
    return ExecuteProcess(
        cmd=command,
        output="screen",
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'infer' and '", LaunchConfiguration("drive"), "' == 'true'"
        ])),
    )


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
            default_value="/home/ubuntu/ros2_ws/dagger_data/session_20261213_022549_108597/models/bc_with_tire_pwm/best_policy.pt",
            description="Default trained best_policy.pt path; override with checkpoint:=/path/to/best_policy.pt"),
        DeclareLaunchArgument(
            "output_dir", default_value="dagger_data",
            description="Root directory for recorded sessions"),
        DeclareLaunchArgument(
            "serial_port", default_value="/dev/ACMSTM32",
            description="STM32 USB serial device used for expert labels"),
        DeclareLaunchArgument(
            "ready_timeout", default_value="30.0",
            description="Seconds to wait for all sensor and STM32 streams"),
        DeclareLaunchArgument(
            "drive", default_value="false",
            description="true: send policy actions to the STM32 while it reports laptop "
                        "mode (mode:=infer or mode:=both). Default false never drives."),

    ] + [
        DeclareLaunchArgument(name, default_value=default, description=text)
        for name, default, text in BRIDGE_LIMITS
    ] + [
        # Must come after the argument declarations so their values exist.
        OpaqueFunction(function=check_arguments),

        # Recording modes use session_manager so the STM32 expert recorder,
        # shared START signal, shutdown, and dataset builder remain coordinated.
        session_manager_process(mode, output_dir, serial_port, ready_timeout, False),
        session_manager_process(mode, output_dir, serial_port, ready_timeout, True),

        # Infer-only driving has no session manager, so a telemetry-only
        # rc_interface owns the serial port and forwards the policy action.
        telemetry_bridge_process(mode, serial_port),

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
