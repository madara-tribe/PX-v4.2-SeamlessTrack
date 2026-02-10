from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Pretty console colors
    color = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")

    # Allow overriding package/executable names at CLI
    arg_px2_pkg  = DeclareLaunchArgument("px2_pkg",  default_value="px2", description="px2 package")
    arg_px2_exec = DeclareLaunchArgument("px2_exec", default_value="px2", description="px2 executable")

    # -------- px2 (camera + control) arguments --------
    arg_camera   = DeclareLaunchArgument("camera_path", default_value="/dev/video2")

    # ABS control only
    arg_lost     = DeclareLaunchArgument("lost_max_frames", default_value="15")
    arg_save     = DeclareLaunchArgument("save_frames",     default_value="false")
    arg_xmax     = DeclareLaunchArgument("xmax", default_value="350.0")
    arg_xmin     = DeclareLaunchArgument("xmin", default_value="0.0")
    arg_ymax     = DeclareLaunchArgument("ymax", default_value="90.0")
    arg_ymin     = DeclareLaunchArgument("ymin", default_value="20.0")

    # px2 center params (your existing px2 logic)
    arg_Xcenter_deg = DeclareLaunchArgument("Xcenter_deg", default_value="30.0", description="X center used in px2 logic (deg)")
    arg_Ycenter_deg = DeclareLaunchArgument("Ycenter_deg", default_value="20.0", description="Y center used in px2 logic (deg)")

    # Tracker controls
    arg_thirds      = DeclareLaunchArgument("thirds_target_",       default_value="center", description="left|center|right|auto")
    arg_prepro_use  = DeclareLaunchArgument("preprocess_enable",    default_value="true",   description="use preprocess")

    # -------- px3(serial) args moved into px2 params (because px3 is embedded) --------
    arg_serial   = DeclareLaunchArgument("serial_port", default_value="/dev/ttyACM0")
    arg_baudrate = DeclareLaunchArgument("baudrate",    default_value="115200")

    # -------- px2 node: includes embedded px3 (servo) node inside same process --------
    px2_node = Node(
        package=LaunchConfiguration("px2_pkg"),
        executable=LaunchConfiguration("px2_exec"),
        name="px2",
        output="screen",
        emulate_tty=True,
        parameters=[{
            # px2
            "device_path":     LaunchConfiguration("camera_path"),
            "lost_max_frames": ParameterValue(LaunchConfiguration("lost_max_frames"), value_type=int),
            "save_frames":     ParameterValue(LaunchConfiguration("save_frames"),     value_type=bool),
            "thirds_target_":  LaunchConfiguration("thirds_target_"),
            "preprocess_enable": ParameterValue(LaunchConfiguration("preprocess_enable"), value_type=bool),
            "xmax": ParameterValue(LaunchConfiguration("xmax"), value_type=float),
            "xmin": ParameterValue(LaunchConfiguration("xmin"), value_type=float),
            "ymax": ParameterValue(LaunchConfiguration("ymax"), value_type=float),
            "ymin": ParameterValue(LaunchConfiguration("ymin"), value_type=float),
            "Xcenter_deg": ParameterValue(LaunchConfiguration("Xcenter_deg"), value_type=float),
            "Ycenter_deg": ParameterValue(LaunchConfiguration("Ycenter_deg"), value_type=float),

            # embedded px3 (moved here)
            "serial_port": LaunchConfiguration("serial_port"),
            "baudrate":    ParameterValue(LaunchConfiguration("baudrate"), value_type=int),
        }]
    )

    return LaunchDescription([
        color,

        # arg declarations (px2 only)
        arg_px2_pkg, arg_px2_exec,

        # px2 args
        arg_camera, arg_lost, arg_save, arg_thirds, arg_prepro_use,
        arg_xmax, arg_xmin, arg_ymax, arg_ymin,
        arg_Xcenter_deg, arg_Ycenter_deg,

        # embedded px3 args (now part of px2)
        arg_serial, arg_baudrate,

        # node
        px2_node,
    ])
