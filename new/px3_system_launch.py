from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Pretty console colors
    color = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")

    # Allow overriding package/executable names at CLI
    arg_px2_pkg = DeclareLaunchArgument("px2_pkg", default_value="px2", description="px2 package")
    arg_px2_exec = DeclareLaunchArgument("px2_exec", default_value="px2", description="px2 executable")

    # WATCH node (separate executable)
    # NOTE: default pkg assumes px_watch_node is built in the same package; override if needed.
    arg_watch_pkg = DeclareLaunchArgument("watch_pkg", default_value="px2", description="px_watch package")
    arg_watch_exec = DeclareLaunchArgument(
        "watch_exec", default_value="px_watch_node", description="px_watch executable"
    )

    # -------- Shared camera argument (WATCH and px2 use same /dev/videoX with handoff) --------
    arg_camera = DeclareLaunchArgument("camera_path", default_value="/dev/video2")

    # -------- WATCH tuning (optional; defaults match px_watch_node.cpp) --------
    arg_watch_w = DeclareLaunchArgument("watch_width", default_value="320")
    arg_watch_h = DeclareLaunchArgument("watch_height", default_value="240")
    arg_watch_f = DeclareLaunchArgument("watch_fps", default_value="2.0")
    arg_diff_th = DeclareLaunchArgument("motion_diff_thresh", default_value="25")
    arg_ratio_th = DeclareLaunchArgument("motion_ratio_thresh", default_value="0.01")
    arg_min_fr = DeclareLaunchArgument("motion_min_frames", default_value="2")

    # -------- px2 (camera + control) arguments --------
    # ABS control only
    arg_lost = DeclareLaunchArgument("lost_max_frames", default_value="15")
    arg_save = DeclareLaunchArgument("save_frames", default_value="false")
    arg_xmax = DeclareLaunchArgument("xmax", default_value="350.0")
    arg_xmin = DeclareLaunchArgument("xmin", default_value="0.0")
    arg_ymax = DeclareLaunchArgument("ymax", default_value="90.0")
    arg_ymin = DeclareLaunchArgument("ymin", default_value="20.0")

    # px2 center params (your existing px2 logic)
    arg_Xcenter_deg = DeclareLaunchArgument(
        "Xcenter_deg", default_value="30.0", description="X center used in px2 logic (deg)"
    )
    arg_Ycenter_deg = DeclareLaunchArgument(
        "Ycenter_deg", default_value="20.0", description="Y center used in px2 logic (deg)"
    )

    # Tracker controls
    arg_thirds = DeclareLaunchArgument(
        "thirds_target_", default_value="center", description="left|center|right|auto"
    )
    arg_prepro_use = DeclareLaunchArgument(
        "preprocess_enable", default_value="true", description="use preprocess"
    )

    # -------- embedded px3(serial) args --------
    arg_serial = DeclareLaunchArgument("serial_port", default_value="/dev/ttyACM0")
    arg_baudrate = DeclareLaunchArgument("baudrate", default_value="115200")

    # -------- px_watch_node: motion detect -> publish /px_wakeup=true --------
    watch_node = Node(
        package=LaunchConfiguration("watch_pkg"),
        executable=LaunchConfiguration("watch_exec"),
        name="px_watch_node",
        output="screen",
        emulate_tty=True,
        parameters=[
            {
                "device_path": LaunchConfiguration("camera_path"),
                "watch_width": ParameterValue(LaunchConfiguration("watch_width"), value_type=int),
                "watch_height": ParameterValue(LaunchConfiguration("watch_height"), value_type=int),
                "watch_fps": ParameterValue(LaunchConfiguration("watch_fps"), value_type=float),
                "motion_diff_thresh": ParameterValue(
                    LaunchConfiguration("motion_diff_thresh"), value_type=int
                ),
                "motion_ratio_thresh": ParameterValue(
                    LaunchConfiguration("motion_ratio_thresh"), value_type=float
                ),
                "motion_min_frames": ParameterValue(
                    LaunchConfiguration("motion_min_frames"), value_type=int
                ),
            }
        ],
    )

    # -------- px2 node: uses /px_wakeup state to open/release camera (exclusive ownership) --------
    px2_node = Node(
        package=LaunchConfiguration("px2_pkg"),
        executable=LaunchConfiguration("px2_exec"),
        name="px2",
        output="screen",
        emulate_tty=True,
        parameters=[
            {
                # px2 camera (opened only when /px_wakeup==true)
                "device_path": LaunchConfiguration("camera_path"),
                "lost_max_frames": ParameterValue(LaunchConfiguration("lost_max_frames"), value_type=int),
                "save_frames": ParameterValue(LaunchConfiguration("save_frames"), value_type=bool),
                "thirds_target_": LaunchConfiguration("thirds_target_"),
                "preprocess_enable": ParameterValue(
                    LaunchConfiguration("preprocess_enable"), value_type=bool
                ),
                "xmax": ParameterValue(LaunchConfiguration("xmax"), value_type=float),
                "xmin": ParameterValue(LaunchConfiguration("xmin"), value_type=float),
                "ymax": ParameterValue(LaunchConfiguration("ymax"), value_type=float),
                "ymin": ParameterValue(LaunchConfiguration("ymin"), value_type=float),
                "Xcenter_deg": ParameterValue(LaunchConfiguration("Xcenter_deg"), value_type=float),
                "Ycenter_deg": ParameterValue(LaunchConfiguration("Ycenter_deg"), value_type=float),

                # embedded px3
                "serial_port": LaunchConfiguration("serial_port"),
                "baudrate": ParameterValue(LaunchConfiguration("baudrate"), value_type=int),
            }
        ],
    )

    return LaunchDescription(
        [
            color,

            # package/executable override
            arg_px2_pkg,
            arg_px2_exec,
            arg_watch_pkg,
            arg_watch_exec,

            # shared camera
            arg_camera,

            # watch params
            arg_watch_w,
            arg_watch_h,
            arg_watch_f,
            arg_diff_th,
            arg_ratio_th,
            arg_min_fr,

            # px2 params
            arg_lost,
            arg_save,
            arg_thirds,
            arg_prepro_use,
            arg_xmax,
            arg_xmin,
            arg_ymax,
            arg_ymin,
            arg_Xcenter_deg,
            arg_Ycenter_deg,

            # embedded px3 params
            arg_serial,
            arg_baudrate,

            # nodes
            watch_node,
            px2_node,
        ]
    )
