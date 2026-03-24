from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    color = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")

    arg_px2_pkg = DeclareLaunchArgument("px2_pkg", default_value="px2")
    arg_px2_exec = DeclareLaunchArgument("px2_exec", default_value="px2")

    arg_watch_pkg = DeclareLaunchArgument("watch_pkg", default_value="px2")
    arg_watch_exec = DeclareLaunchArgument("watch_exec", default_value="px_watch_node")

    arg_camera = DeclareLaunchArgument("camera_path", default_value="/dev/video2")

    arg_watch_w = DeclareLaunchArgument("watch_width", default_value="320")
    arg_watch_h = DeclareLaunchArgument("watch_height", default_value="240")
    arg_watch_f = DeclareLaunchArgument("watch_fps", default_value="2.0")
    arg_diff_th = DeclareLaunchArgument("motion_diff_thresh", default_value="25")
    arg_ratio_th = DeclareLaunchArgument("motion_ratio_thresh", default_value="0.01")
    arg_min_fr = DeclareLaunchArgument("motion_min_frames", default_value="2")

    arg_lost = DeclareLaunchArgument("lost_max_frames", default_value="15")
    arg_save = DeclareLaunchArgument("save_frames", default_value="false")

    arg_xmax = DeclareLaunchArgument("xmax", default_value="350.0")
    arg_xmin = DeclareLaunchArgument("xmin", default_value="0.0")
    arg_ymax = DeclareLaunchArgument("ymax", default_value="90.0")
    arg_ymin = DeclareLaunchArgument("ymin", default_value="20.0")

    arg_x_center_deg = DeclareLaunchArgument("x_center_deg", default_value="30.0")
    arg_y_center_deg = DeclareLaunchArgument("y_center_deg", default_value="20.0")

    arg_thirds = DeclareLaunchArgument("thirds_target", default_value="center")
    arg_prepro_use = DeclareLaunchArgument("preprocess_enable", default_value="true")

    arg_serial = DeclareLaunchArgument("serial_port", default_value="/dev/ttyACM0")
    arg_baudrate = DeclareLaunchArgument("baudrate", default_value="115200")

    camera_node = Node(
        package="camera_publisher_cpp",
        executable="camera_pub",
        name="camera_publisher",
        output="screen",
        parameters=[{"device_path": LaunchConfiguration("camera_path")}],
    )

    px2_node = Node(
        package=LaunchConfiguration("px2_pkg"),
        executable=LaunchConfiguration("px2_exec"),
        name="px2",
        output="screen",
        emulate_tty=True,
        parameters=[
            {
                # px2
                "lost_max_frames": ParameterValue(
                    LaunchConfiguration("lost_max_frames"), value_type=int
                ),
                "save_frames": ParameterValue(
                    LaunchConfiguration("save_frames"), value_type=bool
                ),
                "thirds_target": LaunchConfiguration("thirds_target"),
                "preprocess_enable": ParameterValue(
                    LaunchConfiguration("preprocess_enable"), value_type=bool
                ),
                "xmax": ParameterValue(LaunchConfiguration("xmax"), value_type=float),
                "xmin": ParameterValue(LaunchConfiguration("xmin"), value_type=float),
                "ymax": ParameterValue(LaunchConfiguration("ymax"), value_type=float),
                "ymin": ParameterValue(LaunchConfiguration("ymin"), value_type=float),
                "x_center_deg": ParameterValue(
                    LaunchConfiguration("x_center_deg"), value_type=float
                ),
                "y_center_deg": ParameterValue(
                    LaunchConfiguration("y_center_deg"), value_type=float
                ),
                # embedded px3
                "serial_port": LaunchConfiguration("serial_port"),
                "baudrate": ParameterValue(
                    LaunchConfiguration("baudrate"), value_type=int
                ),
                # watch
                "watch_width": ParameterValue(
                    LaunchConfiguration("watch_width"), value_type=int
                ),
                "watch_height": ParameterValue(
                    LaunchConfiguration("watch_height"), value_type=int
                ),
                "watch_fps": ParameterValue(
                    LaunchConfiguration("watch_fps"), value_type=float
                ),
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

    return LaunchDescription(
        [
            color,
            arg_px2_pkg,
            arg_px2_exec,
            arg_watch_pkg,
            arg_watch_exec,
            arg_camera,
            arg_watch_w,
            arg_watch_h,
            arg_watch_f,
            arg_diff_th,
            arg_ratio_th,
            arg_min_fr,
            arg_lost,
            arg_save,
            arg_thirds,
            arg_prepro_use,
            arg_xmax,
            arg_xmin,
            arg_ymax,
            arg_ymin,
            arg_x_center_deg,
            arg_y_center_deg,
            arg_serial,
            arg_baudrate,
            px2_node,
            camera_node,
        ]
    )
