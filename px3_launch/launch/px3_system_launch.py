from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    # Pretty console colors
    color = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")

    # Allow overriding package/executable names at CLI
    arg_px2_pkg  = DeclareLaunchArgument("px2_pkg",  default_value="px2",    description="px2 package")
    arg_px2_exec = DeclareLaunchArgument("px2_exec", default_value="px2",    description="px2 executable")
    arg_px3_pkg  = DeclareLaunchArgument("px3_pkg",  default_value="hw_px3", description="px3 package")
    arg_px3_exec = DeclareLaunchArgument("px3_exec", default_value="hw_px3", description="px3 executable")

    # -------- px2 (camera + control) arguments --------
    arg_camera   = DeclareLaunchArgument("camera_path",     default_value="/dev/video2")

    # ABS control only
    arg_lost     = DeclareLaunchArgument("lost_max_frames", default_value="15")
    arg_save     = DeclareLaunchArgument("save_frames",     default_value="false")
    arg_xmax     = DeclareLaunchArgument("xmax",     default_value="350.0")
    arg_xmin     = DeclareLaunchArgument("xmin",     default_value="0.0")
    arg_ymax     = DeclareLaunchArgument("ymax",     default_value="90.0")
    arg_ymin     = DeclareLaunchArgument("ymin",     default_value="20.0")

    arg_Xcenter_deg2   = DeclareLaunchArgument("Xcenter_deg2",         default_value="90.0",  description="X Servo center (deg) at px2")
    arg_Ycenter_deg2   = DeclareLaunchArgument("Ycenter_deg2",         default_value="60.0",  description="Y Servo center (deg) at px2")
   
    # Tracker controls
    arg_thirds   = DeclareLaunchArgument("thirds_target_",       default_value="center", description="left|center|right|auto")
    arg_prepro_use  = DeclareLaunchArgument("preprocess_enable", default_value="true",   description="use preproccess")

    # -------- px3 (serial) arguments --------
    arg_serial   = DeclareLaunchArgument("serial_port",     default_value="/dev/ttyACM0")
    arg_center_deg   = DeclareLaunchArgument("center_deg",         default_value="90.0",  description="X Servo center (deg) at px3")
    arg_Xcenter_deg   = DeclareLaunchArgument("Xcenter_deg",         default_value="90.0",  description="X Servo center (deg) at px3")
    arg_Ycenter_deg   = DeclareLaunchArgument("Ycenter_deg",         default_value="60.0",  description="Y Servo center (deg) at px3")
    
    # -------- px3 node: opens serial, writes 90°, publishes px3_ready (latched) --------
    px3_node = Node(
        package=LaunchConfiguration("px3_pkg"),
        executable=LaunchConfiguration("px3_exec"),
        name="px3",
        output="screen",
        emulate_tty=True,
        parameters=[{
            "serial_port":     LaunchConfiguration("serial_port"),
            "Xcenter_deg":      ParameterValue(LaunchConfiguration("Xcenter_deg"), value_type=float),
            "Ycenter_deg":      ParameterValue(LaunchConfiguration("Ycenter_deg"), value_type=float),
        }]
    )

    # -------- px2 node: waits for px3_ready, then DETECT → (optional) TRACK --------
    px2_node = TimerAction(
        period=1.0,  # give px3 a moment to publish px3_ready (latched)
        actions=[Node(
            package=LaunchConfiguration("px2_pkg"),
            executable=LaunchConfiguration("px2_exec"),
            name="px2",
            output="screen",
            emulate_tty=True,
            parameters=[{
                "device_path":     LaunchConfiguration("camera_path"),
                "lost_max_frames": ParameterValue(LaunchConfiguration("lost_max_frames"), value_type=int),
                "save_frames":     ParameterValue(LaunchConfiguration("save_frames"),     value_type=bool),
                "thirds_target_":       LaunchConfiguration("thirds_target_"),
                "preprocess_enable": ParameterValue(LaunchConfiguration("preprocess_enable"), value_type=bool),
                "xmax": ParameterValue(LaunchConfiguration("xmax"), value_type=float),
                "xmin": ParameterValue(LaunchConfiguration("xmin"), value_type=float),
                "ymax": ParameterValue(LaunchConfiguration("ymax"), value_type=float),
                "ymin": ParameterValue(LaunchConfiguration("ymin"), value_type=float),
                "Xcenter_deg2": ParameterValue(LaunchConfiguration("Xcenter_deg2"), value_type=float),
                "Ycenter_deg2": ParameterValue(LaunchConfiguration("Ycenter_deg2"), value_type=float),
            }]
        )]
    )

    return LaunchDescription([
        color,
        # arg declarations
        arg_px2_pkg, arg_px2_exec, arg_px3_pkg, arg_px3_exec,
        
        # px2 args
        arg_camera, arg_lost, arg_save, arg_thirds, arg_prepro_use,
        arg_xmax, arg_xmin, arg_Xcenter_deg2, arg_Ycenter_deg2,
        arg_ymax, arg_ymin,


        # px3 args
        arg_serial, arg_Xcenter_deg, arg_Ycenter_deg,
       
        # nodes
        px3_node, px2_node
    ])
