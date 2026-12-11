import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    TimerAction,
)
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_name = "articubot_one"
    pkg_share = get_package_share_directory(package_name)

    # Launch arguments
    world_arg = DeclareLaunchArgument(
        "world",
        default_value=os.path.join(pkg_share, "worlds", "empty_world.sdf"),
        description="Gazebo world file",
    )
    world = LaunchConfiguration("world")

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation time",
    )
    use_sim_time = LaunchConfiguration("use_sim_time")

    # Robot description
    robot_description = ParameterValue(
        Command([
            "xacro ",
            os.path.join(pkg_share, "description", "tracked_vehicle.urdf.xacro"),
        ]),
        value_type=str,
    )

    # Robot State Publisher
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": use_sim_time,
        }],
        output="screen",
    )

    # Gazebo Sim, server-only, wrapped in xvfb-run so the sensor plugins still have
    # an X display to render against inside a headless container.
    gazebo = ExecuteProcess(
        cmd=(
            ["env", "-u", "WAYLAND_DISPLAY",
             "-u", "__NV_PRIME_RENDER_OFFLOAD",
             "-u", "__GLX_VENDOR_LIBRARY_NAME",
             "-u", "LIBGL_ALWAYS_SOFTWARE",
             "ign", "gazebo", "-r", "-v", "4", "-s", world]
            if os.environ.get("UGV_USE_DESKTOP_GL") == "1"
            else ["xvfb-run", "-a", "ign", "gazebo", "-r", "-v", "4", "-s", world]
        ),
        output="screen",
    )

    # Spawn robot
    def spawn_robot(context):
        single_story = Path(world.perform(context)).name == "ruined_single_story.sdf"
        x, y = ("-2.25", "-11.0") if single_story else ("0", "-14")
        return [Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-topic", "robot_description",
                "-name", "articubot",
                "-x", x, "-y", y, "-z", "0.15", "-Y", "1.5708",
            ],
            output="screen",
        )]

    # Keep 2D SLAM and Nav2 fed from the central layer of the 3D cloud.
    cloud_to_scan = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="cloud_to_scan",
        remappings=[
            ("cloud_in", "/scan/points"),
            ("scan", "/scan"),
        ],
        parameters=[{
            "use_sim_time": use_sim_time,
            "min_height": -1.12,
            "max_height": -0.55,
            "angle_min": -3.14159,
            "angle_max": 3.14159,
            "angle_increment": 0.0174533,
            "scan_time": 0.25,
            "range_min": 0.15,
            "range_max": 12.0,
        }],
        output="screen",
    )

    # Bridge - connects Gazebo transport topics to ROS 2 topics.
    # `[` is Gazebo -> ROS, `]` is ROS -> Gazebo.
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
            "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
            # SLAM Toolbox and the Nav2 costmaps both feed off /scan.
            "/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
            "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "/chase/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        ],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )

    return LaunchDescription([
        world_arg,
        use_sim_time_arg,
        gazebo,
        rsp,
        cloud_to_scan,
        TimerAction(period=5.0, actions=[OpaqueFunction(function=spawn_robot)]),
        TimerAction(period=7.0, actions=[bridge]),
    ])
