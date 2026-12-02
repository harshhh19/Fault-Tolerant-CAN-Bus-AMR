import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_bringup = get_package_share_directory("amr_bringup")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")
    pkg_nav2 = get_package_share_directory("nav2_bringup")

    use_sim = LaunchConfiguration("use_sim")
    can_interface = LaunchConfiguration("can_interface")
    can_timeout_ms = LaunchConfiguration("can_timeout_ms")
    slam = LaunchConfiguration("slam")
    nav = LaunchConfiguration("nav")
    rviz = LaunchConfiguration("rviz")
    headless = LaunchConfiguration("headless")

    controllers_yaml = os.path.join(pkg_bringup, "config", "controllers.yaml")
    ekf_yaml = os.path.join(pkg_bringup, "config", "ekf.yaml")
    twist_mux_yaml = os.path.join(pkg_bringup, "config", "twist_mux.yaml")
    gz_bridge_yaml = os.path.join(pkg_bringup, "config", "gz_bridge.yaml")
    nav2_yaml = os.path.join(pkg_bringup, "config", "nav2_params.yaml")
    rviz_config = os.path.join(pkg_bringup, "config", "amr.rviz")
    world_sdf = os.path.join(pkg_bringup, "worlds", "amr_warehouse.sdf")
    urdf_xacro = os.path.join(pkg_bringup, "urdf", "amr.urdf.xacro")

    robot_description_content = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            urdf_xacro,
            " use_sim:=",
            use_sim,
            " can_interface:=",
            can_interface,
            " can_timeout_ms:=",
            can_timeout_ms,
            " controllers_yaml:=",
            controllers_yaml,
        ]
    )
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    # ---- Robot State Publisher (Sim & Real) ---------------------------------
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": use_sim}],
    )

    # ---- Simulation (Gazebo Harmonic + Bridge + Spawn) ----------------------
    gz_args = [
        "-r ",
        world_sdf,
    ]
    gz_sim_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": gz_args}.items(),
        condition=IfCondition(use_sim),
    )

    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "amr",
            "-x",
            "0.0",
            "-y",
            "0.0",
            "-z",
            "0.1",
        ],
        condition=IfCondition(use_sim),
    )

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        parameters=[{"config_file": gz_bridge_yaml, "use_sim_time": use_sim}],
        condition=IfCondition(use_sim),
    )

    # ---- Real Hardware (ros2_control_node with SocketCanSystemInterface) ---
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[robot_description, controllers_yaml, {"use_sim_time": False}],
        condition=UnlessCondition(use_sim),
    )

    # ---- Controllers (Sim & Real) -------------------------------------------
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    diff_drive_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    delay_diff_drive_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_spawner],
        )
    )

    # ---- Safety, Twist Mux & EKF (Sim & Real) -------------------------------
    twist_mux_node = Node(
        package="twist_mux",
        executable="twist_mux",
        output="screen",
        parameters=[twist_mux_yaml, {"use_sim_time": use_sim}],
        remappings=[("cmd_vel_out", "/diff_drive_controller/cmd_vel")],
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_yaml, {"use_sim_time": use_sim}],
    )

    safety_supervisor_node = Node(
        package="amr_safety",
        executable="safety_supervisor_node",
        name="amr_safety_supervisor",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim,
                "use_sim": use_sim,
                "lidar_timeout_sec": 0.5,
                "odom_timeout_sec": 0.5,
                "can_diag_timeout_sec": 0.5,
                "max_odom_cov_xx": 0.5,
                "wheel_slip_vel_diff_thresh": 0.35,
            }
        ],
    )

    # ---- Optional SLAM Toolbox & Nav2 ---------------------------------------
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("slam_toolbox"),
                "launch",
                "online_async_launch.py",
            )
        ),
        launch_arguments={"use_sim_time": use_sim}.items(),
        condition=IfCondition(slam),
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim,
            "params_file": nav2_yaml,
        }.items(),
        condition=IfCondition(nav),
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": use_sim}],
        condition=IfCondition(rviz),
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim",
                default_value="true",
                description="true: Gazebo Harmonic (gz_ros2_control); false: SocketCAN hardware",
            ),
            DeclareLaunchArgument(
                "can_interface",
                default_value="can0",
                description="SocketCAN interface name when use_sim:=false (e.g. can0 or vcan0)",
            ),
            DeclareLaunchArgument(
                "can_timeout_ms",
                default_value="100",
                description="CAN RX heartbeat timeout (ms) before fault state",
            ),
            DeclareLaunchArgument(
                "slam",
                default_value="false",
                description="Launch slam_toolbox online_async",
            ),
            DeclareLaunchArgument(
                "nav",
                default_value="false",
                description="Launch Nav2 navigation stack",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Launch RViz2 visualization",
            ),
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                description="Reserved for headless sim extensions",
            ),
            robot_state_publisher,
            gz_sim_gui,
            gz_spawn_entity,
            gz_bridge,
            ros2_control_node,
            joint_state_broadcaster_spawner,
            delay_diff_drive_after_jsb,
            twist_mux_node,
            ekf_node,
            safety_supervisor_node,
            slam_launch,
            nav2_launch,
            rviz_node,
        ]
    )
