import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_gazebo = get_package_share_directory("inchworm_gazebo")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")

    world_file = os.path.join(pkg_gazebo, "worlds", "truss_zerog.sdf")
    sim_xacro = os.path.join(pkg_gazebo, "urdf", "inchworm_sim.urdf.xacro")

    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run Gazebo Harmonic headless (-s -r) without GUI",
    )
    x_arg = DeclareLaunchArgument("x", default_value="0.0", description="Spawn X (m)")
    y_arg = DeclareLaunchArgument("y", default_value="0.0", description="Spawn Y (m)")
    z_arg = DeclareLaunchArgument("z", default_value="0.0", description="Spawn Z (m)")

    gz_args = PythonExpression(
        [
            "'-s -r -v 2 ' + '",
            world_file,
            "' if '",
            LaunchConfiguration("headless"),
            "' == 'true' else '-r -v 2 ' + '",
            world_file,
            "'",
        ]
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    robot_description = ParameterValue(
        Command(["xacro ", sim_xacro]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            {"robot_description": robot_description, "use_sim_time": True}
        ],
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "inchworm_7dof",
            "-x",
            LaunchConfiguration("x"),
            "-y",
            LaunchConfiguration("y"),
            "-z",
            LaunchConfiguration("z"),
        ],
    )

    # Bridge clock, DetachableJoint attach/detach/state, and 6-axis FT sensors
    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/inchworm/grapple_a/attach@std_msgs/msg/Empty]gz.msgs.Empty",
            "/inchworm/grapple_a/detach@std_msgs/msg/Empty]gz.msgs.Empty",
            "/inchworm/grapple_b/attach@std_msgs/msg/Empty]gz.msgs.Empty",
            "/inchworm/grapple_b/detach@std_msgs/msg/Empty]gz.msgs.Empty",
            "/inchworm/grapple_a/state@std_msgs/msg/String[gz.msgs.StringMsg",
            "/inchworm/grapple_b/state@std_msgs/msg/String[gz.msgs.StringMsg",
            "/inchworm/ft_a@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench",
            "/inchworm/ft_b@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench",
        ],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    joint_trajectory_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_trajectory_controller",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            headless_arg,
            x_arg,
            y_arg,
            z_arg,
            gz_sim,
            robot_state_publisher,
            spawn_robot,
            ros_gz_bridge,
            joint_state_broadcaster_spawner,
            joint_trajectory_controller_spawner,
        ]
    )
