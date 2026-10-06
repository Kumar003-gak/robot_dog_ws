import math
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import TimerAction
import xacro
import yaml

def generate_launch_description():
    pkg_name = 'robot_description'
    pkg_share = get_package_share_directory(pkg_name)

    # 1. PARSE XACRO
    xacro_file = os.path.join(pkg_share, 'urdf', 'robot.xacro')
    robot_description_config = xacro.process_file(xacro_file)
    robot_description = {'robot_description': robot_description_config.toxml()}

    # 2. ROBOT STATE PUBLISHER
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': True}]
    )

    # 3. START GAZEBO FORTRESS
    world_file = os.path.join(pkg_share, 'worlds', 'empty_world.world')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        # Was '-r empty.sdf' (Gazebo's built-in world, no physics tuning
        # possible). Switched to this package's own world file so the
        # <physics> block (DART pgs solver) actually takes effect.
        launch_arguments={'gz_args': f'-r {world_file}'}.items()
    )

    # 4. SPAWN ROBOT IN GAZEBO
    # Spawn with the feet just above the ground in the home pose (joints
    # start there via initial_value): tallest hip height (planar FK of the
    # home hip/knee angles) + toe sphere radius (macro.xacro toe_radius)
    # + 1 cm clearance.
    with open(os.path.join(pkg_share, 'config', 'robot_geometry.yaml')) as f:
        g = yaml.safe_load(f)['cpg_walk_node']['ros__parameters']
    hip_height = max(
        g['l_upper'] * math.cos(-g[f'home_hip_{e}'])
        + g['l_lower'] * math.cos(g[f'home_knee_{e}'] + g[f'home_hip_{e}'])
        for e in ('front', 'rear'))
    spawn_z = hip_height + 0.020 + 0.010

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-string', robot_description_config.toxml(),
            '-name', 'robot',
            '-allow_renaming', 'true',
            '-z', str(spawn_z)
        ],
        output='screen'
    )

    # 5. LOAD CONTROLLERS
    # Delayed: gz_ros2_control doesn't fetch robot_description from
    # robot_state_publisher (and activate the hardware interface) until
    # after spawn_entity completes, so spawning these immediately races
    # it and fails with "Failed to configure controller".
    load_joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    load_leg_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["leg_controller", "--controller-manager", "/controller_manager"],
    )

    # Gait node: sim clock so the gait stays in step with physics when
    # Gazebo runs slower than real time. It publishes nothing until
    # leg_controller subscribes, so it can start with the controllers.
    # gait:=false starts everything but the gait node, e.g. to run cpg_walk.py
    # by hand with parameter overrides while tuning.
    cpg_walk = Node(
        package=pkg_name,
        executable='cpg_walk.py',
        output='screen',
        condition=IfCondition(LaunchConfiguration('gait')),
        parameters=[os.path.join(pkg_share, 'config', 'robot_geometry.yaml'), {'use_sim_time': True}]
    )

    delayed_controllers = TimerAction(
        period=12.0,
        actions=[load_joint_state_broadcaster, load_leg_controller, cpg_walk]
    )

    rviz_config_file = os.path.join(pkg_share, 'rviz', 'robot.rviz')

    # 6. START RVIZ2 WITH CONFIG
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file]
     )

    # 7. BRIDGE GROUND-TRUTH ODOMETRY (Gazebo -> ROS 2) for gait tuning/verification
    # and /clock: without it every use_sim_time node sees time frozen at 0
    # (timers never fire, TF stamped 0).
    odom_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/model/robot/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                   '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                   '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU'],  # mpu6050_imu, 250 Hz
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument('gait', default_value='true', description='start cpg_walk.py'),
        node_robot_state_publisher,
        gazebo,
        spawn_entity,
        delayed_controllers,
        rviz_node,
        odom_bridge
    ])
