import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare




def generate_launch_description():


    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_lab = get_package_share_directory('ros_project_scene')
    xacro_file = os.path.join(pkg_lab, 'urdf', 'robot_model.xacro')

    world_path = PathJoinSubstitution([
        FindPackageShare('ros_project_scene'),
        'worlds','simple.world'
    ])

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': [world_path, ' -r'],
        }.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[
            {'use_sim_time': True},
            {'robot_description': Command(['xacro ', LaunchConfiguration('urdf_model')])},
        ]
    )

    rviz = Node(
       package='rviz2',
       executable='rviz2',
       parameters=[{'use_sim_time': True}],
       arguments=['-d', os.path.join(pkg_lab, 'config', 'rviz.rviz')],
    )

    spawn = Node(
        package='ros_gz_sim', 
        executable='create', 
        arguments=[ '-name', 'diff_drive', '-topic', 'robot_description', '-x', '1', '-y', '1', '-z', '0.2'], 
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(pkg_lab, 'config', 'ros_gz_bridge.yaml'),
            'qos_overrides./tf_static.publisher.durability': 'transient_local',
        }],
        output='screen'
    )
    spawn_controller = Node(
        package="controller_manager",
        executable="spawner",
        name=f"spawn_controller_left_wheel_controller",
        arguments=["velocity_controller", "sensor_orientation_controller", "--controller-manager-timeout", "60", "--switch-timeout", "30"],
        output="screen"
    )

    driver = ExecuteProcess(
        cmd=[LaunchConfiguration('driver_python'), '-u', '-m', 'ros_project_scene.drive'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('autonomous')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('autonomous', default_value='false'),
        DeclareLaunchArgument('driver_python', default_value=sys.executable),
        gz_sim,
        DeclareLaunchArgument(
            'urdf_model',
            default_value=xacro_file,
            description='Full path to the Xacro file'
        ),
        bridge,
        spawn,
        robot_state_publisher,
        rviz,
        spawn_controller,
        driver,

    ])
