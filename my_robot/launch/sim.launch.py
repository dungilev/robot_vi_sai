import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_share = get_package_share_directory('my_robot')
    gazebo_ros_pkg = get_package_share_directory('gazebo_ros')
    gazebo_params_file = os.path.join(pkg_share, 'config', 'gazebo_params.yaml')
    default_world = os.path.join(pkg_share, 'worlds', 'empty_robot.world')
    nav_rviz_config = os.path.join(pkg_share, 'rviz', 'nav.rviz')

    # Khai bao cac tham so toa do spawn ban dau, world, trang thai pause va RViz
    x_arg = DeclareLaunchArgument('x', default_value='0.0', description='Toa do x ban dau')
    y_arg = DeclareLaunchArgument('y', default_value='0.0', description='Toa do y ban dau')
    z_arg = DeclareLaunchArgument('z', default_value='0.05', description='Toa do z ban dau')
    yaw_arg = DeclareLaunchArgument('yaw', default_value='0.0', description='Goc huong yaw ban dau (rad)')
    pause_arg = DeclareLaunchArgument('pause', default_value='true', description='Khoi dong Gazebo o che do Pause (cho bam Play)')
    gui_arg = DeclareLaunchArgument('gui', default_value='true', description='Mo cua so Gazebo GUI')
    world_arg = DeclareLaunchArgument('world', default_value=default_world, description='Duong dan file world SDF cho Gazebo')
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true', description='Mo kem RViz2 de xem Path va TF')

    x_val = LaunchConfiguration('x')
    y_val = LaunchConfiguration('y')
    z_val = LaunchConfiguration('z')
    yaw_val = LaunchConfiguration('yaw')
    pause_val = LaunchConfiguration('pause')
    gui_val = LaunchConfiguration('gui')
    world_val = LaunchConfiguration('world')
    rviz_val = LaunchConfiguration('rviz')

    # 1. Xu ly file mo hinh URDF
    xacro_file = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    # 2. Node phat mo hinh robot len ROS
    node_rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}]
    )

    # 3. Mo Gazebo voi file cau hinh /clock 300 Hz va trang thai Pause mac dinh
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_pkg, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'pause': pause_val,
            'gui': gui_val,
            'world': world_val,
            'params_file': gazebo_params_file,
        }.items()
    )

    # 4. Tha robot vao vi tri chi dinh trong Gazebo
    spawn_robot = TimerAction(
        period=2.0,
        actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                output='screen',
                arguments=[
                    '-topic', 'robot_description',
                    '-entity', 'my_robot',
                    '-x', x_val,
                    '-y', y_val,
                    '-z', z_val,
                    '-Y', yaw_val
                ]
            )
        ]
    )

    # 5. RViz2 tuy chon (rviz:=true)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', nav_rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz_val),
    )

    return LaunchDescription([
        x_arg,
        y_arg,
        z_arg,
        yaw_arg,
        pause_arg,
        gui_arg,
        world_arg,
        rviz_arg,
        node_rsp,
        gazebo,
        spawn_robot,
        rviz_node,
    ])
