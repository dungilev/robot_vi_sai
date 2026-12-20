import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from my_robot.trajectories import get_initial_pose


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('my_robot')
    params_file = os.path.join(pkg_share, 'config', 'params.yaml')

    traj_val = context.perform_substitution(LaunchConfiguration('trajectory'))
    ctrl_val = context.perform_substitution(LaunchConfiguration('controller'))
    pause_val = context.perform_substitution(LaunchConfiguration('pause'))
    gui_val = context.perform_substitution(LaunchConfiguration('gui'))
    rviz_val = context.perform_substitution(LaunchConfiguration('rviz'))

    # Lay toa do khoi tao q0 phu hop voi tung quy dao
    x0, y0, yaw0 = get_initial_pose(traj_val)

    # 1. Khoi dong Gazebo (Pause cho bam Play) + mo kem RViz2 de xem robot va quy dao
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'sim.launch.py')
        ),
        launch_arguments={
            'x': str(x0),
            'y': str(y0),
            'yaw': str(yaw0),
            'pause': pause_val,
            'gui': gui_val,
            'rviz': rviz_val,
        }.items()
    )

    # 2. Node dieu khien bam quy dao
    tracking_node = Node(
        package='my_robot',
        executable='tracking_node.py',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': True,
                'trajectory': str(traj_val),
                'controller': str(ctrl_val),
            }
        ]
    )

    return [sim_launch, tracking_node]


def generate_launch_description():
    traj_arg = DeclareLaunchArgument(
        'trajectory',
        default_value='circle',
        description='Quy dao bam: circle hoac figure8'
    )
    ctrl_arg = DeclareLaunchArgument(
        'controller',
        default_value='linear',
        description='Bo dieu khien: linear, lyapunov, fuzzy'
    )
    pause_arg = DeclareLaunchArgument(
        'pause',
        default_value='true',
        description='Khoi dong Gazebo o che do Pause (cho bam Play)'
    )
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Mo cua so Gazebo GUI'
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Mo kem RViz2 de xem /reference_path va /actual_path'
    )

    return LaunchDescription([
        traj_arg,
        ctrl_arg,
        pause_arg,
        gui_arg,
        rviz_arg,
        OpaqueFunction(function=launch_setup)
    ])
