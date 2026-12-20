import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory('my_robot')

    pause_arg = DeclareLaunchArgument(
        'pause',
        default_value='false',
        description='Mac dinh chay ngay Gazebo de lai thu bang ban phim'
    )
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Mo cua so Gazebo GUI'
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Mo kem RViz2 de quan sat TF, /odom va banh xe quay'
    )

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'sim.launch.py')
        ),
        launch_arguments={
            'pause': LaunchConfiguration('pause'),
            'gui': LaunchConfiguration('gui'),
            'rviz': LaunchConfiguration('rviz'),
        }.items()
    )

    hint = LogInfo(
        msg='\n>>> Mo mot terminal moi va chay lenh sau de lai thu robot:\n'
            '    ros2 run teleop_twist_keyboard teleop_twist_keyboard\n'
    )

    return LaunchDescription([
        pause_arg,
        gui_arg,
        rviz_arg,
        sim_launch,
        hint,
    ])

