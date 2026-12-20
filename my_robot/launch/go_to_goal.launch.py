import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('my_robot')
    params_file = os.path.join(pkg_share, 'config', 'params.yaml')

    mode_arg = DeclareLaunchArgument('mode', default_value='pose', description='Che do: pose hoac position')
    goal_x_arg = DeclareLaunchArgument('goal_x', default_value='3.0', description='Toa do x dich')
    goal_y_arg = DeclareLaunchArgument('goal_y', default_value='2.0', description='Toa do y dich')
    goal_phi_arg = DeclareLaunchArgument('goal_phi', default_value='0.0', description='Goc huong phi dich (rad)')
    pause_arg = DeclareLaunchArgument('pause', default_value='true', description='Khoi dong Gazebo o che do Pause (cho bam Play)')
    gui_arg = DeclareLaunchArgument('gui', default_value='true', description='Mo cua so Gazebo GUI')
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true', description='Mo kem RViz2 (xem Path & chon 2D Goal Pose gui /goal_pose)')

    mode_val = LaunchConfiguration('mode')
    goal_x_val = LaunchConfiguration('goal_x')
    goal_y_val = LaunchConfiguration('goal_y')
    goal_phi_val = LaunchConfiguration('goal_phi')
    pause_val = LaunchConfiguration('pause')
    gui_val = LaunchConfiguration('gui')
    rviz_val = LaunchConfiguration('rviz')

    # Khoi dong Gazebo (Pause cho Play) + mo kem RViz2
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'sim.launch.py')
        ),
        launch_arguments={
            'x': '0.0',
            'y': '0.0',
            'yaw': '1.570796',
            'pause': pause_val,
            'gui': gui_val,
            'rviz': rviz_val,
        }.items()
    )

    # Node Go-to-Goal (nap params.yaml + ghi de tham so CLI)
    go_to_goal_node = Node(
        package='my_robot',
        executable='go_to_goal_node.py',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': True,
                'mode': ParameterValue(mode_val, value_type=str),
                'goal_x': ParameterValue(goal_x_val, value_type=float),
                'goal_y': ParameterValue(goal_y_val, value_type=float),
                'goal_phi': ParameterValue(goal_phi_val, value_type=float),
            }
        ]
    )

    return LaunchDescription([
        mode_arg,
        goal_x_arg,
        goal_y_arg,
        goal_phi_arg,
        pause_arg,
        gui_arg,
        rviz_arg,
        sim_launch,
        go_to_goal_node
    ])
