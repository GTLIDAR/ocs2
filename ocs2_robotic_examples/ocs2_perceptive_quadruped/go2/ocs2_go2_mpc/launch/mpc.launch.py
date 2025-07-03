import os
import sys

import launch
import launch_ros.actions
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    ld = launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            name='robot_name'
        ),
        launch.actions.DeclareLaunchArgument(
            name='config_name',
        ),
        launch.actions.DeclareLaunchArgument(
            name='rviz',
            default_value='true'
        ),
        launch.actions.DeclareLaunchArgument(
            name='target_command',
            default_value=''
        ),
        launch.actions.DeclareLaunchArgument(
            name='description_name',
            default_value='ocs2_go2_description'
        ),
        launch.actions.DeclareLaunchArgument(
            "taskFile",
            default_value=os.path.join(
                get_package_share_directory("go2_interface"),
                "config/task.info"
            ),
            description="Absolute path to task file",
        ),    
        launch.actions.DeclareLaunchArgument(
            "urdfFile",
            default_value=LaunchConfiguration('description_name'),
            description="Absolute path to robot urdf file",
        ),           
        launch.actions.DeclareLaunchArgument(
            "frameFile",
            default_value=os.path.join(
                get_package_share_directory("go2_interface"),
                "config/frame_declaration.info"
            ),
            description="Absolute path to frame file",
        ),        
        launch.actions.DeclareLaunchArgument(
            "sqpFile",
            default_value=os.path.join(
                get_package_share_directory("go2_interface"),
                "config/sqp.info"
            ),
            description="Absolute path to SQP file",
        ),       
        launch.actions.DeclareLaunchArgument(
            "gaitCommandFile",
            default_value=os.path.join(
                get_package_share_directory("go2_interface"),
                "config/gait_go2.info"
            ),
            description="Absolute path to OCS2 gait command file",
        ),         
        launch.actions.IncludeLaunchDescription(
            launch.launch_description_sources.PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory(
                    'ocs2_custom_quadruped_interface'), 'launch/visualization.launch.py')
            ),
            launch_arguments={
                'description_name': LaunchConfiguration('description_name'),
            }.items()
        ),
        launch_ros.actions.Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name='robot_state_publisher',
            output='screen',
            arguments=[LaunchConfiguration("description_name")],
        ),
        launch_ros.actions.Node(
            package='ocs2_go2_mpc',
            executable='ocs2_go2_mpc_mpc_node',
            name='ocs2_go2_mpc_mpc_node',
            prefix="",
            # arguments=[LaunchConfiguration('description_name'), LaunchConfiguration('config_name')],
            output='screen',
            parameters=[
                {
                    'taskFile': LaunchConfiguration('taskFile'),
                    'urdfFile': LaunchConfiguration('urdfFile'),
                    'frameFile': LaunchConfiguration('frameFile'),
                    'sqpFile': LaunchConfiguration('sqpFile'),
                }
            ]
        ),
        launch_ros.actions.Node(
            package='ocs2_go2_mpc',
            executable='ocs2_go2_mpc_dummy_mrt_node',
            name='ocs2_go2_mpc_dummy_mrt_node',
            prefix="gnome-terminal --",
            # arguments=[LaunchConfiguration('description_name'), LaunchConfiguration('config_name')],
            output='screen',
            parameters=[
                {
                    'taskFile': LaunchConfiguration('taskFile'),
                    'urdfFile': LaunchConfiguration('urdfFile'),
                    'frameFile': LaunchConfiguration('frameFile'),
                    'sqpFile': LaunchConfiguration('sqpFile'),
                }
            ]
        ),
        launch_ros.actions.Node(
            package='ocs2_go2_commands',
            executable='gait_command_node',
            name='gait_command_node',
            prefix="gnome-terminal --",
            output='screen',
            parameters=[
                {
                    'gaitCommandFile': launch.substitutions.LaunchConfiguration('gaitCommandFile'),
                }
            ]
        ),
        launch_ros.actions.Node(
            package='ocs2_go2_commands',
            executable='target_command_node',
            name='target_command_node',
            prefix="gnome-terminal --",
            arguments=[LaunchConfiguration('target_command')],
            output='screen'
        ),
        launch_ros.actions.Node(
            package='ocs2_go2_commands',
            executable='motion_command_node',
            name='motion_command_node',
            prefix="gnome-terminal --",
            arguments=['dummy'],
            output='screen'
        ),
    ])
    return ld


if __name__ == '__main__':
    generate_launch_description()
