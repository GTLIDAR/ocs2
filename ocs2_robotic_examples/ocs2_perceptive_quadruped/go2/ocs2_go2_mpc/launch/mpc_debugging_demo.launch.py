import os
import sys

import launch
import launch_ros.actions
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    ld = launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            "urdfFile",
            default_value=os.path.join(
                get_package_share_directory("go2_description"),
                "urdf/go2_simplified.urdf"
            ),
            description="Absolute path to robot urdf file",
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
        launch_ros.actions.Node(
            package='ocs2_go2_mpc',
            executable='ocs2_go2_mpc_debugging_node',
            output='screen',
            parameters=[
                {
                    'taskFile': launch.substitutions.LaunchConfiguration('taskFile'),
                    'frameFile': launch.substitutions.LaunchConfiguration('frameFile'),
                    'sqpFile': launch.substitutions.LaunchConfiguration('sqpFile'),
                    'urdfFile': launch.substitutions.LaunchConfiguration('urdfFile'),
                }
            ]
        )
    ])


    
    return ld



if __name__ == '__main__':
    generate_launch_description()