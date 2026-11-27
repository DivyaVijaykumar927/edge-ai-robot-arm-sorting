
import os

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    urdf_file = os.path.join(
        os.path.expanduser('~'),
        'colour_sorting_robot',
        'ros2_ws',
        'src',
        'colour_sorting_description',
        'urdf',
        'robot_arm.urdf'
    )

    with open(urdf_file, 'r') as file:
        robot_description = file.read()

    return LaunchDescription([

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description
            }]
        ),

        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher',
            arguments=[urdf_file],
            output='screen'
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz',
            output='screen'
        )

    ])
from launch import LaunchService

if __name__ == '__main__':
    launch_service = LaunchService()
    launch_service.include_launch_description(
        generate_launch_description()
    )
    launch_service.run()
