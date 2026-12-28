from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('p05_diff_drive_kinematics')
    return LaunchDescription([
        Node(package='p05_diff_drive_kinematics', executable='odometry_lab', output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', [share, '/rviz/demo.rviz']]),
    ])
