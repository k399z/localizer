from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # Get the launch file path for slam_toolbox
    slam_toolbox_dir = get_package_share_directory('wheeltec_slam_toolbox')
    slam_launch_file = os.path.join(slam_toolbox_dir, 'launch', 'online_async_launch.py')
    
    return LaunchDescription([
        # Launch SLAM Toolbox first
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(slam_launch_file)
        # ),
        
        # ArUco detector node
        Node(
            package='localizer',
            executable='aruco_detector',
            name='aruco_detector',
            output='screen'
        ),
        
        # TF listener node
        Node(
            package='localizer',
            executable='tf_listener_node',
            name='tf_listener_node',
            output='screen'
        )
    ])
