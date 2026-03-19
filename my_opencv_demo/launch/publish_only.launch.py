from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # LaunchDescriptionにNodeのリストを渡してインスタンスを作成
    return LaunchDescription([
        Node
        (
            package='my_opencv_demo',
            executable='visualizer_node',
            name='floor_visualizer_node',
            output='screen'
        )
    ])