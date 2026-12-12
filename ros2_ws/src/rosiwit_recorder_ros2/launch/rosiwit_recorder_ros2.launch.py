from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rosiwit_recorder_ros2',
            executable='rosiwit_recorder_node',
            name='rosiwit_recorder',
            output='screen',
            parameters=[{
                'output_dir': '~/bags',
                'bag_prefix': 'scan',
                'topics': [],
                'video_topics': [],
                'image_topics': [],
                'image_encoder': 'mpph264enc',
                'image_bitrate_kbps': 4000,
                'image_gop': 30,
                'image_fps': 30,
                'exclude_topics': ['/rosout', '/parameter_events'],
                'compression': 'zstd',
                'compression_level': -1,
                'chunk_size': 1048576,
                'max_bag_size': 2147483648,
                'max_bag_duration': 0.0,
                'autostart': False,
            }],
        ),
    ])
