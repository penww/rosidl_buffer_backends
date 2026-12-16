from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='dmabuf_buffer_backend_demo',
            namespace='',
            executable='demo_pub_node',
            name='demo_pub_node',
            ros_arguments=['--log-level', 'info']
        ),
        Node(
            package='dmabuf_buffer_backend_demo',
            namespace='',
            executable='demo_sub_node',
            name='demo_sub_node',
            parameters=[
                {
                    'acceptable_buffer_backends': 'dmabuf'
                },
            ],
            ros_arguments=['--log-level', 'info']
        ),
    ])
