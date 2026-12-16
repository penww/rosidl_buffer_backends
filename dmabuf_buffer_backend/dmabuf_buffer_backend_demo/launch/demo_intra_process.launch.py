from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    return LaunchDescription([
        ComposableNodeContainer(
            name='demo_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            arguments=[
                '--executor-type', 'multi-threaded'
            ],
            composable_node_descriptions=[
                ComposableNode(
                    package='dmabuf_buffer_backend_demo',
                    plugin='dmabuf_buffer_backend_demo::DemoPubNode',
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
                ComposableNode(
                    package='dmabuf_buffer_backend_demo',
                    plugin='dmabuf_buffer_backend_demo::DemoSubNode',
                    parameters=[
                        {
                            'acceptable_buffer_backends': 'dmabuf'
                        },
                    ],
                    extra_arguments=[{'use_intra_process_comms': False}],
                ),
            ]
        ),
    ])
