from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    config = '/home/user/nomad_ws/config'
    params = {
        'calibration_file': config + '/oak_basalt_calib.json',
        'vio_config_file': config + '/basalt_vio_config.json',
        'use_sim_time': False,
    }
    return LaunchDescription([
        ComposableNodeContainer(
            name='basalt_vio_container',
            namespace='basalt',
            package='rclcpp_components',
            executable='component_container',
            output='screen',
            composable_node_descriptions=[
                ComposableNode(
                    package='basalt_ros', plugin='basalt_ros::VIOFrontEndNode',
                    name='vio_frontend', namespace='basalt', parameters=[params],
                    remappings=[('left_image', '/oak/left/image_rect'),
                                ('right_image', '/oak/right/image_rect')],
                ),
                ComposableNode(
                    package='basalt_ros', plugin='basalt_ros::VIOBackEndNode',
                    name='vio_backend', namespace='basalt', parameters=[params],
                    remappings=[('imu', '/oak/imu/data')],
                ),
            ],
        ),
    ])
