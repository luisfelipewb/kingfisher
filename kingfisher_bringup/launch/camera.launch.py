from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ns = LaunchConfiguration('robot_ns')
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='kingfisher'),
        DeclareLaunchArgument('jpeg_quality', default_value='60'),
        Node(
            package='gscam', executable='gscam_node', name='camera_driver',
            namespace=ns, output='screen',
            parameters=[{
                'gscam_config': [
                    'dc1394src ! video/x-bayer,format=gbrg,width=1280,height=960,framerate=15/4 '
                    '! bayer2rgb ! videoconvert ! jpegenc quality=',
                    LaunchConfiguration('jpeg_quality'),
                ],
                'camera_info_url': 'package://kingfisher_bringup/config/camera_1280x960.yaml',
                'image_encoding': 'jpeg',
                'camera_name': 'camera',
                'frame_id': [ns, '/camera_link_optical'],
            }],
            # As the sim's camera_sensor (kingfisher_sensors_gazebo.xacro, bridged by vrx_gz)
            remappings=[
                ('camera/image_raw/compressed',
                 'sensors/cameras/camera_sensor/image_raw/compressed'),
                ('camera/camera_info', 'sensors/cameras/camera_sensor/camera_info'),
            ],
        ),
    ])
