from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    map_file = '/home/thesis/thesis_ws/maps/rplidar_rf2o_hallway_map.yaml'

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'yaml_filename': map_file
        }]
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[{
            'use_sim_time': False,

            'global_frame_id': 'map',
            'odom_frame_id': 'odom',
            'base_frame_id': 'base_link',
            'scan_topic': 'scan',

            'robot_model_type': 'nav2_amcl::OmniMotionModel',

            'min_particles': 500,
            'max_particles': 2000,

            'laser_min_range': 0.10,
            'laser_max_range': 12.0,
            'max_beams': 60,

            'alpha1': 0.2,
            'alpha2': 0.2,
            'alpha3': 0.2,
            'alpha4': 0.2,
            'alpha5': 0.2,

            'update_min_d': 0.10,
            'update_min_a': 0.10,
            'resample_interval': 1,
            'transform_tolerance': 1.0,

            'set_initial_pose': False
        }]
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['map_server', 'amcl']
        }]
    )

    return LaunchDescription([
        map_server,
        amcl,
        lifecycle_manager
    ])
