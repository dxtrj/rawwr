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

            # More particles for robust re-localization in long corridors
            'min_particles': 1000,
            'max_particles': 5000,

            'laser_model_type': 'likelihood_field',
            'laser_min_range': 0.10,
            'laser_max_range': 12.0,
            'max_beams': 180,  # more beams = better scan matching
            'sigma_hit': 0.2,
            'z_hit': 0.5,
            'z_rand': 0.5,

            # Higher alphas = more motion uncertainty spread for mecanum wheels.
            # Mecanum robots slip sideways on smooth floors so alpha5 is important.
            'alpha1': 0.5,
            'alpha2': 0.5,
            'alpha3': 0.5,
            'alpha4': 0.5,
            'alpha5': 0.3,

            # Update more frequently so AMCL corrects drift sooner
            'update_min_d': 0.05,
            'update_min_a': 0.05,
            'resample_interval': 1,
            'transform_tolerance': 0.5,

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
