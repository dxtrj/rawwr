from setuptools import find_packages, setup

package_name = 'thesis_nav'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/frame_routes.yaml']),
    ],
    package_data={
        'thesis_nav': ['*.yaml'],
    },
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='thesis',
    maintainer_email='thesis@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
          # Current A* frame-stop navigation stack.
          'motor_uart_bridge_fixed = thesis_nav.motor_uart_bridge_fixed:main',
          'motor_ticks_odom = thesis_nav.motor_ticks_odom:main',
          'astar_frame_navigator = thesis_nav.astar_frame_navigator:main',

          'actuator_uart_bridge_fixed = thesis_nav.actuator_uart_bridge_fixed:main',
          'mission_node = thesis_nav.mission_node:main',
          'apriltag_node = thesis_nav.apriltag_node:main',
          'apriltag_approach_node = thesis_nav.apriltag_approach_node:main',
          # 'actuator_uart_bridge_fixed = thesis_nav.actuator_uart_bridge_fixed:main',
          # 'wastebin_mqtt_bridge = thesis_nav.wastebin_mqtt_bridge:main',
          # 'scan_beam_filter = thesis_nav.scan_beam_filter:main',
          # 'rviz_goal_saver = thesis_nav.rviz_goal_saver:main',
          # 'obstacle_cmd_vel_guard = thesis_nav.obstacle_cmd_vel_guard:main',
          # 'lidar_virtual_bumper_guard = thesis_nav.lidar_virtual_bumper_guard:main',
          'hybrid_lidar_bumper_guard = thesis_nav.hybrid_lidar_bumper_guard:main',
          'slam_wander = thesis_nav.slam_wander:main',
          # 'wall_distance_debug = thesis_nav.wall_distance_debug:main',

          # Old route/PID/master-autonomy nodes were moved to
          # src/thesis_nav/not_used_for_astar to keep this package focused.
        ],
    },
)
