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
    ],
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
	  'simple_node = thesis_nav.simple_node:main',
          # 'state_machine_node = thesis_nav.state_machine_node:main',
          # 'master_autonomy_raspi = thesis_nav.master_autonomy_raspi:main',
          # 'master_autonomy_easynav = thesis_nav.master_autonomy_easynav:main',
          # 'master_autonomy_nav2 = thesis_nav.master_autonomy_nav2:main',
          'actuator_uart_bridge_fixed = thesis_nav.actuator_uart_bridge_fixed:main',
          'motor_uart_bridge_fixed = thesis_nav.motor_uart_bridge_fixed:main',
          'master_autonomy_raspi_corrected_v2 = thesis_nav.master_autonomy_raspi_corrected_v2:main',
          'wastebin_mqtt_bridge = thesis_nav.wastebin_mqtt_bridge:main',
          'motor_ticks_odom = thesis_nav.motor_ticks_odom:main',
          # 'pid_route_node = thesis_nav.pid_route_node:main',
          'coordinate_navigation_node = thesis_nav.coordinate_navigation_node:main',
          'station_master_autonomy = thesis_nav.station_master_autonomy:main',
          'scan_beam_filter = thesis_nav.scan_beam_filter:main',
          'stop_goal_driver = thesis_nav.stop_goal_driver:main',
        ],
    },
)
