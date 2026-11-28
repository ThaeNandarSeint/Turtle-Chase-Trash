from setuptools import find_packages, setup

package_name = 'turtle_patrol'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # Marker file so ROS 2 tools (ros2 pkg list, ros2 run) can find the package.
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='turtle_patrol developer',
    maintainer_email='you@example.com',
    description='Turtlesim patrol + trash chasing nodes.',
    license='Apache-2.0',
    # Tells `colcon test` to run the test/ folder with pytest.
    extras_require={'test': ['pytest']},
    entry_points={
        # Each entry becomes an executable: `ros2 run turtle_patrol <name>`.
        'console_scripts': [
            'trash_spawner = turtle_patrol.trash_spawner:main',
            'patrol_controller = turtle_patrol.patrol_controller:main',
        ],
    },
)
