from glob import glob

from setuptools import setup

package_name = 'turtle_patrol_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[],  # no Python modules, only launch + config files
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Install launch and config files into share/<pkg>/ so that
        # `ros2 launch` and get_package_share_directory() can find them.
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='turtle_patrol developer',
    maintainer_email='you@example.com',
    description='Launch + config for turtle_patrol.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
)
