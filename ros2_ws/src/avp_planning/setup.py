from glob import glob
from setuptools import find_packages, setup

package_name = 'avp_planning'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(
        exclude=['test', 'test.*']
    ),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            'share/' + package_name,
            ['package.xml', 'LICENSE'],
        ),
        (
            'share/' + package_name + '/config',
            glob('config/*.yaml'),
        ),
        (
            'share/' + package_name + '/launch',
            glob('launch/*.launch.py'),
        ),
        (
            'share/' + package_name + '/rviz',
            glob('rviz/*.rviz'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='duyhoang',
    maintainer_email='bihoang0044@gmail.com',
    description=(
        'ROS 2 integration layer for '
        'Automated Valet Parking planning.'
    ),
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'map_visualization_node = '
            'avp_planning.nodes.map_visualization_node:main',
            'vehicle_visualization_node = avp_planning.nodes.vehicle_visualization_node:main',
            'mission_node = avp_planning.nodes.mission_node:main',
            'planning_visualization_node = avp_planning.nodes.planning_visualization_node:main',
            'continuous_playback_node = avp_planning.nodes.continuous_playback_node:main',
        ],
    },
)
