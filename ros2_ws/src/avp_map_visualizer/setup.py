
from setuptools import find_packages, setup

package_name = 'avp_map_visualizer'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            'share/' + package_name,
            ['package.xml'],
        ),
        (
            'share/' + package_name + '/hook',
            ['hook/ament_prefix_path.dsv'],
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='duyhoang',
    maintainer_email='bihoang0044@gmail.com',
    description='RViz2 visualization of the AVP map and vehicle',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'map_visualizer = avp_map_visualizer.map_visualizer:main',
            'vehicle_visualizer = avp_map_visualizer.vehicle_visualizer:main',
        ],
    },
)
