from setuptools import find_packages, setup

package_name = 'vehicle_pose_demo'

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
    maintainer='duyhoang',
    maintainer_email='bihoang0044@gmail.com',
    description='ROS 2 vehicle pose demo using a kinematic bicycle model and TF2.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
    'console_scripts': [
        'vehicle_pose_publisher = vehicle_pose_demo.vehicle_pose_publisher:main',
        'vehicle_pose_subscriber = vehicle_pose_demo.vehicle_pose_subscriber:main', # Cap nhat subscriber
        ],
    },
)
