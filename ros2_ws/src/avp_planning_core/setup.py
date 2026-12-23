from setuptools import find_packages, setup

package_name = 'avp_planning_core'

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
    ],
    install_requires=['setuptools', 'PyYAML', 'Shapely'],
    zip_safe=True,
    maintainer='duyhoang',
    maintainer_email='bihoang0044@gmail.com',
    description=(
        'ROS-independent planning algorithms and data models '
        'for Automated Valet Parking.'
    ),
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [],
    },
)
