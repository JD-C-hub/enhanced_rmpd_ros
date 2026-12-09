from setuptools import find_packages, setup

package_name = 'rmpd_testing'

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
    maintainer='Joshua Deckman',
    maintainer_email='jzdeckman@cpp.edu',
    description='Implementation of RMPD and extensions in ROS 2',
    license='Apache 2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'rmpd = rmpd_testing.rmpd_node:main',
            'marker_manager = rmpd_testing.marker_manager:main',
            'test_manager = rmpd_testing.test_manager:main',
            'osm_occupancy_grid = rmpd_testing.osm_occupancy_grid:main'
        ],
    },
)
