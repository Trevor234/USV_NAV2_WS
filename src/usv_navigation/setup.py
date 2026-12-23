from setuptools import setup
import os
from glob import glob

package_name = 'usv_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name, ['pytest.ini']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config'), glob('config/*.geojson')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jkjkzhang',
    maintainer_email='jkjkzhang@todo.todo',
    description='USV shore maps, dynamic obstacle forecasts and waterline filtering support',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dynamic_obstacle_tracker = usv_navigation.dynamic_obstacle_tracker:main',
            'heading_to_imu = usv_navigation.heading_to_imu:main',
            'shore_map_node = usv_navigation.shore_map:main',
            'fresh_forecast = usv_navigation.fresh_forecast:main',
        ],
    },
)
