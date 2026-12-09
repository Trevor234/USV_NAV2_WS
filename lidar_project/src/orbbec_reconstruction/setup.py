from setuptools import setup
import os
from glob import glob

package_name = 'orbbec_reconstruction'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name, ['pytest.ini']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*.py')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*.sh')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jkjkzhang',
    maintainer_email='jkjkzhang@todo.todo',
    description='Orbbec Astra Pro Plus RGB-D 3D reconstruction (RTAB-Map + Open3D)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'open3d_fusion = orbbec_reconstruction.open3d_fusion:main',
        ],
    },
)
