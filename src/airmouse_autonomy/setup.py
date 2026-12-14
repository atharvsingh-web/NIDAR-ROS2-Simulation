import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'airmouse_autonomy'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Team GarudDrishti',
    maintainer_email='pilot@airmouse.dev',
    description='Autonomous indoor drone survivor detection and 2D mapping simulation',
    license='MIT',
    entry_points={
        'console_scripts': [
            'arena_simulator = airmouse_autonomy.arena_simulator:main',
            'mission_manager = airmouse_autonomy.mission_manager:main',
            'survivor_detector = airmouse_autonomy.survivor_detector:main',
        ],
    },
)