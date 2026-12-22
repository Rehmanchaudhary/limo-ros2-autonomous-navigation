import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'limo_navigation'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'),
         glob('worlds/*.world')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Abdul Rehman',
    maintainer_email='rehmanchaudhary1975@gmail.com',
    description='SLAM, Nav2 navigation and waypoint patrol for the LIMO.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'waypoint_patrol = limo_navigation.waypoint_patrol:main',
            'safety_monitor = limo_navigation.safety_monitor:main',
        ],
    },
)
