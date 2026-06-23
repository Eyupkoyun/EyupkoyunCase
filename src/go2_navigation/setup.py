from glob import glob
from setuptools import find_packages, setup

package_name = 'go2_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='eyup',
    maintainer_email='creyupkoyun0@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'goal_controller = go2_navigation.goal_controller:main',
            'waypoint_navigator = go2_navigation.waypoint_navigator:main',
            'obstacle_avoider = go2_navigation.obstacle_avoider:main',
            'demo_sequence = go2_navigation.demo_sequence:main',
        ],
    },
)
