import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'lunar_rover_navigation'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='M V Pranav',
    maintainer_email='188042495+MVpranav168@users.noreply.github.com',
    description='SLAM, Nav2, and autonomous exploration for lunar rover',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'frontier_explorer = lunar_rover_navigation.frontier_explorer:main',
        ],
    },
)
