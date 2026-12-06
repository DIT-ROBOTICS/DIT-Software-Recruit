from glob import glob

from setuptools import setup

package_name = 'fleet_coordinator'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*_launch.py')),
        ('share/' + package_name + '/params', glob('params/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Fleet coordinator for the DIT fleet exam.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'coordinator = fleet_coordinator.coordinator:main',
        ],
    },
)
