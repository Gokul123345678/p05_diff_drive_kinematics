from glob import glob
from setuptools import setup
package_name = 'p05_diff_drive_kinematics'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Gokul Parthasarathy',
    maintainer_email='your.email@example.com',
    description='Kinematics Lab: Why Robots Get Lost',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'odometry_lab = p05_diff_drive_kinematics.odometry_lab:main',
        ],
    },
)
