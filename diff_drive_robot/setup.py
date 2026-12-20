from setuptools import find_packages, setup
from glob import glob

package_name = 'diff_drive_robot'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='Simple differential-drive robot: URDF, RViz2 and Arduino control',
    license='MIT',
    entry_points={
        'console_scripts': [
            'controller = diff_drive_robot.controller:main',
        ],
    },
)
