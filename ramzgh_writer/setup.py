from glob import glob
from setuptools import setup

setup(
    name='ramzgh_writer', version='0.1.0', packages=['ramzgh_writer'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/ramzgh_writer']),
                ('share/ramzgh_writer', ['package.xml']),
                ('share/ramzgh_writer/launch', glob('launch/*.py')),
                ('share/ramzgh_writer/config', glob('config/*.yaml'))],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['driver = ramzgh_writer.driver:main',
                                      'writer = ramzgh_writer.writer:main']})
