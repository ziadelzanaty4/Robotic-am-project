from glob import glob
from setuptools import setup

setup(
    name='ramzgh_writer_cv', version='0.1.0', packages=['ramzgh_writer_cv'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/ramzgh_writer_cv']),
                ('share/ramzgh_writer_cv', ['package.xml']),
                ('share/ramzgh_writer_cv/launch', glob('launch/*.py')),
                ('share/ramzgh_writer_cv/config', glob('config/*.yaml'))],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['driver = ramzgh_writer_cv.driver:main',
                                      'writer = ramzgh_writer_cv.writer:main',
                                      'cv = ramzgh_writer_cv.cv:main']})
