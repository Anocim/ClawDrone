"""Setuptools configuration for f550_bringup."""

from glob import glob

from setuptools import find_packages, setup


setup(
    name='f550_bringup',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/f550_bringup']),
        ('share/f550_bringup', ['package.xml', 'README.md']),
        ('share/f550_bringup/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ClawDrone maintainers',
    maintainer_email='mapy7772004@gmail.com',
    description='Parameterized launch configuration for the ClawDrone F550.',
    license='Apache-2.0',
    tests_require=['pytest'],
)
