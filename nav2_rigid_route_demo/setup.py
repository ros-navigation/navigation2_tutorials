from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'nav2_rigid_route_demo'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'graphs'), glob('graphs/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ola Ghattas',
    maintainer_email='oghattas@hello-robot.com',
    description='Demo package for rigid edge-by-edge route following with nav2',
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'example_rigid_route = nav2_rigid_route_demo.example_rigid_route:main',
        ],
    },
)
