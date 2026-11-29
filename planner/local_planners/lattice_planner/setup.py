from setuptools import setup
import os
from glob import glob

package_name = 'lattice_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='misys',
    maintainer_email='none@example.com',
    description='Frenet lattice planner with pure-pursuit tracking and Hybrid A* recovery',
    license='MIT',
    entry_points={
        'console_scripts': [
            'lattice_planner = lattice_planner.lattice_planner_node:main',
            'start_pose = lattice_planner.start_pose:main',
        ],
    },
)
