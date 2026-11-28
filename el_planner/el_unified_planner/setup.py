import os
from glob import glob

from setuptools import setup

package_name = 'el_unified_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='EL team',
    maintainer_email='you@example.com',
    description='Unified MPC local planner (corridor + path MPC), replaces state machine + spliner',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'el_unified_planner = el_unified_planner.el_unified_planner_node:main',
        ],
    },
)
