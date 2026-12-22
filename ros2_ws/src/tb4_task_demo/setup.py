from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'tb4_task_demo'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tran Minh Toan',
    maintainer_email='toan@example.com',
    description='Minimal sequential Nav2 task runner for TurtleBot 4 learning.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'task_runner = tb4_task_demo.task_runner:main',
        ],
    },
)
