from setuptools import setup
from glob import glob
import os

package_name = 'tb3_reactive_nav_py'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Reactive navigation without Nav2: Bug1 and TangentBug',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bug1 = tb3_reactive_nav_py.bug1_node:main',
            'tangent_bug = tb3_reactive_nav_py.tangent_bug_node:main',
        ],
    },
)
