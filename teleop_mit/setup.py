import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'teleop_mit'

setup(
    name=package_name,
    version='0.0.0',
    packages=['UR'] + find_packages(where='src/telemoma'),
    package_dir={
        'UR': 'src/UR',
        'telemoma': 'src/telemoma/telemoma',
    },
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Teleoperation controller for UR5e',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'main_ur = UR.main_UR:main',
        ],
    },
)
