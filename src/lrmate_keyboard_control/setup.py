from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'lrmate_keyboard_control'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Keyboard control for FANUC LR Mate robot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'keyboard_control = lrmate_keyboard_control.keyboard_control:main',
            'camera_control = lrmate_keyboard_control.camera_control:main',
        ],
    },
)
