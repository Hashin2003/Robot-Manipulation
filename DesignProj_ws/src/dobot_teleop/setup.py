import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'dobot_teleop'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.xml')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'meshes', 'dae'), glob('meshes/dae/*.dae')),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dobot',
    maintainer_email='21784712@student.curtin.edu.au, 21834950@student.curtin.edu.au',
    description='MXEN3005 Design Project',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
    'console_scripts': [
        'keyboard_teleop_node = dobot_teleop.keyboard_teleop_node:main',
        'dobot_control_node = dobot_teleop.dobot_control_node:main',
    ],
},
)
