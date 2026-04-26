import os
from glob import glob
from setuptools import setup

package_name = 'nav2_depth_anything'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'torch', 'opencv-python', 'numpy'],
    zip_safe=True,
    maintainer='Chandan Sheikder',
    maintainer_email='chandan@bit.edu.cn',
    description='Depth Anything V2 integration with Nav2 Costmaps',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'depth_node = nav2_depth_anything.depth_node:main'
        ],
    },
)
