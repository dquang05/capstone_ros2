from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'amr_localization'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'LICENSE', 'LICENSE.Apache-2.0', 'NOTICE']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='quangtran',
    maintainer_email='trandanhquang2005@gmail.com',
    description='Sensor fusion (EKF) and localization for Food Delivery AMR',
    license='MIT AND Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [],
    },
)
