from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'sentry_sensors'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RoboVigor Algorithm Team',
    maintainer_email='captain@robovigor.org',
    description='Dual lidar (Mid-360S + Odin1 Lite) launch package',
    license='Apache-2.0',
)
