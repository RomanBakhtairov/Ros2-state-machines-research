from setuptools import find_packages, setup
import os
from glob import glob
package_name = 'sm_turtle'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        (os.path.join('share', 'sm_turtle', 'state_machines_config'), 
         glob('state_machines_config/*.xml')),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.xml'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='roman',
    maintainer_email='romanbakhtairov@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'turtle_controller = sm_turtle.turtle_controller:main'
        ],
    },
)
