from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'mpc_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'maps'), glob('mpc_controller/maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='takesato',
    maintainer_email='takesato@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mpc_controller_node = mpc_controller.mpc_controller:main',
            'mux_switcher.py = mpc_controller.mux_switcher:main',
        ],
    },
)
