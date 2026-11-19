from glob import glob

from setuptools import setup

package_name = 'gem_pacmod2_interface'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Zillur Rahman',
    maintainer_email='zillur991@gmail.com',
    description='Autoware vehicle interface for the Polaris GEM (PACMod2)',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'gem_pacmod2_interface = gem_pacmod2_interface.gem_pacmod2_interface_node:main',
        ],
    },
)
