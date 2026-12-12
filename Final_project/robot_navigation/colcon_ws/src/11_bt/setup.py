from glob import glob
from setuptools import find_packages, setup

package_name = '11_bt'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/behaviors_tree/edit',
         ['behaviors_tree/edit/nav_to.xml', 'behaviors_tree/edit/nav_thru.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='edu50',
    maintainer_email='moll25987@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)
