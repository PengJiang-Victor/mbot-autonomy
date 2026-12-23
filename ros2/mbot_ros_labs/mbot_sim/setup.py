from glob import glob
from setuptools import setup

package_name = 'mbot_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/worlds', glob('worlds/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Lightweight 2D simulator for the MBot Classic',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sim_node = mbot_sim.sim_node:main',
            'make_world = mbot_sim.make_world:main',
        ],
    },
)
