from glob import glob
from setuptools import setup

package_name = 'mbot_patrol'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Event 2 task logic: AprilTag recording and worksite patrol',
    license='MIT',
    entry_points={
        'console_scripts': [
            'tag_recorder = mbot_patrol.tag_recorder:main',
            'tag_sweep = mbot_patrol.tag_sweep:main',
            'patrol = mbot_patrol.patrol:main',
        ],
    },
)
