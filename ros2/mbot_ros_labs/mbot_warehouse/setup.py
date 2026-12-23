from glob import glob
from setuptools import setup

package_name = 'mbot_warehouse'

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
    description='Event 3 (warehouse): forklift driver, crate survey and the stacking mission',
    license='MIT',
    entry_points={
        'console_scripts': [
            'fork_node = mbot_warehouse.fork_node:main',
            'scan_mask = mbot_warehouse.scan_mask:main',
            'crate_recorder = mbot_warehouse.crate_recorder:main',
            'crate_map = mbot_warehouse.crate_map:main',
            'warehouse = mbot_warehouse.warehouse:main',
        ],
    },
)
