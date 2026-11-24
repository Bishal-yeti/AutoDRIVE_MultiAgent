from setuptools import setup
import os
from glob import glob

package_name = 'autodrive_multiagent'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    package_data={
        package_name: ['*.npz', '*.csv'],
    },
    zip_safe=True,
    maintainer='AutoDRIVE Multi-Agent Team',
    maintainer_email='ad@autodrive.local',
    description='AutoDRIVE Multi-Agent F1TENTH Autonomous Racing Framework',
    license='BSD',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'multiagent_bridge = autodrive_multiagent.multiagent_bridge:main',
            'race_manager = autodrive_multiagent.race_manager:main',
            'agent_controller = autodrive_multiagent.agent_controller:main',
            'teleop_multi = autodrive_multiagent.teleop_multi:main',
        ],
    },
)
