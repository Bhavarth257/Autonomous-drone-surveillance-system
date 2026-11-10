import os
from glob import glob

from setuptools import setup

package_name = 'follow_sim'


def tree(src, dst_root):
    """data_files entries for every file under src, preserving layout."""
    out = []
    for root, _, files in os.walk(src):
        if files:
            out.append((os.path.join(dst_root, root),
                        [os.path.join(root, f) for f in files]))
    return out


share = os.path.join('share', package_name)
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (share, ['package.xml']),
        (os.path.join(share, 'launch'), glob('launch/*.py')),
        (os.path.join(share, 'config'), glob('config/*')),
        (os.path.join(share, 'worlds'), glob('worlds/*.sdf')),
    ] + tree('models', share),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bhavarth',
    maintainer_email='bhavarthkokane257@gmail.com',
    description='City-block Gazebo scenario for the human-follow drone',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'gen_world = follow_sim.gen_world:main',
            'target_gps_sim = follow_sim.target_gps_sim:main',
            'human_teleop = follow_sim.human_teleop:main',
            'pedestrian_driver = follow_sim.pedestrian_driver:main',
            'obstacle_spawner = follow_sim.obstacle_spawner:main',
            'depth_cloud = follow_sim.depth_cloud:main',
        ],
    },
)
