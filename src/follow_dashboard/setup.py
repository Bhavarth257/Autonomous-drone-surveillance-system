from glob import glob

from setuptools import setup

package_name = 'follow_dashboard'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/web', glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bhavarth',
    maintainer_email='bhavarthkokane257@gmail.com',
    description='Localhost web dashboard for the human-follow drone',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'dashboard_node = follow_dashboard.dashboard_node:main',
        ],
    },
)
