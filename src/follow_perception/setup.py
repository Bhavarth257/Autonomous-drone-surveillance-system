from setuptools import setup

package_name = 'follow_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bhavarth',
    maintainer_email='bhavarthkokane257@gmail.com',
    description='Camera perception for the human-follow drone',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'perception_node = follow_perception.perception_node:main',
        ],
    },
)
