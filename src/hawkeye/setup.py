from setuptools import setup

package_name = 'hawkeye'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bhavarth',
    maintainer_email='bhavarthkokane257@gmail.com',
    description='HAWKEYE multi-rate visual UAV tracker',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hawkeye_node = hawkeye.hawkeye_node:main',
        ],
    },
)
