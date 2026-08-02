from setuptools import find_packages, setup

package_name = 'px4_vio'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hazem-a17',
    maintainer_email='hazem@example.com',
    description='Visual-Inertial Odometry implementation for UAV state estimation in PX4 ROS 2 environments.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vio_node = src.vio:main',
        ],
    },
)
