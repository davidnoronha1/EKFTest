from setuptools import find_packages, setup

package_name = 'car_sim_trajectory'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='david',
    maintainer_email='davidjohnnoronha@gmail.com',
    description='Publishes a fixed, repeatable driving pattern for the car sensor-accuracy simulation.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'trajectory_publisher = car_sim_trajectory.trajectory_publisher:main',
        ],
    },
)
