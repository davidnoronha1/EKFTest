from setuptools import find_packages, setup

package_name = 'car_sim_analysis'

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
    description='Compares EKF-fused pose estimate against simulator ground truth and reports position error.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'accuracy_logger = car_sim_analysis.accuracy_logger:main',
            'plot_bag = car_sim_analysis.plot_bag:main',
        ],
    },
)
