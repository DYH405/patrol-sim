from setuptools import find_packages, setup

package_name = 'patrol_odom_tf'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robot',
    maintainer_email='robot@todo.todo',
    description='Bypass node: imu_covariance_fix republishes /imu as /imu/fixed '
                'with measured covariance and the calibrated zero bias removed',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        'odom_to_tf = patrol_odom_tf.odom_to_tf:main',
        'imu_covariance_fix = patrol_odom_tf.imu_covariance_fix:main',
        ],
    },
)