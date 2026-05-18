from setuptools import find_packages, setup

package_name = 'abyss_filter'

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
    maintainer='exusiai',
    maintainer_email='16367454+exusiai_r@user.noreply.gitee.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ekf_node = abyss_filter.ekf_node:main',
            'imu_debug_node = abyss_filter.imu_debug_node:main',
        ],
    },
)
