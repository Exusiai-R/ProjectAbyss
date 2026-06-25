from setuptools import find_packages, setup

package_name = 'abyss_control'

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
            'pid_controller = abyss_control.pid_controller:main',
            'gamepad_teleop = abyss_control.gamepad_teleop:main',
            'manual_thruster_allocator = abyss_control.manual_thruster_allocator:main',
        ],
    },
)
