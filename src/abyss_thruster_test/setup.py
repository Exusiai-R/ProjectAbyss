from glob import glob

from setuptools import find_packages, setup

package_name = 'abyss_thruster_test'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='exusiai',
    maintainer_email='16367454+exusiai_r@user.noreply.gitee.com',
    description='Standalone thruster PWM link test tools for Project Abyss.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'thruster_link_tester = abyss_thruster_test.thruster_link_tester:main',
        ],
    },
)
