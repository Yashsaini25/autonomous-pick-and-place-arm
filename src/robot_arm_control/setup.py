from setuptools import find_packages, setup

package_name = 'robot_arm_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yash Saini',
    maintainer_email='saini.yash154@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pregrasp_diagnostics = robot_arm_control.pregrasp_diagnostics:main',
		'arm_controller = robot_arm_control.arm_controller:main',
            'pick_place_coordinator = robot_arm_control.pick_place_coordinator:main',
        ],
    },
)
