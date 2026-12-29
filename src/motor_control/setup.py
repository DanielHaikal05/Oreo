from setuptools import find_packages, setup

package_name = 'motor_control'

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
    maintainer='daniel',
    maintainer_email='cyberarc28@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        'joint_state_plotter = motor_control.joint_state_plotter:main',
        'keyboard_listener = motor_control.keyboard_listener:main',
        'motor_control = motor_control.motor_control:main',
        'motor_control_1 = motor_control.motor_control_1:main',
        'motor_sim = motor_control.motor_sim:main',
        'motor_state = motor_control.motor_state:main'
        ],
    },
)
