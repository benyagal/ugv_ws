from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ugv_tools'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share',package_name,'launch'),glob(os.path.join('launch','*launch.py'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dudu',
    maintainer_email='dudu@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'keyboard_ctrl = ugv_tools.keyboard_ctrl:main',
            'joy_ctrl = ugv_tools.joy_ctrl:main',
            'behavior_ctrl = ugv_tools.behavior_ctrl:main',
            'localization_test = ugv_tools.localization_test:main',
            'localization_accuracy_test = ugv_tools.localization_accuracy_test:main',
            'localization_drive_test = ugv_tools.localization_drive_test:main',
            'generate_manual_map = ugv_tools.generate_manual_map:main',
            'visualize_manual_map = ugv_tools.visualize_manual_map:main',
            'compute_map_origin = ugv_tools.compute_map_origin:main',
            'test_rosmaster_board = ugv_tools.test_rosmaster_board:main',
            'calibrate_linear_speed = ugv_tools.calibrate_linear_speed:main',
            'calibrate_angular_speed = ugv_tools.calibrate_angular_speed:main',
            'calibrate_gyro_yaw = ugv_tools.calibrate_gyro_yaw:main',
            'profile_motion_response = ugv_tools.profile_motion_response:main',
            'tune_motor_pid = ugv_tools.tune_motor_pid:main',
            'test_gripper_hw = ugv_tools.test_gripper_hw:main',
            'test_switch_pin = ugv_tools.test_switch_pin:main',
            'gripper_repl = ugv_tools.gripper_repl:main',
            'diagnose_yaw_pipeline = ugv_tools.diagnose_yaw_pipeline:main',
            'fake_chickens = ugv_tools.fake_chickens:main',
            'fake_dead_chickens = ugv_tools.fake_dead_chickens:main',
            'gripper_server = ugv_tools.gripper_server:main',
            'dock_measure = ugv_tools.dock_measure:main',
            'nav_bag_eval = ugv_tools.nav_bag_eval:main',
            'nav_test = ugv_tools.nav_test:main',
            'motor_test = ugv_tools.motor_test:main',
        ],
    },
)
