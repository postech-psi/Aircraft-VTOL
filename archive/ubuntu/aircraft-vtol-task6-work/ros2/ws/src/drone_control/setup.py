import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'drone_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='qntmdghkss',
    maintainer_email='qntmdghkss@todo.todo',
    description='Drone control package',
    license='TODO',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'mission_manager = drone_control.supervision:main',
            'setpoint_mux = drone_control.setpoint_mux:main',
            'generator_tracking = drone_control.generator_tracking:main',
            'task6_generator = drone_control.task6:generator_main',
            'task6_supervisor = drone_control.task6:supervisor_main',
            'task6_safety = drone_control.task6_safety:main',
            'vertiport_tracking = drone_control.vertiport_tracking:main',

            'precision_mission_controller = drone_control.precision_mission_controller:main',
            'precision_landing_controller = drone_control.precision_landing_controller:main',
            'precision_landing_test_input = drone_control.precision_landing_test_input:main',

            'q_generator_tracking = drone_control.q_generator_tracking:main',
            'q_precision_landing_test_input = drone_control.q_precision_landing_test_input:main',
            'q_quadrotor_path_generator = drone_control.q_quadrotor_path_generator:main',
            'safety = drone_control.safety:main',
            'q_safety = drone_control.q_safety:main',
            'q_setpoint_mux = drone_control.q_setpoint_mux:main',
            'q_supervision = drone_control.q_supervision:main',
            'q_vertiport_tracking = drone_control.q_vertiport_tracking:main',
            'q_wp1_test = drone_control.q_wp1_test:main',
            'q_wp2_stop = drone_control.q_wp2_stop:main',
            'q_wp3_test = drone_control.q_wp3_test:main',
            'q_wp2_test = drone_control.q_wp2_test:main',
            'q_two_yolo_test = drone_control.q_two_yolo_test:main',
            'q_one_yolo = drone_control.q_one_yolo:main',
            'q_generator_trakcing_half = drone_control.q_generator_trakcing_half:main',
            'q_generator_tracking_new_half = drone_control.q_generator_tracking_new_half:main',
            'q_system_identification = drone_control.q_system_identification:main',
            'q_vtol_dashboard = drone_control.q_vtol_dashboard:main',
        ],
    },
)
