from setuptools import find_packages, setup

package_name = 'izci_mission_eval'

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
    maintainer='Ogulcan',
    maintainer_email='ogulcanogul2701@gmail.com',
    description='Python patrol commander, TF2 mast inspector, and GNSS-denied evaluator',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'heartbeat_monitor = izci_mission_eval.heartbeat_monitor:main',
            'tf_mast_inspector = izci_mission_eval.tf_mast_inspector:main',
            'patrol_commander = izci_mission_eval.patrol_commander:main',
            'gnss_denied_evaluator = izci_mission_eval.gnss_denied_evaluator:main',
            'pure_pursuit_follower = izci_mission_eval.pure_pursuit_follower:main',
            'patrol_action_server = izci_mission_eval.patrol_action_server:main',
            'rviz_scenario_director = izci_mission_eval.rviz_scenario_director:main',
            'nav_mission_evaluator = izci_mission_eval.nav_mission_evaluator:main',
            'run_tactical_demo = izci_mission_eval.run_tactical_demo:main',
        ],
    },
)
