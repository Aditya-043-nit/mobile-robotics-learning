from setuptools import setup

package_name = 'go_to_goal'

setup(
    name=package_name,
    version='0.0.0',

    packages=[
        'go_to_goal',
        'go_to_goal_controller',
    ],

    package_dir={
        'go_to_goal': 'go_to_goal',
        'go_to_goal_controller': '../../../go_to_goal_controller',
    },

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
    ],

    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='aditya',
    maintainer_email='193922925+Aditya-043-nit@users.noreply.github.com',

    description='ROS 2 Go-To-Goal controller using a shared Python algorithm',
    license='Apache-2.0',

    extras_require={
        'test': ['pytest'],
    },

    entry_points={
        'console_scripts': [
            'go_to_goal_node = go_to_goal.go_to_goal_node:main',
            'robot_simulator_node = go_to_goal.robot_simulator_node:main',
        ],
    },
)