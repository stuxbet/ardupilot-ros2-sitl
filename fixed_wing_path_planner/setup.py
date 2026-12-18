from setuptools import setup

package_name = 'fixed_wing_path_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        # These two entries are what make ROS 2 tools able to find the package.
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='luke',
    maintainer_email='you@example.com',
    description='A* path planner and waypoint follower for an simulated ArduPlane aircraft.',
    license='GPL-3.0-or-later',
    entry_points={
        'console_scripts': [
            # `ros2 run fixed_wing_path_planner mission` runs main() in mission_node.py.
            'mission = fixed_wing_path_planner.mission_node:main',
        ],
    },
)
