from setuptools import setup

package_name = 'mission_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='labiba-ibnat-matin',
    maintainer_email='labiba-ibnat-matin@todo.todo',
    description='Mission control package',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission_controller = mission_bridge.main:main',
            'goto_goal = mission_bridge.goto_goal:main',
            'goto_goal_2 = mission_bridge.goto_goal_2:main',
            'zed = mission_bridge.zed:main',
            'test_backend = mission_bridge.test_backend:main',
        ],
    },
)