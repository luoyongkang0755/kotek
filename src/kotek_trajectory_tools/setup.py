from setuptools import find_packages, setup

package_name = 'kotek_trajectory_tools'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='trs',
    maintainer_email='trs@todo.todo',
    description='Sim trajectory recording + offline checks for real-arm replay',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sim_trajectory_recorder = '
            'kotek_trajectory_tools.recorder_node:main',
            'check_trajectory = '
            'kotek_trajectory_tools.check_trajectory_cli:main',
        ],
    },
)
