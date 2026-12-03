from setuptools import find_packages, setup

setup(
    name='kotek_real_arm', version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/kotek_real_arm']),
        ('share/kotek_real_arm', ['package.xml']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='kotek', maintainer_email='dev@example.com',
    description='Guarded real Piper FollowJointTrajectory execution bridge',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'real_arm_bridge = kotek_real_arm.bridge_node:main',
    ]},
)
