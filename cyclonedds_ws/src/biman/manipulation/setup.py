from setuptools import find_packages, setup

package_name = 'manipulation'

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
    maintainer='vatel',
    maintainer_email='vatelvandell@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'loco_test = manipulation.test:main',
            'apriltag_follower = manipulation.apriltag_follower_node:main',
            'low_level_cmd = manipulation.lowlevel_cmd_node:main',
            'head_sine = manipulation.head_sine_node:main',
            'joint_states = manipulation.joint_state_node:main',
            'head_tracker = manipulation.head_tracker_node:main',
            'joint_move = manipulation.joint_move_node:main'
        ],
    },
)
