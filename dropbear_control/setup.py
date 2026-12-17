from setuptools import find_packages, setup

package_name = 'dropbear_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['mocap_motions/config/joint_values.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Priyanshupareek',
    maintainer_email='ppareek85@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hand_controller = joint_controls.hand_joints_publisher_node:main',
            'leg_controller = joint_controls.leg_joints_publisher_node:main',
            'walking_node = joint_controls.walking_node:main',
            'idle_anim  = mocap_motions.idle_anim_node:main',
            'jump_anim  = mocap_motions.jump_anim_node:main',
            'run_anim   = mocap_motions.run_anim_node:main',
            'walk_anim  = mocap_motions.walk_anim_node:main',
        ],
    },
)
