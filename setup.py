import os
from glob import glob
from setuptools import setup

package_name = 'asv_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mahasiswa',
    maintainer_email='you@example.com',
    description='Simulasi Gazebo ASV KKI 2026',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mission_node = asv_sim.mission_node:main',
            'scorer_node = asv_sim.scorer_node:main',
            'viz_node = asv_sim.viz_node:main',
            'gen_world = asv_sim.generate_world:main',
        ],
    },
)
