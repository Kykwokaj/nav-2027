from glob import glob

from setuptools import setup

name = 'nav_bringup'
share = f'share/{name}'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{name}']),
        (share, ['package.xml']),
        *((f'{share}/{folder}', glob(f'{folder}/*.*')) for folder in ('launch', 'config', 'maps', 'tours', 'worlds')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},     # makes colcon test run pytest
    zip_safe=True,
    maintainer='Trident RoboMaster',
    maintainer_email='noreply@trident-rm.org',
    description='Launch files, robot configuration, a simulated robot and test tools.',
    license='Unspecified',
    entry_points={'console_scripts': [
        f'sim_robot = {name}.sim_robot:main',
        f'mujoco_sim = {name}.mujoco_sim:main',
        f'goal_tour = {name}.goal_tour:main',
        f'preflight = {name}.preflight:main',
        f'step_test = {name}.step_test:main',
        f'wait_for_lidar = {name}.wait_for_lidar:main',
    ]},
)
