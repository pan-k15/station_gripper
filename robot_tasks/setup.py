from glob import glob

from setuptools import setup

setup(
    name='robot_tasks',
    version='0.1.0',
    packages=['robot_tasks'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/robot_tasks']),
        ('share/robot_tasks', ['package.xml']),
        ('share/robot_tasks/launch', glob('launch/*.launch.py')),
        ('share/robot_tasks/config', glob('config/*.yaml'))],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Station Arm maintainer',
    maintainer_email='maintainer@example.com',
    description='Station tasks of the Station Arm: pick action, safety monitor, HTTP API and bringup.',
    license='Proprietary',
    entry_points={'console_scripts': [
        'check_station = robot_tasks.check_station:main',
        'station_picker = robot_tasks.station_picker:main',
        'safety_monitor = robot_tasks.safety_monitor:main',
        'mission_api = robot_tasks.mission_api:main']})
