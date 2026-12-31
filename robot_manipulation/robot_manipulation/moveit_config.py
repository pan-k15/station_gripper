"""Parameters of move_group and RViz, from moveit_config/."""
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro
import yaml


def folder():
    return Path(get_package_share_directory('robot_manipulation')) / 'moveit_config'


def named_poses():
    """{name: six joint angles} from the SRDF."""
    root = ET.parse(folder() / 'station_arm.srdf').getroot()
    return {s.get('name'): [float(j.get('value')) for j in s.findall('joint')]
            for s in root.findall('group_state')}


def pose_parameters():
    return {f'poses.{n}': q for n, q in named_poses().items()}


def robot_parameters(hardware='sim'):
    def load(name):
        return yaml.safe_load((folder() / f'{name}.yaml').read_text())
    urdf = Path(get_package_share_directory('robot_simulation')) / 'urdf/station_sim.urdf.xacro'
    return {
        'robot_description': xacro.process_file(
            str(urdf), mappings={'hardware': hardware}).toxml(),
        'robot_description_semantic': (folder() / 'station_arm.srdf').read_text(),
        'robot_description_kinematics': load('kinematics'),
        'robot_description_planning': load('joint_limits')}


def move_group_parameters(hardware='sim'):
    def load(name):
        return yaml.safe_load((folder() / f'{name}.yaml').read_text())
    return {
        **robot_parameters(hardware), **load('controllers'),
        'planning_pipelines': ['ompl', 'pilz'], 'default_planning_pipeline': 'ompl',
        'ompl': load('ompl_planning'), 'pilz': load('pilz_planning'),
        'publish_planning_scene': True, 'publish_geometry_updates': True,
        'publish_state_updates': True, 'publish_transforms_updates': True}
