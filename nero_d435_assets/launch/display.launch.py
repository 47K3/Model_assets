"""Inspect either the source bundle or installed package in RViz."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def preview_description(package):
    """Resolve mesh URIs in memory so source launches need no package index entry."""
    filename = package / 'urdf/nero_d435.urdf'
    robot = ET.parse(filename).getroot()
    for mesh in robot.findall('.//mesh'):
        name = mesh.get('filename')
        if name.startswith('package://nero_d435_assets/'):
            path = package / name.removeprefix('package://nero_d435_assets/')
        else:
            path = filename.parent / name
        path = path.resolve()
        if not path.is_relative_to(package) or not path.is_file():
            raise FileNotFoundError(f'Preview mesh missing or outside bundle: {name}')
        mesh.set('filename', path.as_uri())
    return ET.tostring(robot, encoding='unicode')


def generate_launch_description():
    package = Path(__file__).resolve().parents[1]
    description = ParameterValue(preview_description(package), value_type=str)
    initial = json.loads((package / 'joint_metadata.json').read_text())['initial_pose']
    joint_parameters = [{'zeros': initial}]
    gui = LaunchConfiguration('joint_gui')
    return LaunchDescription([
        DeclareLaunchArgument('use_rviz',default_value='true'),
        DeclareLaunchArgument('joint_gui',default_value='true'),
        Node(package='robot_state_publisher',executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
        Node(package='joint_state_publisher_gui',executable='joint_state_publisher_gui',
             parameters=joint_parameters,condition=IfCondition(gui)),
        Node(package='joint_state_publisher',executable='joint_state_publisher',
             parameters=joint_parameters,condition=UnlessCondition(gui)),
        Node(package='rviz2',executable='rviz2',arguments=['-d',str(package/'config/model.rviz')],condition=IfCondition(LaunchConfiguration('use_rviz'))),
    ])
