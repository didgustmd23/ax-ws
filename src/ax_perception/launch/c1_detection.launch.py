"""Run C1 on the B1 color stream that shares C2's RGB-D measurement header."""
from pathlib import Path
from shlex import quote

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    robot = LaunchConfiguration('robot_id').perform(context)
    camera = LaunchConfiguration('camera').perform(context)
    weights = Path(LaunchConfiguration('weights').perform(context)).expanduser().resolve()
    python = LaunchConfiguration('python_executable').perform(context)
    role = LaunchConfiguration('role').perform(context)
    if not weights.is_file():
        raise ValueError(f'C1 weights file does not exist: {weights}')
    if camera == 'arm_rgbd' and robot not in ('robot_1', 'robot_3'):
        raise ValueError(f'{robot} has no arm RGB-D camera')
    if python and not Path(python).is_file():
        raise ValueError(f'C1 Python executable does not exist: {python}')
    extra = {}
    if role == 'b3':
        extra = {'name': 'environment_detection', 'remappings': [
            ('perception/detections', 'environment/detections'),
            ('perception/detection_health', 'environment/detection_health')]}
    return [Node(
        package='ax_perception', executable='object_detection.py', namespace=f'/ax/{robot}',
        prefix=quote(python) if python else None,
        arguments=['--weights', str(weights)], output='screen',
        **extra,
        parameters=[{
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            'confidence': ParameterValue(LaunchConfiguration('confidence'), value_type=float),
            'device': ParameterValue(LaunchConfiguration('device'), value_type=str),
            'input_topic': f'sensors/{camera}/processed/image',
            'camera_frame': f'{robot}/{camera}_optical_frame',
        }],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('weights'),
        DeclareLaunchArgument('role', default_value='c1', choices=['c1', 'b3'],
                              description='Choose item detection or B3 semantic observation topics'),
        DeclareLaunchArgument('python_executable', default_value=''),
        DeclareLaunchArgument('robot_id', default_value='robot_2',
                              choices=['robot_1', 'robot_2', 'robot_3', 'robot_4']),
        DeclareLaunchArgument('camera', default_value='front_rgbd',
                              choices=['front_rgbd', 'arm_rgbd']),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('device', default_value='cpu', description='PyTorch inference device'),
        DeclareLaunchArgument('confidence', default_value='0.60',
                              description='Minimum YOLO detection confidence.'),
        OpaqueFunction(function=setup),
    ])
