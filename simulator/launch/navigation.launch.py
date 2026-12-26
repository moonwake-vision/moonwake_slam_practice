import math
from pathlib import Path
import secrets
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from moonwake_challenge.course import Course, overlay


def start(context, folder):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory('moonwake_sim'))
    source = share / 'worlds/corridor_a.world.xml'
    exam = arg('mode') == 'exam'
    random_spawn = exam or arg('random_spawn') == 'true'
    seed = secrets.randbits(63) if arg('seed') == 'auto' else int(arg('seed'))
    sim, training = int(arg('sim_domain')), int(arg('training_domain'))
    if sim == training or not all(0 <= d <= 101 for d in (sim, training)):
        raise ValueError('Use distinct ROS domains between 0 and 101')
    distance, hold = float(arg('success_distance')), float(arg('hold_duration'))
    if not (0.27 < distance < 1 and math.isfinite(hold) and hold > 0):
        raise ValueError('Require 0.27 < success_distance < 1 and positive hold_duration')
    course = Course(ET.parse(source).getroot(), seed, random_spawn)
    world = overlay(source, Path(folder.name), course.start())
    return [
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(str(share / 'launch/sim.launch.xml')),
            launch_arguments={'world_file': str(world), 'gui': 'false' if exam else arg('gui'),
                              'sim_domain': str(sim), 'training_domain': str(training)}.items()),
        Node(package='moonwake_sim', executable='challenge', output='screen',
             arguments=[str(seed), str(int(random_spawn)), str(sim), str(training),
                        str(distance), str(hold), arg('results')],
             on_exit=Shutdown(reason='Challenge stopped')),
    ]


def generate_launch_description():
    # Keep the temporary world and local mesh alive for the launch lifetime.
    folder = tempfile.TemporaryDirectory(prefix='moonwake-')
    flags = ['true', 'false']
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='practice', choices=['practice', 'exam']),
        DeclareLaunchArgument('gui', default_value='true', choices=flags),
        DeclareLaunchArgument('random_spawn', default_value='true', choices=flags),
        DeclareLaunchArgument('seed', default_value='auto'),
        DeclareLaunchArgument('sim_domain', default_value='42'),
        DeclareLaunchArgument('training_domain', default_value='43'),
        DeclareLaunchArgument('success_distance', default_value='0.50'),
        DeclareLaunchArgument('hold_duration', default_value='2.0'),
        DeclareLaunchArgument('results', default_value=str(Path.cwd() / 'runs/challenge.jsonl')),
        OpaqueFunction(function=start, args=[folder]),
    ])
