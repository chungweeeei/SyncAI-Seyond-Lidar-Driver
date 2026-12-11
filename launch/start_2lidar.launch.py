import configparser
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

FALLBACK_ROBOT_ID = 'default_robot'
logger = get_logger('seyond.start_2lidar')


def read_robot_id(config_path):
    config = configparser.ConfigParser()
    robot_id = ''
    if config.read(config_path):
        robot_id = config.get('system', 'robot_id', fallback='').strip()
    if not robot_id:
        logger.warning(f"No [system] robot_id in '{config_path}'; falling back to '{FALLBACK_ROBOT_ID}'")
        return FALLBACK_ROBOT_ID
    return robot_id


def launch_setup(context):
    config_path = LaunchConfiguration('config_path').perform(context)
    robot_id = LaunchConfiguration('robot_id').perform(context) or read_robot_id(
        LaunchConfiguration('system_config').perform(context))

    # The YAML wins over every ROS parameter, so the TF frames (which ROS does
    # not namespace) are prefixed with robot_id in a generated copy of it.
    with open(config_path) as f:
        config = yaml.safe_load(f)
    for entry in config['lidars']:
        lidar = entry['lidar']
        lidar['frame_id'] = f"{robot_id}/{lidar['frame_id'].lstrip('/')}"
    out_dir = os.path.join(tempfile.gettempdir(), 'syncai_seyond', robot_id)
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, os.path.basename(config_path))
    with open(out_path, 'w') as f:
        yaml.safe_dump(config, f, sort_keys=False)

    # Topics in the YAML are relative, so they land under /<robot_id>/.
    return [Node(
        package='seyond',
        executable='seyond_node',
        namespace=robot_id,
        parameters=[{'config_path': out_path}],
    )]


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable(name='RCUTILS_COLORIZED_OUTPUT', value='1'),
        DeclareLaunchArgument(
            'config_path',
            default_value=os.path.join(get_package_share_directory('seyond'), 'config_2.yaml'),
            description='config path'),
        DeclareLaunchArgument(
            'system_config', default_value='config/system.ini',
            description='INI whose [system] robot_id is the namespace (relative to the workspace root)'),
        DeclareLaunchArgument(
            'robot_id', default_value='',
            description='namespace and TF frame prefix; empty = read from system_config'),
        OpaqueFunction(function=launch_setup),
    ])
