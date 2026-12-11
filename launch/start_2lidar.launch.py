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


def static_tf(parent, lidar, child=None, key=''):
    """parent -> child (the lidar's frame_id) from the lidar's <key>x .. <key>roll."""
    # shortcut: x/y/z + yaw/pitch/roll in rad only; a transform_matrix extrinsic would need converting here.
    if not key and lidar.get('transform_matrix'):
        raise RuntimeError(f"{lidar['lidar_name']}: transform_matrix is not supported for its static TF")
    args = [a for k in ('x', 'y', 'z', 'yaw', 'pitch', 'roll') for a in (f'--{k}', str(lidar.get(key + k, 0.0)))]
    return Node(
        package='tf2_ros', executable='static_transform_publisher',
        name=f"{lidar['lidar_name']}_{key}tf",
        arguments=args + ['--frame-id', parent, '--child-frame-id', child or lidar['frame_id']])


def launch_setup(context):
    config_path = LaunchConfiguration('config_path').perform(context)
    robot_id = LaunchConfiguration('robot_id').perform(context) or read_robot_id(
        LaunchConfiguration('system_config').perform(context))

    # The YAML wins over every ROS parameter, so the TF frames (which ROS does
    # not namespace) are prefixed with robot_id in a generated copy of it.
    with open(config_path) as f:
        config = yaml.safe_load(f)
    prefix = lambda frame: f"{robot_id}/{frame.lstrip('/')}"
    common = config['common']
    fusion_frame = common.get('fusion_frame_id') or ''
    if fusion_frame:
        common['fusion_frame_id'] = fusion_frame = prefix(fusion_frame)
    static_tfs = []
    for entry in config['lidars']:
        lidar = entry['lidar']
        lidar['frame_id'] = prefix(lidar['frame_id'])
        # The fusion moves this cloud into fusion_frame with the extrinsic, so TF
        # carries the same extrinsic for anyone reading the lidar's own topic.
        if fusion_frame and not lidar.get('transform_enable', False):
            static_tfs.append(static_tf(fusion_frame, lidar))
        # The IMU in its own frame when its axes are not the points'.
        if lidar.get('enable_imu_msg', False) and lidar.get('imu_frame_id'):
            lidar['imu_frame_id'] = prefix(lidar['imu_frame_id'])
            static_tfs.append(static_tf(lidar['frame_id'], lidar, child=lidar['imu_frame_id'], key='imu_'))
    out_dir = os.path.join(tempfile.gettempdir(), 'syncai_seyond', robot_id)
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, os.path.basename(config_path))
    with open(out_path, 'w') as f:
        yaml.safe_dump(config, f, sort_keys=False)

    # Topics in the YAML are relative, so they land under /<robot_id>/.
    return static_tfs + [Node(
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
