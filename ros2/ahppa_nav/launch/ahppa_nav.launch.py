"""ahppa_nav.launch.py: the AHPPA navigation stack for one PX4 drone with a 360 depth rig.

  ros2 launch ahppa_nav ahppa_nav.launch.py variant:=v31 world:=glass_test

Starts: tf_broadcaster_360 -> cloud_merger (/fused_points) -> octomap_server -> navigator.
PX4 itself (SITL or a real autopilot over uXRCE-DDS) and the camera drivers / Gazebo bridge
are started separately. The planner is configured through AHPPA_* environment variables
(the same switches the simulation studies used); the launch arguments below set them.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

VARIANTS = {
    'stock': {'AHPPA_PORTFOLIO': '0'},
    'v1': {'AHPPA_PORTFOLIO': '1'},
    'v2': {'AHPPA_PORTFOLIO': '1', 'AHPPA_V2': '1'},
    'v3': {'AHPPA_PORTFOLIO': '1', 'AHPPA_V3': '1', 'AHPPA_V3_FUSE': '0'},
    'v31': {'AHPPA_PORTFOLIO': '1', 'AHPPA_V3': '1'},
    'v32': {'AHPPA_PORTFOLIO': '1', 'AHPPA_V3': '1', 'AHPPA_S2_DETECT': 'learned', 'AHPPA_S2_LOCALISE': '1'},
    'v33': {'AHPPA_PORTFOLIO': '1', 'AHPPA_V3': '1', 'AHPPA_V3_RELIEF': '1'},
    'bumper': {'AHPPA_PORTFOLIO': '1', 'AHPPA_V3': '1', 'AHPPA_BUMPER': '1'},
}
TRUE = ('1', 'true', 'True', 'yes')


def _nodes(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in
         ('variant', 'safety', 'body_r', 'safety_margin', 'world', 'use_sim_time', 'octomap', 'log_dir',
          'pose', 'camera_topics', 'origin_x', 'origin_y', 'origin_z')}
    if a['pose'] not in ('gazebo', 'px4'):
        raise RuntimeError(f"pose must be gazebo or px4, got {a['pose']!r}")
    if a['variant'] not in VARIANTS:
        raise RuntimeError(f"variant must be one of {sorted(VARIANTS)}, got {a['variant']!r}")
    env = dict(VARIANTS[a['variant']])
    # safety: true = full Stage 4 layer; lite = only lost-estimate hold/land + fence; false = off.
    # Default (empty): lite on hardware (pose:=px4), off in simulation.  AHPPA-S7A
    sm = a['safety'] or ('lite' if a['pose'] == 'px4' else 'false')
    env.update(AHPPA_SAFETY='lite' if sm == 'lite' else '1' if sm in TRUE else '0', AHPPA_BODY_R=a['body_r'],
               AHPPA_SAFETY_MARGIN=a['safety_margin'], PYTHONUNBUFFERED='1')
    if a['log_dir']:
        env['AHPPA_LOG_DIR'] = a['log_dir']
    sim = {'use_sim_time': a['use_sim_time'] in TRUE}
    # pose:=px4 (hardware): the map pose comes from PX4's EKF2 through the pose bridge,
    # never from the simulator. pose:=gazebo keeps the simulation studies' ground truth.
    pose = {'world': a['world'], 'pose_topic': '/ahppa/pose' if a['pose'] == 'px4' else ''}
    merger = dict(sim)
    if a['camera_topics']:
        merger['input_topics'] = [t.strip() for t in a['camera_topics'].split(',') if t.strip()]
    out = []
    if a['pose'] == 'px4':
        out.append(Node(package='ahppa_nav', executable='pose_bridge', name='px4_pose_bridge',
                        parameters=[sim, {'origin_x': float(a['origin_x']), 'origin_y': float(a['origin_y']),
                                          'origin_z': float(a['origin_z'])}], output='screen'))
    out += [
        Node(package='ahppa_nav', executable='tf_broadcaster_360', name='tf_broadcaster_360',
             parameters=[sim, pose], output='screen'),
        Node(package='ahppa_nav', executable='cloud_merger', name='cloud_merger',
             parameters=[merger], output='screen'),
    ]
    if a['octomap'] in TRUE:
        out.append(Node(package='octomap_server', executable='octomap_server_node', name='octomap_server',
                        parameters=[sim, {'resolution': 0.10, 'frame_id': 'map',
                                          'sensor_model.max_range': 5.0, 'sensor_model.min_range': 0.3,
                                          'sensor_model.hit': 0.7, 'sensor_model.miss': 0.4,
                                          'occupancy_min_z': 0.15, 'occupancy_max_z': 7.5}],
                        remappings=[('cloud_in', '/fused_points')], output='screen'))
    out.append(Node(package='ahppa_nav', executable='navigator', name='navigator',
                    parameters=[sim, pose], additional_env=env, output='screen'))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('variant', default_value='v31', description='|'.join(VARIANTS)),
        DeclareLaunchArgument('safety', default_value='', description='true = full Stage 4 layer (lowered reach in the Stage 4 test); lite = lost-estimate hold/land + fence only; false = off. Empty: lite with pose:=px4, else off'),
        DeclareLaunchArgument('body_r', default_value='0.44', description='body radius (m); 0.44 = caged x500'),
        DeclareLaunchArgument('safety_margin', default_value='0.55', description='A* obstacle inflation (m)'),
        DeclareLaunchArgument('world', default_value='glass_test', description='Gazebo world (sim TF source)'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('octomap', default_value='true', description='start octomap_server'),
        DeclareLaunchArgument('log_dir', default_value='', description='planner CSV logs (AHPPA_LOG_DIR)'),
        DeclareLaunchArgument('pose', default_value='gazebo',
                              description='gazebo = simulator ground truth; px4 = PX4 EKF2 estimate (hardware)'),
        DeclareLaunchArgument('camera_topics', default_value='',
                              description='comma-separated PointCloud2 topics for the cloud merger (default: the 5 sim cameras)'),
        DeclareLaunchArgument('origin_x', default_value='0.0', description='pose:=px4 - map position of the take-off point'),
        DeclareLaunchArgument('origin_y', default_value='0.0'),
        DeclareLaunchArgument('origin_z', default_value='0.0'),
        OpaqueFunction(function=_nodes),
    ])
