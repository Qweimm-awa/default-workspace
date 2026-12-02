from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown,
)
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from air_ground_sim.simulation_assets import WAREHOUSE_GOALS, write_warehouse_scene


def start(context):
    sim_share = Path(get_package_share_directory('air_ground_sim'))
    gui = LaunchConfiguration('gui').perform(context).lower() in ('true', '1')
    scenario = LaunchConfiguration('scenario').perform(context)
    scene = LaunchConfiguration('scene').perform(context)
    planner = LaunchConfiguration('planner').perform(context)
    avoid = scenario == 'avoid'
    warehouse_scene = scene in WAREHOUSE_GOALS
    if planner == 'auto':
        planner = 'autoware' if warehouse_scene else 'grid'
    if warehouse_scene and avoid and planner == 'grid':
        raise ValueError(f'scene:={scene} uses planner:=autoware')

    warehouse = sim_share / 'maps' / scene
    world = sim_share / 'worlds' / 'coordination.sdf'
    actions = []
    if warehouse_scene:
        scene_files = TemporaryDirectory(prefix='air_ground_warehouse_')
        combined = Path(scene_files.name) / 'warehouse.sdf'
        write_warehouse_scene(world, warehouse / 'warehouse.world', combined)
        world = combined

        def cleanup_scene(_context):
            scene_files.cleanup()

        actions.append(RegisterEventHandler(OnShutdown(
            on_shutdown=[OpaqueFunction(function=cleanup_scene)])))

    server = ['ign', 'gazebo', '-s', '-r', '-v', '2']
    if not gui:
        server.append('--headless-rendering')
    server.append(str(world))

    def setting(name, value_type):
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

    bridges = [
        '/world/coordination/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
        '/ground/tof/scan_raw@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
        '/ground/imu/data@sensor_msgs/msg/Imu[ignition.msgs.IMU',
        '/ground/pose@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
        '/ground/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
        '/air/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
        '/ground/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
        '/air/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
    ]
    # WSLg's D3D12 OpenGL path cannot run all Ogre 2 texture operations.
    render_env = {'LIBGL_ALWAYS_SOFTWARE': '1', 'LP_NUM_THREADS': '4'}
    actions.extend([
        ExecuteProcess(cmd=server, output='screen', additional_env=render_env,
                       on_exit=[Shutdown(reason='Gazebo server exited')]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=bridges,
             remappings=[('/world/coordination/clock', '/clock')], output='screen',
             on_exit=[Shutdown(reason='ROS–Gazebo bridge exited')]),
    ])
    if gui:
        actions.append(ExecuteProcess(
            cmd=['ign', 'gazebo', '-g', '-v', '2'], output='screen', additional_env=render_env,
            on_exit=[Shutdown(reason='Gazebo window closed')],
        ))
    if avoid and planner == 'autoware':
        actions.append(Node(
            package='air_ground_autoware', executable='hybrid_astar', output='screen',
            parameters=[{'use_sim_time': True}],
            on_exit=[Shutdown(reason='Hybrid A* service exited')],
        ))
    nodes = {
        'tof': {},
        'lora': {'delay_ms': setting('lora_delay_ms', float),
                 'packet_loss': setting('lora_packet_loss', float),
                 'bitrate_bps': setting('lora_bitrate_bps', int)},
        'ground': {'avoid': avoid, 'planner': planner, 'scene': scene,
                   'map_yaml': str(warehouse / 'map.yaml') if warehouse_scene else '',
                   'stop_distance_m': setting('stop_distance_m', float)},
        'air': {'avoid': avoid, 'scene': scene, 'auto_start': setting('auto_start', bool),
                'rover_speed_mps': setting('rover_speed_mps', float)},
    }
    for executable, parameters in nodes.items():
        actions.append(Node(
            package='air_ground_sim', executable=executable, output='screen',
            parameters=[{'use_sim_time': True, **parameters}],
            on_exit=[Shutdown(reason=f'{executable} node exited')],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='avoid', choices=['avoid', 'stop'],
                              description='Navigate to a goal or drive until ToF stops the rover.'),
        DeclareLaunchArgument('scene', default_value='compact', choices=['compact', *WAREHOUSE_GOALS],
                              description='Small demo or an imported warehouse.'),
        DeclareLaunchArgument('planner', default_value='auto', choices=['auto', 'grid', 'autoware'],
                              description='Grid A* or the ported Autoware Hybrid A* core.'),
        DeclareLaunchArgument('gui', default_value='true', description='Open Gazebo using WSLg.'),
        DeclareLaunchArgument('auto_start', default_value='true',
                              description='Start the air mission when the world loads.'),
        DeclareLaunchArgument('lora_delay_ms', default_value='100.0',
                              description='Additional one-way link delay in milliseconds.'),
        DeclareLaunchArgument('lora_packet_loss', default_value='0.06',
                              description='Independent loss probability between 0 and 1.'),
        DeclareLaunchArgument('lora_bitrate_bps', default_value='4800',
                              description='Effective shared radio bitrate in bits/s.'),
        DeclareLaunchArgument('stop_distance_m', default_value='0.35',
                              description='ToF stop threshold in metres.'),
        DeclareLaunchArgument('rover_speed_mps', default_value='0.35',
                              description='Rover cruising speed in metres/s, with a limit of 0.6.'),
        OpaqueFunction(function=start),
    ])
