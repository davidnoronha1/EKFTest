import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('car_sim_bringup')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    world_sdf = os.environ.get('CAR_WORLD_SDF', '/workspace/generated/car_world.sdf')
    # Safety cap only -- the run normally ends when TRAJECTORY_DISTANCE_M has
    # been driven (see accuracy_logger's target_distance_m), well before this.
    run_duration_s = float(os.environ.get('RUN_DURATION_S', '1800'))
    target_distance_m = float(os.environ.get('TRAJECTORY_DISTANCE_M', '1300'))
    seed_env = os.environ.get('TRAJECTORY_SEED', '').strip()
    random_seed = int(seed_env) if seed_env else -1
    # Shared timestamp tag so the rosbag directory and the accuracy_logger's
    # CSV/summary/plot from the same run are easy to match up.
    run_tag = datetime.now().strftime('%Y%m%d_%H%M%S')
    # Set HEADLESS=1 to run gz sim server-only (no GUI window) -- useful for
    # batch/overnight runs or environments without an X11 display.
    headless = os.environ.get('HEADLESS', '0') == '1'
    gz_flags = '-s -r' if headless else '-r'

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'{gz_flags} {world_sdf}'}.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{
            'config_file': os.path.join(bringup_share, 'config', 'bridge.yaml'),
        }],
    )

    # Static mounting transforms for the chassis-mounted IMU and GNSS
    # sensors. robot_localization needs base_link_frame ("car") -> sensor
    # frame_id to be resolvable via TF to rotate/place incoming
    # measurements; there's no robot_state_publisher/URDF in this sim, so
    # these are published directly. Offsets match the sensors' pose in
    # car/model.sdf.template (both live in the "chassis" link, which sits
    # at (0, 0, 0.25) relative to the model/base_link origin, with no
    # further per-sensor offset).
    imu_static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='imu_static_tf',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0.25',
            '--frame-id', 'car', '--child-frame-id', 'car/chassis/imu_sensor',
        ],
        parameters=[{'use_sim_time': True}],
    )

    navsat_static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='navsat_static_tf',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0.25',
            '--frame-id', 'car', '--child-frame-id', 'car/chassis/navsat_sensor',
        ],
        parameters=[{'use_sim_time': True}],
    )

    # IMU-only EKF that exists solely to bootstrap navsat_transform (see
    # ekf.yaml for why). Its own output isn't used for anything else.
    ekf_local = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_local',
        output='screen',
        parameters=[
            os.path.join(bringup_share, 'config', 'ekf.yaml'),
            {'use_sim_time': True},
        ],
        remappings=[
            ('odometry/filtered', '/odometry/filtered/local'),
        ],
    )

    # Converts the rover's lat/lon fix into a local ENU odometry estimate,
    # datum'd off the first GPS fix received (the car's spawn point).
    navsat_transform = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform',
        output='screen',
        parameters=[
            os.path.join(bringup_share, 'config', 'ekf.yaml'),
            {'use_sim_time': True},
        ],
        remappings=[
            ('gps/fix', '/navsat/rover'),
            ('imu', '/imu'),
            ('odometry/filtered', '/odometry/filtered/local'),
            ('odometry/gps', '/odometry/gps'),
        ],
    )

    # Fuses IMU + GPS-derived odometry into /odometry/filtered. This is the
    # estimate that gets compared against simulator ground truth.
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            os.path.join(bringup_share, 'config', 'ekf.yaml'),
            {'use_sim_time': True},
        ],
        remappings=[
            ('odometry/filtered', '/odometry/filtered'),
        ],
    )

    trajectory_publisher = Node(
        package='car_sim_trajectory',
        executable='trajectory_publisher',
        name='trajectory_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'target_distance_m': target_distance_m,
            'random_seed': random_seed,
        }],
    )

    accuracy_logger = Node(
        package='car_sim_analysis',
        executable='accuracy_logger',
        name='accuracy_logger',
        output='screen',
        parameters=[{
            'run_duration_s': run_duration_s,
            'target_distance_m': target_distance_m,
            'run_tag': run_tag,
            'use_sim_time': True,
        }],
    )

    # Give gz sim / the bridge a moment to come up before driving and logging.
    delayed_nodes = TimerAction(
        period=5.0,
        actions=[trajectory_publisher, accuracy_logger],
    )

    # Records the estimate vs. ground truth (plus raw sensor topics, for
    # good measure) over the whole run, so it can be replayed/plotted later
    # with car_sim_analysis's plot_bag script -- independent of the live CSV
    # accuracy_logger already writes. Started immediately (not delayed) so
    # it catches everything from t=0, and torn down by the same shutdown
    # event as everything else (SIGINT flushes and finalizes the bag).
    bag_record = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'record',
            '-o', f'/workspace/results/bag_{run_tag}',
            '--use-sim-time',
            '/clock', '/tf', '/tf_static',
            '/imu', '/navsat/rover', '/navsat/base',
            '/odometry/filtered', '/odometry/filtered/local', '/odometry/gps',
            '/odometry_ground_truth',
        ],
        output='screen',
    )

    # accuracy_logger exits on its own once it's written results/ (see
    # accuracy_logger.py); tear the rest of the launch down (and thus exit
    # the container) when that happens instead of leaving gz sim/EKF running
    # forever.
    shutdown_on_results_written = RegisterEventHandler(
        OnProcessExit(
            target_action=accuracy_logger,
            on_exit=[EmitEvent(event=Shutdown(reason='accuracy_logger finished'))],
        )
    )

    return LaunchDescription([
        gz_sim,
        bridge,
        bag_record,
        imu_static_tf,
        navsat_static_tf,
        ekf_local,
        navsat_transform,
        ekf_node,
        delayed_nodes,
        shutdown_on_results_written,
    ])
