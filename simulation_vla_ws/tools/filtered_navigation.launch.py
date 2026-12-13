"""Start the existing Nav2 configuration using the Project 3 filtered scan.

  ros2 launch tools/filtered_navigation.launch.py map:=$HOME/waffle_mpx/maps/project3_arena.yaml
  ros2 launch tools/filtered_navigation.launch.py map:=... controller:=dwb   # DWB instead of MPPI
  ros2 launch tools/filtered_navigation.launch.py map:=... profile:=mission  # settings for learning/mission.py (inflation 0.20 m)
  ... profile:=mission rviz:=true      # + RViz (nav2_bringup's nav2 view)

profile:=mission also gives AMCL the start mark as its initial pose (from learning_runs/arena-frame.json): without one
AMCL publishes no map frame, the global costmap waits for map -> base_link, and the lifecycle manager aborts the
whole bringup after 60 s (planner_server, bt_navigator stay inactive and every goal is rejected).
"""

from pathlib import Path
import sys
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml
import yaml

DWB_BLOCK = Path(__file__).with_name('dwb_follow_path.yaml')
FRAME_FILE = Path.home()/'waffle_mpx/learning_runs/arena-frame.json'
MISSION_BT = Path(__file__).resolve().parent/'bt/navigate_to_pose_mission.xml'
UNMAPPED_CLOUD = Path(__file__).with_name('unmapped_cloud.py')
MISSION_VX = 0.20    # m/s forward limit of profile:=mission (controller and velocity smoother)
MISSION_WZ = 0.30    # rad/s turn limit (controller, rotation shim, smoother; 0.5 until 2026-12-13, user: turn slower)
SPIN_WZ = (0.10, 0.30)   # rad/s min / max of the recovery spin (stock 0.4 / 1.0 spun past the mission turn limit)
# Second observation source of both costmaps in profile:=mission: lidar returns off the map grown 13 cm (see
# tools/unmapped_cloud.py). Marking only; the scan source still clears by raytracing.
UNMAPPED_SOURCE = dict(topic='/unmapped_cloud', data_type='PointCloud2', marking=True, clearing=False,
                       min_obstacle_height=0.0, max_obstacle_height=2.0, obstacle_min_range=0.0,
                       obstacle_max_range=1.2)


def start_pose_on_map(frame_file=FRAME_FILE):
    """Map pose (x, y, yaw) of the drawn start mark, through the drawing -> map transform mission.py saved."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'learning'))
    import json
    import mission_geometry as G
    d = json.loads(Path(frame_file).read_text())
    arena = G.load_arena(d.get('arena', G.ARENA_FILE))
    return G.SE2.from_dict(d['transform']).pose(arena['start'])


def map_resolution(map_yaml):
    """Cell size (m) of a map_server YAML."""
    return float(yaml.safe_load(Path(map_yaml).read_text())['resolution'])


def start_keepout(map_yaml):
    """Keepout mask of every zone (items are below the lidar) on the grid of map_yaml (the map Nav2 loads), written
    next to the frame; mission.py rewrites it as items are collected. None without a frame file."""
    if not FRAME_FILE.exists():
        return None
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'learning'))
    import json
    import mission_geometry as G
    d = json.loads(FRAME_FILE.read_text())
    arena = G.load_arena(d.get('arena', G.ARENA_FILE))
    m = G.load_map(map_yaml)
    return G.write_keepout(m, arena, G.SE2.from_dict(d['transform']), arena['zones'], FRAME_FILE.with_name('keepout.yaml'))


def mission_profile(source, controller, zones=False):
    """learning/mission.py settings for the 2.4 x 2.0 m arena: the stock 0.25 m / 0.25 rad goal tolerance is wider
    than the 0.15 m search radius precise_dock starts with, the 0.70 m inflation covers most of the arena, and
    0.26 m/s skids on the carpet."""
    params = yaml.safe_load(Path(source).read_text())
    ctl = params['controller_server']['ros__parameters']
    # Nav2 only has to bring the robot near the look / bin poses: precise_dock searches 15 cm around the item and
    # go_odom does the last bin approach. 5 cm / 0.1 rad made MPPI dither at every goal (user OK 2026-12-07 17:25).
    ctl['general_goal_checker'].update(xy_goal_tolerance=0.10, yaw_goal_tolerance=0.26)
    # Turning at 0.5 rad/s (was 0.8): less scan smear, and less time with /scan_steady held back.
    # Forward 0.20 m/s (0.15 until 2026-12-11; the user asked for a brisker patrol). 0.26 m/s skidded on the carpet.
    if controller == 'mppi':
        ctl['FollowPath'].update(vx_max=MISSION_VX, vx_min=-0.10, wz_max=MISSION_WZ)
        # Short arena goals (zone1 look pose: 0.44 m away, 90 deg turn) left MPPI stalled near the goal for 20 s twice
        # ('Failed to make progress'); only the recovery's 90 deg spin got it there (real 2026-12-07 17:37). Turn in
        # place to the path's heading first and to the goal heading at the end; MPPI only drives in between.
        # Lyrical wants the primary controller as a namespace holding its own plugin and parameters.
        mppi = ctl['FollowPath']
        ctl['FollowPath'] = dict(
            plugin='nav2_rotation_shim_controller::RotationShimController',
            primary_controller=mppi,
            angular_dist_threshold=0.6, forward_sampling_distance=0.3, rotate_to_heading_angular_vel=MISSION_WZ,
            max_angular_accel=1.6, simulate_ahead_time=1.0, rotate_to_goal_heading=True)
    else:
        ctl['FollowPath'].update(max_vel_x=MISSION_VX, max_speed_xy=MISSION_VX, max_vel_theta=MISSION_WZ)
    smoother = params['velocity_smoother']['ros__parameters']
    smoother.update(max_velocity=[MISSION_VX, 0.0, MISSION_WZ], min_velocity=[-0.10, 0.0, -MISSION_WZ])
    for name in ('local_costmap', 'global_costmap'):
        cm = params[name][name]['ros__parameters']
        # Tight arena (user 2026-12-07: 'cut the costmap more aggressively'): the cost falls off within 0.20 m, so the
        # I1 stub - zone3 gap and the corridors between zones stay plannable.
        cm['inflation_layer'].update(inflation_radius=0.20, cost_scaling_factor=10.0)
        if name == 'global_costmap':
            # Far returns smear most and the walls are on the map already: mark lidar obstacles within 1.2 m only.
            cm['obstacle_layer']['scan'].update(obstacle_max_range=1.2, raytrace_max_range=2.0)
        # The planner keeps a point 0.135 m off obstacles and the BT checks the path with a 0.12 m octagon, but the
        # base is 0.16 m to the side: 2026-12-10 21:40 the path ran 12-15 cm beside an upright PET (its top reaches the
        # scan plane), the collision monitor held the robot for 100 s and Nav2 never replanned. Returns off the map
        # come in again grown 13 cm (tools/unmapped_cloud.py); walls and bins keep their size (a costmap-wide padding
        # closed the way to the bin survey pose).
        layer = cm['voxel_layer' if name == 'local_costmap' else 'obstacle_layer']
        layer['observation_sources'] = f"{layer['observation_sources']} unmapped"
        layer['unmapped'] = dict(UNMAPPED_SOURCE)
        # Zones still holding an item (below the lidar): the keepout mask is read by a second static layer placed
        # before the inflation, so the zones are inflated like walls. The stock KeepoutFilter runs after inflation:
        # the planner then took an 11 cm gap between the I1 stub and zone3, and the robot got stuck there.
        cm['filters'] = [f for f in cm.get('filters', []) if f != 'keepout_filter']
        if not cm['filters']:
            del cm['filters']     # an empty list has no parameter type: the costmap constructor throws on it
        if not zones:
            continue              # zones:=false (default since 2026-12-07 17:15, user): no virtual zone obstacles
        cm['plugins'] = [p for p in cm['plugins'] if p != 'inflation_layer'] + ['zone_layer', 'inflation_layer']
        cm['zone_layer'] = dict(plugin='nav2_costmap_2d::StaticLayer', map_topic='/keepout_filter_mask',
                                map_subscribe_transient_local=True, subscribe_to_updates=False)
        # A StaticLayer overwrites the layers below it by default, and the mask's free cells wiped the walls and the
        # lidar obstacles (2026-12-07: walls read 0, NavFn planned straight into the I1 stub). use_maximum is a
        # costmap-level parameter (StaticLayer reads it from the node, not from the layer).
        cm['use_maximum'] = True
    amcl = params['amcl']['ros__parameters']
    amcl.update(update_min_d=0.05, update_min_a=0.10)    # small arena: update the pose every 5 cm / 6 deg
    # The scan is stamped a few ms after the newest odom TF; base_shift_correction looks odom up at the scan stamp,
    # fails ("extrapolation into the future"), and collision_monitor stops the robot every second or so.
    params['collision_monitor']['ros__parameters']['base_shift_correction'] = False
    # Recoveries (spin, backup) projected 2 s ahead into the zones next to the robot and refused ('Collision Ahead'),
    # so a stuck robot never turned around. Look 0.5 s ahead instead.
    params['behavior_server']['ros__parameters']['simulate_ahead_time'] = 0.5
    params['behavior_server']['ros__parameters'].update(min_rotational_vel=SPIN_WZ[0], max_rotational_vel=SPIN_WZ[1])
    # Path check with the planner's own robot size (see tools/bt/navigate_to_pose_mission.xml).
    params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(MISSION_BT)
    # Stops at the arena's corners and the collision monitor's approach slow-down: 10 s for 8 cm was too tight.
    ctl['progress_checker']['movement_time_allowance'] = 20.0
    if FRAME_FILE.exists():
        x, y, yaw = start_pose_on_map()
        amcl.update(set_initial_pose=True, initial_pose=dict(x=float(x), y=float(y), z=0.0, yaw=float(yaw)))
        print(f'[mission] AMCL 초기 위치 = 출발점: 지도 ({x:+.3f}, {y:+.3f}) m, {yaw*57.29578:+.1f}도 ({FRAME_FILE})')
    else:
        print(f'[mission] {FRAME_FILE} 없음: 60초 안에 RViz 2D Pose Estimate로 초기 위치를 찍어야 Nav2가 다 켜집니다')
    with tempfile.NamedTemporaryFile('w', prefix='nav2_mission_', suffix='.yaml', delete=False) as copy:
        yaml.safe_dump(params, copy, sort_keys=False)
    return Path(copy.name)


def nav2_with_controller(context):
    bringup = Path(get_package_share_directory('turtlebot3_manipulation_bringup'))
    nav2 = Path(get_package_share_directory('nav2_bringup'))
    source = bringup / 'config/nav2.yaml'
    controller = LaunchConfiguration('controller').perform(context)
    if controller == 'dwb':
        # Replace the whole FollowPath block: MPPI and DWB both use the key 'critics' with different names.
        params = yaml.safe_load(source.read_text())
        params['controller_server']['ros__parameters']['FollowPath'] = yaml.safe_load(DWB_BLOCK.read_text())['FollowPath']
        with tempfile.NamedTemporaryFile('w', prefix='nav2_dwb_', suffix='.yaml', delete=False) as copy:
            yaml.safe_dump(params, copy, sort_keys=False)
        source = Path(copy.name)
    elif controller != 'mppi':
        raise RuntimeError(f"controller must be 'mppi' or 'dwb', not {controller!r}")
    profile = LaunchConfiguration('profile').perform(context)
    if profile == 'mission':
        source = mission_profile(source, controller, LaunchConfiguration('zones').perform(context).lower() == 'true')
    elif profile != 'stock':
        raise RuntimeError(f"profile must be 'stock' or 'mission', not {profile!r}")

    scan_parameters = (
        'amcl.ros__parameters.scan_topic',
        'local_costmap.local_costmap.ros__parameters.voxel_layer.scan.topic',
        'global_costmap.global_costmap.ros__parameters.obstacle_layer.scan.topic',
        'collision_monitor.ros__parameters.scan.topic',
    )
    parameters = dict.fromkeys(scan_parameters, '/scan_filtered')
    # /scan_steady (scan_self_filter.py, no scans while turning fast) is published but not used yet: with it the
    # real AMCL never published the map frame (2026-12-07 17:00, not yet understood). Everything reads /scan_filtered.
    # The arena's short goals can be closer than the stock 0.5 m progress radius.
    parameters['controller_server.ros__parameters.progress_checker.required_movement_radius'] = '0.08'
    # Both costmaps on the map's grid (0.025 m since 2026-12-10, stock 0.05). The global costmap follows the static
    # map's grid anyway; the rolling local costmap only reads `resolution`. The keepout mask (zone_layer) is written on
    # the map's grid too (mission_geometry.write_keepout, patrol.write_item_keepout).
    resolution = map_resolution(LaunchConfiguration('map').perform(context))
    for name in ('local_costmap', 'global_costmap'):
        parameters[f'{name}.{name}.ros__parameters.resolution'] = f'{resolution:g}'
    params = RewrittenYaml(
        source_file=str(source),
        param_rewrites=parameters,
        convert_types=True,
    )
    actions = []
    if profile == 'mission':
        actions.append(ExecuteProcess(
            cmd=[sys.executable, str(UNMAPPED_CLOUD), '--map', LaunchConfiguration('map').perform(context)],
            name='project3_unmapped_cloud', output='screen'))
    zones = LaunchConfiguration('zones').perform(context).lower() == 'true'
    keepout = start_keepout(LaunchConfiguration('map').perform(context)) if profile == 'mission' and zones else None
    if keepout:
        print(f'[mission] 진입 금지 구역 = 구역 3개 (벽처럼 부풀림): {keepout}')
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        # Plain rviz2 process: including nav2_bringup's rviz_launch.py leaks its namespace:=navigation default into
        # bringup_launch.py, which then puts every Nav2 node (and its /tf remap) under /navigation and never sees odom.
        actions.append(ExecuteProcess(cmd=['rviz2', '-d', str(nav2 / 'rviz/nav2_default_view.rviz')], name='rviz2',
                                      output='log'))
    return actions + [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav2 / 'launch/bringup_launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': 'false',
            'params_file': params,
            'use_keepout_zones': 'true' if keepout else 'false',
            'keepout_mask': str(keepout or ''),
            'use_speed_zones': 'false',
        }.items(),
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path to the saved map YAML'),
        DeclareLaunchArgument('controller', default_value='mppi', choices=['mppi', 'dwb'],
                              description='controller_server FollowPath plugin'),
        DeclareLaunchArgument('profile', default_value='stock', choices=['stock', 'mission'],
                              description='mission: goal tolerance 10 cm / 15 deg, 0.20 m/s, inflation 0.20 m, '
                                          'AMCL starts at the start mark'),
        DeclareLaunchArgument('zones', default_value='false', choices=['true', 'false'],
                              description='mission: also mark the uncollected zones as obstacles (items are below the lidar)'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false'],
                              description='also open RViz with the Nav2 view'),
        ExecuteProcess(
            cmd=[sys.executable, str(Path(__file__).with_name('scan_self_filter.py'))],
            name='project3_scan_self_filter',
            output='screen',
        ),
        OpaqueFunction(function=nav2_with_controller),
    ])
