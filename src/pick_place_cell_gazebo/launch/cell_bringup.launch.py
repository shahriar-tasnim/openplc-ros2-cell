"""
cell_bringup.launch.py -- ONE-COMMAND launch for the UR5e pick-and-place cell.

Starts everything in the correct order with delays so the Modbus bridge is
up before the PLC-facing nodes (avoids the coil-write binding problem):

  0s  : Gazebo + UR5e + controllers (cell_sim.launch.py)
  5s  : rtf_monitor        (experiment kit: publishes /cell/rtf)
  6s  : modbus_bridge      (must be up before OpenPLC starts)
        or ros_sequencer    (experiment kit, controller:=ros: PLC logic in ROS, no OpenPLC)
  8s  : gazebo_robot        (UR5e motion node)
  9s  : conveyor
 10s  : grasp_manager
 11s  : label_detector
 12s  : sorter
 13s  : part_spawner        (single randomized feeder)

You still start the OpenPLC Runtime yourself, LAST, after this is up
(Connect -> transfer -> Start), then Reset -> Start to run cycles.
The experiment kit's run_campaign.py sends Reset and Start for you.

Usage:
  ros2 launch pick_place_cell_gazebo cell_bringup.launch.py

Faster robot example:
  ros2 launch pick_place_cell_gazebo cell_bringup.launch.py robot_speed_scale:=0.75

[experiment kit] Every argument below defaults to the original behaviour, so the
plain command above runs the cell exactly as in the conference study, plus
the RTF monitor. Example of a fully specified run:
  ros2 launch pick_place_cell_gazebo cell_bringup.launch.py \
      robot_speed_scale:=1.0 min_move_time:=0.20 done_hold:=0.2 \
      sim_clock_timers:=true headless:=true parcel_seed:=101
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# (name, default, type, description) -- defaults reproduce the original cell
ARGS = [
    ('robot_speed_scale', '0.60', float, 'UR5e trajectory speed scale, 0.10 to 1.00'),
    ('min_move_time', '0.45', float, 'Minimum duration of one motion segment (s)'),
    ('trajectory_margin', '1.15', float, 'Safety margin on segment duration'),
    ('done_hold', '1.0', float, 'Length of the RobotDone pulse (s)'),
    ('sim_clock_timers', 'false', bool,
     'true = robot, conveyor, sorter and grasp manager run on simulation time'),
    ('confirm_frames', '2', int, 'Consecutive matching ArUco detections needed'),
    ('vision_timeout', '1.0', float, 'Seconds before the sorter falls back'),
    ('gate_on_active_id', 'true', bool, 'false = camera alone decides the class'),
    ('sorter_fallback', 'active_id', str, "Fallback after timeout: 'active_id' or 'reject'"),
    ('exchange_period', '0.1', float, 'Modbus bridge exchange period (s)'),
    ('conveyor_speed', '0.50', float, 'Belt speed (m/s)'),
    ('parcel_seed', '-1', int, 'Parcel order seed; -1 = random'),
    ('world', '', str, 'World SDF; empty = installed cell_world.sdf'),
    ('headless', 'false', str, 'true = Gazebo server only (no GUI)'),
    ('rtf_monitor', 'true', str, 'Start the RTF monitor node'),
    ('controller', 'plc', str,
     "'plc' = OpenPLC through the Modbus bridge; 'ros' = ROS-only sequencer (no PLC, no Modbus)"),
    ('scan_period', '0.02', float, 'ROS sequencer scan period (s); controller:=ros only'),
]


def generate_launch_description():
    gazebo_pkg = get_package_share_directory('pick_place_cell_gazebo')
    cfg = {name: LaunchConfiguration(name) for name, *_ in ARGS}

    def pv(name, typ):
        return ParameterValue(cfg[name], value_type=typ)

    cell = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_pkg, 'launch', 'cell_sim.launch.py')),
        launch_arguments={'world': cfg['world'], 'headless': cfg['headless']}.items())

    sim_time = pv('sim_clock_timers', bool)

    def ctrl(exe, parameters=None):
        return Node(package='pick_place_cell_controller',
                    executable=exe, output='screen',
                    parameters=parameters or [])

    robot = ctrl('gazebo_robot', [{
        'speed_scale': pv('robot_speed_scale', float),
        'min_move_time': pv('min_move_time', float),
        'trajectory_margin': pv('trajectory_margin', float),
        'done_hold': pv('done_hold', float),
        'sim_clock_timers': sim_time,
        'use_sim_time': sim_time,
    }])
    conveyor = ctrl('conveyor', [{
        'speed': pv('conveyor_speed', float),
        'sim_clock_timers': sim_time,
        'use_sim_time': sim_time,
    }])
    grasp = ctrl('grasp_manager', [{'use_sim_time': sim_time}])
    sorter = ctrl('sorter', [{
        'confirm_frames': pv('confirm_frames', int),
        'vision_timeout': pv('vision_timeout', float),
        'gate_on_active_id': pv('gate_on_active_id', bool),
        'fallback': pv('sorter_fallback', str),
        'sim_clock_timers': sim_time,
        'use_sim_time': sim_time,
    }])
    use_ros = PythonExpression(["'", cfg['controller'], "' == 'ros'"])
    use_plc = PythonExpression(["'", cfg['controller'], "' != 'ros'"])
    bridge = Node(package='pick_place_cell_controller', executable='modbus_bridge', output='screen',
                  parameters=[{'exchange_period': pv('exchange_period', float)}],
                  condition=IfCondition(use_plc))
    sequencer = Node(package='pick_place_cell_controller', executable='ros_sequencer', output='screen',
                     parameters=[{'scan_period': pv('scan_period', float)}],
                     condition=IfCondition(use_ros))
    spawner = ctrl('part_spawner', [{'seed': pv('parcel_seed', int)}])
    rtf = Node(package='pick_place_cell_controller', executable='rtf_monitor',
               output='screen', condition=IfCondition(cfg['rtf_monitor']))

    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=desc)
         for n, d, _t, desc in ARGS] + [
            cell,                                                 # 0s
            TimerAction(period=5.0, actions=[rtf]),
            TimerAction(period=6.0, actions=[bridge, sequencer]),
            TimerAction(period=8.0, actions=[robot]),
            TimerAction(period=9.0, actions=[conveyor]),
            TimerAction(period=10.0, actions=[grasp]),
            TimerAction(period=11.0, actions=[ctrl('label_detector')]),
            TimerAction(period=12.0, actions=[sorter]),
            TimerAction(period=13.0, actions=[spawner]),
        ])
