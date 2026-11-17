"""Run one trajectory-tracking experiment (Gazebo must already be running).

    ros2 launch fxt_asmc_controller track.launch.py
    ros2 launch fxt_asmc_controller track.launch.py start_x:=0.3 start_y:=-0.4 run_name:=S1_start3
    ros2 launch fxt_asmc_controller track.launch.py trajectory:=eight
    ros2 launch fxt_asmc_controller track.launch.py disturbance:=true run_name:=S2_fxt
    ros2 launch fxt_asmc_controller track.launch.py disturbance:=true inner_loop:=false run_name:=S2_kin
    ros2 launch fxt_asmc_controller track.launch.py tau_v:=0.4 tau_w:=0.2 run_name:=S4_wrong_tau
    ros2 launch fxt_asmc_controller track.launch.py disturbance:=true inner_controller:=casmc run_name:=S5_casmc

Real robot: add sim:=false (wall clock instead of Gazebo's /clock) and a safety radius, e.g.
    ros2 launch fxt_asmc_controller track.launch.py sim:=false max_range:=2.5 run_name:=R1_a
and cmd_stamped:=false if the robot's /cmd_vel is geometry_msgs/Twist.

Any argument left out uses the value in config/fxt_params.yaml (controller) or the
defaults of disturbance_node.py (v_step, v_noise, v_on / v_on_frac, w_step, w_noise, w_on / w_on_frac).
Each run is one complete lap of the reference (laps:=2 for two); the launch ends when the
controller has stopped the robot at the end point.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

CTRL_ARGS = ['trajectory', 'size', 'v_ref', 'laps', 'duration', 'start_x', 'start_y', 'start_yaw', 'run_name',
             'inner_loop', 'tau_v', 'tau_w', 'inner_controller', 'casmc_lam', 'casmc_beta',
             'max_range', 'cmd_stamped']
DIST_ARGS = ['v_step', 'v_noise', 'v_on', 'v_on_frac', 'w_step', 'w_noise', 'w_on', 'w_on_frac']
STRINGS = {'trajectory', 'run_name', 'inner_controller'}
BOOLS = {'inner_loop', 'cmd_stamped'}


def collect(context, names):
    out = {}
    for name in names:
        val = context.launch_configurations.get(name, '')
        if val == '':
            continue
        if name in STRINGS:
            out[name] = val
        elif name in BOOLS:
            out[name] = val.lower() in ('true', '1', 'yes')
        else:
            out[name] = float(val)
    return out


def make_nodes(context):
    share = get_package_share_directory('fxt_asmc_controller')
    params = [os.path.join(share, 'config', 'fxt_params.yaml')]
    sim = context.launch_configurations.get('sim', 'true').lower() in ('true', '1', 'yes')
    ctrl_over = {'use_sim_time': sim, **collect(context, CTRL_ARGS)}
    params.append(ctrl_over)
    stamped = ctrl_over.get('cmd_stamped', True)
    disturb = context.launch_configurations.get('disturbance', 'false').lower() in ('true', '1', 'yes')

    controller = Node(package='fxt_asmc_controller', executable='fxt_controller', output='screen',
                      emulate_tty=True, parameters=params,
                      remappings=([('cmd_vel', 'cmd_vel_raw')] if disturb else []) + [('cmd_vel_stop', 'cmd_vel')])
    actions = [controller,
               RegisterEventHandler(OnProcessExit(target_action=controller,
                                                  on_exit=[EmitEvent(event=Shutdown(reason='run finished'))]))]
    if disturb:
        actions.append(Node(package='fxt_asmc_controller', executable='disturbance', output='screen',
                            emulate_tty=True,
                            parameters=[{'use_sim_time': sim, 'cmd_stamped': stamped,
                                         **collect(context, DIST_ARGS)}]))
    return actions


def generate_launch_description():
    args = [DeclareLaunchArgument(n, default_value='') for n in CTRL_ARGS + DIST_ARGS]
    args.append(DeclareLaunchArgument('disturbance', default_value='false',
                                      description='insert the disturbance injector between controller and robot'))
    args.append(DeclareLaunchArgument('sim', default_value='true',
                                      description='true: Gazebo (/clock), false: real robot (wall clock)'))
    return LaunchDescription(args + [OpaqueFunction(function=make_nodes)])
