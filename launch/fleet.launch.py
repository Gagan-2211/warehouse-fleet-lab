"""Gazebo server, one shared map server, and per robot its own AMCL, lidar transform and lane controller (src/fleet_control).
A robot on "baseline" gets Phase 2's Nav2 controller server and velocity smoother instead of our lane controller.
New in Phase 7: a robot named in the run folder's docking.json also gets a camera transform, a tote pose estimator and a docking supervisor (src/wdl_perception, src/wdl_docking). Without that file nothing is different.
run:=FOLDER is a run folder written by scripts/make_run.py. If any of these processes ends, the whole launch ends, so no robot is left driving blind."""
import json
import os
import re

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _required_exit_handler():
    # Keep fail-stop behaviour, but emit at most one global Shutdown event.
    # ROS Humble launch sets is_shutdown before Ctrl-C teardown. Multiple
    # required-process exit callbacks during teardown must not emit it again.
    requested = False

    def end(what):
        def on_exit(_event, launch_context):
            nonlocal requested
            if launch_context.is_shutdown or requested:
                return []
            requested = True
            return [Shutdown(reason=what + ' ended')]
        return on_exit

    return end


def setup(context):
    run = context.launch_configurations['run']; chosen = json.load(open(os.path.join(run, 'controllers.json'))); shared = os.path.join(ROOT, 'config', 'shared.yaml'); end = _required_exit_handler(); dock = os.path.join(run, 'docking.json'); eyes = json.load(open(dock)) if os.path.exists(dock) else {}
    out = [ExecuteProcess(cmd=['gzserver', '--verbose', '--seed', context.launch_configurations['seed'], '-s', 'libgazebo_ros_init.so', os.path.join(run, 'run.world'), '--ros-args', '--params-file', shared], output='screen', on_exit=end('Gazebo server')),
           Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen', on_exit=end('map server'), parameters=[shared, {'yaml_filename': os.path.join(ROOT, 'maps', 'surfaces.yaml')}]),
           Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map', output='screen', parameters=[shared])]
    for n in sorted(f[:3] for f in os.listdir(run) if re.fullmatch(r'R\d\d\.yaml', f)):
        tf = [('/tf', f'/{n}/tf'), ('/tf_static', f'/{n}/tf_static')]           # on one shared /tf every process had to read the positions of all eight robots. Both the container and what it loads need the rename
        conf = os.path.join(run, n+'.yaml'); part = lambda pkg, plugin, name, params, remap=(): ComposableNode(package=pkg, plugin=plugin, name=name, namespace=n, parameters=params, remappings=list(remap)+tf)
        nav2 = chosen[n]['controller'] == 'baseline'
        out.append(Node(package='nav2_controller', executable='controller_server', namespace=n, output='screen', parameters=[conf], remappings=[('cmd_vel', 'cmd_vel_raw')]+tf, on_exit=end(n+' controller')) if nav2 else       # own process: inside the container it crashes on shutdown
                   Node(package='fleet_control', executable='lane_controller', name='lane_controller', namespace=n, output='screen', parameters=[conf], remappings=[('cmd_vel', 'cmd_vel_request')], on_exit=end(n+' controller')))
        out.append(ComposableNodeContainer(name='nav', namespace=n, package='fleet_control', executable='container', output='screen', parameters=[conf], remappings=tf, on_exit=end(n+' navigation'), composable_node_descriptions=[
            part('tf2_ros', 'tf2_ros::StaticTransformBroadcasterNode', 'lidar_tf', [{'frame_id': n+'/base_footprint', 'child_frame_id': n+'/lidar', 'translation.x': 0.202, 'translation.y': 0.0, 'translation.z': 0.0945, 'rotation.x': 0.0, 'rotation.y': 0.0, 'rotation.z': 0.0, 'rotation.w': 1.0}]),
            *([part('tf2_ros', 'tf2_ros::StaticTransformBroadcasterNode', 'dock_camera_tf', [{'frame_id': n+'/base_footprint', 'child_frame_id': n+'/dock_camera', **eyes[n]['camera']}])] if n in eyes else []),
            part('nav2_amcl', 'nav2_amcl::AmclNode', 'amcl', [conf]),
            *([part('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother', 'velocity_smoother', [conf], [('cmd_vel', 'cmd_vel_raw'), ('cmd_vel_smoothed', 'cmd_vel_request')])] if nav2 else []),
            part('nav2_lifecycle_manager', 'nav2_lifecycle_manager::LifecycleManager', 'lifecycle_manager', [conf])]))
        if n in eyes:                                                           # the supervisor's wheel commands go through the actuator lease; the lane controller says nothing without a goal of its own, and the agent never gives both an order
            own = {'use_sim_time': True, 'base_frame': n+'/base_footprint'}; cam = 'dock_camera/depth/'
            out.append(Node(package='wdl_perception', executable='tote_pose_node', name='tote_pose', namespace=n, output='screen', parameters=[own, eyes[n]['estimator']], remappings=[('depth', cam+'image_raw'), ('camera_info', cam+'camera_info')]+tf, on_exit=end(n+' tote pose estimator')))
            out.append(Node(package='wdl_docking', executable='docking_supervisor', name='docking_supervisor', namespace=n, output='screen', parameters=[own, {'odom_frame': n+'/odom'}, eyes[n]['supervisor']], remappings=[('docking_vel', 'cmd_vel_request'), ('scan', 'dock_scan')]+tf, on_exit=end(n+' docking supervisor')))
    return out


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('run'), DeclareLaunchArgument('seed', default_value='1'), OpaqueFunction(function=setup)])
