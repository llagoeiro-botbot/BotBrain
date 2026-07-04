#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""Simulated TurtleBot3 interface launch.

Loaded transparently by bot_bringup when `robot_model: "tb3_sim"`. Starts the
sensor+camera bridge and the command bridge as lifecycle nodes.

When `auto_start:=true` (default) the nodes are configured and activated
automatically, so the simulator interface works standalone. Set
`auto_start:=false` when the lifecycle is managed externally (bot_state_machine).
"""
import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, EmitEvent
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch.event_handlers import OnProcessStart
from launch_ros.events.lifecycle import ChangeState
from launch.events import matches_action
from lifecycle_msgs.msg import Transition


def generate_launch_description():

    launch_dir = os.path.dirname(os.path.abspath(__file__))
    workspace_dir = os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.dirname(os.path.dirname(launch_dir)))))
    config_file = os.path.join(workspace_dir, 'robot_config.yaml')
    with open(config_file, 'r') as f:
        config = yaml.safe_load(f)['robot_configuration']

    robot_name = config['robot_name']
    prefix = robot_name + '/' if robot_name != '' else ''
    # In simulation, messages/commands live on the /clock timeline.
    use_sim_time = config.get('simulation', False)

    auto_start_arg = DeclareLaunchArgument(
        'auto_start', default_value='false',
        description='Automatically configure+activate the lifecycle nodes.')
    auto_start = LaunchConfiguration('auto_start')

    read_node = LifecycleNode(
        package='tb3_sim_pkg',
        executable='tb3_sim_read.py',
        parameters=[{'prefix': prefix, 'use_sim_time': use_sim_time}],
        name='robot_read_node',
        namespace=robot_name,
        output='screen',
    )

    write_node = LifecycleNode(
        package='tb3_sim_pkg',
        executable='tb3_sim_write.py',
        parameters=[{'prefix': prefix, 'use_sim_time': use_sim_time}],
        name='robot_write_node',
        namespace=robot_name,
        output='screen',
    )

    def auto_lifecycle(node):
        """Configure on process start, then activate once it reaches 'inactive'."""
        configure = RegisterEventHandler(
            OnProcessStart(
                target_action=node,
                on_start=[EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(node),
                    transition_id=Transition.TRANSITION_CONFIGURE))]),
            condition=IfCondition(auto_start))
        activate = RegisterEventHandler(
            OnStateTransition(
                target_lifecycle_node=node,
                goal_state='inactive',
                entities=[EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(node),
                    transition_id=Transition.TRANSITION_ACTIVATE))]),
            condition=IfCondition(auto_start))
        return [configure, activate]

    return LaunchDescription([
        read_node,
        write_node,

        # Handlers
        # auto_start_arg,
        # *auto_lifecycle(read_node),
        # *auto_lifecycle(write_node),
    ])
