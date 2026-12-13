# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='turtlesim', executable='turtlesim_node',
             name='turtlesim', output='screen'),
        Node(package='turtle_love', executable='love_drawer_left',
             name='love_drawer_left', output='screen'),
        Node(package='turtle_love', executable='love_drawer_right',
             name='love_drawer_right', output='screen'),
        # 延后 2 s 启动协调节点，确保仿真与绘制节点已就绪
        TimerAction(period=2.0, actions=[
            Node(package='turtle_love', executable='love_coordinator',
                 name='love_coordinator', output='screen'),
        ]),
    ])
