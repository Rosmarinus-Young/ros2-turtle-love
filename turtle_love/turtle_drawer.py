# -*- coding: utf-8 -*-
"""半心轨迹绘制节点，通过 side 配置区分左右两侧海龟。"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String
from turtlesim.msg import Pose
from turtlesim.srv import SetPen

from turtle_love.heart_geometry import half_waypoints

# 闭环比例控制参数（与表 4 对应）
TIMER_PERIOD = 0.04        # 25 Hz 控制周期
MAX_LINEAR_VEL = 2.0       # 最大线速度
MIN_LINEAR_VEL = 0.6       # 最小推进线速度，避免近点停滞
MAX_ANGULAR_VEL = 2.4      # 最大角速度
K_LINEAR = 4.0             # 线速度比例增益
K_ANGULAR = 2.0            # 角速度比例增益
ANGLE_THRESHOLD = 0.55     # 姿态切换阈值（rad）
ARRIVAL_TOLERANCE = 0.06   # 航点到达阈值（画布单位）

SIDE_CONFIG = {
    'left': {
        'node_name': 'love_drawer_left',
        'turtle': 'turtle1',
        'state_topic': '/love/state_left',
        'home': (5.42, 6.20),
        'pen_color': (255, 60, 100),
    },
    'right': {
        'node_name': 'love_drawer_right',
        'turtle': 'turtle2',
        'state_topic': '/love/state_right',
        'home': (5.67, 6.20),
        'pen_color': (255, 60, 100),
    },
}


def normalize_angle(angle):
    """将角度归一化到 [-π, π]。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, limit):
    """对称限幅到 [-limit, limit]。"""
    return max(-limit, min(limit, value))


class TurtleDrawer(Node):
    """单侧半心绘制节点，实现 WAIT -> DRAW -> WAIT_HOME -> HOME -> END 状态机。"""

    def __init__(self, side):
        cfg = SIDE_CONFIG[side]
        super().__init__(cfg['node_name'])
        self.side = side
        self.turtle = cfg['turtle']
        self.home_point = cfg['home']
        self.pen_color = cfg['pen_color']
        self.draw_waypoints = half_waypoints(side)

        self.state = 'WAIT'
        self.pose = None
        self.waypoints = []
        self.wp_idx = 0
        self.start_time = None
        self.max_arrival_error = 0.0
        self.pen_future = None
        self.min_x = float('inf')
        self.max_x = float('-inf')
        self.min_y = float('inf')
        self.max_y = float('-inf')
        self.start_pose = None
        self.end_pose = None

        self.cmd_pub = self.create_publisher(Twist, f'/{self.turtle}/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, cfg['state_topic'], 10)
        self.pose_sub = self.create_subscription(
            Pose, f'/{self.turtle}/pose', self.on_pose, 10)
        self.cmd_sub = self.create_subscription(
            String, '/love/command', self.on_command, 10)
        self.pen_cli = self.create_client(SetPen, f'/{self.turtle}/set_pen')

        self.timer = self.create_timer(TIMER_PERIOD, self.on_timer)
        self.publish_state('waiting')
        self.get_logger().info(
            f'[{self.side}] 绘制节点已就绪（绑定 /{self.turtle}，共 {len(self.draw_waypoints)} 个航点），等待 draw 命令...')

    def publish_state(self, text):
        msg = String()
        msg.data = text
        self.state_pub.publish(msg)

    def set_pen(self, off, width=2):
        if not self.pen_cli.service_is_ready():
            self.pen_future = None
            return
        req = SetPen.Request()
        req.r, req.g, req.b = self.pen_color
        req.width = width
        req.off = 1 if off else 0
        self.pen_future = self.pen_cli.call_async(req)

    def stop_turtle(self):
        self.cmd_pub.publish(Twist())

    def on_pose(self, msg):
        self.pose = msg
        if self.state == 'DRAW' and self.pen_future is None:
            self.min_x = min(self.min_x, msg.x)
            self.max_x = max(self.max_x, msg.x)
            self.min_y = min(self.min_y, msg.y)
            self.max_y = max(self.max_y, msg.y)

    def on_command(self, msg):
        cmd = msg.data.strip().lower()
        # 幂等状态迁移：仅在 WAIT 响应 draw，仅在 WAIT_HOME 响应 home
        if cmd == 'draw' and self.state == 'WAIT':
            self.waypoints = list(self.draw_waypoints)
            self.wp_idx = 0
            self.max_arrival_error = 0.0
            self.min_x = float('inf')
            self.max_x = float('-inf')
            self.min_y = float('inf')
            self.max_y = float('-inf')
            self.start_pose = (self.pose.x, self.pose.y) if self.pose else None
            self.start_time = time.monotonic()
            self.set_pen(off=False, width=2)
            self.state = 'DRAW'
            self.publish_state('drawing')
            self.get_logger().info(f'[{self.side}] 收到 draw 命令，落笔开始绘制')
        elif cmd == 'home' and self.state == 'WAIT_HOME':
            self.waypoints = [self.home_point]
            self.wp_idx = 0
            self.set_pen(off=True, width=2)
            self.state = 'HOME'
            self.get_logger().info(
                f'[{self.side}] 收到 home 命令，抬笔返回中心 {self.home_point}')

    def track(self):
        """按分层比例控制律跟踪当前航点序列，全部到达后返回 True。"""
        if self.pose is None:
            return False

        # 等待异步画笔服务完成，避免起笔漏画或回归拖痕（回调中不嵌套自旋）
        if self.pen_future is not None and not self.pen_future.done():
            return False
        self.pen_future = None

        while self.wp_idx < len(self.waypoints):
            tx, ty = self.waypoints[self.wp_idx]
            dist = math.hypot(tx - self.pose.x, ty - self.pose.y)
            if dist <= ARRIVAL_TOLERANCE:
                if self.state == 'DRAW':
                    self.max_arrival_error = max(self.max_arrival_error, dist)
                self.wp_idx += 1
            else:
                break

        if self.wp_idx >= len(self.waypoints):
            self.stop_turtle()
            return True

        tx, ty = self.waypoints[self.wp_idx]
        dx = tx - self.pose.x
        dy = ty - self.pose.y
        dist = math.hypot(dx, dy)
        target_theta = math.atan2(dy, dx)
        dtheta = normalize_angle(target_theta - self.pose.theta)

        twist = Twist()
        if abs(dtheta) > ANGLE_THRESHOLD:
            twist.linear.x = 0.0
            twist.angular.z = clamp(K_ANGULAR * dtheta, MAX_ANGULAR_VEL)
        else:
            twist.linear.x = max(
                MIN_LINEAR_VEL, min(MAX_LINEAR_VEL, K_LINEAR * dist))
            twist.angular.z = clamp(K_ANGULAR * dtheta, MAX_ANGULAR_VEL)
        self.cmd_pub.publish(twist)
        return False

    def on_timer(self):
        if self.state == 'WAIT':
            self.publish_state('waiting')
        elif self.state == 'DRAW':
            if self.pose is not None and self.start_pose is None:
                self.start_pose = (self.pose.x, self.pose.y)
            if self.track():
                elapsed = time.monotonic() - self.start_time
                self.end_pose = (self.pose.x, self.pose.y) if self.pose else (0.0, 0.0)
                self.set_pen(off=True, width=2)
                self.state = 'WAIT_HOME'
                self.publish_state('drawn')
                self.get_logger().info(
                    f'[{self.side}] 半心绘制完成，用时 {elapsed:.3f} s，'
                    f'最大航点到达误差 {self.max_arrival_error:.4f}，'
                    f'起止位姿 {self.start_pose} -> {self.end_pose}，'
                    f'包络 x=[{self.min_x:.4f}, {self.max_x:.4f}], '
                    f'y=[{self.min_y:.4f}, {self.max_y:.4f}]')
        elif self.state == 'WAIT_HOME':
            self.publish_state('drawn')
        elif self.state == 'HOME':
            if self.track():
                home_err = math.hypot(
                    self.home_point[0] - self.pose.x,
                    self.home_point[1] - self.pose.y)
                self.state = 'END'
                self.publish_state('finished')
                self.get_logger().info(
                    f'[{self.side}] 返回中心完成，终点位姿 ({self.pose.x:.4f}, {self.pose.y:.4f})，'
                    f'距目标回家点误差 {home_err:.4f}')
        elif self.state == 'END':
            self.publish_state('finished')


def _run(side, args=None):
    rclpy.init(args=args)
    node = TurtleDrawer(side)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_turtle()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main_left(args=None):
    _run('left', args)


def main_right(args=None):
    _run('right', args)
