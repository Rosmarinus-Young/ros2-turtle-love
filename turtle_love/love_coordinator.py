# -*- coding: utf-8 -*-
"""双海龟协同调度节点，负责场景初始化、命令广播与完成统计。"""
import math
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Empty
from turtlesim.srv import Kill, SetPen, Spawn, TeleportAbsolute

from turtle_love.heart_geometry import heart_point, tangent_theta

SERVICE_TIMEOUT = 5.0   # 服务等待与应答超时（s）
BROADCAST_PERIOD = 0.1  # 10 Hz 命令广播周期


class LoveCoordinator(Node):
    """协同调度节点，实现 INIT -> PREPARE -> DRAWING -> HOMING -> END 状态机。"""

    def __init__(self):
        super().__init__('love_coordinator')
        self.state = 'INIT'
        self.done = False

        self.left_state = ''
        self.right_state = ''
        self.prepare_start = None
        self.draw_start = None
        self.left_drawn_time = None
        self.right_drawn_time = None

        # 命令发布者与双侧状态订阅者
        self.cmd_pub = self.create_publisher(String, '/love/command', 10)
        self.left_sub = self.create_subscription(
            String, '/love/state_left', self.on_left_state, 10)
        self.right_sub = self.create_subscription(
            String, '/love/state_right', self.on_right_state, 10)

        # 七个 turtlesim 服务客户端
        self.clear_cli = self.create_client(Empty, '/clear')
        self.kill_cli = self.create_client(Kill, '/kill')
        self.spawn_cli = self.create_client(Spawn, '/spawn')
        self.tp1_cli = self.create_client(TeleportAbsolute, '/turtle1/teleport_absolute')
        self.tp2_cli = self.create_client(TeleportAbsolute, '/turtle2/teleport_absolute')
        self.pen1_cli = self.create_client(SetPen, '/turtle1/set_pen')
        self.pen2_cli = self.create_client(SetPen, '/turtle2/set_pen')

        self.timer = self.create_timer(BROADCAST_PERIOD, self.on_timer)
        self.get_logger().info('协同调度节点已创建，进入场景准备阶段')

    def call_service(self, executor, client, request, name):
        """在启动阶段同步等待服务调用完成，超时则告警并继续。"""
        if not client.wait_for_service(timeout_sec=SERVICE_TIMEOUT):
            self.get_logger().warn(f'服务 {name} 在 {SERVICE_TIMEOUT} s 内未就绪，跳过')
            return None
        future = client.call_async(request)
        executor.spin_until_future_complete(future, timeout_sec=SERVICE_TIMEOUT)
        if not future.done():
            self.get_logger().warn(f'服务 {name} 调用超时（{SERVICE_TIMEOUT} s）')
            return None
        try:
            return future.result()
        except Exception as exc:
            self.get_logger().warn(f'服务 {name} 返回异常：{exc}')
            return None

    def _pen_req(self, off=1, width=2):
        req = SetPen.Request()
        req.r, req.g, req.b = 255, 60, 100
        req.width = width
        req.off = off
        return req

    def prepare(self, executor):
        """依次执行清屏、清除残留海龟、生成 turtle2 并定位两龟至端点 T 与 B。"""
        self.state = 'PREPARE'
        self.prepare_start = time.monotonic()

        # 1. 清空画布
        self.call_service(executor, self.clear_cli, Empty.Request(), '/clear')

        # 2. 清除上次运行残留的 turtle2
        kill_req = Kill.Request()
        kill_req.name = 'turtle2'
        self.call_service(executor, self.kill_cli, kill_req, '/kill')

        # 3. turtle1 抬笔
        self.call_service(executor, self.pen1_cli, self._pen_req(off=1), '/turtle1/set_pen')

        # 4. 在上凹点 T 生成 turtle2 并按差分切向设定初值
        tx, ty = heart_point(0.0)
        spawn_req = Spawn.Request()
        spawn_req.x = float(tx)
        spawn_req.y = float(ty)
        spawn_req.theta = float(tangent_theta(0.0))
        spawn_req.name = 'turtle2'
        self.call_service(executor, self.spawn_cli, spawn_req, '/spawn')

        # 5. turtle2 抬笔
        self.call_service(executor, self.pen2_cli, self._pen_req(off=1), '/turtle2/set_pen')

        # 6. 将 turtle1 置于下尖点 B 并设定初始朝向
        bx, by = heart_point(math.pi)
        tp1_req = TeleportAbsolute.Request()
        tp1_req.x = float(bx)
        tp1_req.y = float(by)
        tp1_req.theta = float(tangent_theta(math.pi))
        self.call_service(
            executor, self.tp1_cli, tp1_req, '/turtle1/teleport_absolute')

        # 7. 两侧再次抬笔并清屏，确保定位过程无痕迹
        self.call_service(executor, self.pen1_cli, self._pen_req(off=1), '/turtle1/set_pen')
        self.call_service(executor, self.pen2_cli, self._pen_req(off=1), '/turtle2/set_pen')
        self.call_service(executor, self.clear_cli, Empty.Request(), '/clear')

        # 等待两侧绘制节点完成话题发现与最新位姿同步，确保同时起步
        wait_end = time.monotonic() + 2.0
        while time.monotonic() < wait_end:
            executor.spin_once(timeout_sec=0.05)
            if self.cmd_pub.get_subscription_count() >= 2:
                break
        time.sleep(0.15)
        executor.spin_once(timeout_sec=0.05)

        # 广播 draw 命令并开始计时
        self.draw_start = time.monotonic()
        self.state = 'DRAWING'
        self.broadcast('draw')
        self.get_logger().info(
            f'场景初始化完成（耗时 {self.draw_start - self.prepare_start:.3f} s），已广播 draw 命令')

    def broadcast(self, command):
        msg = String()
        msg.data = command
        self.cmd_pub.publish(msg)

    def on_left_state(self, msg):
        self.left_state = msg.data.strip().lower()
        if self.state == 'DRAWING' and self.left_state == 'drawn' and self.left_drawn_time is None:
            self.left_drawn_time = time.monotonic() - self.draw_start
            self.get_logger().info(f'左半心上报 drawn（协调侧计时 {self.left_drawn_time:.3f} s）')
        self.check_transitions()

    def on_right_state(self, msg):
        self.right_state = msg.data.strip().lower()
        if self.state == 'DRAWING' and self.right_state == 'drawn' and self.right_drawn_time is None:
            self.right_drawn_time = time.monotonic() - self.draw_start
            self.get_logger().info(f'右半心上报 drawn（协调侧计时 {self.right_drawn_time:.3f} s）')
        self.check_transitions()

    def check_transitions(self):
        if self.state == 'DRAWING' and self.left_state == 'drawn' and self.right_state == 'drawn':
            sync_diff = abs(self.left_drawn_time - self.right_drawn_time)
            self.state = 'HOMING'
            self.broadcast('home')
            self.get_logger().info(
                f'两侧均已绘制完成，同步偏差 {sync_diff:.3f} s，改发 home 命令')
        elif self.state == 'HOMING' and self.left_state == 'finished' and self.right_state == 'finished':
            total_time = time.monotonic() - self.draw_start
            full_time = time.monotonic() - self.prepare_start
            sync_diff = abs(self.left_drawn_time - self.right_drawn_time)
            self.state = 'END'
            self.timer.cancel()
            self.get_logger().info(
                f'双龟均已返回中心！绘制同步偏差 {sync_diff:.3f} s，'
                f'绘制至归位用时 {total_time:.3f} s，全程用时（含准备）{full_time:.3f} s')
            self.done = True

    def on_timer(self):
        if self.state == 'DRAWING':
            self.broadcast('draw')
        elif self.state == 'HOMING':
            self.broadcast('home')


def main(args=None):
    rclpy.init(args=args)
    node = LoveCoordinator()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        node.prepare(executor)
        while rclpy.ok() and not node.done:
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
