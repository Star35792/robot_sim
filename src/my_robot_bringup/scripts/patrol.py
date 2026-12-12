#!/usr/bin/env python3
"""差速机器人自主巡航：按预设路点行驶，用于 SLAM 建图时覆盖整个场地。

简单的 P 控制器：根据 odom 反馈计算到目标点的距离和角度，
发布 cmd_vel 驱动机器人逐点到达。到达所有路点后发布 /patrol/done。

WAYPOINTS 使用 Gazebo world 坐标；/odom 原点在机器人 spawn 点，因此先用
spawn_x/spawn_y/spawn_yaw 参数把 odom 反馈变换到 world 坐标再计算误差。
这三个参数必须与 sim.launch.py 的 spawn 位姿一致。
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

# 场地 12x12m，起点 (-2,-2)。路径避开中央隔墙 (x≈0, y∈[-1,4])
WAYPOINTS = [
    (-4.0, -4.0),
    (-4.0, 4.0),
    (-2.0, 4.5),
    (2.0, 4.5),
    (4.0, 4.0),
    (4.0, -4.0),
    (2.0, -4.5),
    (-2.0, -4.5),
    (-2.0, -2.0),
]


def yaw_from_quaternion(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class Patrol(Node):
    def __init__(self):
        super().__init__('patrol')
        self.declare_parameter('spawn_x', -2.0)
        self.declare_parameter('spawn_y', -2.0)
        self.declare_parameter('spawn_yaw', 0.0)
        self.spawn_x = self.get_parameter('spawn_x').value
        self.spawn_y = self.get_parameter('spawn_y').value
        self.spawn_yaw = self.get_parameter('spawn_yaw').value
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.done_pub = self.create_publisher(Bool, '/patrol/done', 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.on_odom, 10)
        self.timer = self.create_timer(0.1, self.step)
        self.x = self.y = self.yaw = None
        self.index = 0
        self.finished = False
        self.get_logger().info(f'巡航开始，共 {len(WAYPOINTS)} 个世界坐标路点')

    def on_odom(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        # odom -> world 的 2D 刚体变换，与 fake_lidar.py 保持一致
        c, s = math.cos(self.spawn_yaw), math.sin(self.spawn_yaw)
        self.x = self.spawn_x + c * p.x - s * p.y
        self.y = self.spawn_y + s * p.x + c * p.y
        self.yaw = yaw + self.spawn_yaw

    def step(self):
        if self.finished or self.x is None:
            return
        tx, ty = WAYPOINTS[self.index]
        dx, dy = tx - self.x, ty - self.y
        distance = math.hypot(dx, dy)
        if distance < 0.35:
            self.index += 1
            if self.index >= len(WAYPOINTS):
                self.finished = True
                self.cmd_pub.publish(Twist())
                self.done_pub.publish(Bool(data=True))
                self.get_logger().info('巡航完成')
            else:
                self.get_logger().info(
                    f'到达路点 {self.index}, 前往 {WAYPOINTS[self.index]}')
            return

        target_yaw = math.atan2(dy, dx)
        error = normalize_angle(target_yaw - self.yaw)
        cmd = Twist()
        if abs(error) > 0.4:
            cmd.angular.z = max(-0.6, min(0.6, 1.2 * error))
        else:
            cmd.linear.x = max(0.05, min(0.35, 0.6 * distance))
            cmd.angular.z = max(-0.4, min(0.4, 1.0 * error))
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = Patrol()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # launch 关停时 rclpy 的 SIGINT 处理器会先关闭默认 context 并抛出
        # KeyboardInterrupt，再次 shutdown 会抛 RCLError（继承 RuntimeError）；
        # 清理期间若再收到一次 SIGINT（连按 Ctrl+C）同样会抛 KeyboardInterrupt。
        # 这些都不影响退出，统一忽略，避免进程以 exit code 1 结束。
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except (KeyboardInterrupt, RuntimeError):
            pass


if __name__ == '__main__':
    main()
