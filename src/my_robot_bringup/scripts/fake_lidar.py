#!/usr/bin/env python3
"""基于世界几何的射线投射式 2D 激光雷达。

本机 Gazebo (gz-sim 8) 的 OpenGL 上下文不可用，gpu_lidar 无法初始化，
而 CPU lidar 在该版本尚未实现。本节点订阅 /odom 获取机器人位姿，
对 sim_world.sdf 中的障碍物做射线求交，发布与真实激光雷达等价的 /scan。

Gazebo DiffDrive 的 /odom 原点在机器人 spawn 点，而 BOXES/CIRCLES 使用
Gazebo world 坐标。本节点通过 spawn_x/spawn_y/spawn_yaw 参数将 odom 位姿
变换到 world 坐标后再投射射线；这三个参数必须与 sim.launch.py 的 spawn 位姿一致。

障碍物几何与 my_robot_description/worlds/sim_world.sdf 保持一致。
"""

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

PI = math.pi
NUM_RAYS = 360
MAX_RANGE = 12.0
MIN_RANGE = 0.15

# (cx, cy, half_x, half_y, yaw)  旋转矩形障碍物
BOXES = [
    (0.0, 6.0, 6.2, 0.1, 0.0),       # 北墙
    (0.0, -6.0, 6.2, 0.1, 0.0),      # 南墙
    (6.0, 0.0, 0.1, 6.2, 0.0),       # 东墙
    (-6.0, 0.0, 0.1, 6.2, 0.0),      # 西墙
    (0.0, 1.5, 0.1, 2.5, 0.0),       # 中央隔墙
    (-3.0, -2.5, 0.5, 0.5, 0.3),     # 障碍物 1
    (3.0, -2.0, 0.4, 0.7, -0.4),     # 障碍物 2
    (-1.5, -4.2, 1.5, 0.1, 0.785),   # 斜墙
]
# (cx, cy, radius)  圆柱障碍物
CIRCLES = [
    (3.2, 3.0, 0.35),
    (-3.5, 3.2, 0.3),
]


def ray_box(ox, oy, dx, dy, cx, cy, hx, hy, yaw):
    """射线与旋转矩形求交，返回最近正距离，无交点返回 inf。"""
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    rx = ox - cx
    ry = oy - cy
    # 旋转到矩形局部坐标系
    lx = cos_y * rx + sin_y * ry
    ly = -sin_y * rx + cos_y * ry
    ldx = cos_y * dx + sin_y * dy
    ldy = -sin_y * dx + cos_y * dy

    tmin, tmax = -float('inf'), float('inf')
    for origin, direction, half in ((lx, ldx, hx), (ly, ldy, hy)):
        if abs(direction) < 1e-9:
            if origin < -half or origin > half:
                return float('inf')
            continue
        t1 = (-half - origin) / direction
        t2 = (half - origin) / direction
        if t1 > t2:
            t1, t2 = t2, t1
        tmin = max(tmin, t1)
        tmax = min(tmax, t2)
        if tmin > tmax:
            return float('inf')
    if tmax < 0:
        return float('inf')
    return tmin if tmin >= 0 else tmax


def ray_circle(ox, oy, dx, dy, cx, cy, radius):
    """射线与圆求交，返回最近正距离，无交点返回 inf。"""
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - radius * radius
    disc = b * b - c
    if disc < 0:
        return float('inf')
    sqrt_disc = math.sqrt(disc)
    t1 = -b - sqrt_disc
    t2 = -b + sqrt_disc
    if t1 >= 0:
        return t1
    if t2 >= 0:
        return t2
    return float('inf')


def yaw_from_quaternion(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class FakeLidar(Node):
    def __init__(self):
        super().__init__('fake_lidar')
        self.declare_parameter('spawn_x', -2.0)
        self.declare_parameter('spawn_y', -2.0)
        self.declare_parameter('spawn_yaw', 0.0)
        self.spawn_x = self.get_parameter('spawn_x').value
        self.spawn_y = self.get_parameter('spawn_y').value
        self.spawn_yaw = self.get_parameter('spawn_yaw').value
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.on_odom, 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.timer = self.create_timer(0.1, self.publish_scan)  # 10 Hz
        self.x, self.y = self.spawn_x, self.spawn_y
        self.yaw = self.spawn_yaw
        self.get_logger().info(
            f'fake_lidar 已启动 (360 射线, 10 Hz, '
            f'world origin=({self.spawn_x}, {self.spawn_y}, {self.spawn_yaw}))')

    def on_odom(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        # odom -> world 的 2D 刚体变换（spawn_z 不影响水平面射线）
        c, s = math.cos(self.spawn_yaw), math.sin(self.spawn_yaw)
        self.x = self.spawn_x + c * p.x - s * p.y
        self.y = self.spawn_y + s * p.x + c * p.y
        self.yaw = yaw + self.spawn_yaw

    def publish_scan(self):
        ranges = []
        for i in range(NUM_RAYS):
            # LaserScan 约定：angle_min 对应 ranges[0]，逆时针递增
            angle = self.yaw - PI + i * (2.0 * PI / NUM_RAYS)
            dx, dy = math.cos(angle), math.sin(angle)
            best = MAX_RANGE
            for box in BOXES:
                d = ray_box(self.x, self.y, dx, dy, *box)
                if d < best:
                    best = d
            for circle in CIRCLES:
                d = ray_circle(self.x, self.y, dx, dy, *circle)
                if d < best:
                    best = d
            ranges.append(float(min(max(best, MIN_RANGE), MAX_RANGE)))

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'lidar_link'
        scan.angle_min = -PI
        scan.angle_max = PI
        scan.angle_increment = 2.0 * PI / NUM_RAYS
        scan.range_min = MIN_RANGE
        scan.range_max = MAX_RANGE
        scan.ranges = ranges
        self.scan_pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = FakeLidar()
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
