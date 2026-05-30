#!/usr/bin/env python3
"""
sim_bridge — Mini-ROV 水下物理仿真桥梁节点

订阅控制节点的推力/扭矩指令，基于流体阻力模型模拟水下运动，
以 50 Hz 发布 DVL 与 IMU 传感器数据（机器人坐标系）。

物理模型 (来自 Mini ROV 技术手册):
    m * a = F - c * v * |v|
    Iz * α = τ - cr * ω * |ω|
"""

import math
import rclpy
from rclpy.node import Node
from rov_msgs.msg import SimThrust, SimDvl, SimImu


class SimBridge(Node):
    def __init__(self):
        super().__init__('sim_bridge')

        # --- 物理参数 (来自技术手册) ---
        self.mass = 1.0               # kg
        self.Iz = 0.5                # kg·m²
        self.c_drag = 0.5            # N·s²/m²  流体阻力系数
        self.cr_drag = 0.3           # N·m·s²/rad²  旋转阻力系数
        self.F_max = 10.0            # N  最大推力
        self.tau_max = 5.0           # N·m  最大扭矩

        # --- 状态变量 (世界坐标系) ---
        self.x = 5.5         # m, 初始位置 (turtlesim 默认中心)
        self.y = 5.5
        self.theta = 0.0     # rad, 0 = 指向 +Y (North)
        self.vx = 0.0        # m/s, 世界坐标系 x 方向速度
        self.vy = 0.0        # m/s, 世界坐标系 y 方向速度
        self.omega = 0.0     # rad/s, 角速度

        # --- 当前指令 ---
        self.cmd_force = 0.0
        self.cmd_torque = 0.0

        # --- 扰动噪声标准差 (选做) ---
        self.disturbance_std = 0.02

        # --- ROS 2 接口 ---
        self.sub = self.create_subscription(
            SimThrust, 'sim_thrust', self.thrust_callback, 10)

        self.pub_dvl = self.create_publisher(SimDvl, 'sim_dvl', 10)
        self.pub_imu = self.create_publisher(SimImu, 'sim_imu', 10)

        # 50 Hz 物理更新循环
        self.dt = 0.02  # 20 ms
        self.timer = self.create_timer(self.dt, self.update)

        self.get_logger().info('sim_bridge 已启动 (50 Hz 物理循环)')

    def thrust_callback(self, msg: SimThrust):
        self.cmd_force = max(-self.F_max, min(self.F_max, msg.force))
        self.cmd_torque = max(-self.tau_max, min(self.tau_max, msg.torque))

    def update(self):
        """主物理更新 (50 Hz) — 欧拉积分"""
        F = self.cmd_force
        tau = self.cmd_torque
        c = self.c_drag
        cr = self.cr_drag
        m = self.mass
        Iz = self.Iz
        dt = self.dt

        # 推力在世界坐标系中的分量 (theta=0 时指向 +Y/North)
        Fx_world = F * math.sin(self.theta)
        Fy_world = F * math.cos(self.theta)

        # 流体阻力: Fd = -c * v * |v|
        Fd_x = -c * self.vx * abs(self.vx)
        Fd_y = -c * self.vy * abs(self.vy)

        # 环境扰动 (高斯噪声)
        import random
        dist_x = random.gauss(0, self.disturbance_std)
        dist_y = random.gauss(0, self.disturbance_std)

        # 加速度 (世界坐标系)
        ax = (Fx_world + Fd_x + dist_x) / m
        ay = (Fy_world + Fd_y + dist_y) / m

        # 角加速度
        tau_drag = -cr * self.omega * abs(self.omega)
        alpha = (tau + tau_drag) / Iz

        # 欧拉积分
        self.vx += ax * dt
        self.vy += ay * dt
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.omega += alpha * dt
        self.theta += self.omega * dt

        # 角度归一化到 [-π, π]
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        # --- 发布传感器数据 (机器人坐标系) ---
        # DVL: 世界速度 → 机器人坐标系
        cos_t = math.cos(self.theta)
        sin_t = math.sin(self.theta)
        vx_robot = self.vx * cos_t + self.vy * sin_t
        vy_robot = -self.vx * sin_t + self.vy * cos_t

        dvl_msg = SimDvl()
        dvl_msg.vx = vx_robot
        dvl_msg.vy = vy_robot
        self.pub_dvl.publish(dvl_msg)

        # IMU: 世界加速度 → 机器人坐标系
        ax_robot = ax * cos_t + ay * sin_t
        ay_robot = -ax * sin_t + ay * cos_t

        imu_msg = SimImu()
        imu_msg.ax = ax_robot
        imu_msg.ay = ay_robot
        imu_msg.omega_z = self.omega
        self.pub_imu.publish(imu_msg)

        # 终端打印状态
        self.get_logger().info(
            f'Pos=({self.x:.2f}, {self.y:.2f}) '
            f'Heading={math.degrees(self.theta):.1f}° '
            f'Vel=({self.vx:.2f}, {self.vy:.2f}) m/s '
            f'Omega={self.omega:.2f} rad/s')


def main(args=None):
    rclpy.init(args=args)
    node = SimBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
