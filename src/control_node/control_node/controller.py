#!/usr/bin/env python3
"""
control_node — Mini-ROV 控制算法节点

订阅 sim_dvl / sim_imu 传感器反馈，实现三种控制模式:
    1. 定点移动 (MoveTo)  — 闭环移动到目标坐标
    2. 定速巡航 (Cruise)   — 维持恒定线速度
    3. 画圆轨迹 (Circle)   — 沿圆形轨迹运动

使用 PID 控制器实现位置/速度闭环。
"""

import math
import rclpy
from rclpy.node import Node
from rov_msgs.msg import SimThrust, SimDvl, SimImu


class PID:
    """离散 PID 控制器 (带积分限幅)"""
    def __init__(self, kp, ki, kd, out_max, integral_max=None):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_max = out_max
        self.integral_max = integral_max or out_max
        self.reset()

    def reset(self):
        self.prev_error = 0.0
        self.integral = 0.0

    def update(self, error, dt):
        self.integral += error * dt
        self.integral = max(-self.integral_max, min(self.integral_max, self.integral))
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0
        self.prev_error = error
        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        return max(-self.out_max, min(self.out_max, output))


class ControlNode(Node):
    def __init__(self):
        super().__init__('control_node')

        # --- 物理限制 ---
        self.F_max = 10.0
        self.tau_max = 5.0

        # --- 传感器状态 (机器人坐标系) ---
        self.vx = 0.0     # DVL 横向速度
        self.vy = 0.0     # DVL 纵向速度
        self.omega = 0.0  # IMU 角速度
        self.ax = 0.0
        self.ay = 0.0

        # --- 仿真状态估计 (世界坐标系, 由传感器积分得到) ---
        self.x_est = 5.5
        self.y_est = 5.5
        self.theta_est = 0.0
        self.last_time = self.get_clock().now()

        # --- PID 控制器 ---
        # 速度 PID (纵向)
        self.speed_pid = PID(kp=8.0, ki=0.5, kd=1.0, out_max=self.F_max)
        # 航向 PID
        self.heading_pid = PID(kp=4.0, ki=0.2, kd=1.5, out_max=self.tau_max)
        # 位置 PID (外环, 输出目标速度)
        self.pos_pid = PID(kp=0.8, ki=0.05, kd=0.3, out_max=3.0)

        # --- 控制模式 ---
        self.mode = 'idle'          # 'idle' | 'moveto' | 'cruise' | 'circle'
        self.target_x = 5.5
        self.target_y = 5.5
        self.target_speed = 1.0     # m/s  巡航目标速度
        self.circle_cx = 5.5        # 圆心 X
        self.circle_cy = 5.5        # 圆心 Y
        self.circle_radius = 2.0    # 半径
        self.circle_omega = 0.4     # rad/s  绕圆角速度

        # --- ROS 2 接口 ---
        self.pub_thrust = self.create_publisher(SimThrust, 'sim_thrust', 10)
        self.sub_dvl = self.create_subscription(SimDvl, 'sim_dvl', self.dvl_callback, 10)
        self.sub_imu = self.create_subscription(SimImu, 'sim_imu', self.imu_callback, 10)

        # 控制循环 (50 Hz, 与 sim_bridge 同步)
        self.dt = 0.02
        self.timer = self.create_timer(self.dt, self.control_loop)

        self.get_logger().info('control_node 已启动, 模式: idle')
        self.get_logger().info('可用模式: moveto <x> <y> | cruise <speed> | circle <cx> <cy> <radius> <omega>')

    def dvl_callback(self, msg: SimDvl):
        self.vx = msg.vx
        self.vy = msg.vy

    def imu_callback(self, msg: SimImu):
        self.ax = msg.ax
        self.ay = msg.ay
        self.omega = msg.omega_z

    def update_state_estimate(self, dt):
        """由传感器数据积分估算世界坐标系位姿"""
        cos_t = math.cos(self.theta_est)
        sin_t = math.sin(self.theta_est)
        # 机器人速度 → 世界速度
        vx_world = self.vx * cos_t - self.vy * sin_t
        vy_world = self.vx * sin_t + self.vy * cos_t

        self.x_est += vx_world * dt
        self.y_est += vy_world * dt
        self.theta_est += self.omega * dt
        self.theta_est = math.atan2(math.sin(self.theta_est), math.cos(self.theta_est))

    def control_loop(self):
        """主控制循环 (50 Hz)"""
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        if dt <= 0 or dt > 0.1:
            dt = self.dt
        self.last_time = now

        self.update_state_estimate(dt)

        force = 0.0
        torque = 0.0

        if self.mode == 'moveto':
            force, torque = self._control_moveto(dt)
        elif self.mode == 'cruise':
            force, torque = self._control_cruise(dt)
        elif self.mode == 'circle':
            force, torque = self._control_circle(dt)

        msg = SimThrust()
        msg.force = force
        msg.torque = torque
        self.pub_thrust.publish(msg)

    # ─── 定点移动: 先转向再前进 ───
    def _control_moveto(self, dt):
        dx = self.target_x - self.x_est
        dy = self.target_y - self.y_est
        dist = math.hypot(dx, dy)
        target_heading = math.atan2(dx, dy)  # dx=sin, dy=cos → atan2(dx, dy)

        if dist < 0.1:
            self.get_logger().info(f'到达目标 ({self.target_x:.1f}, {self.target_y:.1f})')
            self.heading_pid.reset()
            self.speed_pid.reset()
            self.pos_pid.reset()
            self.mode = 'idle'
            return 0.0, 0.0

        # 航向误差
        heading_error = target_heading - self.theta_est
        heading_error = math.atan2(math.sin(heading_error), math.cos(heading_error))

        # 先对准方向 (±15° 内), 再前进
        if abs(heading_error) > math.radians(15):
            torque = self.heading_pid.update(heading_error, dt)
            return 0.0, torque

        # 位置 PID 生成目标速度
        target_speed = self.pos_pid.update(dist, dt)
        # 速度 PID 跟踪
        forward_speed = self.vy  # 机器人坐标系纵向速度
        speed_error = target_speed - forward_speed
        force = self.speed_pid.update(speed_error, dt)

        # 同时持续微调航向
        torque = self.heading_pid.update(heading_error, dt)

        return force, torque

    # ─── 定速巡航: 维持恒定前进速度 ───
    def _control_cruise(self, dt):
        speed_error = self.target_speed - self.vy
        force = self.speed_pid.update(speed_error, dt)

        # 航向保持 (维持当前方向)
        heading_error = -self.omega * 0.5
        torque = self.heading_pid.update(heading_error, dt)

        return force, torque

    # ─── 画圆轨迹 ───
    def _control_circle(self, dt):
        t = self.get_clock().now().nanoseconds * 1e-9
        # 目标点在圆上
        target_x = self.circle_cx + self.circle_radius * math.cos(self.circle_omega * t)
        target_y = self.circle_cy + self.circle_radius * math.sin(self.circle_omega * t)
        # 切线方向 (运动方向)
        tangent = math.atan2(
            -self.circle_radius * self.circle_omega * math.sin(self.circle_omega * t),
            self.circle_radius * self.circle_omega * math.cos(self.circle_omega * t)
        )

        dx = target_x - self.x_est
        dy = target_y - self.y_est
        cross_track = dx * math.cos(tangent) + dy * math.sin(tangent)

        # 目标速度 = 切向速度
        target_speed = self.circle_radius * self.circle_omega

        # 速度控制
        speed_error = target_speed - self.vy
        force = self.speed_pid.update(speed_error, dt)

        # 航向: 指向圆切线方向 + 横向修正
        heading_desired = tangent
        heading_error = heading_desired - self.theta_est
        heading_error = math.atan2(math.sin(heading_error), math.cos(heading_error))
        heading_error += 0.3 * cross_track  # 横向偏差修正
        torque = self.heading_pid.update(heading_error, dt)

        return force, torque

    # ─── 外部命令接口 (通过 ROS 2 parameter 或 service 调用) ───
    def set_moveto(self, x, y):
        self.mode = 'moveto'
        self.target_x = float(x)
        self.target_y = float(y)
        self.heading_pid.reset()
        self.speed_pid.reset()
        self.pos_pid.reset()
        self.get_logger().info(f'[Moveto] 目标: ({self.target_x:.1f}, {self.target_y:.1f})')

    def set_cruise(self, speed):
        self.mode = 'cruise'
        self.target_speed = float(speed)
        self.speed_pid.reset()
        self.heading_pid.reset()
        self.get_logger().info(f'[Cruise] 目标速度: {self.target_speed:.1f} m/s')

    def set_circle(self, cx, cy, radius, omega):
        self.mode = 'circle'
        self.circle_cx = float(cx)
        self.circle_cy = float(cy)
        self.circle_radius = float(radius)
        self.circle_omega = float(omega)
        self.speed_pid.reset()
        self.heading_pid.reset()
        self.get_logger().info(f'[Circle] 圆心({self.circle_cx:.1f},{self.circle_cy:.1f}) r={self.circle_radius:.1f} ω={self.circle_omega:.2f}')


def main(args=None):
    rclpy.init(args=args)
    node = ControlNode()

    # 简单的命令行交互 (在终端输入指令)
    import threading
    def cmd_loop():
        print("\n=== Mini-ROV 控制台 ===")
        print("  moveto <x> <y>       — 定点移动到 (x, y)")
        print("  cruise <speed>        — 定速巡航 (m/s)")
        print("  circle <cx> <cy> <r> <ω> — 画圆轨迹")
        print("  stop                  — 停止")
        print("  quit                  — 退出\n")
        while rclpy.ok():
            try:
                line = input()
                parts = line.strip().split()
                if not parts:
                    continue
                cmd = parts[0].lower()
                if cmd == 'moveto' and len(parts) >= 3:
                    node.set_moveto(parts[1], parts[2])
                elif cmd == 'cruise' and len(parts) >= 2:
                    node.set_cruise(parts[1])
                elif cmd == 'circle' and len(parts) >= 5:
                    node.set_circle(parts[1], parts[2], parts[3], parts[4])
                elif cmd == 'stop':
                    node.mode = 'idle'
                    node.get_logger().info('停止')
                elif cmd == 'quit':
                    rclpy.shutdown()
                    break
            except (EOFError, KeyboardInterrupt):
                break

    thread = threading.Thread(target=cmd_loop, daemon=True)
    thread.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
