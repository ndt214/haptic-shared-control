#!/usr/bin/env python3
"""Haptic teleop cho xe mecanum mo phong (vx, vy, wz) + tuong ao tu LiDAR.

- Vi tri tay cam lech khoi tam -> van toc xe; loc nhieu + vung chet muot
- LiDAR -> khoang trong truoc/sau/trai/phai cua than xe
    -> gioi han van toc theo tung huong (xe khong dam xuyen tuong)
    -> gioi han hanh trinh tay cam (/haptic/limits) -> driver tao tuong cung 1 kHz
- recenter: ros2 param set /haptic_teleop recenter true  (buong tay truoc)
- Dieu khien chia se voi Nav2 (/cmd_vel_nav), param 'mode':
    manual : chi nguoi lai
    auto   : chi Nav2 lai; tay cam tu troi theo y dinh cua robot
    shared : u = a*u_nguoi + (1-a)*u_robot, a tang khi nguoi day lech khoi huong dan
  Tam lo xo dan huong gui qua /haptic/center (driver Falcon keo tay cam ve do).
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import PointStamped, PoseStamped, Twist, WrenchStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64, Float64MultiArray, String

AXES = {'x': 0, 'y': 1, 'z': 2}
CHANNELS = ('vx', 'vy', 'wz')
FREE = 0.2


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class HapticTeleop(Node):
    def __init__(self):
        super().__init__('haptic_teleop')
        defaults = {
            'pose_scale': 1.0,
            'vx_axis': 'z', 'vx_sign': -1.0, 'vx_scale': 16.0, 'vx_max': 1.0,
            'vy_axis': 'x', 'vy_sign': -1.0, 'vy_scale': 16.0, 'vy_max': 1.0,
            'wz_axis': 'y', 'wz_sign': 1.0, 'wz_scale': 33.0, 'wz_max': 2.0,
            'deadzone': 0.01,
            'filter': 0.1,
            'k_spring': 40.0, 'b_damp': 2.0, 'max_force': 3.0, 'force_scale': 1.0,
            'auto_origin': True,
            'origin_x': 0.0, 'origin_y': 0.0, 'origin_z': 0.0,
            'calib_time': 1.0, 'still_speed': 0.01, 'recenter': False,
            'timeout': 0.2,
            'wall_enable': True,
            'half_length': 0.25,
            'half_width': 0.23,
            'side_margin': 0.03,
            'd_safe': 0.6,
            'd_stop': 0.05,
            'limit_filter': 0.3,
            'k_wall': 300.0,
            'scan_timeout': 0.5,
            'mode': 'manual',
            'alpha_dev': 0.015,
            'nav_timeout': 0.5,
            'guide_gain': 1.0,
            'intent_ramp': 0.3,
            'nav_tau': 0.3,
            'alpha_dead': 0.006,
            'alpha_rise': 0.1,
            'alpha_fall': 0.5,
            'publish_center': False,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.add_on_set_parameters_callback(self.on_param)

        self.raw = None
        self.vel = [0.0, 0.0, 0.0]
        self.origin = None if self.p('auto_origin') else self.param_origin()
        self.still_since = None
        self.last_pose = None
        self.scan = None
        self.scan_time = None
        self.allow = {'vx+': 1.0, 'vx-': 1.0, 'vy+': 1.0, 'vy-': 1.0}

        self.create_subscription(PoseStamped, '/haptic/pose', self.pose_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(Twist, '/cmd_vel_nav', self.nav_cb, 10)
        self.nav = Twist()
        self.nav_time = None
        self.nav_f = None
        self.alpha_f = 1.0
        self.loop_time = None
        self.center_pub = self.create_publisher(PointStamped, '/haptic/center', 10)
        self.alpha_pub = self.create_publisher(Float64, '/shared/alpha', 10)
        self.mode_pub = self.create_publisher(String, '/shared/mode', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.force_pub = self.create_publisher(WrenchStamped, '/haptic/force', 10)
        self.limit_pub = self.create_publisher(Float64MultiArray, '/haptic/limits', 10)
        self.create_timer(0.02, self.loop)
        self.get_logger().info('haptic_teleop started — BUONG TAY de lay tam')

    def p(self, name):
        return self.get_parameter(name).value

    def param_origin(self):
        return [self.p('origin_x'), self.p('origin_y'), self.p('origin_z')]

    def on_param(self, params):
        for prm in params:
            if prm.name == 'recenter' and prm.value:
                self.origin = None
                self.still_since = None
                self.get_logger().info('Recenter: buong tay, giu yen ~1 s...')
            elif prm.name.startswith('origin_') and not self.p('auto_origin'):
                o = self.param_origin()
                o[AXES[prm.name[-1]]] = prm.value
                self.origin = o
        return SetParametersResult(successful=True)

    def nav_cb(self, msg):
        self.nav = msg
        self.nav_time = self.get_clock().now()

    def nav_cmd(self):
        """Lenh Nav2 con moi (vx, vy, wz) hoac None."""
        if self.nav_time is None:
            return None
        age = (self.get_clock().now() - self.nav_time).nanoseconds * 1e-9
        if age > self.p('nav_timeout'):
            self.nav_f = None
            return None
        raw = {'vx': self.nav.linear.x, 'vy': self.nav.linear.y, 'wz': self.nav.angular.z}
        if self.nav_f is None:
            self.nav_f = dict(raw)
        k = min(1.0, 0.02 / max(self.p('nav_tau'), 1e-3))
        for c in raw:
            self.nav_f[c] += k * (raw[c] - self.nav_f[c])
        return dict(self.nav_f)

    def intent_disp(self, ch, v):
        """Do lech tay cam (m, theo kenh) tuong ung van toc v (nguoc cua channel())."""
        ramp = min(1.0, abs(v) / max(self.p('intent_ramp') * self.p(f'{ch}_max'), 1e-6))
        d = self.p('deadzone') * ramp + abs(v) / self.p(f'{ch}_scale')
        return math.copysign(min(d, 0.045), v)

    def scan_cb(self, msg):
        self.scan = msg
        self.scan_time = self.get_clock().now()

    def pose_cb(self, msg):
        now = self.get_clock().now()
        s = self.p('pose_scale')
        v = [msg.pose.position.x * s, msg.pose.position.y * s, msg.pose.position.z * s]
        a = self.p('filter')
        if self.raw is None:
            self.raw = v
        else:
            dt = (now - self.last_pose).nanoseconds * 1e-9
            new = [(1 - a) * self.raw[i] + a * v[i] for i in range(3)]
            if dt > 1e-4:
                self.vel = [0.8 * self.vel[i] + 0.2 * (new[i] - self.raw[i]) / dt
                            for i in range(3)]
            self.raw = new
        self.last_pose = now

        if self.origin is None:
            speed = math.sqrt(sum(c * c for c in self.vel))
            if speed < self.p('still_speed'):
                if self.still_since is None:
                    self.still_since = now
                elif (now - self.still_since).nanoseconds * 1e-9 > self.p('calib_time'):
                    self.origin = list(self.raw)
                    if self.p('recenter'):
                        self.set_parameters([Parameter('recenter', value=False)])
                    self.get_logger().info(
                        'Da lay tam: (%.4f, %.4f, %.4f) — san sang lai' % tuple(self.origin))
            else:
                self.still_since = None

    def clearances(self):
        """Khoang trong (m) tu mep than xe toi vat can: truoc, sau, trai, phai."""
        inf = float('inf')
        gaps = {'vx+': inf, 'vx-': inf, 'vy+': inf, 'vy-': inf}
        if self.scan is None or self.scan_time is None:
            return gaps
        age = (self.get_clock().now() - self.scan_time).nanoseconds * 1e-9
        if age > self.p('scan_timeout'):
            return gaps
        hl, hw, m = self.p('half_length'), self.p('half_width'), self.p('side_margin')
        sc = self.scan
        a = sc.angle_min
        for r in sc.ranges:
            if sc.range_min < r < sc.range_max and math.isfinite(r):
                px, py = r * math.cos(a), r * math.sin(a)
                if abs(py) < hw + m:
                    if px > 0:
                        gaps['vx+'] = min(gaps['vx+'], px - hl)
                    else:
                        gaps['vx-'] = min(gaps['vx-'], -px - hl)
                if abs(px) < hl + m:
                    if py > 0:
                        gaps['vy+'] = min(gaps['vy+'], py - hw)
                    else:
                        gaps['vy-'] = min(gaps['vy-'], -py - hw)
            a += sc.angle_increment
        return gaps

    def update_allow(self):
        """Toc do cho phep (ti le 0..1 cua v_max) theo tung huong."""
        k = self.p('limit_filter')
        ds, dstop = self.p('d_safe'), self.p('d_stop')
        gaps = self.clearances()
        for key, g in gaps.items():
            target = 1.0 if not self.p('wall_enable') else clamp((g - dstop) / (ds - dstop), 0.0, 1.0)
            rate = 1.0 if target < self.allow[key] else k
            self.allow[key] += rate * (target - self.allow[key])
        return gaps

    def allowed_disp(self, ch, frac):
        """Do lech tay cam toi da (m, theo kenh) ung voi ti le toc do cho phep."""
        if frac >= 0.999:
            return FREE
        return self.p('deadzone') + frac * self.p(f'{ch}_max') / self.p(f'{ch}_scale')

    def channel(self, name, disp):
        d = self.p(f'{name}_sign') * disp[AXES[self.p(f'{name}_axis')]]
        dz = self.p('deadzone')
        if abs(d) < dz:
            return 0.0
        d = math.copysign(abs(d) - dz, d)
        m = self.p(f'{name}_max')
        return clamp(d * self.p(f'{name}_scale'), -m, m)

    def loop(self):
        now = self.get_clock().now()
        alive = (self.last_pose is not None and
                 (now - self.last_pose).nanoseconds * 1e-9 < self.p('timeout'))
        ready = alive and self.origin is not None
        disp = [self.raw[i] - self.origin[i] for i in range(3)] if ready else [0.0] * 3
        self.update_allow()

        mode = self.p('mode')
        nav = self.nav_cmd() if mode in ('auto', 'shared') else None

        guide = [0.0, 0.0, 0.0]
        if nav is not None:
            g = self.p('guide_gain')
            for ch in CHANNELS:
                i = AXES[self.p(f'{ch}_axis')]
                guide[i] += g * self.p(f'{ch}_sign') * self.intent_disp(ch, nav[ch])

        if mode == 'manual' or nav is None:
            alpha = 1.0 if mode != 'auto' else 0.0
        elif mode == 'auto':
            alpha = 0.0
        else:
            used = {AXES[self.p(f'{c}_axis')] for c in CHANNELS}
            dev = math.sqrt(sum((disp[i] - guide[i]) ** 2 for i in used))
            dead = self.p('alpha_dead')
            target = clamp((dev - dead) / max(self.p('alpha_dev') - dead, 1e-4), 0.0, 1.0)
            tau = self.p('alpha_rise') if target > self.alpha_f else self.p('alpha_fall')
            self.alpha_f += min(1.0, 0.02 / max(tau, 1e-3)) * (target - self.alpha_f)
            alpha = self.alpha_f
        if mode != 'shared' or nav is None:
            self.alpha_f = alpha

        cmd = Twist()
        if ready:
            u = {ch: self.channel(ch, disp) for ch in CHANNELS}
            r = nav if nav is not None else {'vx': 0.0, 'vy': 0.0, 'wz': 0.0}
            vx = alpha * u['vx'] + (1 - alpha) * r['vx']
            vy = alpha * u['vy'] + (1 - alpha) * r['vy']
            wz = alpha * u['wz'] + (1 - alpha) * r['wz']
            vx = clamp(vx, -self.allow['vx-'] * self.p('vx_max'), self.allow['vx+'] * self.p('vx_max'))
            vy = clamp(vy, -self.allow['vy-'] * self.p('vy_max'), self.allow['vy+'] * self.p('vy_max'))
            cmd.linear.x, cmd.linear.y, cmd.angular.z = vx, vy, wz
        self.cmd_pub.publish(cmd)
        self.alpha_pub.publish(Float64(data=float(alpha)))
        self.mode_pub.publish(String(data=mode))

        if ready and self.p('publish_center'):
            c = PointStamped()
            c.header.stamp = now.to_msg()
            c.header.frame_id = 'haptic'
            c.point.x, c.point.y, c.point.z = (self.origin[i] + guide[i] for i in range(3))
            self.center_pub.publish(c)

        lo = [-FREE, -FREE, -FREE]
        hi = [FREE, FREE, FREE]
        for ch in ('vx', 'vy'):
            i, s = AXES[self.p(f'{ch}_axis')], self.p(f'{ch}_sign')
            pos_lim = self.allowed_disp(ch, self.allow[f'{ch}+'])
            neg_lim = self.allowed_disp(ch, self.allow[f'{ch}-'])
            if s > 0:
                hi[i], lo[i] = pos_lim, -neg_lim
            else:
                hi[i], lo[i] = neg_lim, -pos_lim
        o = self.origin if self.origin is not None else [0.0, 0.0, 0.0]
        lim = Float64MultiArray()
        if ready:
            lim.data = [o[0] + lo[0], o[0] + hi[0], o[1] + lo[1], o[1] + hi[1],
                        o[2] + lo[2], o[2] + hi[2]]
        else:
            lim.data = [-1.0, 1.0, -1.0, 1.0, -1.0, 1.0]
        self.limit_pub.publish(lim)

        f = [0.0, 0.0, 0.0]
        if ready and self.p('k_spring') > 0.0:
            for i in {AXES[self.p(f'{c}_axis')] for c in CHANNELS}:
                f[i] = -self.p('k_spring') * disp[i] - self.p('b_damp') * self.vel[i]
                if disp[i] > hi[i]:
                    f[i] -= self.p('k_wall') * (disp[i] - hi[i])
                elif disp[i] < lo[i]:
                    f[i] += self.p('k_wall') * (lo[i] - disp[i])
            n = math.sqrt(sum(c * c for c in f))
            if n > self.p('max_force'):
                f = [c / n * self.p('max_force') for c in f]
        w = WrenchStamped()
        w.header.stamp = now.to_msg()
        w.header.frame_id = 'haptic'
        k = self.p('force_scale')
        w.wrench.force.x, w.wrench.force.y, w.wrench.force.z = (k * c for c in f)
        self.force_pub.publish(w)


def main():
    rclpy.init()
    node = HapticTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.cmd_pub.publish(Twist())
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
