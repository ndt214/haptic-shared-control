#!/usr/bin/env python3
"""Chay MOT luot thi nghiem va ghi so lieu ra CSV.

Vi du:
  python3 run_trial.py --mode shared --participant P1 --trial 1 --goal 2.5 -2.0
  python3 run_trial.py --mode manual --participant P1 --trial 1 --goal 2.5 -2.0

Moi luot:
  1. Dat che do /haptic_teleop (manual | auto | shared)
  2. Dua xe ve diem xuat phat (neu world co plugin gazebo_ros_state)
  3. Dem nguoc, gui dich cho Nav2, ghi so lieu 20 Hz
  4. Ket thuc khi xe toi dich (va dung yen), het gio, hoac Ctrl+C
  5. Luu <out>/<participant>_<mode>_t<trial>.csv + them 1 dong vao <out>/trials.csv
"""
import argparse
import csv
import math
import os
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64
from rcl_interfaces.srv import SetParameters
from nav2_msgs.action import NavigateToPose

try:
    from gazebo_msgs.srv import SetEntityState
except ImportError:
    SetEntityState = None

HALF_L, HALF_W = 0.25, 0.23
COLUMNS = ['t', 'x', 'y', 'yaw', 'v_meas',
           'vx_cmd', 'vy_cmd', 'wz_cmd', 'vx_nav', 'vy_nav', 'wz_nav',
           'alpha', 'clearance', 'hx', 'hy', 'hz', 'dist_goal']


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def quat_of(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


class TrialRecorder(Node):
    def __init__(self, a):
        super().__init__('trial_recorder')
        self.a = a
        self.odom = None
        self.cmd = Twist()
        self.nav = Twist()
        self.alpha = float('nan')
        self.clear = float('nan')
        self.hpos = (float('nan'),) * 3
        self.rows = []
        self.t0 = None
        self.nav_status = 'none'

        self.create_subscription(Odometry, '/odom', self.odom_cb, 20)
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self, 'cmd', m), 20)
        self.create_subscription(Twist, '/cmd_vel_nav', lambda m: setattr(self, 'nav', m), 20)
        self.create_subscription(Float64, '/shared/alpha',
                                 lambda m: setattr(self, 'alpha', m.data), 20)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/falcon/pose', self.hpos_cb, 20)

        self.param_cli = self.create_client(SetParameters, '/haptic_teleop/set_parameters')
        self.nav_cli = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.state_cli = (self.create_client(SetEntityState, '/set_entity_state')
                          if SetEntityState else None)

    def odom_cb(self, m):
        self.odom = m

    def hpos_cb(self, m):
        p = m.pose.position
        self.hpos = (p.x, p.y, p.z)

    def scan_cb(self, sc):
        """Khoang cach nho nhat tu MEP than xe (hinh chu nhat) toi diem LiDAR."""
        best = float('inf')
        a = sc.angle_min
        for r in sc.ranges:
            if sc.range_min < r < sc.range_max and math.isfinite(r):
                px, py = r * math.cos(a), r * math.sin(a)
                dx = max(abs(px) - HALF_L, 0.0)
                dy = max(abs(py) - HALF_W, 0.0)
                best = min(best, math.hypot(dx, dy))
            a += sc.angle_increment
        self.clear = best

    def wait(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def set_mode(self, mode):
        if not self.param_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Khong thay /haptic_teleop - da chay shared_nav.launch.py chua?')
            return False
        req = SetParameters.Request()
        req.parameters = [Parameter('mode', value=mode).to_parameter_msg()]
        fut = self.param_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        ok = fut.result() is not None and fut.result().results[0].successful
        self.get_logger().info(f'Che do = {mode}' if ok else 'Dat che do THAT BAI')
        return ok

    def reset_pose(self, x, y, yaw):
        if self.state_cli is None or not self.state_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('Khong co /set_entity_state -> KHONG dua xe ve diem xuat phat. '
                                   'Hay tu lai xe ve (%.1f, %.1f) truoc khi chay.' % (x, y))
            return False
        req = SetEntityState.Request()
        req.state.name = 'mecanum_car'
        req.state.pose.position.x, req.state.pose.position.y = x, y
        req.state.pose.position.z = 0.02
        (req.state.pose.orientation.x, req.state.pose.orientation.y,
         req.state.pose.orientation.z, req.state.pose.orientation.w) = quat_of(yaw)
        req.state.reference_frame = 'world'
        fut = self.state_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        self.get_logger().info('Da dua xe ve (%.2f, %.2f)' % (x, y))
        return True

    def send_goal(self, gx, gy, gyaw):
        if not self.nav_cli.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn('Khong thay Nav2 (navigate_to_pose) - chi ghi so lieu, khong gui dich')
            return None
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = gx, gy
        (goal.pose.pose.orientation.x, goal.pose.pose.orientation.y,
         goal.pose.pose.orientation.z, goal.pose.pose.orientation.w) = quat_of(gyaw)
        fut = self.nav_cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        handle = fut.result()
        if handle is None or not handle.accepted:
            self.get_logger().warn('Nav2 tu choi dich')
            return None
        self.nav_status = 'running'
        handle.get_result_async().add_done_callback(self._nav_done)
        return handle

    def _nav_done(self, fut):
        try:
            st = fut.result().status
        except Exception:
            st = -1
        self.nav_status = {4: 'succeeded', 5: 'canceled', 6: 'aborted'}.get(st, 'status_%d' % st)

    def sample(self, gx, gy):
        o = self.odom
        if o is None:
            return None
        p = o.pose.pose.position
        v = o.twist.twist.linear
        d = math.hypot(gx - p.x, gy - p.y)
        self.rows.append([
            time.time() - self.t0, p.x, p.y, yaw_of(o.pose.pose.orientation), math.hypot(v.x, v.y),
            self.cmd.linear.x, self.cmd.linear.y, self.cmd.angular.z,
            self.nav.linear.x, self.nav.linear.y, self.nav.angular.z,
            self.alpha, self.clear, *self.hpos, d])
        return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', required=True, choices=['manual', 'auto', 'shared'])
    ap.add_argument('--participant', default='P1')
    ap.add_argument('--trial', type=int, default=1)
    ap.add_argument('--goal', type=float, nargs=2, default=[2.5, -2.0], metavar=('X', 'Y'))
    ap.add_argument('--goal-yaw', type=float, default=0.0)
    ap.add_argument('--start', type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--tol', type=float, default=0.25, help='m: ban kinh coi la toi dich')
    ap.add_argument('--timeout', type=float, default=120.0)
    ap.add_argument('--countdown', type=int, default=3)
    ap.add_argument('--out', default=os.path.expanduser('~/haptic_results'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    rclpy.init()
    n = TrialRecorder(a)
    gx, gy = a.goal
    try:
        if not n.set_mode(a.mode):
            return 1
        n.reset_pose(*a.start)
        n.wait(1.5)
        if n.odom is None:
            n.get_logger().error('Khong nhan duoc /odom - Gazebo co dang chay khong?')
            return 1
        print('\n=== %s | %s | luot %d | dich (%.2f, %.2f) ===' % (a.participant, a.mode, a.trial, gx, gy))
        if a.mode == 'manual':
            print('Ban tu lai xe toi dich bang Falcon.')
        else:
            print('BUONG TAY cam Falcon (shared: chi can thiep khi can).')
        for i in range(a.countdown, 0, -1):
            print('  Bat dau sau %d...' % i)
            n.wait(1.0)
        print('  >>> BAT DAU')

        n.t0 = time.time()
        goal_handle = n.send_goal(gx, gy, a.goal_yaw)
        result, still_since = 'timeout', None
        next_t = time.time()
        while time.time() - n.t0 < a.timeout:
            rclpy.spin_once(n, timeout_sec=0.005)
            if time.time() < next_t:
                continue
            next_t += 0.05
            d = n.sample(gx, gy)
            if d is None:
                continue
            if a.mode != 'manual' and n.nav_status == 'succeeded':
                result = 'success'
                break
            slow = n.rows[-1][4] < 0.05
            if d < a.tol and slow:
                still_since = still_since or time.time()
                if time.time() - still_since > (1.0 if a.mode == 'manual' else 3.0):
                    result = 'success'
                    break
            else:
                still_since = None
            if a.mode == 'auto' and n.nav_status == 'aborted':
                result = 'nav_aborted'
                break
    except KeyboardInterrupt:
        result = 'interrupted'
    finally:
        try:
            if 'goal_handle' in locals() and goal_handle is not None and n.nav_status == 'running':
                goal_handle.cancel_goal_async()
                n.wait(0.3)
        except Exception:
            pass

    name = '%s_%s_t%d' % (a.participant, a.mode, a.trial)
    path = os.path.join(a.out, name + '.csv')
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        w.writerows(n.rows)

    dur = n.rows[-1][0] if n.rows else 0.0
    summary = os.path.join(a.out, 'trials.csv')
    new = not os.path.exists(summary)
    with open(summary, 'a', newline='') as f:
        w = csv.writer(f)
        if new:
            w.writerow(['file', 'participant', 'mode', 'trial', 'goal_x', 'goal_y', 'result',
                        'duration_s', 'stamp'])
        w.writerow([name + '.csv', a.participant, a.mode, a.trial, gx, gy, result,
                    '%.2f' % dur, time.strftime('%Y-%m-%d %H:%M:%S')])

    print('\nKet qua: %s | thoi gian %.1f s | %d mau' % (result, dur, len(n.rows)))
    print('Da luu: %s' % path)
    n.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
