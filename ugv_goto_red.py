import math
import re
import subprocess
import sys
import threading
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


class SmoothVFHGoTo(Node):
    """
    Smooth & collision-free UGV navigator using:
    1) Exact geometric obstacle inflation (robot radius + safety margin)
    2) Continuity-weighted heading selection (no left/right dithering)
    3) Curvature-based velocity profiling & acceleration ramping
    4) Gazebo ground-truth pose feedback
    """

    def __init__(self, goal_x=6.0, goal_y=4.0):
        super().__init__('ugv_goto_red_smooth')
        self.goal_x = goal_x
        self.goal_y = goal_y

        # Control & motion parameters
        self.dt = 0.05                 # 20 Hz
        self.max_v = 0.75              # m/s
        self.min_v = 0.14              # minimum forward creep during smooth arc
        self.max_w = 1.35              # rad/s
        self.max_accel = 0.70          # m/s^2
        self.max_decel = 1.30          # m/s^2
        self.max_ang_accel = 2.4       # rad/s^2
        self.goal_tol = 0.14           # meters

        # Geometry & LiDAR inflation parameters
        self.robot_safety_radius = 0.50  # robot half-width + safety buffer (m)
        self.sense_range = 2.8           # start curving around obstacles early (m)
        self.num_bins = 72               # 5-degree resolution
        self.step_rad = 2.0 * math.pi / self.num_bins

        self.cmd_pub = self.create_publisher(Twist, '/ugv/cmd_vel', 10)
        self.create_subscription(
            LaserScan, '/ugv/scan', self.scan_cb, qos_profile_sensor_data
        )

        self.lock = threading.Lock()
        self.x = None
        self.y = None
        self.yaw = 0.0
        self.model_name = None

        self.raw_bins = [10.0] * self.num_bins
        self.inflated_bins = [10.0] * self.num_bins
        self.front_min = 10.0

        self.cur_v = 0.0
        self.cur_w = 0.0
        self.smooth_heading = 0.0
        self.prev_steer_err = 0.0
        self.commit_side = 0           # +1 left, -1 right, 0 none
        self.reached = False
        self.tick = 0

        self.gz_proc = subprocess.Popen(
            ['gz', 'topic', '-e', '-t', '/world/sar_world/dynamic_pose/info'],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
        )
        self.thread = threading.Thread(target=self.read_gz_pose, daemon=True)
        self.thread.start()

        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info(
            f'Smooth VFH navigator waiting for Gazebo pose -> target ({goal_x}, {goal_y})...'
        )

    def read_gz_pose(self):
        ignore = {'ground_plane', 'obstacle_1', 'obstacle_2', 'target_pad', 'sun'}
        in_pose = False
        depth = 0
        buf = []

        for line in self.gz_proc.stdout:
            s = line.strip()
            if not in_pose:
                if s.startswith('pose {'):
                    in_pose = True
                    depth = 1
                    buf = [s]
                continue

            buf.append(s)
            depth += s.count('{') - s.count('}')
            if depth > 0:
                continue

            in_pose = False
            block = '\n'.join(buf)
            m_name = re.search(r'name:\s*"([^"]+)"', block)
            if not m_name:
                continue
            name = m_name.group(1)
            if '::' in name or '/' in name or name in ignore or 'uav' in name.lower():
                continue

            if self.model_name is None:
                self.model_name = name
                self.get_logger().info(f'Tracking Gazebo model: {name}')
            elif name != self.model_name:
                continue

            px = py = 0.0
            qx = qy = qz = 0.0
            qw = 1.0

            m_pos = re.search(r'position\s*\{([^}]*)\}', block)
            if m_pos:
                p = m_pos.group(1)
                mx = re.search(r'x:\s*([-\d.eE+]+)', p)
                my = re.search(r'y:\s*([-\d.eE+]+)', p)
                if mx:
                    px = float(mx.group(1))
                if my:
                    py = float(my.group(1))

            m_ori = re.search(r'orientation\s*\{([^}]*)\}', block)
            if m_ori:
                o = m_ori.group(1)
                for k, var in [('x', 'qx'), ('y', 'qy'), ('z', 'qz'), ('w', 'qw')]:
                    mv = re.search(rf'{k}:\s*([-\d.eE+]+)', o)
                    if mv:
                        if var == 'qx':
                            qx = float(mv.group(1))
                        elif var == 'qy':
                            qy = float(mv.group(1))
                        elif var == 'qz':
                            qz = float(mv.group(1))
                        elif var == 'qw':
                            qw = float(mv.group(1))

            siny = 2.0 * (qw * qz + qx * qy)
            cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
            yaw = math.atan2(siny, cosy)

            with self.lock:
                self.x = px
                self.y = py
                self.yaw = yaw

    def scan_cb(self, msg: LaserScan):
        raw = [msg.range_max] * self.num_bins
        front_vals = []

        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or r < msg.range_min:
                continue
            dist = msg.range_max if math.isinf(r) else r
            ang = normalize_angle(msg.angle_min + i * msg.angle_increment)
            idx = int((ang + math.pi) / (2.0 * math.pi) * self.num_bins) % self.num_bins
            if dist < raw[idx]:
                raw[idx] = dist
            if -0.45 <= ang <= 0.45:
                front_vals.append(dist)

        # Geometric obstacle inflation: expand every close obstacle by robot_safety_radius
        inflated = list(raw)
        for idx, d in enumerate(raw):
            if d < self.sense_range:
                # Angular half-width subtended by safety radius at distance d
                ratio = clamp(self.robot_safety_radius / max(d, 0.05), 0.0, 1.0)
                half_angle = math.asin(ratio)
                span = int(math.ceil(half_angle / self.step_rad))
                for offset in range(-span, span + 1):
                    j = (idx + offset) % self.num_bins
                    if d < inflated[j]:
                        inflated[j] = d

        self.raw_bins = raw
        self.inflated_bins = inflated
        self.front_min = min(front_vals) if front_vals else msg.range_max

    def choose_smooth_heading(self, goal_err: float, dist_to_goal: float) -> float:
        center = self.num_bins // 2
        best_theta = None
        best_score = -1e9

        # Search candidates from -110 deg to +110 deg
        for k in range(-22, 23):
            b = (center + k) % self.num_bins
            clearance = self.inflated_bins[b]

            # Allow approaching closer to goal if obstacle is behind the goal
            min_req = min(0.75, max(0.35, dist_to_goal - 0.1))
            if clearance < min_req:
                continue

            theta = k * self.step_rad
            goal_diff = abs(normalize_angle(theta - goal_err))
            smooth_diff = abs(normalize_angle(theta - self.smooth_heading))

            # Reward: align with goal, stay smooth with previous heading, prefer open clearance
            score = (
                -2.6 * goal_diff
                - 0.85 * smooth_diff
                + 0.75 * min(clearance, self.sense_range)
            )

            # Mild commitment bonus so robot doesn't hesitate left/right
            if self.commit_side != 0 and (theta * self.commit_side) > 0:
                score += 0.25

            if score > best_score:
                best_score = score
                best_theta = theta

        if best_theta is None:
            # Front is heavily blocked: turn cleanly toward the more open side
            left_open = sum(self.raw_bins[center + 4 : center + 20])
            right_open = sum(self.raw_bins[center - 20 : center - 4])
            if self.commit_side == 0:
                self.commit_side = 1 if left_open >= right_open else -1
            return 1.25 * self.commit_side

        # Update side commitment when actively avoiding
        if abs(normalize_angle(best_theta - goal_err)) > 0.35:
            self.commit_side = 1 if best_theta >= 0 else -1
        elif self.front_min > 1.3:
            self.commit_side = 0

        return best_theta

    def control_loop(self):
        with self.lock:
            x, y, yaw = self.x, self.y, self.yaw

        if x is None or self.reached:
            return

        dx = self.goal_x - x
        dy = self.goal_y - y
        dist = math.hypot(dx, dy)

        self.tick += 1
        if self.tick % 20 == 0:
            self.get_logger().info(
                f'POS=({x:.2f}, {y:.2f}) | DIST={dist:.2f}m | FRONT={self.front_min:.2f}m | V={self.cur_v:.2f}'
            )

        if dist < self.goal_tol:
            self.reached = True
            self.stop_robot()
            self.get_logger().info(
                f'ARRIVED SMOOTHLY! Pos=({x:.2f}, {y:.2f}), err={dist:.3f}m'
            )
            return

        goal_angle = math.atan2(dy, dx)
        goal_err = normalize_angle(goal_angle - yaw)

        # Emergency close-range backup & turn so robot never gets pinned on a corner
        if self.front_min < 0.38:
            target_v = -0.15
            turn_dir = self.commit_side if self.commit_side != 0 else (1 if goal_err >= 0 else -1)
            target_w = 0.9 * turn_dir
            self.smooth_heading = 0.0
        # If goal is far behind and front is clear, rotate smoothly in place first
        elif abs(goal_err) > 1.5 and self.front_min > 0.70:
            target_v = 0.0
            target_w = clamp(1.6 * goal_err, -self.max_w, self.max_w)
            self.smooth_heading = 0.0
        else:
            raw_heading = self.choose_smooth_heading(goal_err, dist)
            # Low-pass filter on heading for silky-smooth trajectory
            alpha = 0.35
            self.smooth_heading = normalize_angle(
                self.smooth_heading + alpha * normalize_angle(raw_heading - self.smooth_heading)
            )

            d_err = (self.smooth_heading - self.prev_steer_err) / self.dt
            self.prev_steer_err = self.smooth_heading

            target_w = clamp(
                1.95 * self.smooth_heading + 0.10 * d_err, -self.max_w, self.max_w
            )

            # Curvature-based speed: fast on straights, smooth slow-down on curves & near goal
            curve_factor = 1.0 / (1.0 + 1.4 * abs(target_w))
            obs_factor = clamp((self.front_min - 0.38) / 1.1, 0.25, 1.0)
            goal_speed = min(self.max_v, 0.95 * dist + 0.10)

            target_v = max(self.min_v, goal_speed * curve_factor * obs_factor)
            if abs(self.smooth_heading) > 1.05:
                target_v = 0.06

        # Smooth acceleration & deceleration ramping
        dv = clamp(
            target_v - self.cur_v,
            -self.max_decel * self.dt,
            self.max_accel * self.dt,
        )
        dw = clamp(
            target_w - self.cur_w,
            -self.max_ang_accel * self.dt,
            self.max_ang_accel * self.dt,
        )
        self.cur_v += dv
        self.cur_w += dw

        cmd = Twist()
        cmd.linear.x = self.cur_v
        cmd.angular.z = self.cur_w
        self.cmd_pub.publish(cmd)

    def stop_robot(self):
        self.cur_v = 0.0
        self.cur_w = 0.0
        self.cmd_pub.publish(Twist())

    def cleanup(self):
        self.stop_robot()
        if self.gz_proc and self.gz_proc.poll() is None:
            self.gz_proc.terminate()


def main():
    gx = float(sys.argv[1]) if len(sys.argv) > 1 else 6.0
    gy = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
    rclpy.init()
    node = SmoothVFHGoTo(gx, gy)
    try:
        while rclpy.ok() and not node.reached:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.cleanup()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()