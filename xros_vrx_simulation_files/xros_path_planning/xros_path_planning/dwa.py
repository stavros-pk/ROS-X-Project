#!/usr/bin/env python3
"""
DWA local planner for the WAM-V in VRX, without odometry.

Inputs
  - goal as RELATIVE distance [m] and heading error [rad]  (std_msgs/Float64 each)
  - GPS  (NavSatFix)  -> forward speed, by differencing successive fixes
  - IMU  (Imu)        -> yaw rate
  - LiDAR (PointCloud2) -> obstacles

Output
  - left / right thruster commands (std_msgs/Float64), plus /dwa/cmd_vel for debugging

Everything is computed in the robot frame, so no absolute pose is needed:
the goal point is simply (d*cos(e), d*sin(e)) in the robot frame, with
e = heading error (positive = goal is to the LEFT / counter-clockwise).
"""
import json
import math
import time
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float64, String
from rclpy.signals import SignalHandlerOptions
from visualization_msgs.msg import Marker

EARTH_R = 6378137.0


def wrap_angle(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


class WamvDWA(Node):
    def __init__(self):
        super().__init__('wamv_dwa')

        # ---------------- topics (CHANGE to match system) ----------------
        self.declare_parameter('distance_topic', '/distance_to_goal')
        self.declare_parameter('heading_error_topic', '/bearing_to_goal')
        self.declare_parameter('gps_topic', '/wamv/sensors/gps/gps/fix')
        self.declare_parameter('imu_topic', '/wamv/sensors/imu/imu/data')
        self.declare_parameter('lidar_topic', '/wamv/sensors/lidars/lidar_wamv_sensor/points')
        self.declare_parameter('left_thrust_topic', '/wamv/thrusters/left/thrust')
        self.declare_parameter('right_thrust_topic', '/wamv/thrusters/right/thrust')
        self.declare_parameter('left_pos_topic', '/wamv/thrusters/left/pos')
        self.declare_parameter('right_pos_topic', '/wamv/thrusters/right/pos')

        # ---------------- goal conventions ----------------
        self.declare_parameter('heading_error_in_degrees', True)
        self.declare_parameter('heading_error_sign', -1.0)   # set -1.0 if positive = goal on the RIGHT
        self.declare_parameter('goal_timeout', 1.0)         # s, stop if goal data is older
        self.declare_parameter('goal_tolerance', 5.0)       # m

        # ---------------- dynamic window ----------------
        ''' old
        self.declare_parameter('max_v', 7.2)
        self.declare_parameter('min_v', 0.0)
        self.declare_parameter('max_w', 1.5)
        self.declare_parameter('acc_v', 2.42)
        self.declare_parameter('acc_w', 1.8)
        self.declare_parameter('window_dt', 0.5)
        self.declare_parameter('v_samples', 10)
        self.declare_parameter('w_samples', 15)
        ''' 
        self.declare_parameter('max_v', 2.8082)
        self.declare_parameter('min_v', 0.0)
        self.declare_parameter('max_w', 0.7398)
        self.declare_parameter('acc_v', 0.5895)
        self.declare_parameter('acc_w', 0.7518)
        self.declare_parameter('window_dt', 0.2)
        self.declare_parameter('v_samples', 10)
        self.declare_parameter('w_samples', 15)
        # ---------------- simulation ----------------
        self.declare_parameter('predict_time', 5.0)
        self.declare_parameter('sim_dt', 0.05)

        # ---------------- scoring ----------------
        self.declare_parameter('w_heading', 10.0)
        self.declare_parameter('w_goal_progress', 10.0)
        self.declare_parameter('w_clearance', 70.0)
        self.declare_parameter('w_velocity', 35.0)
        self.declare_parameter('max_clearance', 1.0) #m

        # ---------------- robot / obstacles ----------------
        #self.declare_parameter('robot_radius', 2.5)
        self.declare_parameter('footprint_a', 3.5)   # m, semi-axis toward the bow
        self.declare_parameter('footprint_b', 1.8)   # m, semi-axis across the beam
        self.declare_parameter('lidar_offset_x', 0.0)
        self.declare_parameter('lidar_offset_y', 0.0)
        self.declare_parameter('lidar_min_z', -3.0)
        self.declare_parameter('lidar_max_z', 3.0)
        self.declare_parameter('lidar_max_range', 40.0)
        self.declare_parameter('max_obstacle_points', 400)
        self.declare_parameter('collision_stride', 2)

        # ---------------- state estimation ----------------
        self.declare_parameter('speed_filter_alpha', 0.3)   # low-pass on GPS speed (0..1)

        # ---------------- (v, w) -> thrust ----------------
        ''' old
        self.declare_parameter('kff_v', 1000.0)
        self.declare_parameter('kp_v', 138.0)
        self.declare_parameter('kff_w', 0.12)
        self.declare_parameter('kp_w', 0.04)
        self.declare_parameter('max_thrust', 2000.0)
        '''
        
        self.declare_parameter('kff_v', 746.7364)
        self.declare_parameter('kp_v', 265.9082)
        self.declare_parameter('kff_w', 0.3500)
        self.declare_parameter('kp_w', 0.0473)
        self.declare_parameter('max_thrust', 2000.0)

        gp = self.get_parameter
        self.cmd_pub = self.create_publisher(Twist, '/dwa/cmd_vel', 10)
        self.left_thrust = self.create_publisher(Float64, gp('left_thrust_topic').value, 10)
        self.right_thrust = self.create_publisher(Float64, gp('right_thrust_topic').value, 10)
        self.left_pos = self.create_publisher(Float64, gp('left_pos_topic').value, 10)
        self.right_pos = self.create_publisher(Float64, gp('right_pos_topic').value, 10)
        self.traj_pub = self.create_publisher(String, '/dwa/candidate_trajectories_json', 1)

        self.create_subscription(Float64, gp('distance_topic').value, self.dist_cb, 10)
        self.create_subscription(Float64, gp('heading_error_topic').value, self.herr_cb, 10)
        self.create_subscription(NavSatFix, gp('gps_topic').value, self.gps_cb,
                                 qos_profile_sensor_data)
        self.create_subscription(Imu, gp('imu_topic').value, self.imu_cb,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, gp('lidar_topic').value, self.lidar_cb,
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/xros/robot_status', self.robot_status, 10)

        self.declare_parameter('viz_frame', 'wamv/wamv/base_link')
        self.footprint_pub = self.create_publisher(Marker, '/dwa/footprint_marker', 1)
        self.create_timer(0.5, self.publish_footprint)

        # state
        self.v = 0.0            # forward speed from GPS [m/s]
        self.w = 0.0            # yaw rate from IMU [rad/s]
        self.goal_dist = None
        self.goal_err = None
        self.goal_stamp = None
        self.obstacles = np.empty((0, 2))
        self._last_gps = None   # (t, north, east)

        
        self.create_timer(0.1, self.control_loop)
        self.get_logger().info('WAM-V DWA (relative goal) started.')

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def robot_status(self, msg: String):
        self.robot_status = msg.data

    def dist_cb(self, msg: Float64):
        self.goal_dist = msg.data
        self.goal_stamp = self.get_clock().now()

    def herr_cb(self, msg: Float64):
        e = msg.data
        if self.get_parameter('heading_error_in_degrees').value:
            e = math.radians(e)
        self.goal_err = float(e * self.get_parameter('heading_error_sign').value)
        self.goal_stamp = self.get_clock().now()

    def imu_cb(self, msg: Imu):
        self.w = msg.angular_velocity.z

    def gps_cb(self, msg: NavSatFix):
        if math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t == 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        lat, lon = math.radians(msg.latitude), math.radians(msg.longitude)

        if self._last_gps is None:
            self._last_gps = (t, lat, lon)
            return
        t0, lat0, lon0 = self._last_gps
        dt = t - t0
        if dt <= 1e-3:
            return
        north = (lat - lat0) * EARTH_R
        east = (lon - lon0) * EARTH_R * math.cos(lat0)
        speed = math.hypot(north, east) / dt
        a = self.get_parameter('speed_filter_alpha').value
        self.v = (1.0 - a) * self.v + a * speed
        self._last_gps = (t, lat, lon)

    def lidar_cb(self, msg: PointCloud2):
        gp = self.get_parameter
        raw = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if isinstance(raw, np.ndarray) and raw.dtype.names:
            pts = np.column_stack((raw['x'], raw['y'], raw['z'])).astype(np.float64)
        else:
            pts = np.array(list(raw), dtype=np.float64).reshape(-1, 3)
        if pts.size == 0:
            self.obstacles = np.empty((0, 2))
            return

        mask = (pts[:, 2] > gp('lidar_min_z').value) & (pts[:, 2] < gp('lidar_max_z').value)
        xy = pts[mask, :2]
        xy[:, 0] += gp('lidar_offset_x').value
        xy[:, 1] += gp('lidar_offset_y').value
        rng = np.hypot(xy[:, 0], xy[:, 1])
        xy = xy[(rng > 1.0) & (rng < gp('lidar_max_range').value)]

        max_pts = gp('max_obstacle_points').value
        if len(xy) > max_pts:
            xy = xy[np.random.choice(len(xy), max_pts, replace=False)]
        self.obstacles = xy

    # ------------------------------------------------------------------
    # DWA core (robot frame)
    # ------------------------------------------------------------------
    def dwa(self, goal_body):
        gp = self.get_parameter
        max_v, min_v = gp('max_v').value, gp('min_v').value
        max_w = gp('max_w').value
        wdt = gp('window_dt').value

        # 1) dynamic window
        v_lo = max(min_v, self.v - gp('acc_v').value * wdt)
        v_hi = min(max_v, self.v + gp('acc_v').value * wdt)
        w_lo = max(-max_w, self.w - gp('acc_w').value * wdt)
        w_hi = min(max_w, self.w + gp('acc_w').value * wdt)

        # 2) sample
        vs = np.linspace(v_lo, v_hi, gp('v_samples').value)
        ws = np.linspace(w_lo, w_hi, gp('w_samples').value)
        V, W = np.meshgrid(vs, ws)
        V, W = V.ravel(), W.ravel()
        K = V.size

        # 3) simulate arcs
        dt = gp('sim_dt').value
        
        n_steps = int(gp('predict_time').value / dt)
        x = np.zeros(K)
        y = np.zeros(K)
        th = np.zeros(K)
        traj = np.empty((n_steps, K, 3))
        for i in range(n_steps):
            th = th + W * dt
            x = x + V * np.cos(th) * dt
            y = y + V * np.sin(th) * dt
            traj[i, :, 0], traj[i, :, 1] = x, y

        # 4) clearance
        '''
        max_clear = gp('max_clearance').value
        if len(self.obstacles) > 0:
            sub = traj[::gp('collision_stride').value]
            diff = sub[:, :, None, :] - self.obstacles[None, None, :, :]
            min_d = np.sqrt((diff ** 2).sum(-1)).min(axis=(0, 2))
            clearance = min_d - gp('robot_radius').value
        else:
            clearance = np.full(K, max_clear)
        '''
        max_clear = gp('max_clearance').value
        if len(self.obstacles) > 0:
            a = gp('footprint_a').value            # semi-axis along the bow
            b = gp('footprint_b').value            # semi-axis across the beam
            sub = traj[::gp('collision_stride').value]                 # (n, K, 3): x, y, heading
            dx = self.obstacles[None, None, :, 0] - sub[:, :, None, 0]
            dy = self.obstacles[None, None, :, 1] - sub[:, :, None, 1]
            c = np.cos(sub[:, :, None, 2])
            s = np.sin(sub[:, :, None, 2])
            lx = c * dx + s * dy                   # obstacle in the boat's frame at that arc point
            ly = -s * dx + c * dy                  # (lx toward the bow, ly toward the left)
            dist = np.hypot(lx, ly)
            den = np.sqrt((b * lx) ** 2 + (a * ly) ** 2)
            gap = dist * (1.0 - a * b / np.maximum(den, 1e-9))
            clearance = gap.min(axis=(0, 2))
        else:
            clearance = np.full(K, max_clear)

        stop_ok = V <= np.sqrt(2.0 * np.maximum(clearance, 0.0) * gp('acc_v').value) + 1e-3
        valid = (clearance > 0.0) & stop_ok
        if not valid.any():
            self.publish_trajectories(traj, valid, -1)
            #self.publish_cmd(-4.6, 0.0)
            return None

        # 5) score
        gx, gy = goal_body
        d0 = max(math.hypot(gx, gy), 1e-6)
        d_end = np.hypot(gx - x, gy - y)
        bearing = np.arctan2(gy - y, gx - x)
        heading = 1.0 - np.abs(wrap_angle(bearing - th)) / np.pi
        progress = np.clip((d0 - d_end) / (max_v * gp('predict_time').value), -1, 1)
        progress = (progress + 1.0) / 2.0
        clear_s = np.clip(clearance, 0.0, max_clear) / max_clear
        vel_s = V / max_v

        score = (gp('w_heading').value * heading
                 + gp('w_goal_progress').value * progress
                 + gp('w_clearance').value * clear_s
                 + gp('w_velocity').value * vel_s)
        score[~valid] = -np.inf
        best = int(np.argmax(score))
        self.publish_trajectories(traj, valid, best)
        return float(V[best]), float(W[best])

    # ------------------------------------------------------------------
    # Control loop
    # ------------------------------------------------------------------
    def control_loop(self):
        if self.robot_status == "autonomous":
            if self.goal_dist is None or self.goal_err is None:
                return

            age = (self.get_clock().now() - self.goal_stamp).nanoseconds * 1e-9
            if age > self.get_parameter('goal_timeout').value:
                self.get_logger().warn('Goal data stale - stopping.', throttle_duration_sec=2.0)
                self.publish_cmd(0.0, 0.0)
                return

            if self.goal_dist < self.get_parameter('goal_tolerance').value:
                self.get_logger().info('Goal reached.')
                self.publish_cmd(0.0, 0.0)
                return
            
            # relative goal -> robot-frame point (x forward, y left)
            goal_body = (self.goal_dist * math.cos(self.goal_err),
                        self.goal_dist * math.sin(self.goal_err))

            best = self.dwa(goal_body)
            if best is None:
                self.get_logger().warn('No collision-free trajectory - stopping.', throttle_duration_sec=2.0)
                self.publish_cmd(0.0, 0.0)
                return
            self.publish_cmd(*best)
            #self.get_logger().info(f'best (v, w) = {best}')
        else:
            self.get_logger().info('Not on Auto Mode', throttle_duration_sec=2.0)
                    

    def publish_cmd(self, v_cmd, w_cmd):
        gp = self.get_parameter
        tw = Twist()
        tw.linear.x, tw.angular.z = v_cmd, w_cmd
        self.cmd_pub.publish(tw)

        max_t = gp('max_thrust').value
        if v_cmd == 0.0 and w_cmd == 0.0:
            thrust = steer = 0.0
        else:
            thrust = (gp('kff_v').value * v_cmd / gp('max_v').value
                    + gp('kp_v').value * (v_cmd - self.v))
            if abs(self.goal_err) < np.radians(5) :
                steer = -(gp('kff_w').value * w_cmd / gp('max_w').value
                                        + 0.001* (w_cmd - self.w))
            else:
                steer = -(gp('kff_w').value * w_cmd / gp('max_w').value
                        + gp('kp_w').value * (w_cmd - self.w))
                
        thrust_scaled = float(np.clip(thrust, -max_t, max_t))
        steer_scaled = float(np.clip(steer, -60 * math.pi / 360, 60 * math.pi / 360))
        
        self.left_thrust.publish(Float64(data=thrust_scaled))
        self.right_thrust.publish(Float64(data=thrust_scaled))
        self.left_pos.publish(Float64(data=steer_scaled))
        self.right_pos.publish(Float64(data=steer_scaled))

    def publish_trajectories(self, traj, valid, best):
        if self.traj_pub.get_subscription_count() == 0:
            return                                   # nobody listening, skip the work
        idx = np.flatnonzero(valid)                  # draw only collision-free candidates
        out = [[[0.0, 0.0]] + np.round(traj[:, k, :2], 2).tolist() for k in idx]
        best_pos = int(np.flatnonzero(idx == best)[0]) if best >= 0 and best in idx else -1
        msg = String()
        msg.data = json.dumps({'trajectories': out, 'best_index': best_pos})
        self.traj_pub.publish(msg)

    def publish_footprint(self):
        gp = self.get_parameter
        a = gp('footprint_a').value      # semi-axis toward the bow
        b = gp('footprint_b').value      # semi-axis across the beam

        m = Marker()
        m.header.frame_id = gp('viz_frame').value
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id = 'footprint', 0
        m.type, m.action = Marker.CYLINDER, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 2.0 * a              # a cylinder with x != y scale is drawn as an ellipse
        m.scale.y = 2.0 * b
        m.scale.z = 0.05
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 0.2, 0.3
        self.footprint_pub.publish(m)

def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    node = WamvDWA()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        print("\nCtrl+C detected. Stopping WAM-V...")

        try:
            # Send zero commands while the ROS context is still alive
            for _ in range(10):
                node.publish_cmd(0.0, 0.0)
                time.sleep(0.1)

            print("Zero commands sent successfully.")

        except Exception as e:
            print(f"Failed to send stop commands: {e}")

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

        print("ROS node shut down.")


if __name__ == '__main__':
    main()
