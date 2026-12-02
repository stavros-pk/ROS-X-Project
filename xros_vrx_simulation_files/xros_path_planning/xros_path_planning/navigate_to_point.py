import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from data_interfaces.action import NavigateToPoint
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64


class NavigateToPointNode(Node):

    def __init__(self):
        super().__init__('nav_to_point')

        self.minimum_radius = 5  # meters
        self.current_lat = None
        self.current_lon = None
        #self._current_heading = 0.0
        self._pid_effort = 0.0

        # Callback groups: subscriptions get their own group so they
        # keep firing while execute_callback's while-loop is running.
        self.sub_cb_group = ReentrantCallbackGroup()
        self.action_cb_group = MutuallyExclusiveCallbackGroup()

        self.gps_pos = self.create_subscription(NavSatFix, '/wamv/sensors/gps/gps/fix', self.get_pos_cb, 10)
        self.imu_data = self.create_subscription(Float64, '/xros/current_heading', self._heading_cb, 10)
        self.effort = self.create_subscription(Float64, 'pid_effort', self._effort_cb, 10)

        self.setpoint_pid = self.create_publisher(Float64, 'desired_heading', 10)

        self.nav_to_point_action = ActionServer(self, NavigateToPoint, '/vessel/nav_to_point', self.execute_callback)

    def execute_callback(self, goal_handle):
        self.get_logger().info('Executing goal...')

        feedback = NavigateToPoint.Feedback()
        result = NavigateToPoint.Result()

        if self.current_lat is None or self.current_lon is None:
            self.get_logger().warn('No GPS fix yet — rejecting goal')
            goal_handle.abort()
            result.success = False
            return result

        wp_lat = goal_handle.request.lat
        wp_lon = goal_handle.request.lon

        self.distance_to_goal = self.goal_distance(self.current_lat, self.current_lon, wp_lat, wp_lon)
        self.initial_distance_to_goal = self.distance_to_goal

        while self.distance_to_goal >= self.minimum_radius:

            if not rclpy.ok():
                self.get_logger().warn('Shutdown requested, aborting mission.')
                result.success = False
                return result

            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().error('Goal Canceled')
                result.success = False
                return result

            # current_lat/current_lon/_current_heading are now free to
            # update because the subscription callbacks live in a
            # different (reentrant) callback group than this one.
            self.distance_to_goal = self.goal_distance(self.current_lat, self.current_lon, wp_lat, wp_lon)
            self.bearing_to_goal = self.calculate_bearing(self.current_lat, self.current_lon, wp_lat, wp_lon)
            self.vessel_heading = self._current_heading
            self.relative_bearing = (self.bearing_to_goal - self.vessel_heading + 180) % 360 - 180

            self._publish(self.setpoint_pid, 0.0)
            #self._publish(self.current_heading_pub, self.bearing_to_goal)

            feedback.progress = max(0.0,(1 - self.distance_to_goal / self.initial_distance_to_goal) * 100)
            feedback.distance = self.distance_to_goal
            feedback.angle_diff = self.relative_bearing
            feedback.controller_effort = self._pid_effort
            goal_handle.publish_feedback(feedback)
            #self.get_logger().info(
            #    f"Progress: {round(feedback.progress,2)}, Distance to next WP: {round(feedback.distance,2)}, Bearing to next WP: {round(feedback.angle_diff,2)}"
            #)

            time.sleep(0.1)  # ~10 Hz control loop, avoid busy-spinning

        goal_handle.succeed()
        result.success = True
        self.get_logger().info('Successfully executed goal')
        return result

    def _heading_cb(self, msg: Float64):
        self._current_heading = msg.data

    def get_pos_cb(self, msg: NavSatFix):
        self.current_lat = msg.latitude
        self.current_lon = msg.longitude

    def goal_distance(self, lat, lon, lat_wp, lon_wp):
        R = 6371.0
        lat1 = math.radians(lat)
        lon1 = math.radians(lon)
        lat2 = math.radians(lat_wp)
        lon2 = math.radians(lon_wp)
        dlat = lat2 - lat1
        dlon = lon2 - lon1
        a = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
        c = 2 * math.asin(math.sqrt(a))
        distance = R * c * 1000
        return distance

    def calculate_bearing(self, lat, lon, lat_wp, lon_wp):
        lat1 = math.radians(lat)
        lon1 = math.radians(lon)
        lat2 = math.radians(lat_wp)
        lon2 = math.radians(lon_wp)
        dlon = lon2 - lon1
        x = math.sin(dlon) * math.cos(lat2)
        y = math.cos(lat1) * math.sin(lat2) - (math.sin(lat1) * math.cos(lat2) * math.cos(dlon))
        initial_bearing_rad = math.atan2(x, y)
        initial_bearing_deg = math.degrees(initial_bearing_rad)
        compass_bearing = (initial_bearing_deg + 180) % 360 - 180
        return compass_bearing

    def _effort_cb(self, msg: Float64):
        self._pid_effort = msg.data

    @staticmethod
    def _publish(publisher, value: float):
        msg = Float64()
        msg.data = value
        publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = NavigateToPointNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print("f(Exception occured:{e})")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
    
