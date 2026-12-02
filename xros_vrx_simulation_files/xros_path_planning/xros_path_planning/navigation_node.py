#!/usr/bin/env python3
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from data_interfaces.srv import GetPath
from data_interfaces.action import NavigateToPoint
from std_msgs.msg import Float64

class NavigationNode(Node):

    def __init__(self):
        super().__init__('navigation_node')

        self.wp_client = self.create_client(GetPath, '/vessel/get_route')
        self.distance_to_goal = self.create_publisher(Float64, '/distance_to_goal', 10)
        self.bearing_to_goal = self.create_publisher(Float64, '/bearing_to_goal', 10)
        self.nav_to_point_cli = ActionClient(self, NavigateToPoint, '/vessel/nav_to_point')

        self.get_logger().info('Waiting for /vessel/get_route service...')
        self.wp_client.wait_for_service()

        self.current_wp_index = 0

        self.get_route_request()

    def get_route_request(self):
        request = GetPath.Request()
        future = self.wp_client.call_async(request)
        future.add_done_callback(self.get_route_cb)

    def get_route_cb(self, future):

        try:
            self.response = future.result()
        except Exception as e:
            self.get_logger().error(f'Service call failed: {e}')
            return
        self.total_wp = len(self.response.route.poses)
        self.current_waypoint_lat = self.response.route.poses[self.current_wp_index].pose.position.latitude
        self.current_waypoint_lon = self.response.route.poses[self.current_wp_index].pose.position.longitude
        print(f"Point {self.current_wp_index}: {self.current_waypoint_lat}, {self.current_waypoint_lon}")

        self.nav_to_point_cli.wait_for_server()
        self.send_goal_nav_to_point_action(self.current_waypoint_lat, self.current_waypoint_lon)

    def send_goal_nav_to_point_action(self, lat, lon):
        goal_req = NavigateToPoint.Goal()
        
        goal_req.lat = lat
        goal_req.lon = lon
            
        self.nav_to_point_cli.wait_for_server()

        self.send_goal_future = self.nav_to_point_cli.send_goal_async(
            goal_req, feedback_callback=self.feedback_cb)
        self.send_goal_future.add_done_callback(self.goal_response_cb)

    def goal_response_cb(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected')
            return

        self.get_logger().info('Goal accepted')
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_cb)

    def feedback_cb(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(f"Progress: {round(feedback.progress,2)}, Distance to next WP: {round(feedback.distance,2)}, Bearing to next WP: {round(feedback.angle_diff,2)}") 
        self._publish(self.distance_to_goal,round(feedback.distance,2))
        self._publish(self.bearing_to_goal,round(feedback.angle_diff,2))
        
        #self.get_logger().info('Publishing message')
          

    def get_result_cb(self, future):
        result = future.result().result
        self.get_logger().info(f'Result: success={result.success}')

        if self.current_wp_index < self.total_wp-1:
            self.old_wp = self.current_wp_index
            self.current_wp_index += 1
            self.get_route_request()
            self.get_logger().info(f"Waypoint {self.old_wp} reached. Next WP: {self.current_wp_index}")
        else:
            if result.success == True:
                #self.get_logger().info("Mission Completed!")
                #loop mission
                self.old_wp = self.current_wp_index
                self.current_wp_index = 0
                self.get_route_request()
                self.get_logger().info(f"Waypoint {self.old_wp} reached. Next WP: {self.current_wp_index}")
                #loop mission
            else:
                self.get_logger().info("Mission Failed.")
            #self.destroy_node
            #if rclpy.ok():
            #    rclpy.shutdown()

    @staticmethod
    def _publish(publisher, value: float):
        msg = Float64()
        msg.data = value
        publisher.publish(msg)
    

def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()

