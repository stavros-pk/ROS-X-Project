#!/usr/bin/env python3
'''
Visualize DWA candidate trajectories in RViz2.

Input topic (std_msgs/String), default /dwa/candidate_trajectories_json:
JSON format:
{
  "trajectories": [
    [[x, y], [x, y], ...],
    [[x, y, yaw], [x, y, yaw], ...]
  ],
  "best_index": 0
}

Yaw and z are optional; only x/y are used to draw line strips.
'''

import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point



class DWATrajectoryVisualizer(Node):
    def __init__(self):
        super().__init__('dwa_trajectory_visualizer')

        self.declare_parameter('input_topic', '/dwa/candidate_trajectories_json')
        self.declare_parameter('marker_topic', '/dwa/candidate_trajectory_markers')
        self.declare_parameter('frame_id', 'wamv/wamv/base_link')
        self.declare_parameter('line_width', 0.01)
        self.declare_parameter('z_offset', 0.15)



        input_topic = self.get_parameter('input_topic').value
        marker_topic = self.get_parameter('marker_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.line_width = float(self.get_parameter('line_width').value)
        self.z_offset = float(self.get_parameter('z_offset').value)



        self.marker_pub = self.create_publisher(MarkerArray, marker_topic, 10)
        self.sub = self.create_subscription(String, input_topic, self.trajectory_callback, 10)
        self.previous_marker_count = 0



        self.get_logger().info(f'Subscribing to: {input_topic}')
        self.get_logger().info(f'Publishing RViz markers to: {marker_topic}')
        self.get_logger().info(f'Marker frame: {self.frame_id}')



    def make_marker(self, trajectory, marker_id, is_best):
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'dwa_candidates'
        marker.id = int(marker_id)
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = self.line_width



        if is_best:
            # Selected trajectory: bright green
            marker.color.r = 0.1
            marker.color.g = 1.0
            marker.color.b = 0.1
            marker.color.a = 1.0
        else:
            # Other candidates: blue, semi-transparent
            marker.color.r = 0.1
            marker.color.g = 0.55
            marker.color.b = 1.0
            marker.color.a = 0.45



        for pose in trajectory:
            if not isinstance(pose, (list, tuple)) or len(pose) < 2:
                continue
            point = Point()
            point.x = float(pose[0])
            point.y = float(pose[1])
            point.z = self.z_offset
            marker.points.append(point)

        return marker



    def trajectory_callback(self, msg):
        try:
            data = json.loads(msg.data)
            trajectories = data.get('trajectories', [])
            best_index = data.get('best_index', -1)
            best_index = int(best_index) if best_index is not None else -1
        except (json.JSONDecodeError, TypeError, ValueError) as exc:
            self.get_logger().warning(f'Invalid trajectory JSON: {exc}')
            return



        marker_array = MarkerArray()
        valid_trajectories = [traj for traj in trajectories if isinstance(traj, list)]

        for i, trajectory in enumerate(valid_trajectories):
            marker_array.markers.append(
                self.make_marker(trajectory, i, i == best_index)
            )

        # Delete markers left over from a previous message if fewer candidates now exist.
        for marker_id in range(len(valid_trajectories), self.previous_marker_count):
            delete_marker = Marker()
            delete_marker.header.frame_id = self.frame_id
            delete_marker.header.stamp = self.get_clock().now().to_msg()
            delete_marker.ns = 'dwa_candidates'
            delete_marker.id = marker_id
            delete_marker.action = Marker.DELETE
            marker_array.markers.append(delete_marker)

        self.previous_marker_count = len(valid_trajectories)
        self.marker_pub.publish(marker_array)




def main(args=None):
    rclpy.init(args=args)
    node = DWATrajectoryVisualizer()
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