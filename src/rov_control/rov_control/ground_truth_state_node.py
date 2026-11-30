"""ROS 2 node: simulator ground truth -> /<name>/state.

SIMULATION ONLY. This is the perfect state from Gazebo, used to validate the
controller independently of perception and estimation. A real vehicle (or a
later estimator node) publishes /<name>/state instead; the controller does not
know which source it is listening to.

Subscribes:  /<name>/odometry/ground_truth   nav_msgs/Odometry
Publishes:   /<name>/state                   nav_msgs/Odometry
             pose in the world frame, twist in the body frame (REP 105)

Parameters:
  model_name      vehicle name / topic namespace (default 'rov')
  twist_frame     frame of the incoming twist: 'world' (Gazebo Classic p3d) or
                  'body' (Gazebo Sim OdometryPublisher)
  world_frame_id  frame_id written to the output (default 'world')
  body_frame_id   child_frame_id written to the output (default '<name>/base_link')
"""

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

from rov_control.geometry import rotation_matrix


class GroundTruthState(Node):

    def __init__(self):
        super().__init__('ground_truth_state')
        name = self.declare_parameter('model_name', 'rov').value
        self.twist_frame = self.declare_parameter('twist_frame', 'world').value
        self.world_frame = self.declare_parameter('world_frame_id', 'world').value
        self.body_frame = self.declare_parameter('body_frame_id', f'{name}/base_link').value
        if self.twist_frame not in ('world', 'body'):
            raise RuntimeError("twist_frame must be 'world' or 'body'")

        self.pub = self.create_publisher(Odometry, f'/{name}/state', 10)
        self.create_subscription(Odometry, f'/{name}/odometry/ground_truth', self.on_odom, 10)
        self.get_logger().info(
            f'SIMULATION GROUND TRUTH -> /{name}/state (incoming twist frame: {self.twist_frame})')

    def on_odom(self, msg):
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.world_frame
        out.child_frame_id = self.body_frame
        out.pose = msg.pose
        out.twist = msg.twist
        if self.twist_frame == 'world':
            q = msg.pose.pose.orientation
            try:
                R = rotation_matrix(q.x, q.y, q.z, q.w)
            except ValueError:
                self.get_logger().error('zero-length quaternion; state not published',
                                        throttle_duration_sec=2.0)
                return
            lin, ang = msg.twist.twist.linear, msg.twist.twist.angular
            v = R.T @ np.array([lin.x, lin.y, lin.z])
            w = R.T @ np.array([ang.x, ang.y, ang.z])
            (out.twist.twist.linear.x, out.twist.twist.linear.y,
             out.twist.twist.linear.z) = (float(c) for c in v)
            (out.twist.twist.angular.x, out.twist.twist.angular.y,
             out.twist.twist.angular.z) = (float(c) for c in w)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = GroundTruthState()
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
