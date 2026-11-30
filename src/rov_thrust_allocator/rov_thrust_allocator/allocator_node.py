"""ROS 2 node: body wrench command -> per-thruster force commands.

Subscribes:  /<name>/cmd_wrench                  geometry_msgs/Wrench (body FLU, about the CoM)
Publishes:   /<name>/thrusters/<thruster>/cmd_thrust   std_msgs/Float64 [N]
             /<name>/allocator/achieved_wrench   geometry_msgs/Wrench (what was actually sent)

Parameters:
  vehicle_params_file   path to simple_rov.yaml (thruster geometry and limits)
  command_timeout       [s] send zero thrust once if no command arrives for this long
  unsupported_policy    'project': drop the unachievable part and execute the rest
                        'reject':  send zero thrust for commands with an unachievable part
  unsupported_tolerance [N or N m] size of unachievable part that is tolerated silently
"""

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Wrench
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64

from rov_thrust_allocator.allocation import AXES, ThrustAllocator, thrusters_from_params


def wrench_to_array(msg):
    return np.array([msg.force.x, msg.force.y, msg.force.z,
                     msg.torque.x, msg.torque.y, msg.torque.z])


def array_to_wrench(w):
    msg = Wrench()
    (msg.force.x, msg.force.y, msg.force.z,
     msg.torque.x, msg.torque.y, msg.torque.z) = (float(v) for v in w)
    return msg


class ThrustAllocatorNode(Node):

    def __init__(self):
        super().__init__('thrust_allocator')
        params_file = self.declare_parameter('vehicle_params_file', '').value
        self.timeout = self.declare_parameter('command_timeout', 0.5).value
        self.policy = self.declare_parameter('unsupported_policy', 'project').value
        self.tolerance = self.declare_parameter('unsupported_tolerance', 1e-3).value
        if not params_file:
            raise RuntimeError('parameter vehicle_params_file is required')
        if self.policy not in ('project', 'reject'):
            raise RuntimeError("unsupported_policy must be 'project' or 'reject'")

        with open(params_file, 'r') as f:
            params = yaml.safe_load(f)
        name = params['name']
        self.allocator = ThrustAllocator(thrusters_from_params(params))

        self.thrust_pubs = [
            self.create_publisher(Float64, f'/{name}/thrusters/{t.name}/cmd_thrust', 10)
            for t in self.allocator.thrusters
        ]
        self.achieved_pub = self.create_publisher(Wrench, f'/{name}/allocator/achieved_wrench', 10)
        self.create_subscription(Wrench, f'/{name}/cmd_wrench', self.on_wrench, 10)
        self.create_timer(0.05, self.check_timeout)

        self.last_cmd_time = None
        self.active = False

        caps = self.allocator.axis_capability()
        self.get_logger().info(
            f'Loaded {len(self.allocator.thrusters)} thrusters from {params_file} '
            f'(allocation rank {self.allocator.rank}). '
            + ', '.join(f'{axis}: {cap}' for axis, cap in caps.items()))
        self.get_logger().info(f'Allocation matrix B (rows {AXES}):\n{self.allocator.B}')

    def publish_thrusts(self, thrusts, achieved):
        for pub, t in zip(self.thrust_pubs, thrusts):
            pub.publish(Float64(data=float(t)))
        self.achieved_pub.publish(array_to_wrench(achieved))

    def publish_zero(self):
        self.publish_thrusts(np.zeros(len(self.thrust_pubs)), np.zeros(6))

    def on_wrench(self, msg):
        self.last_cmd_time = self.get_clock().now()
        self.active = True
        try:
            result = self.allocator.allocate(wrench_to_array(msg))
        except ValueError as e:
            self.get_logger().error(f'Invalid wrench command ({e}); sending zero thrust.',
                                    throttle_duration_sec=2.0)
            self.publish_zero()
            return

        if np.linalg.norm(result.unachievable) > self.tolerance:
            parts = ', '.join(f'{a}={v:.3g}' for a, v in zip(AXES, result.unachievable)
                              if abs(v) > self.tolerance)
            if self.policy == 'reject':
                self.get_logger().warn(
                    f'Command has components this thruster layout cannot produce ({parts}); '
                    'rejected, sending zero thrust.', throttle_duration_sec=2.0)
                self.publish_zero()
                return
            self.get_logger().warn(
                f'Ignoring components this thruster layout cannot produce: {parts}',
                throttle_duration_sec=2.0)

        if result.saturated:
            self.get_logger().warn(
                f'Thrust limit reached: all thrusts scaled by {result.scale:.3f}',
                throttle_duration_sec=2.0)

        self.publish_thrusts(result.thrusts, result.achieved)

    def check_timeout(self):
        if not self.active or self.last_cmd_time is None:
            return
        age = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        if age > self.timeout:
            self.get_logger().info(
                f'No wrench command for {self.timeout:.2f} s; sending zero thrust.')
            self.publish_zero()
            self.active = False


def main():
    rclpy.init()
    node = ThrustAllocatorNode()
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
