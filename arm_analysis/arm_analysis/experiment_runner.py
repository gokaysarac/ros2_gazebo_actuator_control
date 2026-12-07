# Copyright 2026 Gokay Sarac
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Play an experiment (trajectories + payload events) against the arm controller.

Publishes
  /arm_pid_controller/reference  std_msgs/Float64MultiArray  [q_ref..., q_dot_ref...]
  /payload/wrench, /payload/clear (bridged to Gazebo's ApplyLinkWrench system)
  /experiment/event              std_msgs/String (JSON) at every segment start, for analysis

All timing uses the simulation clock (use_sim_time), so results do not depend on how fast
the computer runs the simulation.
"""

import json

from arm_analysis.trajectory import ExperimentPlan
from control_msgs.msg import MultiDOFStateStamped
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.msg import Entity, EntityWrench
from std_msgs.msg import Float64MultiArray, String
import yaml


class ExperimentRunner(Node):

    def __init__(self):
        super().__init__('experiment_runner',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.declare_parameter('experiment_file', '')
        self.declare_parameter('experiment', 'reach_and_payload')
        self.declare_parameter('hand_link', 'humanoid_arm::hand_link')
        self.declare_parameter('gravity', 9.81)              # m/s^2
        self.declare_parameter('wait_for_recorder', True)    # wait until a bag records events
        self.declare_parameter('label', '')                  # stored in the start event

        path = self.get_parameter('experiment_file').value
        name = self.get_parameter('experiment').value
        with open(path, 'r') as f:
            self.config = yaml.safe_load(f)[name]
        self.name = name
        self.hand_link = self.get_parameter('hand_link').value
        self.gravity = self.get_parameter('gravity').value
        self.wait_for_recorder = self.get_parameter('wait_for_recorder').value
        self.label = self.get_parameter('label').value

        events_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ref_pub = self.create_publisher(
            Float64MultiArray, '/arm_pid_controller/reference', 10)
        self.event_pub = self.create_publisher(String, '/experiment/event', events_qos)
        self.wrench_pub = self.create_publisher(EntityWrench, '/payload/wrench', 10)
        self.clear_pub = self.create_publisher(Entity, '/payload/clear', 10)
        self.create_subscription(MultiDOFStateStamped, '/arm_pid_controller/controller_state',
                                 self.on_state, 10)

        self.measured = None
        self.plan = None
        self.t_start = None
        self.handled = -1
        self.finished = False
        self.payload_active = False
        rate = float(self.config.get('rate', 200.0))
        self.timer = self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info(f"Experiment '{name}' loaded, waiting for controller...")

    def on_state(self, msg):
        self.measured = [d.feedback for d in msg.dof_states]

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def ready(self):
        if self.measured is None or self.ref_pub.get_subscription_count() == 0:
            return False
        if self.wait_for_recorder and self.event_pub.get_subscription_count() == 0:
            return False
        return True

    def publish_event(self, payload):
        self.event_pub.publish(String(data=json.dumps(payload)))

    # Wrench and clear are two different topics, and Gazebo may receive messages from two
    # topics in either order. So never publish both at once (a "clear, then set" pair can
    # arrive as "set, then clear" and silently remove the payload): payload_on only adds a
    # wrench, payload_off only clears it.
    def add_payload(self, mass):
        if self.payload_active:
            self.get_logger().error('payload_on while a payload is applied; ignored '
                                    '(add a payload_off first)')
            return
        msg = EntityWrench()
        msg.entity = Entity(name=self.hand_link, type=Entity.LINK)
        msg.wrench.force.z = -mass * self.gravity   # weight of the payload, world frame
        self.wrench_pub.publish(msg)
        self.payload_active = True

    def remove_payload(self):
        if self.payload_active:
            self.clear_pub.publish(Entity(name=self.hand_link, type=Entity.LINK))
            self.payload_active = False

    def on_timer(self):
        if self.finished:
            return
        if self.plan is None:
            if not self.ready():
                return
            # Start from the measured pose so the first reference causes no jump.
            self.plan = ExperimentPlan.from_dict(self.config, start=self.measured)
            self.t_start = self.now_s()
            self.publish_event({'type': 'start', 'experiment': self.name, 'label': self.label,
                                'start': self.measured})
            self.get_logger().info(
                f'Started, duration {self.plan.total_duration:.1f} s (sim time)')

        t = self.now_s() - self.t_start
        index = self.plan.segment_index(t)
        # Handle every segment start passed since the last cycle (incl. zero-length events).
        while self.handled < index:
            self.handled += 1
            seg = self.plan.segments[self.handled]
            event = {'type': seg.kind, 'index': self.handled, 'duration': seg.duration}
            if seg.target is not None:
                event['target'] = seg.target
            if seg.kind == 'payload_on':
                event['mass'] = seg.mass
                self.add_payload(seg.mass)
            elif seg.kind == 'payload_off':
                self.remove_payload()
            self.publish_event(event)

        pos, vel = self.plan.reference(t)
        self.ref_pub.publish(Float64MultiArray(data=pos + vel))

        if t >= self.plan.total_duration:
            self.remove_payload()
            self.publish_event({'type': 'done'})
            self.finished = True
            self.get_logger().info('Experiment finished.')


def main(args=None):
    rclpy.init(args=args)
    node = ExperimentRunner()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
        # Give the recorder a moment to store the last messages.
        end = node.now_s() + 0.5
        while rclpy.ok() and node.now_s() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
