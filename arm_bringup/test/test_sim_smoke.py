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
Smoke test of the whole stack: headless Gazebo + ros2_control + ArmPidController.

Runs twice (launch_testing parametrization):
  pc   control law in the controller plugin
  mcu  control law behind the serial link, on virtual_mcu (the firmware logic on a
       pseudo-terminal), so the processor-in-the-loop path is tested without hardware

Checks: both controllers become active, a step reference is reached and held, the arm
does not fall when holding (gravity feedforward + PID work), and in mcu mode the link
reports replies without CRC errors. Afterwards all processes must have exited cleanly.
"""

import math
import os
import time
import unittest

from controller_manager_msgs.srv import ListControllers
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINTS = ['shoulder_pitch_joint', 'elbow_joint']
CONTROLLERS = ['joint_state_broadcaster', 'arm_pid_controller']

# Test parameters (wall-clock limits are generous for slow CI runners; the control
# requirement itself is checked in simulation time).
STARTUP_TIMEOUT = 120.0     # s wall, sim start + spawn + controller activation
STEP_TARGET = [0.3, 0.5]    # rad, [shoulder, elbow], inside the joint limits
POSITION_TOL = 0.02         # rad, |q - q_ref| counted as reached
VELOCITY_TOL = 0.05         # rad/s, |q_dot| at the end counted as at rest
SETTLE_LIMIT = 3.0          # s sim time, settling time into POSITION_TOL must be below
HOLD_TIME = 1.0             # s sim time recorded after SETTLE_LIMIT (stays in the band)
STEP_TIMEOUT = 120.0        # s wall, for the whole step check


@pytest.mark.launch_test
@launch_testing.parametrize('control_location', ['pc', 'mcu'])
def generate_test_description(control_location):
    # Own Gazebo transport partition: a simulation the developer has open does not
    # interfere with the test's Gazebo topics.
    actions = [SetEnvironmentVariable('GZ_PARTITION', f'arm_smoke_{os.getpid()}')]

    mcu_link = f'/tmp/arm_smoke_virtual_mcu_{os.getpid()}'
    if control_location == 'mcu':
        # Started first: the controller sends its config to the MCU on activation.
        actions.append(ExecuteProcess(
            cmd=[PathJoinSubstitution([FindPackagePrefix('arm_control'), 'lib',
                                       'arm_control', 'virtual_mcu']),
                 '--link', mcu_link],
            output='screen'))

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('arm_gazebo'), 'launch', 'sim.launch.py'])),
        launch_arguments={'headless': 'true', 'control_location': control_location,
                          'mcu_port': mcu_link}.items()))

    # The tests wait for the controllers themselves, so they can start right away.
    actions.append(launch_testing.actions.ReadyToTest())
    return LaunchDescription(actions), {}


class TestSimSmoke(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('sim_smoke_test')
        self.joint_states = []
        self.pil_states = []
        self.node.create_subscription(
            JointState, '/joint_states', self.joint_states.append, 100)
        self.node.create_subscription(
            Float64MultiArray, '/arm_pid_controller/pil_state', self.pil_states.append, 100)

    def tearDown(self):
        self.node.destroy_node()

    def spin_until(self, predicate, timeout):
        """Spin until predicate() is true; False on wall-clock timeout."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if predicate():
                return True
        return False

    def active_controllers(self):
        client = self.node.create_client(ListControllers, '/controller_manager/list_controllers')
        try:
            if not client.wait_for_service(timeout_sec=1.0):
                return set()
            future = client.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=2.0)
            if future.result() is None:
                return set()
            return {c.name for c in future.result().controller if c.state == 'active'}
        finally:
            self.node.destroy_client(client)

    def wait_for_controllers(self):
        ok = self.spin_until(lambda: set(CONTROLLERS) <= self.active_controllers(),
                             STARTUP_TIMEOUT)
        self.assertTrue(ok, f'controllers not active after {STARTUP_TIMEOUT} s: '
                            f'{sorted(self.active_controllers())}')

    @staticmethod
    def sample(msg):
        """(sim time [s], positions, velocities) of a JointState, in JOINTS order."""
        idx = [msg.name.index(j) for j in JOINTS]
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        return t, [msg.position[i] for i in idx], [msg.velocity[i] for i in idx]

    def test_controllers_activate(self, control_location):
        self.wait_for_controllers()

    def test_step_reference_reached(self, control_location):
        self.wait_for_controllers()
        pub = self.node.create_publisher(Float64MultiArray, '/arm_pid_controller/reference', 10)
        self.assertTrue(self.spin_until(lambda: pub.get_subscription_count() > 0, 10.0),
                        'controller does not subscribe to the reference')
        # Wait for a fresh joint state so the step time is known in sim time.
        self.joint_states.clear()
        self.assertTrue(self.spin_until(lambda: self.joint_states, 10.0), 'no /joint_states')
        pub.publish(Float64MultiArray(data=STEP_TARGET))
        t_step = self.sample(self.joint_states[-1])[0]
        self.joint_states.clear()

        def window_recorded():
            times = [self.sample(m)[0] for m in self.joint_states]
            return times and times[-1] - t_step > SETTLE_LIMIT + HOLD_TIME

        self.assertTrue(self.spin_until(window_recorded, STEP_TIMEOUT),
                        'simulation time does not advance')
        samples = [self.sample(m) for m in self.joint_states]
        errors = [max(abs(qi - ri) for qi, ri in zip(q, STEP_TARGET)) for _, q, _ in samples]

        # Settling time (same definition as arm_analysis.metrics): the error enters the
        # band and stays inside until the end of the window.
        outside = [i for i, e in enumerate(errors) if not e < POSITION_TOL]
        final_t, final_q, final_qd = samples[-1]
        self.assertTrue(all(math.isfinite(x) for x in final_q + final_qd))
        self.assertFalse(outside and outside[-1] == len(samples) - 1,
                         f'step {STEP_TARGET} not reached, final position {final_q}')
        t_settled = samples[outside[-1] + 1][0] if outside else samples[0][0]
        settling = t_settled - t_step
        print(f'[{control_location}] settling time {settling:.3f} s sim, final error '
              f'{errors[-1]:.4f} rad')
        self.assertLess(settling, SETTLE_LIMIT,
                        f'settling took {settling:.2f} s sim time')
        self.assertLess(max(abs(v) for v in final_qd), VELOCITY_TOL,
                        f'arm still moving at the end: {final_qd} rad/s')

    def test_mcu_link_healthy(self, control_location):
        if control_location != 'mcu':
            self.skipTest('pc mode has no serial link')
        self.wait_for_controllers()
        self.pil_states.clear()
        self.assertTrue(self.spin_until(lambda: len(self.pil_states) > 10, 30.0),
                        'no /arm_pid_controller/pil_state')
        # labels: torque_age_ms, round_trip_us, mcu_compute_us, replies, timeouts,
        #         crc_errors, fault
        last = self.pil_states[-1].data
        self.assertGreater(last[3], 0.0, 'no replies from the MCU')
        self.assertEqual(last[5], 0.0, 'CRC errors on the link')
        self.assertEqual(last[6], 0.0, 'fail-safe active (torque from the MCU too old)')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        # SIGINT from launch on shutdown: ROS nodes and gzserver exit with 0 or -2.
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2])
