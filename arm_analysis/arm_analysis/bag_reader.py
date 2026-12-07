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


"""Read an experiment rosbag into numpy arrays."""

from dataclasses import dataclass, field
import json
from typing import Dict, List, Tuple

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

CONTROLLER_STATE = '/arm_pid_controller/controller_state'
ACTUATOR_STATE = '/arm_pid_controller/actuator_state'
EVENTS = '/experiment/event'
PIL_STATE = '/arm_pid_controller/pil_state'


@dataclass
class Run:
    """One recorded experiment. Times in seconds of simulation time since the start event."""

    label: str
    joints: List[str]
    t: np.ndarray            # (N,)    controller update times
    reference: np.ndarray    # (N, J)  [rad]
    position: np.ndarray     # (N, J)  [rad]
    velocity: np.ndarray     # (N, J)  [rad/s]
    error: np.ndarray        # (N, J)  reference - position [rad]
    torque_cmd: np.ndarray   # (N, J)  controller output [N*m]
    t_act: np.ndarray        # (M,)
    actuator: np.ndarray     # (M, J, 4) [tau_cmd, tau_joint, aux0, aux1]
    actuator_fields: List[str]
    events: List[Tuple[float, Dict]] = field(default_factory=list)
    # Processor-in-the-loop runs only (control_location:=mcu): link timing per control cycle
    t_pil: np.ndarray = field(default_factory=lambda: np.zeros(0))
    pil: np.ndarray = field(default_factory=lambda: np.zeros((0, 0)))
    pil_fields: List[str] = field(default_factory=list)

    def event_times(self, event_type: str) -> List[float]:
        return [t for t, e in self.events if e.get('type') == event_type]


def read_run(bag_path: str) -> Run:
    reader = SequentialReader()
    reader.open(StorageOptions(uri=bag_path, storage_id='mcap'), ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}

    ctrl, act, events, pil = [], [], [], []
    joints, act_fields, pil_fields = [], [], []
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic == CONTROLLER_STATE:
            msg = deserialize_message(data, types[topic])
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            joints = [d.name for d in msg.dof_states]
            ctrl.append([stamp] + [v for d in msg.dof_states for v in
                                   (d.reference, d.feedback, d.feedback_dot, d.error, d.output)])
        elif topic == ACTUATOR_STATE:
            msg = deserialize_message(data, types[topic])
            if msg.layout.dim:
                act_fields = msg.layout.dim[1].label.split(',')
            act.append([t_ns * 1e-9] + list(msg.data))
        elif topic == PIL_STATE:
            msg = deserialize_message(data, types[topic])
            if msg.layout.dim:
                pil_fields = msg.layout.dim[0].label.split(',')
            pil.append([t_ns * 1e-9] + list(msg.data))
        elif topic == EVENTS:
            msg = deserialize_message(data, types[topic])
            events.append((t_ns * 1e-9, json.loads(msg.data)))

    if not ctrl or not events:
        raise RuntimeError(f'{bag_path}: no controller state or experiment events recorded')
    starts = [t for t, e in events if e.get('type') == 'start']
    t0 = starts[0] if starts else events[0][0]
    label = next((e.get('label') for _, e in events if e.get('type') == 'start'), '') or bag_path

    c = np.array(ctrl)
    n_joints = len(joints)
    per_joint = c[:, 1:].reshape(len(c), n_joints, 5)
    a = np.array(act) if act else np.zeros((0, 1 + 4 * n_joints))
    p = np.array(pil) if pil else np.zeros((0, 1))
    return Run(
        label=label,
        joints=joints,
        t=c[:, 0] - t0,
        reference=per_joint[:, :, 0],
        position=per_joint[:, :, 1],
        velocity=per_joint[:, :, 2],
        error=per_joint[:, :, 3],
        torque_cmd=per_joint[:, :, 4],
        t_act=a[:, 0] - t0,
        actuator=a[:, 1:].reshape(len(a), n_joints, 4),
        actuator_fields=act_fields,
        events=[(t - t0, e) for t, e in events],
        t_pil=p[:, 0] - t0,
        pil=p[:, 1:],
        pil_fields=pil_fields,
    )
