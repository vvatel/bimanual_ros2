"""Unitree R1 motor numbering and URDF joint limits.

Motor index (LowCmd.motor_cmd / LowState.motor_state) -> URDF joint name in
r1_description/urdf/R1.urdf. Indices 0-28 follow the actuator order of unitree_mujoco's
R1 model; 14, 20, 21, 27, 28 are slots for joints the R1 doesn't have (waist pitch,
wrist pitch/yaw), and LowState reports them as mode 0. 29/30 are the head.
"""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

MOTOR_JOINTS = {
    0: 'left_hip_pitch_joint',
    1: 'left_hip_roll_joint',
    2: 'left_hip_yaw_joint',
    3: 'left_knee_joint',
    4: 'left_ankle_pitch_joint',
    5: 'left_ankle_roll_joint',
    6: 'right_hip_pitch_joint',
    7: 'right_hip_roll_joint',
    8: 'right_hip_yaw_joint',
    9: 'right_knee_joint',
    10: 'right_ankle_pitch_joint',
    11: 'right_ankle_roll_joint',
    12: 'waist_roll_joint',
    13: 'waist_yaw_joint',
    15: 'left_shoulder_pitch_joint',
    16: 'left_shoulder_roll_joint',
    17: 'left_shoulder_yaw_joint',
    18: 'left_elbow_joint',
    19: 'left_wrist_roll_joint',
    22: 'right_shoulder_pitch_joint',
    23: 'right_shoulder_roll_joint',
    24: 'right_shoulder_yaw_joint',
    25: 'right_elbow_joint',
    26: 'right_wrist_roll_joint',
    29: 'head_pitch_joint',
    30: 'head_yaw_joint',
}


def default_urdf_path():
    return os.path.join(get_package_share_directory('r1_description'), 'urdf', 'R1.urdf')


def load_joint_limits(urdf_path=None):
    """Return {motor index: (lower, upper)} in rad from the URDF's <limit> tags."""
    root = ET.parse(urdf_path or default_urdf_path()).getroot()
    by_name = {}
    for joint in root.findall('joint'):
        limit = joint.find('limit')
        if limit is not None and joint.get('type') == 'revolute':
            by_name[joint.get('name')] = (float(limit.get('lower')), float(limit.get('upper')))
    missing = [name for name in MOTOR_JOINTS.values() if name not in by_name]
    if missing:
        raise ValueError(f'URDF has no revolute limits for: {missing}')
    return {i: by_name[name] for i, name in MOTOR_JOINTS.items()}

