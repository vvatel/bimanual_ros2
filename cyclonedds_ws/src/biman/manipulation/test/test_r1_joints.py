from manipulation.lowlevel_cmd_node import STAND_POSE
from manipulation.r1_joints import load_joint_limits, MOTOR_JOINTS


def test_every_motor_has_urdf_limits():
    limits = load_joint_limits()
    assert set(limits) == set(MOTOR_JOINTS) == set(STAND_POSE)
    assert len(MOTOR_JOINTS) == 26


def test_stand_pose_inside_urdf_limits():
    # The standing pose was read off the real robot, so if the motor -> joint
    # mapping (or a joint's sign) were wrong, some angle would likely fall outside.
    limits = load_joint_limits()
    for i, q in STAND_POSE.items():
        lower, upper = limits[i]
        assert lower < q < upper, f'{MOTOR_JOINTS[i]}: {q} not in ({lower}, {upper})'
