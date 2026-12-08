from types import SimpleNamespace

from manipulation.unitree_crc import crc32_core, lowcmd_crc, NUM_MOTORS


# Expected values come from unitree's C crc32_core (motor_crc_hg.cpp) on the
# same messages.

def _motor(mode=0, q=0.0, dq=0.0, tau=0.0, kp=0.0, kd=0.0):
    return SimpleNamespace(mode=mode, q=q, dq=dq, tau=tau, kp=kp, kd=kd, reserve=0)


def _msg(motors, mode_pr=0, mode_machine=0):
    return SimpleNamespace(mode_pr=mode_pr, mode_machine=mode_machine,
                           motor_cmd=motors, reserve=[0, 0, 0, 0])


def test_crc32_core_words():
    assert crc32_core([0]) == 3338984827
    assert crc32_core([1]) == 3284517068
    assert crc32_core([0, 1, 0x12345678]) == 1478452476


def test_zero_lowcmd():
    assert lowcmd_crc(_msg([_motor() for _ in range(NUM_MOTORS)])) == 4262932383


def test_head_lowcmd():
    motors = [_motor(mode=1, kd=1.0) for _ in range(NUM_MOTORS)]
    motors[29] = _motor(mode=1, q=-0.25, kp=20.0, kd=1.0)
    motors[30] = _motor(mode=1, q=0.125, kp=20.0, kd=1.0)
    assert lowcmd_crc(_msg(motors, mode_machine=6)) == 3500943694
