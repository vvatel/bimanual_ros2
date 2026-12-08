"""CRC for unitree_hg LowCmd, a port of unitree's motor_crc_hg.cpp.

The robot drops any LowCmd whose crc field is wrong, so it must be set on every
message after all other fields are filled in.

The C code packs the message into this struct (natural alignment, little endian):

    uint8 mode_pr, uint8 mode_machine, 2 pad
    35 x { uint8 mode, 3 pad, float q, dq, tau, kp, kd, uint32 reserve }   (28 B each)
    uint32 reserve[4]
    uint32 crc

and runs crc32_core over every 32-bit word except the last (the crc itself).
crc32_core feeds each word MSB first through poly 0x04C11DB7 from 0xFFFFFFFF with
no reflection or final xor, i.e. CRC-32/MPEG-2 over the words in big-endian byte
order, which lets us use a byte table instead of the bit loop.
"""

import struct

NUM_MOTORS = 35

_MOTOR_FMT = 'B3x5fI'
_LOWCMD_FMT = '<BB2x' + _MOTOR_FMT * NUM_MOTORS + '4I'  # everything but the crc word
_NUM_WORDS = struct.calcsize(_LOWCMD_FMT) // 4  # 250

_POLY = 0x04C11DB7


def _make_table():
    table = []
    for byte in range(256):
        crc = byte << 24
        for _ in range(8):
            crc = ((crc << 1) ^ _POLY) if crc & 0x80000000 else (crc << 1)
            crc &= 0xFFFFFFFF
        table.append(crc)
    return tuple(table)


_TABLE = _make_table()


def crc32_core(words):
    """Return unitree's crc32_core over a sequence of uint32 words."""
    crc = 0xFFFFFFFF
    table = _TABLE
    for b in struct.pack(f'>{len(words)}I', *words):
        crc = ((crc << 8) & 0xFFFFFFFF) ^ table[(crc >> 24) ^ b]
    return crc


def lowcmd_crc(msg):
    """Return the crc for a unitree_hg/LowCmd (or anything with the same fields)."""
    values = [msg.mode_pr, msg.mode_machine]
    for m in msg.motor_cmd:
        values += (m.mode, m.q, m.dq, m.tau, m.kp, m.kd, m.reserve)
    # The C reference memcpy's only 4 bytes of reserve (a bug in motor_crc_hg.cpp),
    # so only reserve[0] counts; the others are zero on every message anyway.
    values += (msg.reserve[0], 0, 0, 0)
    words = struct.unpack(f'<{_NUM_WORDS}I', struct.pack(_LOWCMD_FMT, *values))
    return crc32_core(words)
