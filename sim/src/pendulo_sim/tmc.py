"""TMC2209 UART datagrams, written from the datasheet's description and independently of the
firmware (firmware/olivaw-tmc2209), so the two can be compared through fixtures.

Not checked against a real driver: none is owned yet.
"""

from __future__ import annotations

import math

SYNC = 0x05
WRITE = 0x80
GCONF, GSTAT, IFCNT, IOIN, IHOLD_IRUN, TPOWERDOWN, CHOPCONF, DRV_STATUS = 0x00, 0x01, 0x02, 0x06, 0x10, 0x11, 0x6C, 0x6F
V_FULL_SCALE = {False: 0.325, True: 0.180}  # V across the sense resistor at CS = 31, by the vsense bit


def crc8(data: bytes) -> int:
    """CRC-8, polynomial x^8 + x^2 + x + 1, each byte taken least significant bit first."""
    crc = 0
    for byte in data:
        for bit in range(8):
            feedback = ((crc >> 7) ^ (byte >> bit)) & 1
            crc = (crc << 1) & 0xFF
            if feedback:
                crc ^= 0x07
    return crc


def write_datagram(addr: int, reg: int, value: int) -> bytes:
    body = bytes([SYNC, addr, reg | WRITE]) + value.to_bytes(4, "big")
    return body + bytes([crc8(body)])


def read_request(addr: int, reg: int) -> bytes:
    body = bytes([SYNC, addr, reg])
    return body + bytes([crc8(body)])


def read_reply(reg: int, value: int) -> bytes:
    """What the driver answers: master address 0xFF."""
    body = bytes([SYNC, 0xFF, reg]) + value.to_bytes(4, "big")
    return body + bytes([crc8(body)])


def current_scale(rms_ma: int, sense_mohm: int, vsense: bool) -> int:
    """CS (0..31) for an RMS current: I_rms = (CS + 1) / 32 * V_fs / (R_sense + 20 mOhm) / sqrt(2)."""
    full = V_FULL_SCALE[vsense] / ((sense_mohm + 20) / 1000) / math.sqrt(2) * 1000  # mA at CS = 31
    cs = math.floor(32 * rms_ma / full + 0.5) - 1
    return max(0, min(31, cs))


def current_setting(rms_ma: int, sense_mohm: int) -> tuple[int, bool]:
    """(CS, vsense): the sensitive range when the coarse one would give less than half scale."""
    cs = current_scale(rms_ma, sense_mohm, False)
    if cs < 16:
        return current_scale(rms_ma, sense_mohm, True), True
    return cs, False


def rms_ma(cs: int, sense_mohm: int, vsense: bool) -> float:
    """The current a setting really gives."""
    return (cs + 1) / 32 * V_FULL_SCALE[vsense] / ((sense_mohm + 20) / 1000) / math.sqrt(2) * 1000


def mres(microsteps: int) -> int:
    """CHOPCONF.MRES: 0 = 256 microsteps ... 8 = full step."""
    return 8 - int(math.log2(microsteps))


def gconf(spreadcycle: bool) -> int:
    """UART control of microsteps (bit 7), PDN_UART pin as UART (bit 6), filter (bit 8), SpreadCycle (bit 2)."""
    return (1 << 6) | (1 << 7) | (1 << 8) | ((1 << 2) if spreadcycle else 0)


def chopconf(microsteps: int, vsense: bool, base: int = 0x10000053) -> int:
    """The reset value with MRES and vsense replaced; interpolation to 256 microsteps stays on."""
    v = base & ~(0xF << 24) & ~(1 << 17)
    return v | (mres(microsteps) << 24) | ((1 << 17) if vsense else 0)


def ihold_irun(ihold: int, irun: int, delay: int = 4) -> int:
    return (ihold & 0x1F) | ((irun & 0x1F) << 8) | ((delay & 0xF) << 16)
