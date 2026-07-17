from modbus_client import ModbusRTUClient


class MotorModel:
    REG_CTRL = 0x0000
    REG_STATUS = 0x0001

    REG_R = 0x0002
    REG_L = 0x0004
    REG_J = 0x0006
    REG_B = 0x0008
    REG_KT = 0x000A
    REG_KE = 0x000C
    REG_VA = 0x000E
    REG_TL = 0x0010

    REG_CURRENT = 0x0012
    REG_SPEED = 0x0014

    REG_DT = 0x0016
    REG_DIAG = 0x0017

    Q16_SCALE = 65536.0
    Q16_MIN = -32768.0
    Q16_MAX = 32767.99998474121

    def __init__(self, client):
        if not isinstance(client, ModbusRTUClient):
            raise TypeError("client 必须是 ModbusRTUClient 对象")

        self.client = client

    @staticmethod
    def _check_uint16(value, name):
        value = int(value)

        if not 0 <= value <= 0xFFFF:
            raise ValueError(f"{name} 必须在 0 至 65535 之间")

        return value

    @classmethod
    def _float_to_q16_16(cls, value):
        value = float(value)

        if not cls.Q16_MIN <= value <= cls.Q16_MAX:
            raise ValueError(
                f"Q16.16 数值必须在 {cls.Q16_MIN} 至 "
                f"{cls.Q16_MAX} 之间"
            )

        signed_value = round(value * cls.Q16_SCALE)
        unsigned_value = signed_value & 0xFFFFFFFF

        high_word = (unsigned_value >> 16) & 0xFFFF
        low_word = unsigned_value & 0xFFFF

        return high_word, low_word

    @classmethod
    def _q16_16_to_float(cls, high_word, low_word):
        raw_value = (
            ((high_word & 0xFFFF) << 16)
            | (low_word & 0xFFFF)
        )

        if raw_value & 0x80000000:
            raw_value -= 0x100000000

        return raw_value / cls.Q16_SCALE

    def _write_q16_16(self, address, value):
        high_word, low_word = self._float_to_q16_16(value)

        self.client.write_registers(
            address,
            [high_word, low_word]
        )

    def _read_q16_16(self, address):
        registers = self.client.read_holding_registers(
            address,
            2
        )

        return self._q16_16_to_float(
            registers[0],
            registers[1]
        )

    @property
    def ctrl(self):
        return self.client.read_register(self.REG_CTRL)

    @ctrl.setter
    def ctrl(self, value):
        value = self._check_uint16(value, "CTRL")
        self.client.write_register(self.REG_CTRL, value)

    @property
    def status(self):
        return self.client.read_register(self.REG_STATUS)

    @property
    def r(self):
        return self._read_q16_16(self.REG_R)

    @r.setter
    def r(self, value):
        self._write_q16_16(self.REG_R, value)

    @property
    def l(self):
        return self._read_q16_16(self.REG_L)

    @l.setter
    def l(self, value):
        self._write_q16_16(self.REG_L, value)

    @property
    def j(self):
        return self._read_q16_16(self.REG_J)

    @j.setter
    def j(self, value):
        self._write_q16_16(self.REG_J, value)

    @property
    def b(self):
        return self._read_q16_16(self.REG_B)

    @b.setter
    def b(self, value):
        self._write_q16_16(self.REG_B, value)

    @property
    def kt(self):
        return self._read_q16_16(self.REG_KT)

    @kt.setter
    def kt(self, value):
        self._write_q16_16(self.REG_KT, value)

    @property
    def ke(self):
        return self._read_q16_16(self.REG_KE)

    @ke.setter
    def ke(self, value):
        self._write_q16_16(self.REG_KE, value)

    @property
    def va(self):
        return self._read_q16_16(self.REG_VA)

    @va.setter
    def va(self, value):
        self._write_q16_16(self.REG_VA, value)

    @property
    def tl(self):
        return self._read_q16_16(self.REG_TL)

    @tl.setter
    def tl(self, value):
        self._write_q16_16(self.REG_TL, value)

    @property
    def current(self):
        return self._read_q16_16(self.REG_CURRENT)

    @property
    def speed(self):
        return self._read_q16_16(self.REG_SPEED)

    @property
    def dt(self):
        return self.client.read_register(self.REG_DT)

    @dt.setter
    def dt(self, value):
        value = self._check_uint16(value, "DT")
        self.client.write_register(self.REG_DT, value)

    @property
    def diag(self):
        return self.client.read_register(self.REG_DIAG)

    def enable(self):
        self.ctrl = 0x0001

    def disable(self):
        self.ctrl = 0x0000

    def reset(self):
        self.ctrl = 0x0002
        self.ctrl = 0x0000