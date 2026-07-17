import struct
import time

import serial


class ModbusError(Exception):
    pass


class ModbusRTUClient:
    def __init__(
        self,
        port="COM3",
        baudrate=921600,
        slave_id=1,
        timeout=0.5
    ):
        self.port = port
        self.baudrate = baudrate
        self.slave_id = slave_id
        self.timeout = timeout
        self.serial_port = None

    def open(self):
        if self.serial_port is not None and self.serial_port.is_open:
            return

        self.serial_port = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.05,
            write_timeout=self.timeout
        )

        time.sleep(0.1)
        self.serial_port.reset_input_buffer()
        self.serial_port.reset_output_buffer()

    def close(self):
        if self.serial_port is not None:
            if self.serial_port.is_open:
                self.serial_port.close()

            self.serial_port = None

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()

    @staticmethod
    def calculate_crc(data):
        crc = 0xFFFF

        for byte in data:
            crc ^= byte

            for _ in range(8):
                if crc & 0x0001:
                    crc = (crc >> 1) ^ 0xA001
                else:
                    crc >>= 1

        return crc & 0xFFFF

    def build_request(self, function_code, payload):
        request_without_crc = bytes([
            self.slave_id,
            function_code
        ]) + payload

        crc = self.calculate_crc(request_without_crc)

        return request_without_crc + crc.to_bytes(
            2,
            byteorder="little"
        )

    def read_exact(self, count):
        received = bytearray()
        deadline = time.monotonic() + self.timeout

        while len(received) < count:
            if time.monotonic() >= deadline:
                raise ModbusError(
                    f"接收超时，需要 {count} 字节，实际收到 {len(received)} 字节"
                )

            data = self.serial_port.read(count - len(received))

            if data:
                received.extend(data)

        return bytes(received)

    def send_request(self, request, function_code):
        if self.serial_port is None or not self.serial_port.is_open:
            raise ModbusError("串口尚未打开")

        self.serial_port.reset_input_buffer()
        self.serial_port.write(request)
        self.serial_port.flush()

        header = self.read_exact(2)

        if header[0] != self.slave_id:
            raise ModbusError(
                f"从机地址错误：收到 0x{header[0]:02X}"
            )

        response_function = header[1]

        if response_function == (function_code | 0x80):
            remaining = self.read_exact(3)
            response = header + remaining
            self.validate_crc(response)

            exception_code = response[2]

            raise ModbusError(
                f"Modbus 异常响应，异常码 0x{exception_code:02X}"
            )

        if response_function != function_code:
            raise ModbusError(
                f"功能码错误：期望 0x{function_code:02X}，"
                f"收到 0x{response_function:02X}"
            )

        if function_code == 0x03:
            byte_count_data = self.read_exact(1)
            byte_count = byte_count_data[0]
            remaining = self.read_exact(byte_count + 2)

            response = header + byte_count_data + remaining
        else:
            remaining = self.read_exact(6)
            response = header + remaining

        self.validate_crc(response)

        return response

    def validate_crc(self, response):
        if len(response) < 4:
            raise ModbusError("响应长度不足")

        received_crc = int.from_bytes(
            response[-2:],
            byteorder="little"
        )

        calculated_crc = self.calculate_crc(response[:-2])

        if received_crc != calculated_crc:
            raise ModbusError(
                f"CRC 错误：接收 0x{received_crc:04X}，"
                f"计算 0x{calculated_crc:04X}"
            )

    def read_holding_registers(self, address, count):
        if not 0 <= address <= 0xFFFF:
            raise ValueError("寄存器地址必须在 0 至 65535 之间")

        if not 1 <= count <= 125:
            raise ValueError("读取数量必须在 1 至 125 之间")

        payload = struct.pack(
            ">HH",
            address,
            count
        )

        request = self.build_request(
            function_code=0x03,
            payload=payload
        )

        response = self.send_request(
            request=request,
            function_code=0x03
        )

        byte_count = response[2]

        if byte_count != count * 2:
            raise ModbusError(
                f"返回字节数错误：期望 {count * 2}，收到 {byte_count}"
            )

        registers = []

        for index in range(count):
            start = 3 + index * 2
            value = struct.unpack(
                ">H",
                response[start:start + 2]
            )[0]

            registers.append(value)

        return registers

    def read_register(self, address):
        return self.read_holding_registers(
            address=address,
            count=1
        )[0]

    def write_register(self, address, value):
        if not 0 <= address <= 0xFFFF:
            raise ValueError("寄存器地址必须在 0 至 65535 之间")

        if not 0 <= value <= 0xFFFF:
            raise ValueError("寄存器值必须在 0 至 65535 之间")

        payload = struct.pack(
            ">HH",
            address,
            value
        )

        request = self.build_request(
            function_code=0x06,
            payload=payload
        )

        response = self.send_request(
            request=request,
            function_code=0x06
        )

        response_address, response_value = struct.unpack(
            ">HH",
            response[2:6]
        )

        if response_address != address:
            raise ModbusError("FC06 返回地址与写入地址不一致")

        if response_value != value:
            raise ModbusError("FC06 返回值与写入值不一致")

    def write_registers(self, address, values):
        if not values:
            raise ValueError("写入数据不能为空")

        if len(values) > 123:
            raise ValueError("一次最多写入 123 个寄存器")

        for value in values:
            if not 0 <= value <= 0xFFFF:
                raise ValueError("每个寄存器值必须在 0 至 65535 之间")

        register_data = b"".join(
            struct.pack(">H", value)
            for value in values
        )

        payload = struct.pack(
            ">HHB",
            address,
            len(values),
            len(register_data)
        ) + register_data

        request = self.build_request(
            function_code=0x10,
            payload=payload
        )

        response = self.send_request(
            request=request,
            function_code=0x10
        )

        response_address, response_count = struct.unpack(
            ">HH",
            response[2:6]
        )

        if response_address != address:
            raise ModbusError("FC16 返回起始地址错误")

        if response_count != len(values):
            raise ModbusError("FC16 返回寄存器数量错误")


if __name__ == "__main__":
    client = ModbusRTUClient(
        port="COM3",
        baudrate=921600,
        slave_id=1
    )

    try:
        client.open()

        ctrl = client.read_register(0x0000)

        print(f"CTRL = 0x{ctrl:04X}")
        print("Modbus communication: PASS")

    except Exception as error:
        print(f"Modbus communication: FAIL")
        print(error)

    finally:
        client.close()