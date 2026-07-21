import statistics
import time

import serial


PORT = "COM3"
BAUDRATE = 1511600
SLAVE_ID = 0x01

REG_SPEED = 0x0014
REGISTER_COUNT = 2

TEST_COUNT = 200
RESPONSE_TIMEOUT_S = 0.1


class ModbusError(RuntimeError):
    pass


def crc16(data):
    crc = 0xFFFF

    for byte in data:
        crc ^= byte

        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1

    return crc & 0xFFFF


def add_crc(frame):
    crc = crc16(frame)

    return frame + bytes(
        (
            crc & 0xFF,
            (crc >> 8) & 0xFF,
        )
    )


def check_crc(frame):
    if len(frame) < 5:
        raise ModbusError("响应帧长度不足")

    received_crc = frame[-2] | (frame[-1] << 8)
    calculated_crc = crc16(frame[:-2])

    if received_crc != calculated_crc:
        raise ModbusError(
            f"CRC错误：收到0x{received_crc:04X}，"
            f"计算值0x{calculated_crc:04X}"
        )


def build_speed_request():
    request_body = bytes(
        (
            SLAVE_ID,
            0x03,
            (REG_SPEED >> 8) & 0xFF,
            REG_SPEED & 0xFF,
            0x00,
            REGISTER_COUNT,
        )
    )

    return add_crc(request_body)


def read_exact(port, expected_length):
    response = bytearray()
    deadline = time.perf_counter() + RESPONSE_TIMEOUT_S

    while len(response) < expected_length:
        if time.perf_counter() >= deadline:
            break

        available = port.in_waiting

        if available <= 0:
            continue

        remaining = expected_length - len(response)
        read_count = min(available, remaining)

        chunk = port.read(read_count)

        if chunk:
            response.extend(chunk)

    return bytes(response)


def decode_speed(response):
    if len(response) != 9:
        response_hex = response.hex(" ").upper()

        raise ModbusError(
            f"响应长度错误：收到{len(response)}字节，"
            f"数据={response_hex}"
        )

    check_crc(response)

    if response[0] != SLAVE_ID:
        raise ModbusError(
            f"从机地址错误：收到0x{response[0]:02X}"
        )

    if response[1] & 0x80:
        raise ModbusError(
            f"Modbus异常：功能码0x{response[1]:02X}，"
            f"异常码0x{response[2]:02X}"
        )

    if response[1] != 0x03:
        raise ModbusError(
            f"功能码错误：收到0x{response[1]:02X}"
        )

    if response[2] != 4:
        raise ModbusError(
            f"数据字节数错误：收到{response[2]}"
        )

    high_word = (
        (response[3] << 8)
        | response[4]
    )

    low_word = (
        (response[5] << 8)
        | response[6]
    )

    raw = (
        (high_word << 16)
        | low_word
    )

    if raw & 0x80000000:
        raw -= 0x100000000

    return raw / 65536.0


def main():
    request = build_speed_request()

    communication_times = []
    speed_values = []

    success_count = 0
    failure_count = 0

    port = None

    try:
        port = serial.Serial(
            port=PORT,
            baudrate=BAUDRATE,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0,
            write_timeout=RESPONSE_TIMEOUT_S,
            xonxoff=False,
            rtscts=False,
            dsrdtr=False,
        )

        time.sleep(0.1)

        port.reset_input_buffer()
        port.reset_output_buffer()

        print("W3D1 Speed Read Test")
        print(f"Port: {PORT}")
        print(f"Baud: {BAUDRATE}")
        print(f"Test count: {TEST_COUNT}")
        print()

        test_start = time.perf_counter()

        for index in range(TEST_COUNT):
            try:
                start_time = time.perf_counter()

                written = port.write(request)

                if written != len(request):
                    raise ModbusError(
                        f"发送长度错误：发送{written}字节，"
                        f"期望{len(request)}字节"
                    )

                response = read_exact(
                    port,
                    expected_length=9,
                )

                end_time = time.perf_counter()

                speed = decode_speed(response)
                communication_time = end_time - start_time

                communication_times.append(
                    communication_time
                )

                speed_values.append(speed)
                success_count += 1

                if (
                    (index + 1) % 20 == 0
                    or index == 0
                ):
                    frequency = (
                        1.0 / communication_time
                        if communication_time > 0.0
                        else 0.0
                    )

                    print(
                        f"{index + 1:03d}  "
                        f"speed={speed:9.6f} rad/s  "
                        f"time={communication_time * 1000.0:8.3f} ms  "
                        f"freq={frequency:8.2f} Hz"
                    )

            except (
                serial.SerialException,
                ModbusError,
            ) as error:
                failure_count += 1

                print(
                    f"{index + 1:03d}  "
                    f"FAIL  {error}"
                )

                port.reset_input_buffer()

        test_end = time.perf_counter()

    except serial.SerialException as error:
        print(f"串口打开失败：{error}")
        return

    finally:
        if (
            port is not None
            and port.is_open
        ):
            port.close()

    print()
    print(f"测试次数：{TEST_COUNT}")
    print(f"成功次数：{success_count}")
    print(f"失败次数：{failure_count}")

    if not communication_times:
        return

    average_time = statistics.mean(
        communication_times
    )

    median_time = statistics.median(
        communication_times
    )

    minimum_time = min(
        communication_times
    )

    maximum_time = max(
        communication_times
    )

    total_test_time = test_end - test_start

    continuous_frequency = (
        success_count / total_test_time
        if total_test_time > 0.0
        else 0.0
    )

    average_transaction_frequency = (
        1.0 / average_time
        if average_time > 0.0
        else 0.0
    )

    print(
        f"平均单次读取耗时："
        f"{average_time * 1000.0:.3f} ms"
    )

    print(
        f"中位数读取耗时："
        f"{median_time * 1000.0:.3f} ms"
    )

    print(
        f"最短读取耗时："
        f"{minimum_time * 1000.0:.3f} ms"
    )

    print(
        f"最长读取耗时："
        f"{maximum_time * 1000.0:.3f} ms"
    )

    print(
        f"按平均耗时计算的读取频率："
        f"{average_transaction_frequency:.2f} Hz"
    )

    print(
        f"连续读取平均频率："
        f"{continuous_frequency:.2f} Hz"
    )

    print(
        f"最后一次转速："
        f"{speed_values[-1]:.6f} rad/s"
    )


if __name__ == "__main__":
    main()