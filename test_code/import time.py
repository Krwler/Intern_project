import time

import serial


PORT = "COM3"
BAUDRATE = 921600
SLAVE_ID = 0x01

TARGET_FREQUENCY_HZ = 200.0
TARGET_PERIOD_S = 0.02
RESPONSE_TIMEOUT_S = 0.08

REG_VA = 0x000E
REG_SPEED = 0x0014


class ModbusError(RuntimeError):
    pass


def crc16(data):
    crc = 0xFFFF

    for byte in data:
        crc ^= byte

        for _ in range(8):
            if crc & 1:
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


def build_fc23_request():
    body = bytes(
        (
            SLAVE_ID,
            0x17,

            (REG_SPEED >> 8) & 0xFF,
            REG_SPEED & 0xFF,
            0x00,
            0x02,

            (REG_VA >> 8) & 0xFF,
            REG_VA & 0xFF,
            0x00,
            0x02,

            0x04,

            0x00,
            0x00,
            0x00,
            0x00,
        )
    )

    return add_crc(body)


def check_response(response):
    if len(response) != 9:
        raise ModbusError(
            f"响应长度错误：{len(response)}"
        )

    if response[0] != SLAVE_ID:
        raise ModbusError(
            f"从机地址错误：0x{response[0]:02X}"
        )

    if response[1] != 0x17:
        raise ModbusError(
            f"功能码错误：0x{response[1]:02X}"
        )

    if response[2] != 0x04:
        raise ModbusError(
            f"数据长度错误：{response[2]}"
        )

    received_crc = (
        response[-2]
        | (response[-1] << 8)
    )

    calculated_crc = crc16(
        response[:-2]
    )

    if received_crc != calculated_crc:
        raise ModbusError(
            f"CRC错误：收到0x{received_crc:04X}，"
            f"计算0x{calculated_crc:04X}"
        )


def exchange(port, request):
    cycle_start = time.perf_counter()

    written = port.write(request)
    write_end = time.perf_counter()

    if written != len(request):
        raise ModbusError(
            f"发送长度错误：{written}/{len(request)}"
        )

    response = bytearray()
    first_byte_time = None
    deadline = (
        write_end + RESPONSE_TIMEOUT_S
    )

    while len(response) < 9:
        current_time = time.perf_counter()

        if current_time >= deadline:
            raise ModbusError(
                f"响应超时：收到{len(response)}字节，"
                f"数据={response.hex(' ').upper()}"
            )

        available = port.in_waiting

        if available > 0:
            if first_byte_time is None:
                first_byte_time = current_time

            remaining = 9 - len(response)

            response.extend(
                port.read(
                    min(available, remaining)
                )
            )

    response_end = time.perf_counter()

    check_response(response)

    write_time_ms = (
        write_end - cycle_start
    ) * 1000.0

    first_byte_ms = (
        first_byte_time - write_end
    ) * 1000.0

    response_time_ms = (
        response_end - write_end
    ) * 1000.0

    cycle_time_ms = (
        response_end - cycle_start
    ) * 1000.0

    return (
        write_time_ms,
        first_byte_ms,
        response_time_ms,
        cycle_time_ms,
    )


def main():
    request = build_fc23_request()

    port = serial.Serial(
        port=PORT,
        baudrate=BAUDRATE,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=0,
        write_timeout=0.05,
        xonxoff=False,
        rtscts=False,
        dsrdtr=False,
    )

    time.sleep(0.1)

    port.reset_input_buffer()
    port.reset_output_buffer()

    next_deadline = time.perf_counter()
    report_start = next_deadline

    total_cycles = 0
    report_cycles = 0
    total_skipped = 0

    first_byte_sum = 0.0
    response_sum = 0.0
    cycle_sum = 0.0

    response_min = float("inf")
    response_max = 0.0

    print("FC23 Hardware Link Latency Test")
    print(f"Port: {PORT}, Baud: {BAUDRATE}")
    print(
        f"Target: {TARGET_FREQUENCY_HZ:.1f} Hz, "
        f"Period: {TARGET_PERIOD_S * 1000.0:.3f} ms"
    )
    print("按 Ctrl+C 停止\n")

    try:
        while True:
            while time.perf_counter() < next_deadline:
                pass

            cycle_start = time.perf_counter()

            try:
                (
                    write_ms,
                    first_byte_ms,
                    response_ms,
                    cycle_ms,
                ) = exchange(
                    port,
                    request,
                )

            except (
                serial.SerialException,
                ModbusError,
            ) as error:
                port.reset_input_buffer()
                print(f"通信错误：{error}")

                next_deadline = (
                    time.perf_counter()
                    + TARGET_PERIOD_S
                )

                continue

            total_cycles += 1
            report_cycles += 1

            first_byte_sum += first_byte_ms
            response_sum += response_ms
            cycle_sum += cycle_ms

            response_min = min(
                response_min,
                response_ms,
            )

            response_max = max(
                response_max,
                response_ms,
            )

            next_deadline += TARGET_PERIOD_S

            cycle_end = time.perf_counter()

            if next_deadline <= cycle_end:
                skipped = int(
                    (
                        cycle_end
                        - next_deadline
                    )
                    / TARGET_PERIOD_S
                ) + 1

                next_deadline += (
                    skipped
                    * TARGET_PERIOD_S
                )

                total_skipped += skipped

            report_end = time.perf_counter()
            report_duration = (
                report_end - report_start
            )

            if report_duration >= 1.0:
                actual_frequency = (
                    report_cycles
                    / report_duration
                )

                print(
                    f"freq={actual_frequency:7.2f} Hz  "
                    f"first={first_byte_sum / report_cycles:7.3f} ms  "
                    f"response={response_sum / report_cycles:7.3f} ms  "
                    f"cycle={cycle_sum / report_cycles:7.3f} ms  "
                    f"min={response_min:7.3f} ms  "
                    f"max={response_max:7.3f} ms  "
                    f"skip={total_skipped}"
                )

                report_start = report_end
                report_cycles = 0

                first_byte_sum = 0.0
                response_sum = 0.0
                cycle_sum = 0.0

                response_min = float("inf")
                response_max = 0.0

    except KeyboardInterrupt:
        print(
            f"\n测试停止，完成事务数：{total_cycles}"
        )

        print(
            f"累计错过5 ms周期：{total_skipped}"
        )

    finally:
        if port.is_open:
            port.close()


if __name__ == "__main__":
    main()