import csv
import time
import serial


PORT = "COM3"
BAUDRATE = 921600
SLAVE_ID = 0x01
REGISTER_ADDR = 0x0000

ROUNDS = 10000
RESPONSE_TIMEOUT = 0.30
REQUEST_GAP = 0.005

MAX_ERROR_DISPLAY = 20
RESULT_FILE = "d5_stress_result_1000.csv"


# 计算 Modbus CRC-16。
def crc16_modbus(data):
    crc = 0xFFFF

    for byte in data:
        crc ^= byte

        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1

    return crc & 0xFFFF


# 在帧尾添加 CRC。
def append_crc(data):
    crc = crc16_modbus(data)

    return data + bytes([
        crc & 0xFF,
        (crc >> 8) & 0xFF
    ])


# 检查响应帧 CRC。
def check_crc(frame):
    if len(frame) < 4:
        return False

    received_crc = frame[-2] | (frame[-1] << 8)
    calculated_crc = crc16_modbus(frame[:-2])

    return received_crc == calculated_crc


# 生成 FC06 写单寄存器请求。
def make_fc06_request(slave, address, value):
    frame = bytes([
        slave,
        0x06,
        (address >> 8) & 0xFF,
        address & 0xFF,
        (value >> 8) & 0xFF,
        value & 0xFF
    ])

    return append_crc(frame)


# 生成 FC03 读保持寄存器请求。
def make_fc03_request(slave, address, quantity=1):
    frame = bytes([
        slave,
        0x03,
        (address >> 8) & 0xFF,
        address & 0xFF,
        (quantity >> 8) & 0xFF,
        quantity & 0xFF
    ])

    return append_crc(frame)


# 将字节转换为十六进制文本。
def hex_string(data):
    if not data:
        return ""

    return " ".join(f"{byte:02X}" for byte in data)


# 发送请求并读取指定数量的字节。
def send_and_receive(ser, request, expected_length):
    ser.write(request)
    ser.flush()

    response = bytearray()
    start_time = time.monotonic()

    while len(response) < expected_length:
        if time.monotonic() - start_time >= RESPONSE_TIMEOUT:
            break

        waiting = ser.in_waiting

        if waiting > 0:
            remaining = expected_length - len(response)
            read_length = min(waiting, remaining)
            response.extend(ser.read(read_length))
        else:
            time.sleep(0.001)

    return bytes(response)


# 检查 FC06 响应内容。
def check_fc06_response(response, request):
    if len(response) != 8:
        return False, "invalid_length"

    if response[0] != SLAVE_ID:
        return False, "wrong_slave"

    if response[1] == 0x86:
        return False, f"exception_{response[2]:02X}"

    if response[1] != 0x06:
        return False, "wrong_function"

    if not check_crc(response):
        return False, "crc_error"

    if response != request:
        return False, "frame_mismatch"

    return True, ""


# 检查 FC03 响应并提取数值。
def check_fc03_response(response):
    if len(response) != 7:
        return False, None, "invalid_length"

    if response[0] != SLAVE_ID:
        return False, None, "wrong_slave"

    if response[1] == 0x83:
        return False, None, f"exception_{response[2]:02X}"

    if response[1] != 0x03:
        return False, None, "wrong_function"

    if response[2] != 0x02:
        return False, None, "wrong_byte_count"

    if not check_crc(response):
        return False, None, "crc_error"

    value = (response[3] << 8) | response[4]

    return True, value, ""


# 根据轮次生成不同测试值。
def generate_test_value(index):
    return ((index * 257) ^ 0xA55A) & 0xFFFF


# 输出有限数量的错误详情。
def print_error(
    displayed_errors,
    index,
    error_type,
    request,
    response
):
    if displayed_errors >= MAX_ERROR_DISPLAY:
        return displayed_errors

    print()
    print(f"Round {index}: {error_type}")
    print(f"TX: {hex_string(request)}")
    print(
        f"RX: "
        f"{hex_string(response) if response else '<no response>'}"
    )

    return displayed_errors + 1


# 执行压力测试并生成 CSV。
def main():
    write_success = 0
    write_timeout = 0
    write_invalid = 0

    read_success = 0
    read_timeout = 0
    read_invalid = 0

    value_mismatch = 0
    failed_rounds = 0
    serial_errors = 0
    displayed_errors = 0

    test_start_time = time.monotonic()

    print("D5 Modbus RTU Stress Test")
    print(f"Port: {PORT}")
    print(f"Baudrate: {BAUDRATE}")
    print(f"Slave ID: {SLAVE_ID}")
    print(f"Register: 0x{REGISTER_ADDR:04X}")
    print(f"Rounds: {ROUNDS}")
    print(f"Total requests: {ROUNDS * 2}")
    print(f"CSV file: {RESULT_FILE}")
    print()

    try:
        with serial.Serial(
            port=PORT,
            baudrate=BAUDRATE,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0,
            write_timeout=1
        ) as ser:
            time.sleep(0.2)

            ser.reset_input_buffer()
            ser.reset_output_buffer()

            with open(
                RESULT_FILE,
                "w",
                newline="",
                encoding="utf-8-sig"
            ) as csv_file:
                writer = csv.writer(csv_file)

                writer.writerow([
                    "round",
                    "write_value",
                    "write_request",
                    "write_response",
                    "write_ok",
                    "write_error",
                    "read_request",
                    "read_response",
                    "read_value",
                    "read_ok",
                    "read_error",
                    "value_match",
                    "round_ok",
                    "elapsed_ms"
                ])

                for index in range(1, ROUNDS + 1):
                    round_start = time.monotonic()
                    round_failed = False

                    write_value = generate_test_value(index)
                    write_response = b""
                    read_response = b""

                    write_ok = False
                    read_ok = False
                    value_match = False

                    write_error = ""
                    read_error = ""
                    read_value = None

                    write_request = make_fc06_request(
                        SLAVE_ID,
                        REGISTER_ADDR,
                        write_value
                    )

                    try:
                        write_response = send_and_receive(
                            ser,
                            write_request,
                            8
                        )
                    except serial.SerialException as error:
                        write_error = f"serial_error:{error}"
                        serial_errors += 1
                        round_failed = True

                    if not write_error:
                        if not write_response:
                            write_error = "timeout"
                            write_timeout += 1
                            round_failed = True
                        else:
                            write_ok, write_error = (
                                check_fc06_response(
                                    write_response,
                                    write_request
                                )
                            )

                            if write_ok:
                                write_success += 1
                            else:
                                write_invalid += 1
                                round_failed = True

                    if not write_ok:
                        displayed_errors = print_error(
                            displayed_errors,
                            index,
                            f"write_{write_error}",
                            write_request,
                            write_response
                        )

                    time.sleep(REQUEST_GAP)

                    read_request = make_fc03_request(
                        SLAVE_ID,
                        REGISTER_ADDR,
                        1
                    )

                    try:
                        read_response = send_and_receive(
                            ser,
                            read_request,
                            7
                        )
                    except serial.SerialException as error:
                        read_error = f"serial_error:{error}"
                        serial_errors += 1
                        round_failed = True

                    if not read_error:
                        if not read_response:
                            read_error = "timeout"
                            read_timeout += 1
                            round_failed = True
                        else:
                            read_ok, read_value, read_error = (
                                check_fc03_response(
                                    read_response
                                )
                            )

                            if read_ok:
                                read_success += 1
                            else:
                                read_invalid += 1
                                round_failed = True

                    if not read_ok:
                        displayed_errors = print_error(
                            displayed_errors,
                            index,
                            f"read_{read_error}",
                            read_request,
                            read_response
                        )

                    if read_ok:
                        value_match = read_value == write_value

                        if not value_match:
                            value_mismatch += 1
                            round_failed = True

                            if (
                                displayed_errors
                                < MAX_ERROR_DISPLAY
                            ):
                                print()
                                print(
                                    f"Round {index}: "
                                    "value_mismatch"
                                )
                                print(
                                    f"Expected: "
                                    f"0x{write_value:04X}"
                                )
                                print(
                                    f"Received: "
                                    f"0x{read_value:04X}"
                                )

                                displayed_errors += 1

                    if round_failed:
                        failed_rounds += 1

                    elapsed_ms = (
                        time.monotonic() - round_start
                    ) * 1000

                    writer.writerow([
                        index,
                        f"0x{write_value:04X}",
                        hex_string(write_request),
                        hex_string(write_response),
                        write_ok,
                        write_error,
                        hex_string(read_request),
                        hex_string(read_response),
                        (
                            f"0x{read_value:04X}"
                            if read_value is not None
                            else ""
                        ),
                        read_ok,
                        read_error,
                        value_match,
                        not round_failed,
                        f"{elapsed_ms:.3f}"
                    ])

                    if index % 100 == 0:
                        csv_file.flush()

                        print(
                            f"Progress: {index}/{ROUNDS}, "
                            f"failed rounds: {failed_rounds}"
                        )

                    time.sleep(REQUEST_GAP)

    except serial.SerialException as error:
        print()
        print(f"Serial error: {error}")
        print("Check whether COM3 is occupied.")
        return

    except PermissionError:
        print()
        print(f"Cannot write CSV file: {RESULT_FILE}")
        print("Close the CSV file if it is open in Excel.")
        return

    total_time = time.monotonic() - test_start_time
    total_requests = ROUNDS * 2

    communication_failures = (
        write_timeout
        + write_invalid
        + read_timeout
        + read_invalid
        + serial_errors
    )

    communication_failure_rate = (
        communication_failures
        / total_requests
        * 100
    )

    round_failure_rate = (
        failed_rounds
        / ROUNDS
        * 100
    )

    print()
    print("Test Summary")
    print(f"Total rounds: {ROUNDS}")
    print(f"Total requests: {total_requests}")
    print(f"Write success: {write_success}")
    print(f"Write timeout: {write_timeout}")
    print(f"Write invalid response: {write_invalid}")
    print(f"Read success: {read_success}")
    print(f"Read timeout: {read_timeout}")
    print(f"Read invalid response: {read_invalid}")
    print(f"Value mismatch: {value_mismatch}")
    print(f"Serial errors: {serial_errors}")
    print(f"Failed rounds: {failed_rounds}")
    print(
        "Communication failure rate: "
        f"{communication_failure_rate:.6f}%"
    )
    print(
        "Round failure rate: "
        f"{round_failure_rate:.6f}%"
    )
    print(f"Total time: {total_time:.3f} seconds")
    print(f"CSV result: {RESULT_FILE}")

    passed = (
        failed_rounds == 0
        and serial_errors == 0
    )

    print(
        f"Overall result: "
        f"{'PASS' if passed else 'FAIL'}"
    )


if __name__ == "__main__":
    main()