import time
import serial


PORT = "COM3"
BAUDRATE = 921600
SLAVE_ID = 0x01

VALID_ADDR = 0x0000
ILLEGAL_ADDR = 0x0018

RESPONSE_TIMEOUT = 0.30
FRAME_IDLE_TIME = 0.02

LOCAL_ECHO = False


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


def append_crc(data):
    crc = crc16_modbus(data)

    return data + bytes([
        crc & 0xFF,
        (crc >> 8) & 0xFF
    ])


def check_crc(frame):
    if len(frame) < 4:
        return False

    received_crc = frame[-2] | (frame[-1] << 8)
    calculated_crc = crc16_modbus(frame[:-2])

    return received_crc == calculated_crc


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


def make_function_request(
    slave,
    function_code,
    address=0,
    quantity=1
):
    frame = bytes([
        slave,
        function_code,
        (address >> 8) & 0xFF,
        address & 0xFF,
        (quantity >> 8) & 0xFF,
        quantity & 0xFF
    ])

    return append_crc(frame)


def hex_string(data):
    if not data:
        return "<no response>"

    return " ".join(f"{byte:02X}" for byte in data)


def remove_local_echo(received, transmitted):
    if LOCAL_ECHO and received.startswith(transmitted):
        return received[len(transmitted):]

    return received


def send_and_receive(ser, request):
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    ser.write(request)
    ser.flush()

    received = bytearray()
    start_time = time.monotonic()
    last_data_time = start_time

    while time.monotonic() - start_time < RESPONSE_TIMEOUT:
        waiting = ser.in_waiting

        if waiting > 0:
            received.extend(ser.read(waiting))
            last_data_time = time.monotonic()
        else:
            if received:
                idle_time = time.monotonic() - last_data_time

                if idle_time >= FRAME_IDLE_TIME:
                    break

            time.sleep(0.001)

    response = bytes(received)

    return remove_local_echo(response, request)


def check_fc03_response(response):
    if len(response) != 7:
        return False, None

    if response[0] != SLAVE_ID:
        return False, None

    if response[1] != 0x03:
        return False, None

    if response[2] != 0x02:
        return False, None

    if not check_crc(response):
        return False, None

    value = (response[3] << 8) | response[4]

    return True, value


def check_exception_response(
    response,
    request_function,
    exception_code
):
    expected = append_crc(bytes([
        SLAVE_ID,
        request_function | 0x80,
        exception_code
    ]))

    return response == expected


def print_result(name, request, response, passed):
    print()
    print(name)
    print(f"TX: {hex_string(request)}")
    print(f"RX: {hex_string(response)}")
    print(f"Result: {'PASS' if passed else 'FAIL'}")


def test_normal_fc03(ser, name):
    request = make_fc03_request(
        SLAVE_ID,
        VALID_ADDR,
        1
    )

    response = send_and_receive(ser, request)
    passed, value = check_fc03_response(response)

    print_result(name, request, response, passed)

    if passed:
        print(
            f"Register 0x{VALID_ADDR:04X}: "
            f"0x{value:04X}"
        )

    return passed


def test_bad_crc(ser):
    request = make_fc03_request(
        SLAVE_ID,
        VALID_ADDR,
        1
    )

    bad_request = bytearray(request)
    bad_request[-1] ^= 0x01
    bad_request = bytes(bad_request)

    response = send_and_receive(ser, bad_request)
    passed = len(response) == 0

    print_result(
        "Test 2: CRC error",
        bad_request,
        response,
        passed
    )

    return passed


def test_wrong_slave_address(ser):
    wrong_slave = 0x02

    if wrong_slave == SLAVE_ID:
        wrong_slave = 0x03

    request = make_fc03_request(
        wrong_slave,
        VALID_ADDR,
        1
    )

    response = send_and_receive(ser, request)
    passed = len(response) == 0

    print_result(
        "Test 3: Wrong slave address",
        request,
        response,
        passed
    )

    return passed


def test_illegal_function(ser):
    function_code = 0x04

    request = make_function_request(
        SLAVE_ID,
        function_code,
        VALID_ADDR,
        1
    )

    response = send_and_receive(ser, request)

    passed = check_exception_response(
        response,
        function_code,
        0x01
    )

    print_result(
        "Test 4: Illegal function code",
        request,
        response,
        passed
    )

    expected = append_crc(bytes([
        SLAVE_ID,
        function_code | 0x80,
        0x01
    ]))

    print(f"Expected: {hex_string(expected)}")

    return passed


def test_illegal_read_address(ser):
    request = make_fc03_request(
        SLAVE_ID,
        ILLEGAL_ADDR,
        1
    )

    response = send_and_receive(ser, request)

    passed = check_exception_response(
        response,
        0x03,
        0x02
    )

    print_result(
        "Test 5: Illegal FC03 address",
        request,
        response,
        passed
    )

    expected = append_crc(bytes([
        SLAVE_ID,
        0x83,
        0x02
    ]))

    print(f"Expected: {hex_string(expected)}")

    return passed


def test_illegal_write_address(ser):
    request = make_fc06_request(
        SLAVE_ID,
        ILLEGAL_ADDR,
        0xA55A
    )

    response = send_and_receive(ser, request)

    passed = check_exception_response(
        response,
        0x06,
        0x02
    )

    print_result(
        "Test 6: Illegal FC06 address",
        request,
        response,
        passed
    )

    expected = append_crc(bytes([
        SLAVE_ID,
        0x86,
        0x02
    ]))

    print(f"Expected: {hex_string(expected)}")

    return passed


def main():
    print("D5 Modbus RTU Protocol Test")
    print(f"Port: {PORT}")
    print(f"Baudrate: {BAUDRATE}")
    print(f"Slave ID: {SLAVE_ID}")
    print(f"Valid address: 0x{VALID_ADDR:04X}")
    print(f"Illegal address: 0x{ILLEGAL_ADDR:04X}")

    results = []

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

            results.append((
                "Normal FC03",
                test_normal_fc03(
                    ser,
                    "Test 1: Normal FC03"
                )
            ))

            time.sleep(0.05)

            results.append((
                "Bad CRC",
                test_bad_crc(ser)
            ))

            time.sleep(0.05)

            results.append((
                "Wrong slave address",
                test_wrong_slave_address(ser)
            ))

            time.sleep(0.05)

            results.append((
                "Illegal function",
                test_illegal_function(ser)
            ))

            time.sleep(0.05)

            results.append((
                "Illegal read address",
                test_illegal_read_address(ser)
            ))

            time.sleep(0.05)

            results.append((
                "Illegal write address",
                test_illegal_write_address(ser)
            ))

            time.sleep(0.05)

            results.append((
                "Recovery FC03",
                test_normal_fc03(
                    ser,
                    "Test 7: Recovery FC03"
                )
            ))

    except serial.SerialException as error:
        print()
        print(f"Serial error: {error}")
        print("Check whether COM3 is occupied.")
        return

    print()
    print("Test Summary")

    passed_count = 0

    for name, passed in results:
        status = "PASS" if passed else "FAIL"
        print(f"{name:<25} {status}")

        if passed:
            passed_count += 1

    total_count = len(results)

    print(f"Passed: {passed_count}/{total_count}")

    if passed_count == total_count:
        print("Overall result: PASS")
    else:
        print("Overall result: FAIL")


if __name__ == "__main__":
    main()