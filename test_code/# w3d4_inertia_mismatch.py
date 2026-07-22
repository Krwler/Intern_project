# w3d4_inertia_mismatch
import csv
import math
import statistics
import time
from pathlib import Path

import serial


PORT = "COM4"
BAUDRATE = 921600
SLAVE_ID = 0x01

RESPONSE_TIMEOUT_S = 0.08
WRITE_TIMEOUT_S = 0.05

CONTROL_FREQUENCY_HZ = 250.0
CONTROL_PERIOD_S = 1.0 / CONTROL_FREQUENCY_HZ
TEST_DURATION_S = 10.0
TARGET_SPEED_RAD_S = 3.5

FIXED_KP = 1.0
FIXED_KI = 8.0
KD = 0.0

SETTLING_BAND_PERCENT = 2.0
SETTLING_BAND_MIN_RAD_S = 0.01
STEADY_STATE_WINDOW_S = 1.0
BETWEEN_TESTS_DELAY_S = 0.10

VOLTAGE_MIN_V = 0.0
VOLTAGE_MAX_V = 12.0
VOLTAGE_SATURATION_TOLERANCE_V = 0.001

MOTOR_R = 6.6667
MOTOR_L = 0.01

MOTOR_J_BASE = 0.1
MOTOR_J_ERROR = 1.0 #0.5
MOTOR_J = MOTOR_J_BASE * (1.0 + MOTOR_J_ERROR)

MOTOR_J_TESTS = (
    (0.0, MOTOR_J_BASE),
    (MOTOR_J_ERROR, MOTOR_J),
)

MOTOR_B = 0.01629
MOTOR_KT = 0.9807
MOTOR_KE = 2.3804
LOAD_TORQUE = 0.0
DT_CYCLES = 250

REG_CTRL = 0x0000
REG_R = 0x0002
REG_VA = 0x000E
REG_TL = 0x0010
REG_SPEED = 0x0014
REG_DT = 0x0016

RESPONSE_CSV_FILE = Path(
    "week3_d4_inertia_mismatch_data.csv"
)

SUMMARY_CSV_FILE = Path(
    "week3_d4_inertia_mismatch_summary.csv"
)


class ModbusError(RuntimeError):
    pass


class ModbusRTU:
    def __init__(self, port):
        self.port = port

    @staticmethod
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

    @classmethod
    def add_crc(cls, frame):
        crc = cls.crc16(frame)

        return frame + bytes(
            (
                crc & 0xFF,
                (crc >> 8) & 0xFF,
            )
        )

    @classmethod
    def check_crc(cls, frame):
        if len(frame) < 5:
            raise ModbusError(
                "响应帧长度不足"
            )

        received_crc = (
            frame[-2]
            | (frame[-1] << 8)
        )

        calculated_crc = cls.crc16(
            frame[:-2]
        )

        if received_crc != calculated_crc:
            raise ModbusError(
                f"CRC错误：收到0x{received_crc:04X}，"
                f"计算值0x{calculated_crc:04X}"
            )

    def read_response(
        self,
        expected_length,
    ):
        response = bytearray()

        deadline = (
            time.perf_counter()
            + RESPONSE_TIMEOUT_S
        )

        while time.perf_counter() < deadline:
            available = self.port.in_waiting

            if available <= 0:
                continue

            remaining = (
                expected_length
                - len(response)
            )

            if remaining <= 0:
                break

            response.extend(
                self.port.read(
                    min(
                        available,
                        remaining,
                    )
                )
            )

            if (
                len(response) >= 5
                and response[1] & 0x80
            ):
                return bytes(
                    response[:5]
                )

            if len(response) >= expected_length:
                return bytes(
                    response[:expected_length]
                )

        return bytes(response)

    def resync_input(self):
        if self.port.is_open:
            self.port.reset_input_buffer()

    def exchange(
        self,
        request,
        expected_length,
    ):
        try:
            written = self.port.write(
                request
            )

            if written != len(request):
                raise ModbusError(
                    f"串口发送长度错误："
                    f"发送{written}字节，"
                    f"期望{len(request)}字节"
                )

            response = self.read_response(
                expected_length
            )

            if (
                len(response) == 5
                and response[1] & 0x80
            ):
                self.check_crc(response)

                raise ModbusError(
                    f"Modbus异常："
                    f"功能码0x{response[1]:02X}，"
                    f"异常码0x{response[2]:02X}"
                )

            if len(response) != expected_length:
                raise ModbusError(
                    f"响应超时："
                    f"期望{expected_length}字节，"
                    f"实际收到{len(response)}字节，"
                    f"数据={response.hex(' ').upper()}"
                )

            self.check_crc(response)

            if response[0] != SLAVE_ID:
                raise ModbusError(
                    f"从机地址错误："
                    f"收到0x{response[0]:02X}"
                )

            return response

        except (
            serial.SerialException,
            ModbusError,
        ):
            self.resync_input()
            raise

    def write_register(
        self,
        address,
        value,
    ):
        value &= 0xFFFF

        body = bytes(
            (
                SLAVE_ID,
                0x06,
                (address >> 8) & 0xFF,
                address & 0xFF,
                (value >> 8) & 0xFF,
                value & 0xFF,
            )
        )

        request = self.add_crc(body)

        response = self.exchange(
            request,
            8,
        )

        if response[1] != 0x06:
            raise ModbusError(
                f"FC06功能码错误："
                f"收到0x{response[1]:02X}"
            )

        if response[:6] != request[:6]:
            raise ModbusError(
                "FC06响应内容错误"
            )

    def write_registers(
        self,
        start_address,
        values,
    ):
        count = len(values)

        if count < 1 or count > 123:
            raise ValueError(
                "FC16写入数量必须为1到123"
            )

        data = bytearray()

        for value in values:
            value &= 0xFFFF

            data.extend(
                (
                    (value >> 8) & 0xFF,
                    value & 0xFF,
                )
            )

        body = bytes(
            (
                SLAVE_ID,
                0x10,
                (start_address >> 8) & 0xFF,
                start_address & 0xFF,
                (count >> 8) & 0xFF,
                count & 0xFF,
                len(data),
            )
        ) + bytes(data)

        request = self.add_crc(body)

        response = self.exchange(
            request,
            8,
        )

        if response[1] != 0x10:
            raise ModbusError(
                f"FC16功能码错误："
                f"收到0x{response[1]:02X}"
            )

        returned_address = (
            (response[2] << 8)
            | response[3]
        )

        returned_count = (
            (response[4] << 8)
            | response[5]
        )

        if returned_address != start_address:
            raise ModbusError(
                f"FC16起始地址错误："
                f"收到0x{returned_address:04X}，"
                f"期望0x{start_address:04X}"
            )

        if returned_count != count:
            raise ModbusError(
                f"FC16寄存器数量错误："
                f"收到{returned_count}，"
                f"期望{count}"
            )

    def read_write_registers(
        self,
        read_start_address,
        read_count,
        write_start_address,
        write_values,
    ):
        write_count = len(write_values)

        if read_count < 1 or read_count > 125:
            raise ValueError(
                "FC23读取数量必须为1到125"
            )

        if write_count < 1 or write_count > 121:
            raise ValueError(
                "FC23写入数量必须为1到121"
            )

        write_data = bytearray()

        for value in write_values:
            value &= 0xFFFF

            write_data.extend(
                (
                    (value >> 8) & 0xFF,
                    value & 0xFF,
                )
            )

        body = bytes(
            (
                SLAVE_ID,
                0x17,
                (read_start_address >> 8) & 0xFF,
                read_start_address & 0xFF,
                (read_count >> 8) & 0xFF,
                read_count & 0xFF,
                (write_start_address >> 8) & 0xFF,
                write_start_address & 0xFF,
                (write_count >> 8) & 0xFF,
                write_count & 0xFF,
                len(write_data),
            )
        ) + bytes(write_data)

        request = self.add_crc(body)

        response = self.exchange(
            request,
            5 + read_count * 2,
        )

        if response[1] != 0x17:
            raise ModbusError(
                f"FC23功能码错误："
                f"收到0x{response[1]:02X}"
            )

        expected_byte_count = (
            read_count * 2
        )

        if response[2] != expected_byte_count:
            raise ModbusError(
                f"FC23数据长度错误："
                f"收到{response[2]}字节，"
                f"期望{expected_byte_count}字节"
            )

        values = []

        for index in range(read_count):
            offset = 3 + index * 2

            value = (
                (response[offset] << 8)
                | response[offset + 1]
            )

            values.append(value)

        return values


class PIDController:
    def __init__(
        self,
        kp,
        ki,
        kd,
        output_min,
        output_max,
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_min = output_min
        self.output_max = output_max
        self.integral = 0.0
        self.previous_error = None

    def update(
        self,
        target,
        actual,
        dt,
    ):
        if dt <= 0.0:
            dt = CONTROL_PERIOD_S

        error = target - actual

        self.integral += (
            error * dt
        )

        if self.ki != 0.0:
            integral_limit = (
                max(
                    abs(self.output_min),
                    abs(self.output_max),
                )
                / abs(self.ki)
            )

            self.integral = max(
                -integral_limit,
                min(
                    integral_limit,
                    self.integral,
                ),
            )

        if self.previous_error is None:
            derivative = 0.0
        else:
            derivative = (
                error
                - self.previous_error
            ) / dt

        p_term = self.kp * error
        i_term = self.ki * self.integral
        d_term = self.kd * derivative

        output = (
            p_term
            + i_term
            + d_term
        )

        output = max(
            self.output_min,
            min(
                self.output_max,
                output,
            ),
        )

        self.previous_error = error

        return (
            output,
            error,
            p_term,
            i_term,
            d_term,
        )


def float_to_q16_16_words(value):
    raw = int(
        round(
            value * 65536.0
        )
    )

    if (
        raw < -0x80000000
        or raw > 0x7FFFFFFF
    ):
        raise ValueError(
            f"{value}超出Q16.16范围"
        )

    raw &= 0xFFFFFFFF

    return [
        (raw >> 16) & 0xFFFF,
        raw & 0xFFFF,
    ]


def q16_16_words_to_float(
    high_word,
    low_word,
):
    raw = (
        ((high_word & 0xFFFF) << 16)
        | (low_word & 0xFFFF)
    )

    if raw & 0x80000000:
        raw -= 0x100000000

    return raw / 65536.0


def write_q16_16(
    modbus,
    address,
    value,
):
    modbus.write_registers(
        address,
        float_to_q16_16_words(
            value
        ),
    )


def fc23_write_control_read_speed(
    modbus,
    voltage_v,
    load_torque_nm,
):
    write_values = []

    write_values.extend(
        float_to_q16_16_words(
            voltage_v
        )
    )

    write_values.extend(
        float_to_q16_16_words(
            load_torque_nm
        )
    )

    speed_words = modbus.read_write_registers(
        read_start_address=REG_SPEED,
        read_count=2,
        write_start_address=REG_VA,
        write_values=write_values,
    )

    return q16_16_words_to_float(
        speed_words[0],
        speed_words[1],
    )


def reset_motor(modbus):
    modbus.write_register(
        REG_CTRL,
        0x0000,
    )

    modbus.write_register(
        REG_CTRL,
        0x0002,
    )

    time.sleep(0.02)

    modbus.write_register(
        REG_CTRL,
        0x0000,
    )


def write_motor_parameters(
    modbus,
    motor_j,
):
    parameter_values = (
        MOTOR_R,
        MOTOR_L,
        motor_j,
        MOTOR_B,
        MOTOR_KT,
        MOTOR_KE,
        0.0,
        LOAD_TORQUE,
    )

    register_values = []

    for value in parameter_values:
        register_values.extend(
            float_to_q16_16_words(
                value
            )
        )

    modbus.write_registers(
        REG_R,
        register_values,
    )

    modbus.write_register(
        REG_DT,
        DT_CYCLES,
    )


def initialize_motor(
    modbus,
    motor_j,
):
    reset_motor(modbus)

    write_motor_parameters(
        modbus,
        motor_j,
    )

    write_q16_16(
        modbus,
        REG_VA,
        0.0,
    )

    write_q16_16(
        modbus,
        REG_TL,
        LOAD_TORQUE,
    )

    modbus.write_register(
        REG_CTRL,
        0x0001,
    )

    time.sleep(0.02)


def wait_until(target_time):
    while True:
        remaining = (
            target_time
            - time.perf_counter()
        )

        if remaining <= 0.0:
            return

        if remaining > 0.002:
            time.sleep(
                remaining - 0.001
            )
        elif remaining > 0.0003:
            time.sleep(0)


def stop_motor(modbus):
    write_q16_16(
        modbus,
        REG_VA,
        0.0,
    )

    write_q16_16(
        modbus,
        REG_TL,
        0.0,
    )

    modbus.write_register(
        REG_CTRL,
        0x0000,
    )


def find_first_crossing_time(
    records,
    threshold,
):
    for row in records:
        if row["speed_rad_s"] >= threshold:
            return row["time_s"]

    return float("nan")


def calculate_metrics(records):
    if not records:
        raise ValueError(
            "无法根据空记录计算指标"
        )

    target = TARGET_SPEED_RAD_S

    speeds = [
        row["speed_rad_s"]
        for row in records
    ]

    peak_speed = max(speeds)

    if target > 0.0:
        overshoot_percent = max(
            0.0,
            (
                peak_speed - target
            )
            / abs(target)
            * 100.0,
        )
    else:
        overshoot_percent = 0.0

    rise_start_time_s = find_first_crossing_time(
        records,
        target * 0.10,
    )

    rise_end_time_s = find_first_crossing_time(
        records,
        target * 0.90,
    )

    if (
        math.isnan(rise_start_time_s)
        or math.isnan(rise_end_time_s)
    ):
        rise_time_s = float("nan")
    else:
        rise_time_s = max(
            0.0,
            rise_end_time_s
            - rise_start_time_s,
        )

    settling_band = max(
        abs(target)
        * SETTLING_BAND_PERCENT
        / 100.0,
        SETTLING_BAND_MIN_RAD_S,
    )

    last_outside_index = None

    for index, row in enumerate(records):
        if abs(
            row["speed_rad_s"]
            - target
        ) > settling_band:
            last_outside_index = index

    if last_outside_index is None:
        settling_time_s = 0.0
    elif last_outside_index >= len(records) - 1:
        settling_time_s = float("nan")
    else:
        settling_time_s = records[
            last_outside_index + 1
        ]["time_s"]

    final_time_s = records[-1]["time_s"]

    steady_state_start_s = max(
        0.0,
        final_time_s
        - STEADY_STATE_WINDOW_S,
    )

    steady_state_rows = [
        row
        for row in records
        if row["time_s"] >= steady_state_start_s
    ]

    steady_state_speed = statistics.mean(
        row["speed_rad_s"]
        for row in steady_state_rows
    )

    steady_state_error = abs(
        target
        - steady_state_speed
    )

    peak_voltage = max(
        row["next_voltage_v"]
        for row in records
    )

    voltage_saturation_count = sum(
        1
        for row in records
        if (
            row["next_voltage_v"]
            >= VOLTAGE_MAX_V
            - VOLTAGE_SATURATION_TOLERANCE_V
            or row["next_voltage_v"]
            <= VOLTAGE_MIN_V
            + VOLTAGE_SATURATION_TOLERANCE_V
        )
    )

    if len(records) >= 2:
        elapsed_s = (
            records[-1]["time_s"]
            - records[0]["time_s"]
        )

        if elapsed_s > 0.0:
            actual_frequency_hz = (
                len(records) - 1
            ) / elapsed_s
        else:
            actual_frequency_hz = 0.0
    else:
        actual_frequency_hz = 0.0

    average_cycle_time_ms = (
        statistics.mean(
            row["cycle_time_s"]
            for row in records
        )
        * 1000.0
    )

    overrun_count = sum(
        row["cycle_overrun"]
        for row in records
    )

    skipped_periods = sum(
        row["skipped_periods"]
        for row in records
    )

    return {
        "rise_time_s":
            rise_time_s,
        "overshoot_percent":
            overshoot_percent,
        "settling_band_rad_s":
            settling_band,
        "settling_time_s":
            settling_time_s,
        "steady_state_speed_rad_s":
            steady_state_speed,
        "steady_state_error_rad_s":
            steady_state_error,
        "peak_speed_rad_s":
            peak_speed,
        "peak_voltage_v":
            peak_voltage,
        "voltage_saturation_count":
            voltage_saturation_count,
        "actual_frequency_hz":
            actual_frequency_hz,
        "average_cycle_time_ms":
            average_cycle_time_ms,
        "overrun_count":
            overrun_count,
        "skipped_periods":
            skipped_periods,
        "sample_count":
            len(records),
    }


def save_response_csv(records):
    fieldnames = [
        "test_index",
        "kp",
        "ki",
        "motor_j_base",
        "motor_j_error_percent",
        "motor_j",
        "sample",
        "time_s",
        "target_speed_rad_s",
        "speed_rad_s",
        "error_rad_s",
        "load_torque_nm",
        "applied_voltage_v",
        "next_voltage_v",
        "p_term_v",
        "i_term_v",
        "d_term_v",
        "dt_s",
        "actual_frequency_hz",
        "fc23_time_s",
        "pid_time_s",
        "cycle_time_s",
        "deadline_lag_s",
        "cycle_overrun",
        "skipped_periods",
    ]

    with RESPONSE_CSV_FILE.open(
        "w",
        newline="",
        encoding="utf-8-sig",
    ) as file:
        writer = csv.DictWriter(
            file,
            fieldnames=fieldnames,
        )

        writer.writeheader()
        writer.writerows(records)


def save_summary_csv(summaries):
    fieldnames = [
        "kp",
        "ki",
        "motor_j_base",
        "motor_j_error_percent",
        "motor_j",
        "target_speed_rad_s",
        "load_torque_nm",
        "rise_time_s",
        "overshoot_percent",
        "settling_band_rad_s",
        "settling_time_s",
        "steady_state_speed_rad_s",
        "steady_state_error_rad_s",
        "peak_speed_rad_s",
        "peak_voltage_v",
        "voltage_saturation_count",
        "actual_frequency_hz",
        "average_cycle_time_ms",
        "overrun_count",
        "skipped_periods",
        "sample_count",
    ]

    with SUMMARY_CSV_FILE.open(
        "w",
        newline="",
        encoding="utf-8-sig",
    ) as file:
        writer = csv.DictWriter(
            file,
            fieldnames=fieldnames,
        )

        writer.writeheader()
        writer.writerows(summaries)


def run_mismatch_test(
    modbus,
    test_index,
    motor_j_error,
    motor_j,
):
    initialize_motor(
        modbus,
        motor_j,
    )

    controller = PIDController(
        kp=FIXED_KP,
        ki=FIXED_KI,
        kd=KD,
        output_min=VOLTAGE_MIN_V,
        output_max=VOLTAGE_MAX_V,
    )

    records = []

    start_time = time.perf_counter()
    previous_cycle_start = start_time
    next_deadline = start_time
    next_print_time = 0.0

    sample_index = 0
    applied_voltage_v = 0.0

    while True:
        wait_until(
            next_deadline
        )

        scheduled_time = next_deadline
        cycle_start = time.perf_counter()

        elapsed_s = (
            cycle_start
            - start_time
        )

        if elapsed_s >= TEST_DURATION_S:
            break

        if sample_index == 0:
            dt_s = CONTROL_PERIOD_S
        else:
            dt_s = (
                cycle_start
                - previous_cycle_start
            )

        previous_cycle_start = cycle_start

        deadline_lag_s = max(
            0.0,
            cycle_start
            - scheduled_time,
        )

        fc23_start = time.perf_counter()

        speed_rad_s = (
            fc23_write_control_read_speed(
                modbus,
                applied_voltage_v,
                LOAD_TORQUE,
            )
        )

        fc23_time_s = (
            time.perf_counter()
            - fc23_start
        )

        pid_start = time.perf_counter()

        (
            next_voltage_v,
            error_rad_s,
            p_term_v,
            i_term_v,
            d_term_v,
        ) = controller.update(
            target=TARGET_SPEED_RAD_S,
            actual=speed_rad_s,
            dt=dt_s,
        )

        pid_time_s = (
            time.perf_counter()
            - pid_start
        )

        cycle_end = time.perf_counter()

        cycle_time_s = (
            cycle_end
            - cycle_start
        )

        if dt_s > 0.0:
            actual_frequency_hz = (
                1.0
                / dt_s
            )
        else:
            actual_frequency_hz = 0.0

        cycle_overrun = int(
            cycle_time_s
            > CONTROL_PERIOD_S
        )

        next_deadline = (
            scheduled_time
            + CONTROL_PERIOD_S
        )

        skipped_periods = 0

        if next_deadline <= cycle_end:
            skipped_periods = int(
                (
                    cycle_end
                    - next_deadline
                )
                / CONTROL_PERIOD_S
            ) + 1

            next_deadline = cycle_end

        records.append(
            {
                "test_index":
                    test_index,
                "kp":
                    FIXED_KP,
                "ki":
                    FIXED_KI,
                "motor_j_base":
                    MOTOR_J_BASE,
                "motor_j_error_percent":
                    motor_j_error * 100.0,
                "motor_j":
                    motor_j,
                "sample":
                    sample_index,
                "time_s":
                    elapsed_s,
                "target_speed_rad_s":
                    TARGET_SPEED_RAD_S,
                "speed_rad_s":
                    speed_rad_s,
                "error_rad_s":
                    error_rad_s,
                "load_torque_nm":
                    LOAD_TORQUE,
                "applied_voltage_v":
                    applied_voltage_v,
                "next_voltage_v":
                    next_voltage_v,
                "p_term_v":
                    p_term_v,
                "i_term_v":
                    i_term_v,
                "d_term_v":
                    d_term_v,
                "dt_s":
                    dt_s,
                "actual_frequency_hz":
                    actual_frequency_hz,
                "fc23_time_s":
                    fc23_time_s,
                "pid_time_s":
                    pid_time_s,
                "cycle_time_s":
                    cycle_time_s,
                "deadline_lag_s":
                    deadline_lag_s,
                "cycle_overrun":
                    cycle_overrun,
                "skipped_periods":
                    skipped_periods,
            }
        )

        if elapsed_s >= next_print_time:
            print(
                f"t={elapsed_s:7.3f} s  "
                f"speed={speed_rad_s:7.3f} rad/s  "
                f"error={error_rad_s:7.3f} rad/s  "
                f"VA={applied_voltage_v:6.3f} V  "
                f"J={motor_j:.6f}  "
                f"freq={actual_frequency_hz:7.2f} Hz"
            )

            next_print_time += 1.0

        applied_voltage_v = next_voltage_v
        sample_index += 1

    stop_motor(modbus)

    return records


def format_time(value):
    if math.isnan(value):
        return f">{TEST_DURATION_S:.3f} s"

    return f"{value:.6f} s"


def print_group_result(
    test_index,
    total_tests,
    motor_j_error,
    motor_j,
    metrics,
):
    print()

    print(
        f"第{test_index}/{total_tests}组完成："
        f"J误差={motor_j_error * 100.0:.1f}%，"
        f"J={motor_j:.6f}"
    )

    print(
        f"上升时间："
        f"{format_time(metrics['rise_time_s'])}"
    )

    print(
        f"超调量："
        f"{metrics['overshoot_percent']:.6f}%"
    )

    print(
        f"调节时间："
        f"{format_time(metrics['settling_time_s'])}"
    )

    print(
        f"稳态转速："
        f"{metrics['steady_state_speed_rad_s']:.6f} rad/s"
    )

    print(
        f"稳态误差："
        f"{metrics['steady_state_error_rad_s']:.6f} rad/s"
    )

    print(
        f"峰值电压："
        f"{metrics['peak_voltage_v']:.6f} V"
    )

    print(
        f"电压饱和采样数："
        f"{metrics['voltage_saturation_count']}"
    )

    print(
        f"实际平均控制频率："
        f"{metrics['actual_frequency_hz']:.2f} Hz"
    )

    print(
        f"平均完整循环耗时："
        f"{metrics['average_cycle_time_ms']:.3f} ms"
    )

    print(
        f"超周期循环数量："
        f"{metrics['overrun_count']}"
    )

    print(
        f"累计错过周期："
        f"{metrics['skipped_periods']}"
    )

    print()


def calculate_change_percent(
    baseline_value,
    mismatch_value,
):
    if (
        math.isnan(baseline_value)
        or math.isnan(mismatch_value)
        or abs(baseline_value) < 1e-12
    ):
        return float("nan")

    return (
        mismatch_value
        - baseline_value
    ) / abs(baseline_value) * 100.0


def print_final_comparison(summaries):
    baseline = min(
        summaries,
        key=lambda row: row[
            "motor_j_error_percent"
        ],
    )

    mismatch = max(
        summaries,
        key=lambda row: row[
            "motor_j_error_percent"
        ],
    )

    rise_change = calculate_change_percent(
        baseline["rise_time_s"],
        mismatch["rise_time_s"],
    )

    settling_change = calculate_change_percent(
        baseline["settling_time_s"],
        mismatch["settling_time_s"],
    )

    steady_error_change = (
        mismatch["steady_state_error_rad_s"]
        - baseline["steady_state_error_rad_s"]
    )

    print("J参数失配对比：")

    print(
        f"基准组：J={baseline['motor_j']:.6f}，"
        f"上升时间={format_time(baseline['rise_time_s'])}，"
        f"调节时间={format_time(baseline['settling_time_s'])}，"
        f"稳态误差={baseline['steady_state_error_rad_s']:.6f} rad/s"
    )

    print(
        f"失配组：J={mismatch['motor_j']:.6f}，"
        f"上升时间={format_time(mismatch['rise_time_s'])}，"
        f"调节时间={format_time(mismatch['settling_time_s'])}，"
        f"稳态误差={mismatch['steady_state_error_rad_s']:.6f} rad/s"
    )

    if math.isnan(rise_change):
        rise_change_text = "无法计算"
    else:
        rise_change_text = (
            f"{rise_change:.3f}%"
        )

    if math.isnan(settling_change):
        settling_change_text = "无法计算"
    else:
        settling_change_text = (
            f"{settling_change:.3f}%"
        )

    print(
        f"上升时间变化："
        f"{rise_change_text}"
    )

    print(
        f"调节时间变化："
        f"{settling_change_text}"
    )

    print(
        f"稳态误差变化："
        f"{steady_error_change:.6f} rad/s"
    )


def main():
    port = None
    modbus = None

    all_records = []
    summaries = []

    total_tests = len(MOTOR_J_TESTS)

    try:
        port = serial.Serial(
            port=PORT,
            baudrate=BAUDRATE,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0,
            write_timeout=WRITE_TIMEOUT_S,
            xonxoff=False,
            rtscts=False,
            dsrdtr=False,
        )

        time.sleep(0.1)

        port.reset_input_buffer()
        port.reset_output_buffer()

        modbus = ModbusRTU(port)

        print(
            "W3D4 Motor Inertia Mismatch Test "
            "with FC23"
        )

        print(
            f"Port: {PORT}, "
            f"Baud: {BAUDRATE}"
        )

        print(
            f"Target speed: "
            f"{TARGET_SPEED_RAD_S:.3f} rad/s"
        )

        print(
            f"Fixed Kp: {FIXED_KP}"
        )

        print(
            f"Fixed Ki: {FIXED_KI}"
        )

        print(
            f"Base J: {MOTOR_J_BASE:.6f}"
        )

        print(
            f"Mismatch J: {MOTOR_J:.6f} "
            f"(+{MOTOR_J_ERROR * 100.0:.1f}%)"
        )

        print(
            f"Requested frequency: "
            f"{CONTROL_FREQUENCY_HZ:.1f} Hz"
        )

        print(
            f"Requested period: "
            f"{CONTROL_PERIOD_S * 1000.0:.3f} ms"
        )

        print(
            f"Test duration per group: "
            f"{TEST_DURATION_S:.3f} s"
        )

        print()

        for test_index, test_values in enumerate(
            MOTOR_J_TESTS,
            start=1,
        ):
            motor_j_error, motor_j = test_values

            print(
                f"开始第{test_index}/{total_tests}组："
                f"J误差={motor_j_error * 100.0:.1f}%，"
                f"J={motor_j:.6f}"
            )

            group_records = run_mismatch_test(
                modbus,
                test_index,
                motor_j_error,
                motor_j,
            )

            metrics = calculate_metrics(
                group_records
            )

            summary = {
                "kp":
                    FIXED_KP,
                "ki":
                    FIXED_KI,
                "motor_j_base":
                    MOTOR_J_BASE,
                "motor_j_error_percent":
                    motor_j_error * 100.0,
                "motor_j":
                    motor_j,
                "target_speed_rad_s":
                    TARGET_SPEED_RAD_S,
                "load_torque_nm":
                    LOAD_TORQUE,
                **metrics,
            }

            all_records.extend(
                group_records
            )

            summaries.append(
                summary
            )

            save_response_csv(
                all_records
            )

            save_summary_csv(
                summaries
            )

            print_group_result(
                test_index,
                total_tests,
                motor_j_error,
                motor_j,
                metrics,
            )

            time.sleep(
                BETWEEN_TESTS_DELAY_S
            )

    except KeyboardInterrupt:
        print(
            "\n测试已中止，"
            "已完成的数据将保存"
        )

    except (
        serial.SerialException,
        ModbusError,
        ValueError,
    ) as error:
        print(
            f"\n运行失败：{error}"
        )

        if (
            port is not None
            and port.is_open
        ):
            port.reset_input_buffer()

    finally:
        if (
            modbus is not None
            and port is not None
            and port.is_open
        ):
            try:
                stop_motor(modbus)
            except Exception as error:
                print(
                    f"停止电机失败：{error}"
                )

        if (
            port is not None
            and port.is_open
        ):
            port.close()

        save_response_csv(
            all_records
        )

        save_summary_csv(
            summaries
        )

        print()

        print(
            f"已完成参数组："
            f"{len(summaries)}/{total_tests}"
        )

        print(
            f"响应数据CSV："
            f"{RESPONSE_CSV_FILE.resolve()}"
        )

        print(
            f"汇总CSV："
            f"{SUMMARY_CSV_FILE.resolve()}"
        )

        if len(summaries) == total_tests:
            print()
            print_final_comparison(
                summaries
            )


if __name__ == "__main__":
    main()