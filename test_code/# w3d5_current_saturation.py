# w3d5_current_saturation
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

CURRENT_LIMIT_A = 0.1
CURRENT_LIMIT_TOLERANCE_A = 0.002

VOLTAGE_MIN_V = 0.0
VOLTAGE_MAX_V = 12.0

SETTLING_BAND_PERCENT = 2.0
SETTLING_BAND_MIN_RAD_S = 0.01
STEADY_STATE_WINDOW_S = 1.0

MOTOR_R = 6.6667
MOTOR_L = 0.01
MOTOR_J = 0.01
MOTOR_B = 0.01629
MOTOR_KT = 0.9807
MOTOR_KE = 2.3804

LOAD_TORQUE = 0.0
DT_CYCLES = 250

REG_CTRL = 0x0000
REG_R = 0x0002
REG_VA = 0x000E
REG_TL = 0x0010
REG_CURRENT = 0x0012
REG_SPEED = 0x0014
REG_DT = 0x0016

RESPONSE_CSV_FILE = Path(
    "week3_d5_current_saturation_data.csv"
)

SUMMARY_CSV_FILE = Path(
    "week3_d5_current_saturation_summary.csv"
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
                "CRC错误"
            )

    def exchange(
        self,
        request,
        expected_length,
    ):
        self.port.reset_input_buffer()

        written = self.port.write(
            request
        )

        if written != len(request):
            raise ModbusError(
                "串口发送失败"
            )

        response = bytearray()

        deadline = (
            time.perf_counter()
            + RESPONSE_TIMEOUT_S
        )

        while (
            time.perf_counter() < deadline
            and len(response) < expected_length
        ):
            available = self.port.in_waiting

            if available > 0:
                response.extend(
                    self.port.read(
                        min(
                            available,
                            expected_length
                            - len(response),
                        )
                    )
                )
            else:
                time.sleep(0.0001)

        response = bytes(response)

        if (
            len(response) == 5
            and response[1] & 0x80
        ):
            self.check_crc(response)

            raise ModbusError(
                f"Modbus异常码："
                f"0x{response[2]:02X}"
            )

        if len(response) != expected_length:
            raise ModbusError(
                f"响应超时："
                f"期望{expected_length}字节，"
                f"实际{len(response)}字节"
            )

        self.check_crc(response)

        if response[0] != SLAVE_ID:
            raise ModbusError(
                "从机地址错误"
            )

        return response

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

        request = self.add_crc(
            body
        )

        response = self.exchange(
            request,
            8,
        )

        if response[:6] != request[:6]:
            raise ModbusError(
                "FC06响应错误"
            )

    def write_registers(
        self,
        start_address,
        values,
    ):
        count = len(values)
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

        request = self.add_crc(
            body
        )

        response = self.exchange(
            request,
            8,
        )

        returned_address = (
            (response[2] << 8)
            | response[3]
        )

        returned_count = (
            (response[4] << 8)
            | response[5]
        )

        if (
            returned_address != start_address
            or returned_count != count
        ):
            raise ModbusError(
                "FC16响应错误"
            )

    def read_write_registers(
        self,
        read_start_address,
        read_count,
        write_start_address,
        write_values,
    ):
        write_count = len(
            write_values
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
                (read_start_address >> 8)
                & 0xFF,
                read_start_address & 0xFF,
                (read_count >> 8) & 0xFF,
                read_count & 0xFF,
                (write_start_address >> 8)
                & 0xFF,
                write_start_address & 0xFF,
                (write_count >> 8) & 0xFF,
                write_count & 0xFF,
                len(write_data),
            )
        ) + bytes(write_data)

        request = self.add_crc(
            body
        )

        response = self.exchange(
            request,
            5 + read_count * 2,
        )

        if (
            response[1] != 0x17
            or response[2]
            != read_count * 2
        ):
            raise ModbusError(
                "FC23响应错误"
            )

        values = []

        for index in range(
            read_count
        ):
            offset = (
                3 + index * 2
            )

            values.append(
                (response[offset] << 8)
                | response[offset + 1]
            )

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

        derivative = 0.0

        if (
            self.previous_error
            is not None
            and dt > 0.0
        ):
            derivative = (
                error
                - self.previous_error
            ) / dt

        p_term = (
            self.kp * error
        )

        i_term = (
            self.ki * self.integral
        )

        d_term = (
            self.kd * derivative
        )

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


def float_to_q16_16_words(
    value,
):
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


def fc23_write_voltage_load_read_state(
    modbus,
    voltage_v,
    load_torque_nm,
):
    write_values = (
        float_to_q16_16_words(
            voltage_v
        )
        + float_to_q16_16_words(
            load_torque_nm
        )
    )

    state_words = (
        modbus.read_write_registers(
            read_start_address=
                REG_CURRENT,
            read_count=4,
            write_start_address=
                REG_VA,
            write_values=
                write_values,
        )
    )

    current_a = (
        q16_16_words_to_float(
            state_words[0],
            state_words[1],
        )
    )

    speed_rad_s = (
        q16_16_words_to_float(
            state_words[2],
            state_words[3],
        )
    )

    return (
        current_a,
        speed_rad_s,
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


def initialize_motor(modbus):
    reset_motor(modbus)

    parameter_values = (
        MOTOR_R,
        MOTOR_L,
        MOTOR_J,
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


def run_test(modbus):
    initialize_motor(
        modbus
    )

    controller = PIDController(
        kp=FIXED_KP,
        ki=FIXED_KI,
        kd=KD,
        output_min=VOLTAGE_MIN_V,
        output_max=VOLTAGE_MAX_V,
    )

    records = []

    start_time = (
        time.perf_counter()
    )

    previous_time = start_time
    next_time = start_time
    next_print_time = 0.0

    sample_index = 0
    applied_voltage_v = 0.0

    while True:
        remaining = (
            next_time
            - time.perf_counter()
        )

        if remaining > 0.0:
            time.sleep(
                remaining
            )

        now = time.perf_counter()

        elapsed_s = (
            now - start_time
        )

        if elapsed_s >= TEST_DURATION_S:
            break

        if sample_index == 0:
            dt_s = CONTROL_PERIOD_S
        else:
            dt_s = (
                now - previous_time
            )

        previous_time = now

        (
            current_a,
            speed_rad_s,
        ) = (
            fc23_write_voltage_load_read_state(
                modbus,
                applied_voltage_v,
                LOAD_TORQUE,
            )
        )

        (
            next_voltage_v,
            error_rad_s,
            p_term_v,
            i_term_v,
            d_term_v,
        ) = controller.update(
            target=
                TARGET_SPEED_RAD_S,
            actual=
                speed_rad_s,
            dt=
                dt_s,
        )

        current_saturated = int(
            abs(current_a)
            >= CURRENT_LIMIT_A
            - CURRENT_LIMIT_TOLERANCE_A
        )

        records.append(
            {
                "test_index":
                    1,
                "scenario":
                    "current_limit",
                "current_limit_enabled":
                    1,
                "current_limit_a":
                    CURRENT_LIMIT_A,
                "kp":
                    FIXED_KP,
                "ki":
                    FIXED_KI,
                "sample":
                    sample_index,
                "time_s":
                    elapsed_s,
                "target_speed_rad_s":
                    TARGET_SPEED_RAD_S,
                "speed_rad_s":
                    speed_rad_s,
                "current_a":
                    current_a,
                "current_saturated":
                    current_saturated,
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
            }
        )

        if (
            elapsed_s
            >= next_print_time
        ):
            print(
                f"t={elapsed_s:7.3f} s  "
                f"speed={speed_rad_s:7.3f} rad/s  "
                f"current={current_a:7.3f} A  "
                f"limit={current_saturated}  "
                f"VA={applied_voltage_v:6.3f} V"
            )

            next_print_time += 1.0

        applied_voltage_v = (
            next_voltage_v
        )

        sample_index += 1

        next_time += (
            CONTROL_PERIOD_S
        )

        if (
            next_time
            < time.perf_counter()
        ):
            next_time = (
                time.perf_counter()
            )

    return records


def find_first_crossing_time(
    records,
    threshold,
):
    for row in records:
        if (
            row["speed_rad_s"]
            >= threshold
        ):
            return row["time_s"]

    return float("nan")


def calculate_metrics(records):
    target = (
        TARGET_SPEED_RAD_S
    )

    speeds = [
        row["speed_rad_s"]
        for row in records
    ]

    peak_speed = max(
        speeds
    )

    rise_start_time = (
        find_first_crossing_time(
            records,
            target * 0.10,
        )
    )

    rise_end_time = (
        find_first_crossing_time(
            records,
            target * 0.90,
        )
    )

    if (
        math.isnan(
            rise_start_time
        )
        or math.isnan(
            rise_end_time
        )
    ):
        rise_time_s = float("nan")
    else:
        rise_time_s = (
            rise_end_time
            - rise_start_time
        )

    settling_band = max(
        abs(target)
        * SETTLING_BAND_PERCENT
        / 100.0,
        SETTLING_BAND_MIN_RAD_S,
    )

    last_outside_index = None

    for index, row in enumerate(
        records
    ):
        if (
            abs(
                row["speed_rad_s"]
                - target
            )
            > settling_band
        ):
            last_outside_index = (
                index
            )

    if last_outside_index is None:
        settling_time_s = 0.0

    elif (
        last_outside_index
        >= len(records) - 1
    ):
        settling_time_s = (
            float("nan")
        )

    else:
        settling_time_s = records[
            last_outside_index + 1
        ]["time_s"]

    steady_state_start_s = max(
        0.0,
        records[-1]["time_s"]
        - STEADY_STATE_WINDOW_S,
    )

    steady_state_rows = [
        row
        for row in records
        if row["time_s"]
        >= steady_state_start_s
    ]

    steady_state_speed = (
        statistics.mean(
            row["speed_rad_s"]
            for row in steady_state_rows
        )
    )

    steady_state_error = abs(
        target
        - steady_state_speed
    )

    if len(steady_state_rows) >= 2:
        steady_state_speed_std = (
            statistics.stdev(
                row["speed_rad_s"]
                for row
                in steady_state_rows
            )
        )
    else:
        steady_state_speed_std = 0.0

    elapsed_s = (
        records[-1]["time_s"]
        - records[0]["time_s"]
    )

    if elapsed_s > 0.0:
        actual_frequency_hz = (
            (len(records) - 1)
            / elapsed_s
        )
    else:
        actual_frequency_hz = 0.0

    return {
        "scenario":
            "current_limit",
        "current_limit_enabled":
            1,
        "current_limit_a":
            CURRENT_LIMIT_A,
        "kp":
            FIXED_KP,
        "ki":
            FIXED_KI,
        "target_speed_rad_s":
            TARGET_SPEED_RAD_S,
        "load_torque_nm":
            LOAD_TORQUE,
        "rise_time_s":
            rise_time_s,
        "overshoot_percent":
            max(
                0.0,
                (
                    peak_speed
                    - target
                )
                / abs(target)
                * 100.0,
            ),
        "settling_band_rad_s":
            settling_band,
        "settling_time_s":
            settling_time_s,
        "steady_state_speed_rad_s":
            steady_state_speed,
        "steady_state_error_rad_s":
            steady_state_error,
        "steady_state_speed_std_rad_s":
            steady_state_speed_std,
        "peak_speed_rad_s":
            peak_speed,
        "peak_abs_current_a":
            max(
                abs(row["current_a"])
                for row in records
            ),
        "current_saturation_count":
            sum(
                row[
                    "current_saturated"
                ]
                for row in records
            ),
        "current_saturation_duration_s":
            sum(
                row["dt_s"]
                for row in records
                if row[
                    "current_saturated"
                ]
            ),
        "peak_voltage_v":
            max(
                row[
                    "applied_voltage_v"
                ]
                for row in records
            ),
        "actual_frequency_hz":
            actual_frequency_hz,
        "sample_count":
            len(records),
    }


def save_csv(
    file_path,
    rows,
):
    if not rows:
        return

    with file_path.open(
        "w",
        newline="",
        encoding="utf-8-sig",
    ) as file:
        writer = csv.DictWriter(
            file,
            fieldnames=list(
                rows[0].keys()
            ),
        )

        writer.writeheader()
        writer.writerows(
            rows
        )


def format_time(value):
    if math.isnan(value):
        return (
            f">{TEST_DURATION_S:.3f} s"
        )

    return f"{value:.6f} s"


def main():
    port = None
    modbus = None
    records = []

    print(
        "W3D5 Current Saturation Test"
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
        f"FPGA current limit: "
        f"±{CURRENT_LIMIT_A:.3f} A"
    )

    try:
        port = serial.Serial(
            port=PORT,
            baudrate=BAUDRATE,
            bytesize=
                serial.EIGHTBITS,
            parity=
                serial.PARITY_NONE,
            stopbits=
                serial.STOPBITS_ONE,
            timeout=0,
            write_timeout=
                WRITE_TIMEOUT_S,
            xonxoff=False,
            rtscts=False,
            dsrdtr=False,
        )

        time.sleep(0.1)

        port.reset_input_buffer()
        port.reset_output_buffer()

        modbus = ModbusRTU(
            port
        )

        records = run_test(
            modbus
        )

        summary = (
            calculate_metrics(
                records
            )
        )

        save_csv(
            RESPONSE_CSV_FILE,
            records,
        )

        save_csv(
            SUMMARY_CSV_FILE,
            [summary],
        )

        print()
        print(
            "W3D5电流饱和测试完成"
        )

        print(
            f"上升时间："
            f"{format_time(summary['rise_time_s'])}"
        )

        print(
            f"超调量："
            f"{summary['overshoot_percent']:.6f}%"
        )

        print(
            f"调节时间："
            f"{format_time(summary['settling_time_s'])}"
        )

        print(
            f"稳态误差："
            f"{summary['steady_state_error_rad_s']:.6f} rad/s"
        )

        print(
            f"峰值绝对电流："
            f"{summary['peak_abs_current_a']:.6f} A"
        )

        print(
            f"电流饱和采样数："
            f"{summary['current_saturation_count']}"
        )

        print(
            f"电流饱和持续时间："
            f"{summary['current_saturation_duration_s']:.6f} s"
        )

    except KeyboardInterrupt:
        print(
            "\n测试已中止"
        )

    except (
        serial.SerialException,
        ModbusError,
        ValueError,
    ) as error:
        print(
            f"\n运行失败：{error}"
        )

    finally:
        if modbus is not None:
            try:
                stop_motor(
                    modbus
                )
            except Exception as error:
                print(
                    f"停止电机失败："
                    f"{error}"
                )

        if (
            port is not None
            and port.is_open
        ):
            port.close()

        if records:
            save_csv(
                RESPONSE_CSV_FILE,
                records,
            )

        print()

        print(
            f"响应数据CSV："
            f"{RESPONSE_CSV_FILE.resolve()}"
        )

        print(
            f"汇总CSV："
            f"{SUMMARY_CSV_FILE.resolve()}"
        )


if __name__ == "__main__":
    main()