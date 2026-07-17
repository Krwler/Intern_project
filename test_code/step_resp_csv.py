import csv
import time

from modbus_client import ModbusRTUClient
from motor_model import MotorModel


PORT = "COM3"
BAUDRATE = 921600
SLAVE_ID = 1

STEP_TIME_S = 0.1
TOTAL_TIME_S = 1.2
OUTPUT_FILE = "w2d5_fpga_response_aligned.csv"


def q16_16_to_float(high_word, low_word):
    raw_value = (
        ((high_word & 0xFFFF) << 16)
        | (low_word & 0xFFFF)
    )

    if raw_value & 0x80000000:
        raw_value -= 0x100000000

    return raw_value / 65536.0


def read_motor_state(client):
    registers = client.read_holding_registers(
        MotorModel.REG_CURRENT,
        4
    )

    current = q16_16_to_float(
        registers[0],
        registers[1]
    )

    speed = q16_16_to_float(
        registers[2],
        registers[3]
    )

    return current, speed


client = ModbusRTUClient(
    port=PORT,
    baudrate=BAUDRATE,
    slave_id=SLAVE_ID,
    timeout=0.5
)

motor = None
raw_rows = []

try:
    client.open()
    motor = MotorModel(client)

    print("W2D5 FPGA Step Response Test")
    print(f"Port: {PORT}")
    print(f"Baud: {BAUDRATE}")
    print()

    print("Step 1: Reset motor model")

    motor.disable()
    time.sleep(0.05)

    motor.reset()
    time.sleep(0.05)

    print("Step 2: Write motor parameters")

    motor.r = 2.0
    motor.l = 0.01
    motor.j = 0.01
    motor.b = 0.1
    motor.kt = 0.1
    motor.ke = 0.1
    motor.va = 0.0
    motor.tl = 0.0
    motor.dt = 250

    print("Step 3: Enable motor model")

    motor.enable()
    time.sleep(0.02)

    initial_current, initial_speed = read_motor_state(client)

    print("Step 4: Start data acquisition")
    print("Voltage step: 0 V -> 12 V")
    print(f"Aligned step time: {STEP_TIME_S:.3f} s")

    start_time = time.perf_counter()

    raw_rows.append([
        0.0,
        0.0,
        initial_current,
        initial_speed
    ])

    step_applied = False
    actual_step_time = None
    step_write_start = None
    step_write_end = None

    last_pre_step_current = initial_current
    last_pre_step_speed = initial_speed

    while True:
        elapsed_before_read = (
            time.perf_counter() - start_time
        )

        if (
            not step_applied
            and elapsed_before_read >= STEP_TIME_S
        ):
            step_write_start = (
                time.perf_counter() - start_time
            )

            motor.va = 12.0

            step_write_end = (
                time.perf_counter() - start_time
            )

            actual_step_time = (
                step_write_start + step_write_end
            ) / 2.0

            step_applied = True

            raw_rows.append([
                actual_step_time,
                12.0,
                last_pre_step_current,
                last_pre_step_speed
            ])

            print(
                "Voltage write started at "
                f"{step_write_start:.6f} s"
            )

            print(
                "Voltage write completed at "
                f"{step_write_end:.6f} s"
            )

            print(
                "Estimated FPGA step time: "
                f"{actual_step_time:.6f} s"
            )

        current, speed = read_motor_state(client)

        raw_sample_time = (
            time.perf_counter() - start_time
        )

        voltage_command = (
            12.0 if step_applied else 0.0
        )

        raw_rows.append([
            raw_sample_time,
            voltage_command,
            current,
            speed
        ])

        if not step_applied:
            last_pre_step_current = current
            last_pre_step_speed = speed
            continue

        aligned_sample_time = (
            raw_sample_time
            - actual_step_time
            + STEP_TIME_S
        )

        if aligned_sample_time >= TOTAL_TIME_S:
            break

    motor.disable()

    aligned_rows = []

    for raw_time, voltage, current, speed in raw_rows:
        aligned_time = (
            raw_time
            - actual_step_time
            + STEP_TIME_S
        )

        if aligned_time < 0:
            continue

        time_from_step = (
            aligned_time - STEP_TIME_S
        )

        aligned_rows.append([
            aligned_time,
            raw_time,
            time_from_step,
            voltage,
            current,
            speed
        ])

    if (
        not aligned_rows
        or aligned_rows[0][0] > 0
    ):
        aligned_rows.insert(
            0,
            [
                0.0,
                0.0,
                -STEP_TIME_S,
                0.0,
                initial_current,
                initial_speed
            ]
        )

    aligned_rows.sort(
        key=lambda row: row[0]
    )

    with open(
        OUTPUT_FILE,
        "w",
        newline="",
        encoding="utf-8"
    ) as csv_file:
        writer = csv.writer(csv_file)

        writer.writerow([
            "Time_s",
            "RawTime_s",
            "TimeFromStep_s",
            "VoltageCommand_V",
            "Current_A",
            "Speed_rad_s"
        ])

        writer.writerows(aligned_rows)

    print()
    print(
        f"Samples collected: "
        f"{len(aligned_rows)}"
    )

    print(
        f"CSV saved: "
        f"{OUTPUT_FILE}"
    )

    print(
        "FPGA step aligned to: "
        f"{STEP_TIME_S:.6f} s"
    )

except Exception as error:
    print()
    print("FPGA test stopped")
    print(f"Error: {error}")

finally:
    if motor is not None:
        try:
            motor.disable()
        except Exception:
            pass

    try:
        client.close()
    except Exception:
        pass