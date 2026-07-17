import time

from modbus_client import ModbusRTUClient
from motor_model import MotorModel


def check_value(name, actual, expected, tolerance=0.0001):
    error = abs(actual - expected)

    if error <= tolerance:
        print(
            f"{name}: PASS, "
            f"write={expected:.6f}, read={actual:.6f}"
        )
        return True

    print(
        f"{name}: FAIL, "
        f"write={expected:.6f}, read={actual:.6f}"
    )
    return False


client = ModbusRTUClient(
    port="COM3",
    baudrate=921600,
    slave_id=1,
    timeout=0.5
)

try:
    client.open()

    motor = MotorModel(client)

    print("W2D4 MotorModel Test")
    print("Port: COM3")
    print("Baud: 921600")
    print()

    print("Step 1: Reset and disable motor")

    motor.disable()
    motor.reset()

    print(f"CTRL = 0x{motor.ctrl:04X}")
    print()

    print("Step 2: Write motor parameters")

    motor.r = 2.0
    motor.l = 0.01
    motor.j = 0.01
    motor.b = 0.1
    motor.kt = 0.1
    motor.ke = 0.1
    motor.va = 12.0
    motor.tl = 0.0
    motor.dt = 250

    print("Parameter write completed")
    print()

    print("Step 3: Read back motor parameters")

    results = []

    results.append(check_value("R", motor.r, 2.0))
    results.append(check_value("L", motor.l, 0.01))
    results.append(check_value("J", motor.j, 0.01))
    results.append(check_value("B", motor.b, 0.1))
    results.append(check_value("KT", motor.kt, 0.1))
    results.append(check_value("KE", motor.ke, 0.1))
    results.append(check_value("VA", motor.va, 12.0))
    results.append(check_value("TL", motor.tl, 0.0))

    dt_readback = motor.dt

    if dt_readback == 250:
        print(f"DT: PASS, write=250, read={dt_readback}")
        results.append(True)
    else:
        print(f"DT: FAIL, write=250, read={dt_readback}")
        results.append(False)

    print()

    print("Step 4: Enable motor model")

    motor.enable()

    print(f"CTRL = 0x{motor.ctrl:04X}")
    print()

    print("Step 5: Read motor state")

    for sample_index in range(10):
        current = motor.current
        speed = motor.speed
        status = motor.status
        diag = motor.diag

        print(
            f"Sample {sample_index + 1:02d}: "
            f"current={current:.6f} A, "
            f"speed={speed:.6f} rad/s, "
            f"status=0x{status:04X}, "
            f"diag=0x{diag:04X}"
        )

        time.sleep(0.1)

    print()

    if all(results):
        print("Parameter access result: PASS")
    else:
        print("Parameter access result: FAIL")

except Exception as error:
    print()
    print("W2D4 test stopped")
    print(f"Error: {error}")

finally:
    client.close()