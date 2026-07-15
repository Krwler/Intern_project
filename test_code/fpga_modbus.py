from pymodbus.client import ModbusSerialClient


PORT = "COM3"
BAUDRATE = 921600
DEVICE_ID = 1


def create_client():
    return ModbusSerialClient(
        port=PORT,
        baudrate=BAUDRATE,
        bytesize=8,
        parity="N",
        stopbits=1,
        timeout=1,
        retries=1
    )


def read_register(client, address):
    response = client.read_holding_registers(
        address=address,
        count=1,
        device_id=DEVICE_ID
    )

    if response.isError():
        raise RuntimeError(f"FC03 读取失败：{response}")

    if not hasattr(response, "registers"):
        raise RuntimeError("FC03 响应中没有寄存器数据")

    return response.registers[0]


def write_register(client, address, value):
    if not 0 <= value <= 0xFFFF:
        raise ValueError("写入值必须在 0～65535 之间")

    response = client.write_register(
        address=address,
        value=value,
        device_id=DEVICE_ID
    )

    if response.isError():
        raise RuntimeError(f"FC06 写入失败：{response}")


def main():
    client = create_client()

    test_address = 0
    test_value = 0x0001

    try:
        if not client.connect():
            raise ConnectionError(
                f"无法连接 {PORT}，请检查端口占用情况"
            )

        print("Modbus RTU 连接成功")

        value_before = read_register(client, test_address)
        print(
            f"写入前：地址 {test_address} = "
            f"{value_before} / 0x{value_before:04X}"
        )

        write_register(client, test_address, test_value)
        print(
            f"FC06 写入成功：地址 {test_address} = "
            f"0x{test_value:04X}"
        )

        value_after = read_register(client, test_address)
        print(
            f"FC03 回读成功：地址 {test_address} = "
            f"{value_after} / 0x{value_after:04X}"
        )

        if value_after == test_value:
            print("验证通过：写入值与回读值一致")
        else:
            print("验证失败：写入值与回读值不一致")

    except Exception as error:
        print(f"运行失败：{error}")

    finally:
        client.close()
        print("串口已关闭")


if __name__ == "__main__":
    main()