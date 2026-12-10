"""Connect to the ESP32-C3 IMU BLE peripheral with a PC BLE adapter."""

import argparse
import asyncio
import struct

from bleak import BleakClient, BleakScanner
from bleak.exc import BleakError

DEVICE_NAME = "C3-BLE-IMU"
ECHO_UUID = "12345678-1234-5678-1234-56789abcdef1"
IMU_UUID = "12345678-1234-5678-1234-56789abcdef2"
HALL_UUID = "12345678-1234-5678-1234-56789abcdef3"


def print_echo(_characteristic, data: bytearray) -> None:
    print("回显通知:", bytes(data).decode("utf-8", errors="replace"))


def print_imu(_characteristic, data: bytearray) -> None:
    if len(data) != 20:
        print(f"无效 IMU 帧：{len(data)} 字节")
        return

    ax, ay, az, gx, gy, gz, temp, roll, pitch, yaw = struct.unpack("<10h", data)
    print(
        f"加速度(g): {ax / 16384:.3f}, {ay / 16384:.3f}, {az / 16384:.3f} | "
        f"角速度(°/s): {gx / 131:.2f}, {gy / 131:.2f}, {gz / 131:.2f} | "
        f"温度(°C): {temp / 100:.2f} | "
        f"姿态(°): {roll / 100:.2f}, {pitch / 100:.2f}, {yaw / 100:.2f}",
        flush=True,
    )


def print_hall(_characteristic, data: bytearray) -> None:
    if len(data) != 5 or data[4] not in (0, 1):
        print(f"无效霍尔帧：{len(data)} 字节")
        return
    count, level = struct.unpack("<IB", data)
    print(f"霍尔计数：{count} 次 · GPIO10={'低（触发）' if level == 0 else '高（未触发）'}")


async def main(message: str, seconds: float) -> None:
    encoded = message.encode("utf-8")
    if len(encoded) > 20:
        raise ValueError("回显消息最多 20 字节（UTF-8 中文可能占多个字节）")

    print(f"扫描 {DEVICE_NAME} ...")
    device = await BleakScanner.find_device_by_filter(
        lambda dev, adv: adv.local_name == DEVICE_NAME or dev.name == DEVICE_NAME,
        timeout=15.0,
    )
    if device is None:
        print("未找到开发板。请检查已烧录 IMU 固件、电脑支持 BLE，并断开手机连接。")
        return

    async with BleakClient(device) as client:
        print("已连接；订阅 IMU、霍尔计数与回显通知，按 Ctrl+C 退出。")
        await client.start_notify(IMU_UUID, print_imu)
        print_hall(None, await client.read_gatt_char(HALL_UUID))
        await client.start_notify(HALL_UUID, print_hall)
        await client.start_notify(ECHO_UUID, print_echo)
        if encoded:
            await client.write_gatt_char(ECHO_UUID, encoded, response=True)
            reply = await client.read_gatt_char(ECHO_UUID)
            print("读取回显:", bytes(reply).decode("utf-8", errors="replace"))
        if seconds > 0:
            await asyncio.sleep(seconds)
        else:
            await asyncio.Event().wait()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ESP32-C3 BLE IMU 电脑客户端")
    parser.add_argument("--message", default="hello from PC", help="连接时写入的回显文本（最多 20 字节）")
    parser.add_argument("--seconds", type=float, default=0, help="运行秒数；0 表示一直运行")
    args = parser.parse_args()
    try:
        asyncio.run(main(args.message, args.seconds))
    except (BleakError, OSError, ValueError) as exc:
        print(f"蓝牙通信失败: {exc}")
    except KeyboardInterrupt:
        print("已退出")
