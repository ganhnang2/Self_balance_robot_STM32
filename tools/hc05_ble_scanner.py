import asyncio
from bleak import BleakScanner, BleakClient

TARGET_MAC  = "19:36:B9:1A:5B:79"
TARGET_NAME = "HC-05"
SCAN_TIMEOUT = 5.0

async def find_ble_device():
    print(f"[*] Đang tìm thiết bị theo MAC: {TARGET_MAC}...")
    device = await BleakScanner.find_device_by_address(TARGET_MAC, timeout=3.0)
    if device:
        return device

    print(f"[*] Không thấy qua MAC nhanh, đang quét xung quanh ({SCAN_TIMEOUT}s)...")
    devices = await BleakScanner.discover(timeout=SCAN_TIMEOUT)
    for d in devices:
        if d.address.upper() == TARGET_MAC.upper() or (d.name and TARGET_NAME.lower() in d.name.lower()):
            return d
    return None

async def inspect_gatt_profile():
    device = await find_ble_device()
    if not device:
        print(f"[!] Không tìm thấy thiết bị {TARGET_NAME} [{TARGET_MAC}]. Hãy kiểm tra nguồn module!")
        return

    print(f"[+] Đã tìm thấy: {device.name or 'Unknown'} [{device.address}]")
    print("[*] Đang kết nối để đọc bảng GATT (Services & Characteristics)...")

    async with BleakClient(device) as client:
        if not client.is_connected:
            print("[!] Kết nối thất bại!")
            return

        print(f"[+] Kết nối thành công!\n" + "=" * 75)

        for service in client.services:
            print(f"\n[SERVICE] UUID: {service.uuid}")
            print(f"          Mô tả: {service.description}")

            for char in service.characteristics:
                props = ", ".join(char.properties)
                print(f"   ├── [CHAR] UUID       : {char.uuid} (Handle: {char.handle})")
                print(f"   │          Mô tả      : {char.description}")
                print(f"   │          Thuộc tính : [{props}]")

                # Gợi ý vai trò UART
                roles = []
                if "notify" in char.properties or "indicate" in char.properties:
                    roles.append("RX - Nhận dữ liệu từ STM32 (Notify)")
                if "write" in char.properties or "write-without-response" in char.properties:
                    roles.append("TX - Gửi lệnh xuống STM32 (Write)")
                if roles:
                    print(f"   │          => Vai trò : {' | '.join(roles)}")

        print("\n" + "=" * 75)

if __name__ == "__main__":
    try:
        asyncio.run(inspect_gatt_profile())
    except KeyboardInterrupt:
        print("\n[!] Đã dừng chương trình.")