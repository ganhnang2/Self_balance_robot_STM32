import sys
import os
import csv
from datetime import datetime
import time
import asyncio
import threading
import queue
from collections import deque
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets
from bleak import BleakScanner, BleakClient

# ==================== ĐƯỜNG DẪN THƯ MỤC LƯU LOG ==================== #
BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS_DIR = os.path.join(BASE_DIR, "data_logs")

# ==================== CẤU HÌNH PHẦN CỨNG HC-05 ==================== #
TARGET_MAC  = "19:36:B9:1A:5B:79"
TARGET_NAME = "HC-05"
SCAN_TIMEOUT = 6.0

# ==================== CẤU HÌNH ĐỒ THỊ VÀ TRUYỀN THÔNG ==================== #
MAX_POINTS = 500  
data_q = queue.Queue() # Hàng đợi nhận dữ liệu telemetry để vẽ
tx_queue = queue.Queue() # Hàng đợi gửi lệnh (VD: PID, LQR, SET) từ GUI xuống STM32

times = deque(maxlen=MAX_POINTS)
setpoint_data = deque(maxlen=MAX_POINTS)
theta_data = deque(maxlen=MAX_POINTS)
x_data = deque(maxlen=MAX_POINTS)
x_dot_data = deque(maxlen=MAX_POINTS)
theta_dot_data = deque(maxlen=MAX_POINTS)
va_data = deque(maxlen=MAX_POINTS)
yaw_err_data = deque(maxlen=MAX_POINTS)
yaw_rate_data = deque(maxlen=MAX_POINTS)
vyaw_data = deque(maxlen=MAX_POINTS)
int_pos_data = deque(maxlen=MAX_POINTS)
pos_ref_data = deque(maxlen=MAX_POINTS)
vel_ref_data = deque(maxlen=MAX_POINTS)
err_pos_data = deque(maxlen=MAX_POINTS)

# Lưu giữ dữ liệu IMU phụ trợ nếu cần
acc_x = deque(maxlen=MAX_POINTS)
acc_y = deque(maxlen=MAX_POINTS)
acc_z = deque(maxlen=MAX_POINTS)

start_time = None
rx_stream_buffer = ""

# ==================== BLUETOOTH LOGIC ==================== #
def notification_handler(sender, data: bytearray):
    """Callback nhận dữ liệu từ Characteristic Notify của BLE"""
    global rx_stream_buffer, start_time
    try:
        chunk = data.decode('utf-8', errors='ignore')
    except Exception:
        return

    if start_time is None:
        start_time = time.time()

    rx_stream_buffer += chunk

    while '\n' in rx_stream_buffer:
        line, rx_stream_buffer = rx_stream_buffer.split('\n', 1)
        line = line.strip()
        
        # 1. Phân tích cú pháp chuỗi Response LQR (6 trường cũ, 11 trường cũ, hoặc 13 trường mới có int_pos, pos_ref, vel_ref, err_pos)
        if line.startswith("RESP:"):
            payload = line[5:]
            parts = payload.split(',')
            
            if len(parts) in (6, 11, 13):
                try:
                    vals = [float(k) for k in parts]
                    setpoint, x, x_dot, theta, theta_dot, va = vals[:6]
                    if len(vals) == 13:
                        yaw_err, yaw_rate, vyaw, int_pos, pos_ref, vel_ref, err_pos = vals[6:13]
                    elif len(vals) == 11:
                        yaw_err, yaw_rate, vyaw = vals[6:9]
                        int_pos, pos_ref, vel_ref, err_pos = 0.0, 0.0, 0.0, x
                    else:
                        yaw_err, yaw_rate, vyaw = 0.0, 0.0, 0.0
                        int_pos, pos_ref, vel_ref, err_pos = 0.0, 0.0, 0.0, x

                    err = theta - setpoint
                    sys.stdout.write(
                        f"\r[RESP] θ:{theta:>5.2f}° | x:{x:>6.3f}m | Va:{va:>5.2f}V | "
                        f"∫x:{int_pos:>+6.4f} | p_ref:{pos_ref:>+6.3f} | v_ref:{vel_ref:>+5.2f} | e_p:{err_pos:>+6.4f}   "
                    )
                    sys.stdout.flush()

                    data_q.put(("RESP", time.time() - start_time, setpoint, x, x_dot, theta, theta_dot, va,
                                yaw_err, yaw_rate, vyaw, int_pos, pos_ref, vel_ref, err_pos))
                except ValueError:
                    pass

        # 2. Phân tích cú pháp chuỗi IMU cũ (Tương thích ngược)
        elif line.startswith("IMU:"):
            payload = line[4:]
            parts = payload.split(',')
            
            # Firmware STM32 gửi 8 thông số: targetAngle, pitch, ax, ay, az, gx, gy, gz
            if len(parts) == 8:
                try:
                    target_angle, pitch, ax, ay, az, gx, gy, gz = [float(x) for x in parts]
                    
                    err = pitch - target_angle
                    sys.stdout.write(f"\r[IMU] SP: {target_angle:>5.2f}° | θ: {pitch:>5.2f}° | Err: {err:>5.2f}° | "
                                     f"θ̇: {gy:>6.1f}°/s   ")
                    sys.stdout.flush()
                          
                    data_q.put(("IMU", time.time() - start_time, target_angle, pitch, ax, ay, az, gx, gy, gz))
                except ValueError:
                    pass

        # 3. Gói tin phản hồi ACK từ STM32
        elif line.startswith("ACK:"):
            status = line[4:].strip()
            print(f"\n[ACK] -> STM32 Phản hồi: {status}")

async def tx_worker(client, write_char):
    """Vòng lặp chạy ngầm trong BLE thread để lấy lệnh từ tx_queue và gửi đi"""
    while client.is_connected:
        if not tx_queue.empty():
            msg = tx_queue.get()
            payload = msg.encode('utf-8')
            chunk_size = 20  # Gửi chia nhỏ 20 bytes mỗi lần để không quá tải BLE
            try:
                for i in range(0, len(payload), chunk_size):
                    chunk = payload[i:i + chunk_size]
                    if "write-without-response" in write_char.properties:
                        await client.write_gatt_char(write_char, chunk, response=False)
                    else:
                        await client.write_gatt_char(write_char, chunk, response=True)
                    await asyncio.sleep(0.015)
                print(f"\n[TX -> STM32]: {repr(msg)}")
            except Exception as e:
                print(f"\n[TX LỖI]: {e}")
        await asyncio.sleep(0.05)

async def find_target_ble_device():
    print(f"[*] Đang tìm kiếm module BLE HC-05 (MAC: {TARGET_MAC})...")
    device = await BleakScanner.find_device_by_address(TARGET_MAC, timeout=3.0)
    if device:
        print(f"[+] ĐÃ TÌM THẤY HC-05 THEO ĐỊA CHỈ MAC: {device.name or 'HC-05'} [{device.address}]")
        return device

    print(f"[*] Đang quét sóng BLE xung quanh...")
    devices = await BleakScanner.discover(timeout=SCAN_TIMEOUT)
    for d in devices:
        if d.address.upper() == TARGET_MAC.upper():
            return d
    return None

async def find_uart_characteristics(client: BleakClient):
    """Tìm UUID cho luồng nhận (Notify) và luồng gửi (Write)"""
    notify_char = None
    write_char = None
    COMMON_UUIDS = [
        "0000ffe1-0000-1000-8000-00805f9b34fb",
        "0000ffe2-0000-1000-8000-00805f9b34fb",
    ]
    
    for service in client.services:
        for char in service.characteristics:
            uuid_str = str(char.uuid).lower()
            if uuid_str in COMMON_UUIDS:
                if "notify" in char.properties or "indicate" in char.properties:
                    notify_char = char
                if "write" in char.properties or "write-without-response" in char.properties:
                    write_char = char
                    
    # Fallback nếu không có UUID chuẩn
    if not notify_char or not write_char:
        for service in client.services:
            for char in service.characteristics:
                if not notify_char and ("notify" in char.properties or "indicate" in char.properties):
                    notify_char = char
                if not write_char and ("write" in char.properties or "write-without-response" in char.properties):
                    write_char = char
                    
    return notify_char, write_char

async def ble_main():
    while True:
        device = await find_target_ble_device()
        if not device:
            print("[!] Không tìm thấy thiết bị. Đang quét lại sau 3s...")
            await asyncio.sleep(3.0)
            continue

        print(f"\n[*] Đang thiết lập kết nối BLE tới HC-05 [{device.address}]...")
        try:
            async with BleakClient(device) as client:
                if not client.is_connected:
                    print("[!] Không thể kết nối tới HC-05. Đang thử lại...")
                    await asyncio.sleep(2.0)
                    continue

                print(f"[+] KẾT NỐI BLE THÀNH CÔNG VỚI HC-05 ({device.name or 'HC-05'})!\n")

                # Đợi một khoảng ngắn (300ms) để Windows nạp thông tin GATT
                await asyncio.sleep(0.3)

                notify_char, write_char = await find_uart_characteristics(client)
                if not notify_char or not write_char:
                    print("\n[!] LỖI: Không tìm thấy kênh UART Notify/Write phù hợp trên thiết bị.")
                    await asyncio.sleep(2.0)
                    continue

                if not client.is_connected:
                    print("[!] Thiết bị đã ngắt kết nối trước khi cấu hình Notify. Đang kết nối lại...")
                    continue

                try:
                    await client.start_notify(notify_char, notification_handler)
                except Exception as e:
                    print(f"[*] Kích hoạt Notify không thành công: {e}. Đang tái kết nối...")
                    await asyncio.sleep(1.0)
                    continue

                print("[+] Bắt đầu nhận dữ liệu IMU để vẽ đồ thị và sẵn sàng gửi LQR 7 trạng thái...")
                
                # Tạo tiến trình ngầm để chạy tx_worker (chuyên gửi dữ liệu đi)
                tx_task = asyncio.create_task(tx_worker(client, write_char))
                
                try:
                    while client.is_connected:
                        await asyncio.sleep(0.5)
                except asyncio.CancelledError:
                    break
                finally:
                    tx_task.cancel()
                    try:
                        await client.stop_notify(notify_char.uuid)
                    except Exception:
                        pass
                    print("[*] Đã ngắt kết nối BLE.")

        except Exception as e:
            print(f"\n[!] Kết nối BLE bị gián đoạn ({e}). Đang tự động kết nối lại sau 2s...")
            await asyncio.sleep(2.0)

def ble_thread_func():
    """Chạy vòng lặp Asyncio cho Bleak trong một luồng (thread) riêng"""
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    try:
        loop.run_until_complete(ble_main())
    except Exception as e:
        print(f"\nBLE Thread Error: {e}")

# ==================== HÀM TIỆN ÍCH TẠO THẺ SỐ HUD ==================== #
def create_hud_card(title: str, default_val: str, color_hex: str):
    """Tạo một widget thẻ số điện tử HUD gọn đẹp với tiêu đề và giá trị số"""
    card = QtWidgets.QFrame()
    card.setStyleSheet("""
        QFrame {
            background-color: #1E1E1E;
            border: 1px solid #37474F;
            border-radius: 6px;
            padding: 4px;
        }
    """)
    card_layout = QtWidgets.QVBoxLayout(card)
    card_layout.setContentsMargins(6, 6, 6, 6)
    card_layout.setSpacing(3)

    lbl_title = QtWidgets.QLabel(title)
    lbl_title.setStyleSheet("font-size: 11px; font-weight: bold; color: #90A4AE;")
    align_center = QtCore.Qt.AlignCenter if hasattr(QtCore.Qt, 'AlignCenter') else QtCore.Qt.AlignmentFlag.AlignCenter
    lbl_title.setAlignment(align_center)

    lbl_val = QtWidgets.QLabel(default_val)
    lbl_val.setStyleSheet(f"font-family: Consolas, monospace; font-size: 16px; font-weight: bold; color: {color_hex};")
    lbl_val.setAlignment(align_center)

    card_layout.addWidget(lbl_title)
    card_layout.addWidget(lbl_val)
    return card, lbl_val

# ==================== PYQTGRAPH GUI VỚI 2 TAB RIÊNG BIỆT ==================== #
class RealTimePlotter(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Robot Tự Cân Bằng STM32 - Telemetry Dashboard & Điều Khiển LQR 7 Trạng Thái (v2)")
        self.resize(1260, 890)
        
        # 1. Main Central Widget & Tabs
        central_widget = QtWidgets.QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QtWidgets.QVBoxLayout(central_widget)
        main_layout.setContentsMargins(6, 6, 6, 6)
        main_layout.setSpacing(6)

        self.tabs = QtWidgets.QTabWidget()
        self.tabs.setStyleSheet("""
            QTabWidget::pane {
                border: 1px solid #424242;
                background-color: #121212;
            }
            QTabBar::tab {
                background-color: #263238;
                color: #B0BEC5;
                font-size: 13px;
                font-weight: bold;
                padding: 9px 26px;
                margin-right: 4px;
                border-top-left-radius: 4px;
                border-top-right-radius: 4px;
            }
            QTabBar::tab:selected {
                background-color: #1565C0;
                color: #FFFFFF;
            }
            QTabBar::tab:hover:!selected {
                background-color: #37474F;
                color: #ECEFF1;
            }
        """)
        main_layout.addWidget(self.tabs)

        # Trạng thái ghi dữ liệu CSV
        self.is_recording = False
        self.csv_file = None
        self.csv_writer = None
        self.recorded_sample_count = 0
        self.current_csv_filename = ""

        # =========================================================================
        # TAB 1: 📊 GIÁM SÁT ĐÁP ỨNG THỜI GIAN THỰC (4 ĐỒ THỊ RIÊNG BIỆT)
        # =========================================================================
        self.tab_telemetry = QtWidgets.QWidget()
        layout_tab1 = QtWidgets.QVBoxLayout(self.tab_telemetry)
        layout_tab1.setContentsMargins(4, 4, 4, 4)

        self.graph_widget = pg.GraphicsLayoutWidget()
        layout_tab1.addWidget(self.graph_widget)
        pg.setConfigOptions(antialias=True)
        
        dash_style = QtCore.Qt.DashLine if hasattr(QtCore.Qt, 'DashLine') else QtCore.Qt.PenStyle.DashLine
        ref_pen = pg.mkPen(color='#555555', width=1.0, style=dash_style)
        zero_axis_pen = pg.mkPen(color='#90A4AE', width=1.4, style=dash_style)

        # ---- [1] Đồ thị 1: Góc nghiêng θ vs Setpoint (°) ----
        self.plot_pitch = self.graph_widget.addPlot(title="<b>[1] Góc nghiêng θ vs Setpoint (°) - Đáp ứng thăng bằng thân xe</b>")
        self.plot_pitch.showGrid(x=True, y=True, alpha=0.3)
        self.plot_pitch.setYRange(-25, 25)
        self.plot_pitch.addLegend(offset=(10, 10))
        
        self.plot_pitch.addItem(pg.InfiniteLine(pos=0, angle=0, pen=ref_pen))
        self.line_setpoint = pg.InfiniteLine(pos=0.0, angle=0, pen=pg.mkPen(color='#FF5252', width=2.0, style=dash_style))
        self.plot_pitch.addItem(self.line_setpoint)
        self.curve_pitch = self.plot_pitch.plot(pen=pg.mkPen(color='#FFD700', width=2.2), name="Góc θ (°)")

        self.graph_widget.nextRow()

        # ---- [2] Đồ thị 2: Trạng thái tịnh tiến: Vị trí x (m) & Vận tốc ẋ (m/s) ----
        self.plot_pos_vel = self.graph_widget.addPlot(title="<b>[2] Trạng thái tịnh tiến: Vị trí x (m) & Vận tốc ẋ (m/s)</b>")
        self.plot_pos_vel.showGrid(x=True, y=True, alpha=0.3)
        self.plot_pos_vel.setYRange(-1.5, 1.5)
        self.plot_pos_vel.addLegend(offset=(10, 10))
        
        # Đường thẳng x = 0 rõ ràng để tham chiếu chống trôi xe
        self.line_zero_x = pg.InfiniteLine(pos=0, angle=0, pen=zero_axis_pen)
        self.plot_pos_vel.addItem(self.line_zero_x)

        self.curve_x = self.plot_pos_vel.plot(pen=pg.mkPen(color='#00E5FF', width=2.0), name="Vị trí x (m)")
        self.curve_x_dot = self.plot_pos_vel.plot(pen=pg.mkPen(color='#E040FB', width=1.8), name="Vận tốc ẋ (m/s)")
        self.plot_pos_vel.setXLink(self.plot_pitch)

        self.graph_widget.nextRow()

        # ---- [3] Đồ thị 3: Tốc độ góc nghiêng θ̇ (°/s) ----
        self.plot_rate = self.graph_widget.addPlot(title="<b>[3] Tốc độ góc nghiêng θ̇ (°/s) - Kiểm tra dao động & Rung giật</b>")
        self.plot_rate.showGrid(x=True, y=True, alpha=0.3)
        self.plot_rate.setYRange(-150, 150)
        self.plot_rate.addLegend(offset=(10, 10))
        self.plot_rate.addItem(pg.InfiniteLine(pos=0, angle=0, pen=ref_pen))

        self.curve_theta_dot = self.plot_rate.plot(pen=pg.mkPen(color='#76FF03', width=1.8), name="Tốc độ góc θ̇ (°/s)")
        self.plot_rate.setXLink(self.plot_pitch)

        self.graph_widget.nextRow()

        # ---- [4] Đồ thị 4: Tín hiệu điều khiển: Điện áp cân bằng Va & Khóa hướng V_yaw (V) ----
        self.plot_voltage = self.graph_widget.addPlot(title="<b>[4] Tín hiệu điều khiển: Điện áp Va (V) & Điện áp khóa hướng V_yaw (V)</b>")
        self.plot_voltage.showGrid(x=True, y=True, alpha=0.3)
        self.plot_voltage.setYRange(-14, 14)
        self.plot_voltage.addLegend(offset=(10, 10))
        self.plot_voltage.setLabel('bottom', 'Thời gian', units='s')
        self.plot_voltage.addItem(pg.InfiniteLine(pos=0, angle=0, pen=ref_pen))

        # Vạch bão hòa điện áp nguồn ±12V
        sat_pen = pg.mkPen(color='#FF1744', width=1.2, style=dash_style)
        self.plot_voltage.addItem(pg.InfiniteLine(pos=12.0, angle=0, pen=sat_pen))
        self.plot_voltage.addItem(pg.InfiniteLine(pos=-12.0, angle=0, pen=sat_pen))

        self.curve_va = self.plot_voltage.plot(pen=pg.mkPen(color='#FF9100', width=2.0), name="Điện áp Va (V)")
        self.curve_vyaw = self.plot_voltage.plot(pen=pg.mkPen(color='#29B6F6', width=1.8), name="Khóa hướng V_yaw (V)")
        self.plot_voltage.setXLink(self.plot_pitch)

        self.tabs.addTab(self.tab_telemetry, "📊 GIÁM SÁT ĐÁP ỨNG THỜI GIAN THỰC")

        # =========================================================================
        # TAB 2: 🎮 BẢNG ĐIỀU KHIỂN & GHI LOG
        # =========================================================================
        self.tab_control = QtWidgets.QWidget()
        layout_tab2 = QtWidgets.QVBoxLayout(self.tab_control)
        layout_tab2.setContentsMargins(14, 14, 14, 14)
        layout_tab2.setSpacing(12)

        input_style = "font-size: 13px; font-weight: bold; padding: 5px; border: 1px solid #555; border-radius: 4px; background-color: #212121; color: #FFF;"
        trim_btn_style = "background-color: #37474F; color: white; font-weight: bold; font-size: 12px; padding: 6px 12px; border-radius: 4px;"

        # --- 1. KHỐI THẺ SỐ ĐIỆN TỬ HUD (CHUYỂN TỪ TAB 1 SANG) ---
        hud_group = QtWidgets.QGroupBox("📊 BẢNG THEO DÕI THÔNG SỐ THỜI GIAN THỰC (HUD)")
        hud_group.setStyleSheet("QGroupBox { font-size: 13px; font-weight: bold; color: #80D8FF; }")
        hud_vbox = QtWidgets.QVBoxLayout(hud_group)
        hud_vbox.setSpacing(6)

        hud_layout = QtWidgets.QHBoxLayout()
        hud_layout.setSpacing(8)

        card_sp, self.card_sp_val       = create_hud_card("SETPOINT (°)", "0.000°", "#64B5F6")
        card_pitch, self.card_pitch_val = create_hud_card("PITCH θ (°)", "0.00°", "#FFD54F")
        card_err, self.card_err_val     = create_hud_card("SAI SỐ Err (°)", "0.00°", "#81C784")
        card_x, self.card_x_val         = create_hud_card("VỊ TRÍ x (m)", "0.000 m", "#4DD0E1")
        card_vel, self.card_vel_val     = create_hud_card("VẬN TỐC ẋ (m/s)", "0.000 m/s", "#CE93D8")
        card_gyro, self.card_gyro_val   = create_hud_card("TỐC ĐỘ GÓC θ̇ (°/s)", "0.0 °/s", "#AEEA00")
        card_va, self.card_va_val       = create_hud_card("ĐIỆN ÁP Va (V)", "0.00 V", "#FFB74D")

        hud_layout.addWidget(card_sp)
        hud_layout.addWidget(card_pitch)
        hud_layout.addWidget(card_err)
        hud_layout.addWidget(card_x)
        hud_layout.addWidget(card_vel)
        hud_layout.addWidget(card_gyro)
        hud_layout.addWidget(card_va)
        hud_vbox.addLayout(hud_layout)

        # Hàng 2 HUD: Thông số kênh xoay ngang (Yaw) & trạng thái nội bộ LQI (int_pos, pos_ref, vel_ref, err_pos)
        hud_yaw_layout = QtWidgets.QHBoxLayout()
        hud_yaw_layout.setSpacing(8)

        card_yaw_err, self.card_yaw_err_val   = create_hud_card("YAW ERR δ (°)", "0.00°", "#4FC3F7")
        card_yaw_rate, self.card_yaw_rate_val = create_hud_card("YAW RATE δ̇ (°/s)", "0.0 °/s", "#80CBC4")
        card_vyaw, self.card_vyaw_val         = create_hud_card("ĐIỆN ÁP V_yaw (V)", "0.00 V", "#29B6F6")
        card_intp, self.card_intp_val         = create_hud_card("TÍCH PHÂN ∫x (m·s)", "0.0000", "#FFAB91")
        card_pref, self.card_pref_val         = create_hud_card("POS REF (m)", "0.000 m", "#FFE082")
        card_vref, self.card_vref_val         = create_hud_card("VEL REF (m/s)", "0.000 m/s", "#C5E1A5")
        card_errp, self.card_errp_val         = create_hud_card("ERR POS (m)", "0.0000 m", "#F48FB1")

        hud_yaw_layout.addWidget(card_yaw_err)
        hud_yaw_layout.addWidget(card_yaw_rate)
        hud_yaw_layout.addWidget(card_vyaw)
        hud_yaw_layout.addWidget(card_intp)
        hud_yaw_layout.addWidget(card_pref)
        hud_yaw_layout.addWidget(card_vref)
        hud_yaw_layout.addWidget(card_errp)
        hud_vbox.addLayout(hud_yaw_layout)

        layout_tab2.addWidget(hud_group)

        # --- 2. KHỐI THIẾT LẬP VECTOR 7 HỆ SỐ LQR (K1..K7) ---
        lqr_group = QtWidgets.QGroupBox("⚙️ CẤU HÌNH VECTOR 7 HỆ SỐ LQR v2 (K1..K5: Cân bằng dọc & Tích phân | K6..K7: Khóa hướng xoay Yaw)")
        lqr_group.setStyleSheet("QGroupBox { font-size: 13px; font-weight: bold; color: #FFD700; }")
        lqr_vbox = QtWidgets.QVBoxLayout(lqr_group)
        lqr_vbox.setSpacing(8)

        single_btn_style = (
            "background-color: #1565C0; color: white; font-weight: bold; "
            "font-size: 11px; padding: 4px 8px; border-radius: 3px;"
        )

        # Lưu lại giá trị K1..K7 đã gửi gần nhất để chỉ gửi các tham số có thay đổi
        self.last_sent_lqr = {
            1: -30.5711,
            2: -33.4328,
            3: -48.8178,
            4: -0.5627,
            5: -4.9989,
            6:  2.0670,
            7:  0.2360,
        }

        # Hàng 1: 4 hệ số kênh dọc đầu (K1, K2, K3, K4) kèm nút gửi đơn lẻ
        lqr_row1 = QtWidgets.QHBoxLayout()
        lqr_row1.setSpacing(6)

        lqr_row1.addWidget(QtWidgets.QLabel("<b>K1 (x):</b>"))
        self.input_lqr_k1 = QtWidgets.QLineEdit("-30.5711")
        self.input_lqr_k1.setFixedWidth(78)
        self.input_lqr_k1.setStyleSheet(input_style)
        lqr_row1.addWidget(self.input_lqr_k1)
        self.btn_send_k1 = QtWidgets.QPushButton("Gửi K1")
        self.btn_send_k1.setStyleSheet(single_btn_style)
        self.btn_send_k1.clicked.connect(lambda: self.send_single_lqr_parameter(1))
        lqr_row1.addWidget(self.btn_send_k1)

        lqr_row1.addSpacing(8)
        lqr_row1.addWidget(QtWidgets.QLabel("<b>K2 (ẋ):</b>"))
        self.input_lqr_k2 = QtWidgets.QLineEdit("-33.4328")
        self.input_lqr_k2.setFixedWidth(78)
        self.input_lqr_k2.setStyleSheet(input_style)
        lqr_row1.addWidget(self.input_lqr_k2)
        self.btn_send_k2 = QtWidgets.QPushButton("Gửi K2")
        self.btn_send_k2.setStyleSheet(single_btn_style)
        self.btn_send_k2.clicked.connect(lambda: self.send_single_lqr_parameter(2))
        lqr_row1.addWidget(self.btn_send_k2)

        lqr_row1.addSpacing(8)
        lqr_row1.addWidget(QtWidgets.QLabel("<b>K3 (θ):</b>"))
        self.input_lqr_k3 = QtWidgets.QLineEdit("-48.8178")
        self.input_lqr_k3.setFixedWidth(78)
        self.input_lqr_k3.setStyleSheet(input_style)
        lqr_row1.addWidget(self.input_lqr_k3)
        self.btn_send_k3 = QtWidgets.QPushButton("Gửi K3")
        self.btn_send_k3.setStyleSheet(single_btn_style)
        self.btn_send_k3.clicked.connect(lambda: self.send_single_lqr_parameter(3))
        lqr_row1.addWidget(self.btn_send_k3)

        lqr_row1.addSpacing(8)
        lqr_row1.addWidget(QtWidgets.QLabel("<b>K4 (θ̇):</b>"))
        self.input_lqr_k4 = QtWidgets.QLineEdit("-0.5627")
        self.input_lqr_k4.setFixedWidth(78)
        self.input_lqr_k4.setStyleSheet(input_style)
        lqr_row1.addWidget(self.input_lqr_k4)
        self.btn_send_k4 = QtWidgets.QPushButton("Gửi K4")
        self.btn_send_k4.setStyleSheet(single_btn_style)
        self.btn_send_k4.clicked.connect(lambda: self.send_single_lqr_parameter(4))
        lqr_row1.addWidget(self.btn_send_k4)

        lqr_row1.addStretch()
        lqr_vbox.addLayout(lqr_row1)

        # Hàng 2: K5 (Tích phân) + K6, K7 (Kênh xoay ngang Yaw) kèm nút gửi đơn lẻ & gửi thông minh
        lqr_row2 = QtWidgets.QHBoxLayout()
        lqr_row2.setSpacing(6)

        lqr_row2.addWidget(QtWidgets.QLabel("<b>K5 (∫x):</b>"))
        self.input_lqr_k5 = QtWidgets.QLineEdit("-4.9989")
        self.input_lqr_k5.setFixedWidth(78)
        self.input_lqr_k5.setStyleSheet(input_style)
        lqr_row2.addWidget(self.input_lqr_k5)
        self.btn_send_k5 = QtWidgets.QPushButton("Gửi K5")
        self.btn_send_k5.setStyleSheet(single_btn_style)
        self.btn_send_k5.clicked.connect(lambda: self.send_single_lqr_parameter(5))
        lqr_row2.addWidget(self.btn_send_k5)

        lqr_row2.addSpacing(8)
        lqr_row2.addWidget(QtWidgets.QLabel("<b>K6 (Yaw δ):</b>"))
        self.input_lqr_k6 = QtWidgets.QLineEdit("2.0670")
        self.input_lqr_k6.setFixedWidth(78)
        self.input_lqr_k6.setStyleSheet(input_style)
        lqr_row2.addWidget(self.input_lqr_k6)
        self.btn_send_k6 = QtWidgets.QPushButton("Gửi K6")
        self.btn_send_k6.setStyleSheet(single_btn_style)
        self.btn_send_k6.clicked.connect(lambda: self.send_single_lqr_parameter(6))
        lqr_row2.addWidget(self.btn_send_k6)

        lqr_row2.addSpacing(8)
        lqr_row2.addWidget(QtWidgets.QLabel("<b>K7 (Yaw δ̇):</b>"))
        self.input_lqr_k7 = QtWidgets.QLineEdit("0.2360")
        self.input_lqr_k7.setFixedWidth(78)
        self.input_lqr_k7.setStyleSheet(input_style)
        lqr_row2.addWidget(self.input_lqr_k7)
        self.btn_send_k7 = QtWidgets.QPushButton("Gửi K7")
        self.btn_send_k7.setStyleSheet(single_btn_style)
        self.btn_send_k7.clicked.connect(lambda: self.send_single_lqr_parameter(7))
        lqr_row2.addWidget(self.btn_send_k7)

        lqr_row2.addStretch()

        self.btn_send_lqr = QtWidgets.QPushButton("GỬI K ĐÃ ĐỔI")
        self.btn_send_lqr.setToolTip("Chỉ gửi những hệ số K có giá trị thay đổi so với lần gửi trước")
        self.btn_send_lqr.setStyleSheet("background-color: #2E7D32; color: white; font-weight: bold; padding: 6px 14px; border-radius: 4px;")
        self.btn_send_lqr.clicked.connect(self.send_lqr_parameters)
        lqr_row2.addWidget(self.btn_send_lqr)

        self.btn_send_all_lqr = QtWidgets.QPushButton("GỬI TẤT CẢ (7 K)")
        self.btn_send_all_lqr.setToolTip("Gửi toàn bộ cả 7 hệ số K1..K7 xuống STM32")
        self.btn_send_all_lqr.setStyleSheet("background-color: #00695C; color: white; font-weight: bold; padding: 6px 12px; border-radius: 4px;")
        self.btn_send_all_lqr.clicked.connect(lambda: self.send_lqr_parameters(force_all=True))
        lqr_row2.addWidget(self.btn_send_all_lqr)

        self.btn_reset_lqr = QtWidgets.QPushButton("MẶC ĐỊNH")
        self.btn_reset_lqr.setStyleSheet("background-color: #455A64; color: white; font-weight: bold; padding: 6px 12px; border-radius: 4px;")
        self.btn_reset_lqr.clicked.connect(self.reset_default_lqr)
        lqr_row2.addWidget(self.btn_reset_lqr)

        lqr_vbox.addLayout(lqr_row2)
        layout_tab2.addWidget(lqr_group)

        # --- 3. KHỐI CÂN BẰNG TĨNH (θ_offset) & VI CHỈNH NHANH (TRIM) ---
        sp_group = QtWidgets.QGroupBox("⚖️ ĐIỂM CÂN BẰNG TĨNH (θ_offset) & VI CHỈNH NHANH (TRIM)")
        sp_group.setStyleSheet("QGroupBox { font-size: 13px; font-weight: bold; color: #A5D6A7; }")
        sp_layout = QtWidgets.QHBoxLayout(sp_group)
        sp_layout.setSpacing(10)

        sp_layout.addWidget(QtWidgets.QLabel("<b>Góc cân bằng (°):</b>"))
        self.input_setpoint = QtWidgets.QLineEdit("0.000")
        self.input_setpoint.setFixedWidth(85)
        self.input_setpoint.setStyleSheet(input_style)
        sp_layout.addWidget(self.input_setpoint)

        self.btn_trim_minus_fine = QtWidgets.QPushButton("-0.02°")
        self.btn_trim_minus_fine.setStyleSheet(trim_btn_style)
        self.btn_trim_minus_fine.clicked.connect(lambda: self.trim_setpoint(-0.02))
        sp_layout.addWidget(self.btn_trim_minus_fine)

        self.btn_trim_plus_fine = QtWidgets.QPushButton("+0.02°")
        self.btn_trim_plus_fine.setStyleSheet(trim_btn_style)
        self.btn_trim_plus_fine.clicked.connect(lambda: self.trim_setpoint(+0.02))
        sp_layout.addWidget(self.btn_trim_plus_fine)

        self.btn_trim_minus = QtWidgets.QPushButton("-0.10°")
        self.btn_trim_minus.setStyleSheet(trim_btn_style)
        self.btn_trim_minus.clicked.connect(lambda: self.trim_setpoint(-0.10))
        sp_layout.addWidget(self.btn_trim_minus)

        self.btn_trim_plus = QtWidgets.QPushButton("+0.10°")
        self.btn_trim_plus.setStyleSheet(trim_btn_style)
        self.btn_trim_plus.clicked.connect(lambda: self.trim_setpoint(+0.10))
        sp_layout.addWidget(self.btn_trim_plus)

        self.btn_send_sp = QtWidgets.QPushButton("GỬI SETPOINT")
        self.btn_send_sp.setStyleSheet("background-color: #1565C0; color: white; font-weight: bold; padding: 6px 18px; border-radius: 4px;")
        self.btn_send_sp.clicked.connect(self.send_setpoint)
        sp_layout.addWidget(self.btn_send_sp)

        layout_tab2.addWidget(sp_group)

        # Hỗ trợ bấm phím Enter trong ô nhập K nào thì gửi ngay đúng hệ số K đó
        self.input_lqr_k1.returnPressed.connect(lambda: self.send_single_lqr_parameter(1))
        self.input_lqr_k2.returnPressed.connect(lambda: self.send_single_lqr_parameter(2))
        self.input_lqr_k3.returnPressed.connect(lambda: self.send_single_lqr_parameter(3))
        self.input_lqr_k4.returnPressed.connect(lambda: self.send_single_lqr_parameter(4))
        self.input_lqr_k5.returnPressed.connect(lambda: self.send_single_lqr_parameter(5))
        self.input_lqr_k6.returnPressed.connect(lambda: self.send_single_lqr_parameter(6))
        self.input_lqr_k7.returnPressed.connect(lambda: self.send_single_lqr_parameter(7))
        self.input_setpoint.returnPressed.connect(self.btn_send_sp.click)

        # --- 4. KHỐI GHI DỮ LIỆU LOG (.CSV) & ĐIỀU KHIỂN HƯỚNG ---
        lower_layout = QtWidgets.QHBoxLayout()
        lower_layout.setSpacing(12)

        # Cụm Ghi Log CSV
        csv_group = QtWidgets.QGroupBox("💾 GHI NHẬN DỮ LIỆU ĐÁP ỨNG (.CSV) CHO MATLAB")
        csv_group.setStyleSheet("QGroupBox { font-size: 13px; font-weight: bold; color: #FF8A80; }")
        csv_layout = QtWidgets.QVBoxLayout(csv_group)
        csv_layout.setSpacing(8)

        csv_btn_layout = QtWidgets.QHBoxLayout()
        self.btn_toggle_record = QtWidgets.QPushButton("● BẮT ĐẦU GHI (REC)")
        self.btn_toggle_record.setStyleSheet("background-color: #C62828; color: white; font-weight: bold; padding: 6px 16px; border-radius: 4px;")
        self.btn_toggle_record.clicked.connect(self.toggle_recording)
        csv_btn_layout.addWidget(self.btn_toggle_record)

        self.btn_open_csv_dir = QtWidgets.QPushButton("MỞ THƯ MỤC CSV")
        self.btn_open_csv_dir.setStyleSheet("background-color: #455A64; color: white; font-weight: bold; padding: 6px 14px; border-radius: 4px;")
        self.btn_open_csv_dir.clicked.connect(self.open_csv_directory)
        csv_btn_layout.addWidget(self.btn_open_csv_dir)
        csv_layout.addLayout(csv_btn_layout)

        self.lbl_record_status = QtWidgets.QLabel("Trạng thái: Chưa ghi | File: --")
        self.lbl_record_status.setStyleSheet("font-size: 12px; color: #B0BEC5; padding: 2px;")
        csv_layout.addWidget(self.lbl_record_status)
        lower_layout.addWidget(csv_group, stretch=3)

        # Cụm Điều Khiển Tốc Độ & Góc Xoay (Frame J:<vel>,<turn>)
        nav_group = QtWidgets.QGroupBox("🕹️ ĐIỀU KHIỂN DI CHUYỂN & QUAY (FRAME J:vel,turn)")
        nav_group.setStyleSheet("QGroupBox { font-size: 13px; font-weight: bold; color: #B388FF; }")
        nav_vbox = QtWidgets.QVBoxLayout(nav_group)
        nav_vbox.setSpacing(8)

        # Hàng nhập trực tiếp % Tốc độ (vel) và % Góc xoay (turn) trong [-100, 100]
        joy_input_row = QtWidgets.QHBoxLayout()
        joy_input_row.setSpacing(6)

        joy_input_row.addWidget(QtWidgets.QLabel("<b>Tốc độ (%):</b>"))
        self.input_joy_vel = QtWidgets.QLineEdit("0")
        self.input_joy_vel.setFixedWidth(64)
        self.input_joy_vel.setPlaceholderText("-100..100")
        self.input_joy_vel.setToolTip("Phần trăm tốc độ tiến/lùi trong khoảng [-100, 100] (+ tiến, - lùi)")
        self.input_joy_vel.setStyleSheet(input_style)
        self.input_joy_vel.returnPressed.connect(self.send_joystick_from_inputs)
        joy_input_row.addWidget(self.input_joy_vel)

        joy_input_row.addSpacing(6)
        joy_input_row.addWidget(QtWidgets.QLabel("<b>Góc xoay (%):</b>"))
        self.input_joy_turn = QtWidgets.QLineEdit("0")
        self.input_joy_turn.setFixedWidth(64)
        self.input_joy_turn.setPlaceholderText("-100..100")
        self.input_joy_turn.setToolTip("Phần trăm góc xoay trái/phải trong khoảng [-100, 100] (- trái, + phải)")
        self.input_joy_turn.setStyleSheet(input_style)
        self.input_joy_turn.returnPressed.connect(self.send_joystick_from_inputs)
        joy_input_row.addWidget(self.input_joy_turn)

        self.btn_send_joy = QtWidgets.QPushButton("GỬI LỆNH")
        self.btn_send_joy.setStyleSheet("background-color: #2E7D32; color: white; font-weight: bold; font-size: 12px; padding: 6px 12px; border-radius: 4px;")
        self.btn_send_joy.clicked.connect(self.send_joystick_from_inputs)
        joy_input_row.addWidget(self.btn_send_joy)

        nav_vbox.addLayout(joy_input_row)

        # Hàng nút nhanh D-Pad (gửi trực tiếp frame J:vel,turn)
        nav_layout = QtWidgets.QGridLayout()
        nav_layout.setSpacing(6)

        nav_btn_style = "background-color: #263238; color: #ECEFF1; font-weight: bold; font-size: 12px; padding: 5px 10px; border: 1px solid #455A64; border-radius: 4px;"

        btn_fwd = QtWidgets.QPushButton("▲ TIẾN (W)")
        btn_fwd.setStyleSheet(nav_btn_style)
        btn_fwd.clicked.connect(lambda: self.send_joystick_command(100, 0))
        nav_layout.addWidget(btn_fwd, 0, 1)

        btn_left = QtWidgets.QPushButton("◀ TRÁI (A)")
        btn_left.setStyleSheet(nav_btn_style)
        btn_left.clicked.connect(lambda: self.send_joystick_command(0, -100))
        nav_layout.addWidget(btn_left, 1, 0)

        btn_stop = QtWidgets.QPushButton("■ DỪNG (Space)")
        btn_stop.setStyleSheet("background-color: #B71C1C; color: white; font-weight: bold; font-size: 12px; padding: 5px 12px; border-radius: 4px;")
        btn_stop.clicked.connect(lambda: self.send_joystick_command(0, 0))
        nav_layout.addWidget(btn_stop, 1, 1)

        btn_right = QtWidgets.QPushButton("▶ PHẢI (D)")
        btn_right.setStyleSheet(nav_btn_style)
        btn_right.clicked.connect(lambda: self.send_joystick_command(0, 100))
        nav_layout.addWidget(btn_right, 1, 2)

        btn_back = QtWidgets.QPushButton("▼ LÙI (S)")
        btn_back.setStyleSheet(nav_btn_style)
        btn_back.clicked.connect(lambda: self.send_joystick_command(-100, 0))
        nav_layout.addWidget(btn_back, 2, 1)

        nav_vbox.addLayout(nav_layout)

        self.lbl_motion_state = QtWidgets.QLabel("Trạng thái: ■ ĐỨNG YÊN (J:0,0)")
        self.lbl_motion_state.setStyleSheet("font-size: 12px; font-weight: bold; color: #EF9A9A; padding-top: 2px;")
        align_center = QtCore.Qt.AlignCenter if hasattr(QtCore.Qt, 'AlignCenter') else QtCore.Qt.AlignmentFlag.AlignCenter
        self.lbl_motion_state.setAlignment(align_center)
        nav_vbox.addWidget(self.lbl_motion_state)

        lower_layout.addWidget(nav_group, stretch=2)
        layout_tab2.addLayout(lower_layout)

        # Khoảng đệm phía dưới để giao diện cân đối
        layout_tab2.addStretch()

        self.tabs.addTab(self.tab_control, "🎮 BẢNG ĐIỀU KHIỂN & GHI LOG")

        # ---- Thiết lập QTimer cập nhật đồ thị ----
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.update_plots)
        self.timer.start(20)

    def reset_default_lqr(self):
        """Khôi phục các giá trị 7 tham số LQR v2 chuẩn ban đầu"""
        self.input_lqr_k1.setText("-30.5711")
        self.input_lqr_k2.setText("-33.4328")
        self.input_lqr_k3.setText("-48.8178")
        self.input_lqr_k4.setText("-0.5627")
        self.input_lqr_k5.setText("-4.9989")
        self.input_lqr_k6.setText("2.0670")
        self.input_lqr_k7.setText("0.2360")
        print("\n[GUI] Đã khôi phục 7 giá trị LQR v2 mặc định.")

    def send_joystick_command(self, vel_pct: int, turn_pct: int):
        """Gửi lệnh tốc độ & góc xoay xuống STM32 bằng frame 'J:<vel>,<turn>\\r\\n' (giữ liên tục đến khi DỪNG)"""
        vel_pct = max(-100, min(100, int(vel_pct)))
        turn_pct = max(-100, min(100, int(turn_pct)))

        frame = f"J:{vel_pct},{turn_pct}\r\n"
        tx_queue.put(frame)
        print(f"\n[GUI] Đã gửi lệnh điều khiển: {repr(frame)}")

        # Đồng bộ lại ô nhập để người dùng thấy rõ giá trị đang gửi
        if hasattr(self, "input_joy_vel"):
            self.input_joy_vel.setText(str(vel_pct))
        if hasattr(self, "input_joy_turn"):
            self.input_joy_turn.setText(str(turn_pct))

        if hasattr(self, "lbl_motion_state"):
            if vel_pct == 0 and turn_pct == 0:
                text, color = "Trạng thái: ■ ĐỨNG YÊN (J:0,0)", "#EF9A9A"
            else:
                text = f"Đang giữ: J:{vel_pct},{turn_pct}  (Tốc độ: {vel_pct:+d}%, Xoay: {turn_pct:+d}%)"
                color = "#64B5F6" if vel_pct >= 0 else "#FFB74D"
                if vel_pct == 0:
                    color = "#4DB6AC"
            self.lbl_motion_state.setText(text)
            self.lbl_motion_state.setStyleSheet(f"font-size: 12px; font-weight: bold; color: {color}; padding-top: 2px;")

    def send_joystick_from_inputs(self):
        """Đọc % tốc độ và % góc xoay từ 2 ô nhập và gửi xuống STM32 qua frame J:<vel>,<turn>\\r\\n"""
        try:
            vel_pct = int(round(float(self.input_joy_vel.text().strip())))
            turn_pct = int(round(float(self.input_joy_turn.text().strip())))
        except ValueError:
            QtWidgets.QMessageBox.warning(
                self, "Lỗi định dạng",
                "Vui lòng nhập % tốc độ và % góc xoay dưới dạng số nguyên trong khoảng [-100, 100]!"
            )
            return

        if not (-100 <= vel_pct <= 100) or not (-100 <= turn_pct <= 100):
            QtWidgets.QMessageBox.warning(
                self, "Vượt giới hạn",
                "Giá trị % tốc độ và % góc xoay phải nằm trong khoảng [-100, 100]!"
            )
            return

        self.send_joystick_command(vel_pct, turn_pct)

    def keyPressEvent(self, event):
        """Hỗ trợ phím tắt điều khiển robot (W, S, A, D / Phím mũi tên / Space) - gửi J:vel,turn và giữ đến khi Space"""
        if event.isAutoRepeat():
            return
        if isinstance(self.focusWidget(), QtWidgets.QLineEdit):
            super().keyPressEvent(event)
            return

        key = event.key()
        key_w = QtCore.Qt.Key_W if hasattr(QtCore.Qt, 'Key_W') else QtCore.Qt.Key.Key_W
        key_s = QtCore.Qt.Key_S if hasattr(QtCore.Qt, 'Key_S') else QtCore.Qt.Key.Key_S
        key_a = QtCore.Qt.Key_A if hasattr(QtCore.Qt, 'Key_A') else QtCore.Qt.Key.Key_A
        key_d = QtCore.Qt.Key_D if hasattr(QtCore.Qt, 'Key_D') else QtCore.Qt.Key.Key_D
        key_up = QtCore.Qt.Key_Up if hasattr(QtCore.Qt, 'Key_Up') else QtCore.Qt.Key.Key_Up
        key_down = QtCore.Qt.Key_Down if hasattr(QtCore.Qt, 'Key_Down') else QtCore.Qt.Key.Key_Down
        key_left = QtCore.Qt.Key_Left if hasattr(QtCore.Qt, 'Key_Left') else QtCore.Qt.Key.Key_Left
        key_right = QtCore.Qt.Key_Right if hasattr(QtCore.Qt, 'Key_Right') else QtCore.Qt.Key.Key_Right
        key_space = QtCore.Qt.Key_Space if hasattr(QtCore.Qt, 'Key_Space') else QtCore.Qt.Key.Key_Space

        if key in (key_w, key_up):
            self.send_joystick_command(100, 0)
        elif key in (key_s, key_down):
            self.send_joystick_command(-100, 0)
        elif key in (key_a, key_left):
            self.send_joystick_command(0, -100)
        elif key in (key_d, key_right):
            self.send_joystick_command(0, 100)
        elif key == key_space:
            self.send_joystick_command(0, 0)
        else:
            super().keyPressEvent(event)
        
    def get_lqr_input_map(self):
        """Trả về dict ánh xạ chỉ số 1..7 tới từng ô QLineEdit tương ứng"""
        return {
            1: self.input_lqr_k1,
            2: self.input_lqr_k2,
            3: self.input_lqr_k3,
            4: self.input_lqr_k4,
            5: self.input_lqr_k5,
            6: self.input_lqr_k6,
            7: self.input_lqr_k7,
        }

    def send_single_lqr_parameter(self, index: int):
        """Gửi duy nhất 1 tham số K_index (K1..K7) xuống STM32"""
        input_map = self.get_lqr_input_map()
        line_edit = input_map.get(index)
        if line_edit is None:
            return

        try:
            val = float(line_edit.text())
            frame = f"LQR:K{index}={val:.4f}\r\n"
            tx_queue.put(frame)
            self.last_sent_lqr[index] = val
            print(f"\n[GUI] Đã gửi đơn lẻ tham số K{index} xuống STM32: {repr(frame)}")
        except ValueError:
            QtWidgets.QMessageBox.warning(
                self, "Lỗi định dạng",
                f"Vui lòng nhập K{index} dưới dạng số thực hợp lệ (ví dụ: -29.2797)!"
            )

    def send_lqr_parameters(self, force_all: bool = False):
        """Chỉ gửi những thông số K (trong K1..K7) có sự thay đổi so với lần gửi trước (hoặc gửi cả 7 nếu force_all=True)"""
        input_map = self.get_lqr_input_map()
        try:
            current_vals = {idx: float(widget.text()) for idx, widget in input_map.items()}
        except ValueError:
            QtWidgets.QMessageBox.warning(
                self, "Lỗi định dạng",
                "Vui lòng nhập K1..K7 dưới dạng số thực hợp lệ (ví dụ: -29.2797)!"
            )
            return

        changed_frames = []
        for idx, val in current_vals.items():
            prev_val = self.last_sent_lqr.get(idx)
            if force_all or (prev_val is None) or (abs(val - prev_val) > 1e-6):
                frame = f"LQR:K{idx}={val:.4f}\r\n"
                changed_frames.append((idx, val, frame))

        if not changed_frames:
            print("\n[GUI] Không có hệ số K nào thay đổi so với lần gửi trước (Bỏ qua truyền BLE).")
            return

        mode_str = "TẤT CẢ 7" if force_all else f"{len(changed_frames)} HỆ SỐ ĐÃ THAY ĐỔI"
        print(f"\n[GUI] Đã đưa {mode_str} lệnh LQR v2 vào hàng đợi gửi xuống STM32:")
        for idx, val, frame in changed_frames:
            tx_queue.put(frame)
            self.last_sent_lqr[idx] = val
            print(f"      -> {repr(frame)}")

    def trim_setpoint(self, delta):
        """Vi chỉnh góc cân bằng tĩnh theta_offset theo bước delta và gửi ngay"""
        try:
            current_val = float(self.input_setpoint.text())
            new_val = current_val + delta
            if -10.0 <= new_val <= 10.0:
                self.input_setpoint.setText(f"{new_val:.3f}")
                self.send_setpoint()
            else:
                QtWidgets.QMessageBox.warning(
                    self, "Vượt ngưỡng",
                    "Setpoint góc cân bằng tĩnh phải nằm trong khoảng [-10.0°, +10.0°]!"
                )
        except ValueError:
            pass

    def send_setpoint(self):
        """Gửi giá trị Setpoint (góc cân bằng tĩnh theta_offset) mới xuống STM32"""
        try:
            sp = float(self.input_setpoint.text())

            # Giới hạn hợp lệ: [-10.0°, +10.0°] để bảo vệ firmware
            if not (-10.0 <= sp <= 10.0):
                raise ValueError("Out of range")

            frame = f"SET:{sp:.3f}\r\n"
            tx_queue.put(frame)
            print(f"\n[GUI] Đã gửi Setpoint (cân bằng tĩnh) mới: {repr(frame)}")

        except ValueError:
            QtWidgets.QMessageBox.warning(
                self, "Lỗi Setpoint",
                "Setpoint phải là số thực trong khoảng [-10.0, +10.0]° (ví dụ: 0.000)"
            )

    def toggle_recording(self):
        """Bật / Tắt chế độ ghi dữ liệu góc Pitch và IMU ra file CSV"""
        if not self.is_recording:
            # Bắt đầu ghi
            try:
                os.makedirs(LOGS_DIR, exist_ok=True)
                timestamp_str = datetime.now().strftime("%Y%m%d_%H%M%S")
                self.current_csv_filename = f"pitch_log_{timestamp_str}.csv"
                full_path = os.path.join(LOGS_DIR, self.current_csv_filename)
                
                self.csv_file = open(full_path, mode='w', newline='', encoding='utf-8')
                self.csv_writer = csv.writer(self.csv_file)
                # Header chuẩn 8 cột gốc + 3 cột Yaw + 4 cột phân tích LQI (int_pos, pos_ref, vel_ref, err_pos)
                self.csv_writer.writerow([
                    "Timestamp_s",
                    "Setpoint_deg",
                    "x_m",
                    "x_dot_m_s",
                    "theta_deg",
                    "theta_dot_dps",
                    "Va_V",
                    "Error_deg",
                    "Yaw_Err_deg",
                    "Yaw_Rate_dps",
                    "V_yaw_V",
                    "int_pos_ms",
                    "pos_ref_m",
                    "vel_ref_m_s",
                    "err_pos_m"
                ])
                self.csv_file.flush()
                self.recorded_sample_count = 0
                self.is_recording = True
                
                self.btn_toggle_record.setText("■ DỪNG GHI (STOP)")
                self.btn_toggle_record.setStyleSheet(
                    "background-color: #B71C1C; color: #FFF; font-weight: bold; "
                    "padding: 5px 12px; border-radius: 3px; border: 2px solid #FF8A80;"
                )
                self.lbl_record_status.setText(f"● Đang ghi: 0 mẫu | File: {self.current_csv_filename}")
                self.lbl_record_status.setStyleSheet("font-size: 12px; color: #FF8A80; font-weight: bold; padding: 2px;")
                print(f"\n[CSV LOG] Bắt đầu ghi dữ liệu vào: {full_path}")
            except Exception as e:
                QtWidgets.QMessageBox.critical(self, "Lỗi tạo file CSV", f"Không thể tạo file log:\n{e}")
        else:
            # Dừng ghi
            self.stop_recording()

    def stop_recording(self):
        """Dừng ghi, đóng an toàn file CSV và hiển thị tổng số mẫu"""
        if self.is_recording:
            self.is_recording = False
            if self.csv_file:
                try:
                    self.csv_file.flush()
                    self.csv_file.close()
                except Exception:
                    pass
                self.csv_file = None
                self.csv_writer = None

            self.btn_toggle_record.setText("● BẮT ĐẦU GHI (REC)")
            self.btn_toggle_record.setStyleSheet(
                "background-color: #C62828; color: white; font-weight: bold; "
                "padding: 5px 12px; border-radius: 3px;"
            )
            self.lbl_record_status.setText(
                f"Đã lưu: {self.recorded_sample_count} mẫu | File: {self.current_csv_filename}"
            )
            self.lbl_record_status.setStyleSheet("font-size: 12px; color: #A5D6A7; font-weight: bold; padding: 2px;")
            print(f"\n[CSV LOG] Đã hoàn tất và lưu file: {self.current_csv_filename} ({self.recorded_sample_count} mẫu)")

    def open_csv_directory(self):
        """Mở thư mục chứa file log CSV trên Windows File Explorer"""
        os.makedirs(LOGS_DIR, exist_ok=True)
        try:
            if sys.platform == 'win32':
                os.startfile(LOGS_DIR)
            elif sys.platform == 'darwin':
                import subprocess
                subprocess.Popen(['open', LOGS_DIR])
            else:
                import subprocess
                subprocess.Popen(['xdg-open', LOGS_DIR])
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "Lỗi mở thư mục", f"Không thể mở thư mục:\n{e}")

    def closeEvent(self, event):
        """Đảm bảo đóng file an toàn khi người dùng thoát GUI"""
        if self.is_recording:
            self.stop_recording()
        event.accept()

    def update_plots(self):
        """Cập nhật dữ liệu đồ thị"""
        has_new_data = False
        
        while not data_q.empty():
            has_new_data = True
            item = data_q.get()

            # 1. Nhận Frame Response (13 trường: kênh dọc + Yaw + int_pos, pos_ref, vel_ref, err_pos)
            if item[0] == "RESP":
                _, t, sp, x_val, v_val, th, th_dot, va_val, y_err, y_rate, vyaw_val, intp_val, pref_val, vref_val, errp_val = item
                times.append(t)
                setpoint_data.append(sp)
                theta_data.append(th)
                x_data.append(x_val)
                x_dot_data.append(v_val)
                theta_dot_data.append(th_dot)
                va_data.append(va_val)
                yaw_err_data.append(y_err)
                yaw_rate_data.append(y_rate)
                vyaw_data.append(vyaw_val)
                int_pos_data.append(intp_val)
                pos_ref_data.append(pref_val)
                vel_ref_data.append(vref_val)
                err_pos_data.append(errp_val)

                # Ghi dữ liệu vào file CSV
                if self.is_recording and self.csv_writer:
                    err = th - sp
                    self.csv_writer.writerow([
                        f"{t:.4f}",
                        f"{sp:.3f}",
                        f"{x_val:.4f}",
                        f"{v_val:.4f}",
                        f"{th:.3f}",
                        f"{th_dot:.3f}",
                        f"{va_val:.3f}",
                        f"{err:.3f}",
                        f"{y_err:.2f}",
                        f"{y_rate:.2f}",
                        f"{vyaw_val:.3f}",
                        f"{intp_val:.4f}",
                        f"{pref_val:.4f}",
                        f"{vref_val:.4f}",
                        f"{errp_val:.4f}"
                    ])
                    self.recorded_sample_count += 1
                    if self.recorded_sample_count % 20 == 0 and self.csv_file:
                        self.csv_file.flush()

            # 2. Nhận Frame IMU cũ (Tương thích ngược)
            elif item[0] == "IMU":
                _, t, target_angle, pitch, ax, ay, az, gx, gy, gz = item
                times.append(t)
                setpoint_data.append(target_angle)
                theta_data.append(pitch)
                x_data.append(0.0)
                x_dot_data.append(0.0)
                theta_dot_data.append(gy)
                va_data.append(0.0)
                yaw_err_data.append(0.0)
                yaw_rate_data.append(0.0)
                vyaw_data.append(0.0)
                int_pos_data.append(0.0)
                pos_ref_data.append(0.0)
                vel_ref_data.append(0.0)
                err_pos_data.append(0.0)

                if self.is_recording and self.csv_writer:
                    err = pitch - target_angle
                    self.csv_writer.writerow([
                        f"{t:.4f}",
                        f"{target_angle:.3f}",
                        "0.0000",
                        "0.0000",
                        f"{pitch:.3f}",
                        f"{gy:.3f}",
                        "0.000",
                        f"{err:.3f}",
                        "0.00",
                        "0.00",
                        "0.000",
                        "0.0000",
                        "0.0000",
                        "0.0000",
                        "0.0000"
                    ])
                    self.recorded_sample_count += 1
                    if self.recorded_sample_count % 20 == 0 and self.csv_file:
                        self.csv_file.flush()
            
        if has_new_data and len(times) > 0:
            t_list = list(times)

            # 1. Cập nhật đồ thị góc nghiêng theta & Setpoint
            self.curve_pitch.setData(t_list, list(theta_data))
            latest_theta = theta_data[-1]
            latest_sp = setpoint_data[-1]
            self.line_setpoint.setPos(latest_sp)

            # 2. Cập nhật đồ thị trạng thái tịnh tiến (Vị trí x và Vận tốc x_dot)
            self.curve_x.setData(t_list, list(x_data))
            self.curve_x_dot.setData(t_list, list(x_dot_data))

            # 3. Cập nhật đồ thị tốc độ góc theta_dot và điện áp động cơ Va / V_yaw
            self.curve_theta_dot.setData(t_list, list(theta_dot_data))
            self.curve_va.setData(t_list, list(va_data))
            self.curve_vyaw.setData(t_list, list(vyaw_data))

            # 4. Tự động cuộn trục thời gian X theo thời gian thực (Cửa sổ 8 giây gần nhất)
            x_max = t_list[-1]
            x_window = 8.0
            if x_max > x_window:
                self.plot_pitch.setXRange(x_max - x_window, x_max, padding=0.01)
            else:
                self.plot_pitch.setXRange(0.0, x_window, padding=0.01)

            # 5. Cập nhật các thẻ số điện tử HUD trên Tab 2
            err = latest_theta - latest_sp
            latest_x = x_data[-1]
            latest_vel = x_dot_data[-1]
            latest_rate = theta_dot_data[-1]
            latest_va = va_data[-1]

            self.card_sp_val.setText(f"{latest_sp:>6.3f}°")
            self.card_pitch_val.setText(f"{latest_theta:>6.2f}°")
            self.card_err_val.setText(f"{err:>+6.2f}°")

            # Đổi màu động cho sai số góc: Xanh khi cân bằng chuẩn, Cam khi lệch nhẹ, Đỏ khi lệch lớn
            if abs(err) <= 0.4:
                self.card_err_val.setStyleSheet("font-family: Consolas, monospace; font-size: 16px; font-weight: bold; color: #81C784;")
            elif abs(err) <= 1.2:
                self.card_err_val.setStyleSheet("font-family: Consolas, monospace; font-size: 16px; font-weight: bold; color: #FFB74D;")
            else:
                self.card_err_val.setStyleSheet("font-family: Consolas, monospace; font-size: 16px; font-weight: bold; color: #EF5350;")

            self.card_x_val.setText(f"{latest_x:>+6.3f} m")
            self.card_vel_val.setText(f"{latest_vel:>+6.3f} m/s")
            self.card_gyro_val.setText(f"{latest_rate:>+6.1f} °/s")
            self.card_va_val.setText(f"{latest_va:>+6.2f} V")

            # Cập nhật hàng HUD kênh Yaw & trạng thái nội bộ LQI
            self.card_yaw_err_val.setText(f"{yaw_err_data[-1]:>+6.2f}°")
            self.card_yaw_rate_val.setText(f"{yaw_rate_data[-1]:>+6.1f} °/s")
            self.card_vyaw_val.setText(f"{vyaw_data[-1]:>+6.2f} V")
            self.card_intp_val.setText(f"{int_pos_data[-1]:>+7.4f}")
            self.card_pref_val.setText(f"{pos_ref_data[-1]:>+6.3f} m")
            self.card_vref_val.setText(f"{vel_ref_data[-1]:>+6.3f} m/s")
            self.card_errp_val.setText(f"{err_pos_data[-1]:>+7.4f} m")

            # 6. Cập nhật số lượng mẫu đã ghi trên nhãn trạng thái REC
            if self.is_recording:
                self.lbl_record_status.setText(
                    f"● Đang ghi: {self.recorded_sample_count} mẫu | File: {self.current_csv_filename}"
                )

def main():
    print("================================================================")
    print("   MPU6050 REAL-TIME TELEMETRY & 7-STATE LQR v2 TUNING")
    print("================================================================")
    
    # 1. Khởi động luồng chạy BLE độc lập để không cản trở GUI
    ble_thread = threading.Thread(target=ble_thread_func, daemon=True)
    ble_thread.start()

    # 2. Khởi chạy GUI
    app = QtWidgets.QApplication(sys.argv)
    
    # Ép style cho app đẹp hơn nếu cần
    app.setStyle("Fusion")
    
    plotter = RealTimePlotter()
    plotter.show()
    
    sys.exit(app.exec())

if __name__ == "__main__":
    main()
