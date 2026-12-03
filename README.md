# STM32F401CCU6 Bare-Metal & FreeRTOS Development Environment

## 1. Overview
This repository contains the embedded software architecture for the **Self-Balancing Robot** project, powered by the **STM32F401CCU6 (ARM Cortex-M4 with single-precision FPU, 256 KB Flash, 64 KB SRAM)**.

Unlike high-level vendor HAL/LL frameworks, this codebase is built **from the ground up** using bare-metal register manipulation and CMSIS standard headers. It provides an optimized, deterministic, and educational platform for:
- Direct hardware register programming (Clock tree, GPIO, Timer PWM/Encoder, I2C, SPI, USART, ADC).
- Sensor fusion algorithms (MPU6050 6-DoF IMU via Kalman / Complementary Filters).
- Real-time closed-loop motion control (Cascaded PID, DC motor PWM drive via TB6612FNG, quadrature optical/magnetic wheel encoders).
- Dual-execution modes: Bare-metal superloop and FreeRTOS preemptive multitasking.

---

## 2. Directory Structure

```text
Code/
├── CMSIS/                    # ARM Cortex-M4 CMSIS core, device registers & FreeRTOS
├── config/                   # System pinout and interrupt (NVIC) configurations
│   ├── pin_config.c / .h     # Centralized hardware GPIO pin mapping & initialization
│   └── nvic_config.c / .h    # Interrupt priority and vector table configuration
├── driver/                   # User-developed bare-metal microcontroller peripheral drivers
├── lib/                      # External component/device libraries (Modular packages)
│   ├── MPU6050/              # 6-DoF IMU driver (Accelerometer & Gyroscope)
│   ├── TB6612/               # Dual H-Bridge motor driver library
│   ├── OLED/                 # SSD1306 128x64 display library
│   ├── HC05/                 # Bluetooth wireless telemetry & control
│   └── Filter & PID/         # Kalman, Complementary filter & Cascaded PID
├── src/                      # Main application source files
│   ├── main.c                # System entry point, initialization & closed-loop control
│   ├── balance_control.c     # Unified state-machine balancing algorithm
│   └── syscalls.c            # POSIX system call stubs for printf/malloc (Newlib)
├── startup/                  # Architecture startup files
│   └── startup_stm32f401.c   # Vector table, hardware FPU enable, and Reset_Handler
├── tools/                    # Python scripts to support development phase
├── stm32f401ccu6.ld          # Custom linker script (256KB Flash, 64KB SRAM layout)
├── Makefile.mak              # Primary build script for main application
└── README.md                 # Project documentation (this file)
```

---

## 3. Hardware Architecture & Detailed Pinout Mapping (Sơ đồ nối chân phần cứng)

### 3.1. Danh sách linh kiện phần cứng (Bill of Materials - BOM)
1. **Vi điều khiển trung tâm (MCU)**: STM32F401CCU6 "Black Pill" (ARM Cortex-M4, 84 MHz, 3.3V Logic).
2. **Cảm biến góc nghiêng (IMU)**: MPU-6050 (6-DOF: Gyroscope 3 trục + Accelerometer 3 trục).
3. **Màn hình hiển thị**: SSD1306 OLED 0.96 inch I2C (Độ phân giải 128x64 pixels).
4. **Mạch điều khiển động cơ**: TB6612FNG Dual H-Bridge Driver (Hiệu suất cao, tỏa nhiệt thấp hơn L298N).
5. **Động cơ & Encoder**: 2x Động cơ DC JGA25-370 (12V / ~280 RPM, tích hợp đĩa Encoder Hall 2 pha A/B, CPR = 937 xung/vòng).
6. **Truyền thông không dây**: Module Bluetooth HC-05 (UART Serial để nhận lệnh và Tune PID từ xa).
7. **Nguồn cấp**: Pin LiPo / Li-ion (2S 7.4V hoặc 3S 11.1V - 12V), mạch hạ áp Buck DC-DC (LM2596 / Mini-360) hạ xuống 5V.

---

### 3.2. Bảng tổng hợp sơ đồ nối chân STM32F401CCU6

| Chân STM32 | Tên Ngoại vi (Peripheral) | Chế độ GPIO (Mode) | Linh kiện kết nối | Chân trên linh kiện | Chức năng / Ghi chú |
| :---: | :---: | :---: | :---: | :---: | :--- |
| **PC13** | GPIO Output | Output Push-Pull | On-Board LED | LED âm (Cathode) | LED báo trạng thái hệ thống (Active-Low) |
| **PA1**  | GPIO Output | Output Push-Pull | HC-05 Bluetooth | KEY / EN | Chuyển chế độ: High = AT Mode, Low = Data Mode |
| **PA2**  | USART2_TX (AF7) | Alt-Function Push-Pull | HC-05 Bluetooth | RXD | Truyền dữ liệu telemetry / debug từ STM32 sang HC-05 |
| **PA3**  | USART2_RX (AF7) | Alt-Function Pull-up | HC-05 Bluetooth | TXD | Nhận lệnh điều khiển / thông số tune PID từ HC-05 |
| **PA8**  | TIM1_CH1 (AF1) | Alt-Function Pull-up | Động cơ Trái (Encoder) | Pha A (C1) | Đọc xung quadrature kênh 1 Encoder động cơ Trái |
| **PA9**  | TIM1_CH2 (AF1) | Alt-Function Pull-up | Động cơ Trái (Encoder) | Pha B (C2) | Đọc xung quadrature kênh 2 Encoder động cơ Trái |
| **PA12** | GPIO Output | Output Push-Pull | Driver TB6612FNG | STBY | Kích hoạt mạch cầu H (High = Hoạt động, Low = Standby/Ngắt) |
| **PA13** | SWDIO | Alt-Function Debug | ST-Link v2 Programmer | SWDIO | Nạp code và debug thời gian thực qua chuẩn SWD |
| **PA14** | SWCLK | Alt-Function Debug | ST-Link v2 Programmer | SWCLK | Xung nhịp đồng hồ cho nạp code và debug |
| **PB3**  | I2C2_SDA (AF9) | Alt-Function Open-Drain | OLED SSD1306 | SDA | Đường truyền dữ liệu I2C2 cho màn hình OLED |
| **PB4**  | TIM3_CH1 (AF2) | Alt-Function Push-Pull | Driver TB6612FNG | PWMA | Băm xung điều khiển tốc độ Motor Phải (PWM 12.5 kHz) |
| **PB5**  | TIM3_CH2 (AF2) | Alt-Function Push-Pull | Driver TB6612FNG | PWMB | Băm xung điều khiển tốc độ Motor Trái (PWM 12.5 kHz) |
| **PB6**  | TIM4_CH1 (AF2) | Alt-Function Pull-up | Động cơ Phải (Encoder) | Pha B (C2) | Đọc xung quadrature kênh 1 Encoder động cơ Phải |
| **PB7**  | TIM4_CH2 (AF2) | Alt-Function Pull-up | Động cơ Phải (Encoder) | Pha A (C1) | Đọc xung quadrature kênh 2 Encoder động cơ Phải |
| **PB8**  | I2C1_SCL (AF4) | Alt-Function Open-Drain | Cảm biến MPU-6050 | SCL | Xung nhịp đồng hồ I2C1 đọc dữ liệu IMU (Fast Mode 400kHz) |
| **PB9**  | I2C1_SDA (AF4) | Alt-Function Open-Drain | Cảm biến MPU-6050 | SDA | Đường dữ liệu I2C1 đọc gia tốc và vận tốc góc |
| **PB10** | I2C2_SCL (AF4) | Alt-Function Open-Drain | OLED SSD1306 | SCL | Xung nhịp đồng hồ I2C2 cho màn hình OLED |
| **PB12** | GPIO Output | Output Push-Pull | Driver TB6612FNG | AIN2 | Tín hiệu logic chọn chiều quay Motor Phải (AIN1/AIN2) |
| **PB13** | GPIO Output | Output Push-Pull | Driver TB6612FNG | AIN1 | Tín hiệu logic chọn chiều quay Motor Phải (AIN1/AIN2) |
| **PB14** | GPIO Output | Output Push-Pull | Driver TB6612FNG | BIN1 | Tín hiệu logic chọn chiều quay Motor Trái (BIN1/BIN2) |
| **PB15** | GPIO Output | Output Push-Pull | Driver TB6612FNG | BIN2 | Tín hiệu logic chọn chiều quay Motor Trái (BIN1/BIN2) |

---

### 3.3. Chi tiết kết nối theo từng cụm linh kiện

#### 1. Cảm biến MPU-6050 (Giao tiếp I2C1)
* **VCC** $\rightarrow$ Nối nguồn **3.3V** (hoặc 5V nếu module có IC ổn áp 662K).
* **GND** $\rightarrow$ Nối Mass (**GND**).
* **SCL** $\rightarrow$ Nối chân **PB8** (I2C1_SCL).
* **SDA** $\rightarrow$ Nối chân **PB9** (I2C1_SDA).
* **AD0** $\rightarrow$ Nối **GND** (Chọn địa chỉ I2C mặc định `0x68`).

#### 2. Màn hình OLED SSD1306 (Giao tiếp I2C2)
* **VCC** $\rightarrow$ Nối nguồn **3.3V** hoặc **5V**.
* **GND** $\rightarrow$ Nối Mass (**GND**).
* **SCL** $\rightarrow$ Nối chân **PB10** (I2C2_SCL).
* **SDA** $\rightarrow$ Nối chân **PB3** (I2C2_SDA, cấu hình Alternate Function AF9).

#### 3. Mạch điều khiển động cơ TB6612FNG
* **Phần điều khiển logic (Tín hiệu từ STM32)**:
  * **STBY** $\rightarrow$ Nối chân **PA12** (Cần kéo High để bật driver).
  * **PWMA** $\rightarrow$ Nối chân **PB4** (TIM3_CH1 - Điều khiển tốc độ bánh Phải).
  * **AIN1** $\rightarrow$ Nối chân **PB13** (Chiều quay bánh Phải).
  * **AIN2** $\rightarrow$ Nối chân **PB12** (Chiều quay bánh Phải).
  * **PWMB** $\rightarrow$ Nối chân **PB5** (TIM3_CH2 - Điều khiển tốc độ bánh Trái).
  * **BIN1** $\rightarrow$ Nối chân **PB14** (Chiều quay bánh Trái).
  * **BIN2** $\rightarrow$ Nối chân **PB15** (Chiều quay bánh Trái).
* **Phần nguồn & Công suất động cơ**:
  * **VM** $\rightarrow$ Nối nguồn pin động cơ (**7.4V - 12V DC**).
  * **VCC** $\rightarrow$ Nối nguồn logic **3.3V** hoặc **5V**.
  * **GND** $\rightarrow$ Nối chung **GND** toàn hệ thống.
  * **AO1, AO2** $\rightarrow$ Nối 2 dây nguồn động cơ DC Phải.
  * **BO1, BO2** $\rightarrow$ Nối 2 dây nguồn động cơ DC Trái.

#### 4. Đĩa xung Encoder (Động cơ JGA25-370)
* **Encoder Động cơ Trái (Left Motor)**:
  * **VCC** $\rightarrow$ Nối nguồn **3.3V** hoặc **5V**.
  * **GND** $\rightarrow$ Nối Mass (**GND**).
  * **Phase A (C1)** $\rightarrow$ Nối chân **PA8** (TIM1_CH1, Hardware Encoder Mode).
  * **Phase B (C2)** $\rightarrow$ Nối chân **PA9** (TIM1_CH2, Hardware Encoder Mode).
* **Encoder Động cơ Phải (Right Motor)**:
  * **VCC** $\rightarrow$ Nối nguồn **3.3V** hoặc **5V**.
  * **GND** $\rightarrow$ Nối Mass (**GND**).
  * **Phase A (C1)** $\rightarrow$ Nối chân **PB7** (TIM4_CH2, Hardware Encoder Mode).
  * **Phase B (C2)** $\rightarrow$ Nối chân **PB6** (TIM4_CH1, Hardware Encoder Mode).

#### 5. Module Bluetooth HC-05 (Giao tiếp USART2)
* **VCC** $\rightarrow$ Nối nguồn **5V**.
* **GND** $\rightarrow$ Nối Mass (**GND**).
* **TXD (HC-05)** $\rightarrow$ Nối chân **PA3** (USART2_RX của STM32).
* **RXD (HC-05)** $\rightarrow$ Nối chân **PA2** (USART2_TX của STM32).
* **KEY / EN** $\rightarrow$ Nối chân **PA1** (Điều khiển vào chế độ AT hoặc Data).

---

### 3.4. Sơ đồ khối kết nối hệ thống (System Wiring Diagram)

```text
                      +-----------------------------+
                      |   Pin Li-ion / LiPo 2S-3S   |
                      |         (7.4V - 12V)        |
                      +--------------+--------------+
                                     |
               +---------------------+---------------------+
               |                                           |
               v (VM: 7.4V - 12V)                          v
     +-------------------+                       +-------------------+
     | Driver TB6612FNG  |                       | Mạch Buck Hạ áp   |
     +---------+---------+                       |    (LM2596/360)   |
               |                                 +---------+---------+
    AO1/AO2    |    BO1/BO2                                | 5V DC
       v       |       v                                   v
  +---------+  |  +---------+                    +-------------------+
  | Motor R |  |  | Motor L |                    | Nguồn 5V Hệ Thống |
  +----+----+  |  +----+----+                    +---------+---------+
       |       |       |                                   |
       |       |       +-------------------+               +------------+
       |       |                           |               |            |
       v       v                           v               v            v
+--------------+-------------------------------------------+---+   +-----------+
|                           STM32F401CCU6                      |   | HC-05 BT  |
|                                                              |   | VCC: 5V   |
| [TIM3 PWM]     PB4  --> PWMA        PB5  --> PWMB            |   | TXD->PA3  |
| [Direction]    PB13 --> AIN1        PB14 --> BIN1            |   | RXD<-PA2  |
|                PB12 --> AIN2        PB15 --> BIN2            |   | KEY<-PA1  |
| [Standby]      PA12 --> STBY                                 |   +-----------+
|                                                              |
| [TIM1 Encoder] PA8  <-- Left Enc Phase A                     |   +-----------+
|                PA9  <-- Left Enc Phase B                     |   | OLED I2C2 |
| [TIM4 Encoder] PB7  <-- Right Enc Phase A                    |   | SCL: PB10 |
|                PB6  <-- Right Enc Phase B                    |   | SDA: PB3  |
|                                                              |   +-----------+
| [I2C1 Sensor]  PB8  <--> MPU6050 SCL                         |
|                PB9  <--> MPU6050 SDA                         |   +-----------+
|                                                              |   | MPU-6050  |
| [ST-Link SWD]  PA13 <--> SWDIO                               |   | SCL: PB8  |
|                PA14 <--> SWCLK                               |   | SDA: PB9  |
| [Built-in LED] PC13 ---> On-board Blue LED                   |   +-----------+
+--------------------------------------------------------------+
         * LƯU Ý QUAN TRỌNG: NỐI CHUNG TẤT CẢ DÂY MASS (COMMON GND)
```

---

## 4. Toolchain & Prerequisites

Ensure the following tools are installed and accessible in your system `PATH`:
1. **Arm GNU Toolchain**: `arm-none-eabi-gcc`, `arm-none-eabi-gdb`, `arm-none-eabi-objcopy`, `arm-none-eabi-size` (Version 10.3+ recommended).
2. **GNU Make**: Build automation tool (v3.81+).
3. **OpenOCD**: Open On-Chip Debugger for ST-Link v2 / v2.1 programmers.
4. **Hardware**: STM32F401CCU6 board (Black Pill), ST-Link v2 programmer.

---

## 5. Build System Architecture

### Key Build Features:
- **Auto-Discovery (`rwildcard`)**: Any new component folder added under `lib/` (e.g., `lib/OLED/`) is automatically scanned for `.c` source files and included with `-I` flags without touching the Makefile.
- **Floating Point Hardware (`FPU`)**: Fully activated with `-mcpu=cortex-m4 -mfloat-abi=hard -mfpu=fpv4-sp-d16`.
- **Dynamic Semihosting**: Switching `USE_SEMIHOSTING=1` links `--specs=rdimon.specs` and excludes `syscalls.c` automatically to avoid duplicate symbol errors.

---

## 6. Usage & Workflow Guide - Main Application Workflow (`Makefile.mak`)

### 1. Compile the project
```bash
# Clean and build the entire main project
make -f Makefile.mak clean all

# Enable FreeRTOS compilation
make -f Makefile.mak USE_FREERTOS=1 clean all

# Enable Semihosting (printf through ST-Link to console)
make -f Makefile.mak USE_SEMIHOSTING=1 clean all
```

### 2. Flash to the Microcontroller
```bash
make -f Makefile.mak flash
```

### 3. Start Debugging Session
* **Terminal 1** (Start OpenOCD Server on port 3333):
  ```bash
  make -f Makefile.mak debug_server
  ```
* **Terminal 2** (Connect GDB Client):
  ```bash
  make -f Makefile.mak debug_gdb
  ```

---

## 7. Essential GDB Commands Cheatsheet

| Command | Shorthand | Description |
| :--- | :---: | :--- |
| `continue` | `c` | Resume program execution until the next breakpoint. |
| `next` | `n` | Step over next line of code. |
| `step` | `s` | Step into function. |
| `finish` | `fin` | Finish execution of current function and break on return. |
| `break <func/line>` | `b` | Set a breakpoint (e.g., `b main`, `b mpu6050.c:120`). |
| `info breakpoints` | `i b` | List all active breakpoints. |
| `delete <num>` | `d <num>` | Delete breakpoint by index (`d` deletes all). |
| `print <var>` | `p <var>` | Print variable or struct value (e.g., `p/x reg`, `p *pHandle`). |
| `info registers` | `i r` | Display CPU core registers (R0-R12, SP, LR, PC, xPSR). |
| `monitor reset halt` | | Reset MCU and immediately halt at `Reset_Handler`. |
| `monitor reset run` | | Reset MCU and allow it to run freely. |
| `detach` | | Detach GDB and allow CPU to continue running independently. |
| `quit` | `q` | Exit the GDB console. |

---

## 8. Floating-Point & Telemetry Notes

1. **Hardware FPU Activation**:
   Before performing any floating-point computations, initialize the hardware FPU by calling `enable_FPU()` from `driver/inc/stm32f4xx_utils.h`:
   ```c
   #include "stm32f4xx_utils.h"

   int main(void) {
       enable_FPU(); // Enables Full Access to CP10 and CP11
       ...
   }
   ```
2. **Sending Float Values via USART**:
   The USART driver provides two transmission options for real-time telemetry:
   - **ASCII String Formatting**:
     ```c
     USART_Write_Float_String(&hUsart1, pitch_angle); // Outputs "12.3456\r\n"
     ```
     *(Requires `-u _printf_float` enabled in `LDFLAGS` when using `nano.specs`)*.
   - **Binary IEEE-754 High-Speed Stream**:
     ```c
     USART_Write_Float_Bin(&hUsart1, pitch_angle);    // Outputs 4 raw bytes (Little-Endian)
     ```
     *(Minimal CPU overhead; ideal for MATLAB, Python, or Vofa+ serial visualizers)*.

---

## 9. Xây dựng Mô hình Toán học & Phương trình Không gian Trạng thái (Mathematical Modeling & State-Space Representation)

Hệ thống xe hai bánh tự cân bằng (Two-Wheeled Self-Balancing Robot) được mô hình hóa dưới dạng hệ con lắc ngược di động gắn trên hai bánh xe đồng trục dẫn động vi sai độc lập. Toàn bộ quá trình xây dựng hệ phương trình vi phân động lực học (Phương trình 1 $\rightarrow$ 28) và mở rộng lên **7 biến trạng thái** trong [lqr_controller.m](file:///d:/Embedded_Programming/Project/Self-balancing-robot-STM32/Testing/Matlab_scripts/lqr_controller.m) được trình bày chi tiết dưới đây.

---

### 9.1. Bảng Ký hiệu và Thông số Vật lý Chuẩn SI

| Ký hiệu | Ý nghĩa vật lý | Giá trị thực tế trên xe | Đơn vị |
| :---: | :--- | :---: | :---: |
| $M$ | Khối lượng phần thân xe (khung + pin + mạch + 2 vỏ động cơ, không tính 2 bánh) | $0.675$ | $\text{kg}$ |
| $m$ | Khối lượng của 1 bánh xe | $0.050$ | $\text{kg}$ |
| $r$ | Bán kính bánh xe (đường kính $65\text{ mm}$) | $0.0325$ | $\text{m}$ |
| $L$ | Tổng chiều cao thân xe | $0.145$ | $\text{m}$ |
| $a$ | Bề dày thân xe theo phương tiến/lùi | $0.100$ | $\text{m}$ |
| $d$ | Khoảng cách giữa 2 tâm bánh xe (Wheelbase) | $0.185$ | $\text{m}$ |
| $l$ | Khoảng cách từ trục bánh xe $O$ đến trọng tâm thân xe $P$ ($l = L/2$) | $0.0725$ | $\text{m}$ |
| $g$ | Gia tốc trọng trường | $9.80665$ | $\text{m/s}^2$ |
| $I$ | Mô-men quán tính của 1 bánh xe quanh trục quay: $I = \frac{1}{2} m r^2$ | $2.6406 \times 10^{-5}$ | $\text{kg}\cdot\text{m}^2$ |
| $J_P$ | Mô-men quán tính thân xe quanh trọng tâm $P$ (phương Pitch): $J_P = \frac{1}{12} M (L^2 + a^2)$ | $1.7452 \times 10^{-3}$ | $\text{kg}\cdot\text{m}^2$ |
| $J_\delta$ | Mô-men quán tính thân xe quanh trục thẳng đứng (phương Yaw): $J_\delta = \frac{1}{12} M (a^2 + d^2)$ | $2.4877 \times 10^{-3}$ | $\text{kg}\cdot\text{m}^2$ |
| $R_a$ | Điện trở phần ứng động cơ DC JGA25-370 (quy đổi) | $6.66667$ | $\Omega$ |
| $K_m \phi$ | Hằng số mô-men xoắn động cơ quy đổi tại trục bánh xe | $0.1089611$ | $\text{N}\cdot\text{m/A}$ |
| $K_e \phi$ | Hằng số sức phản điện động (Back-EMF) quy đổi tại trục bánh xe | $0.3525948$ | $\text{V}\cdot\text{s/rad}$ |
| $T_s$ | Chu kỳ lấy mẫu vòng lặp điều khiển thời gian thực (200 Hz) | $0.005$ | $\text{s}$ |

**Các biến động học và lực nội tại:**
* $x_L, x_R$: Quãng đường dịch chuyển tịnh tiến của tâm bánh xe Trái và Phải ($\text{m}$).
* $x$: Vị trí dịch chuyển dọc của tâm trục khung xe $O$ ($\text{m}$).
* $\theta_P$: Góc nghiêng (Pitch) của thân xe so với phương thẳng đứng ($\text{rad}$).
* $\delta$: Góc lệch hướng xoay ngang (Yaw / Heading angle) của thân xe ($\text{rad}$).
* $T_L, T_R$: Mô-men xoắn đầu ra tại trục bánh xe Trái và Phải ($\text{N}\cdot\text{m}$).
* $H_{fL}, H_{fR}$: Lực ma sát nghỉ của mặt đất tác dụng lên bánh xe Trái và Phải ($\text{N}$).
* $H_L, H_R$: Thành phần phản lực liên kết ngang giữa thân xe và trục bánh xe Trái, Phải ($\text{N}$).
* $V_L, V_R$: Thành phần phản lực liên kết thẳng đứng giữa thân xe và trục bánh xe Trái, Phải ($\text{N}$).

---

### 9.2. Mô hình Động lực học Bánh xe (Wheel Model)

Xét chuyển động của bánh xe Phải (bánh Trái hoàn toàn tương tự), được phân tích thành chuyển động tịnh tiến của tâm bánh và chuyển động quay quanh trục cố định:

1. **Định luật II Newton cho chuyển động tịnh tiến theo phương ngang của bánh Phải:**
   $$m \ddot{x}_R = H_{fR} - H_R \qquad (1)$$

2. **Phương trình chuyển động quay của bánh Phải quanh trục bánh xe:**
   $$I \dot{\omega}_R = T_R - H_{fR} r \qquad (2)$$

Rút lực ma sát mặt đất $H_{fR} = \dfrac{T_R - I \dot{\omega}_R}{r}$ từ $(2)$ thế vào $(1)$:
$$m \ddot{x}_R = \frac{T_R - I \dot{\omega}_R}{r} - H_R \qquad (3)$$

Khi bánh xe lăn không trượt trên mặt sàn, vận tốc góc và gia tốc góc của bánh xe liên hệ trực tiếp với vận tốc dài và gia tốc dài qua bán kính $r$:
$$\begin{cases} \omega_R = \dfrac{\dot{x}_R}{r} \\ \dot{\omega}_R = \dfrac{\ddot{x}_R}{r} \end{cases} \qquad (4)$$

Thay $(4)$ vào $(3)$, ta thu được phương trình động lực học của **bánh Phải** và tương tự cho **bánh Trái**:
$$\left( m + \frac{I}{r^2} \right) \ddot{x}_R = \frac{T_R}{r} - H_R \qquad (5)$$
$$\left( m + \frac{I}{r^2} \right) \ddot{x}_L = \frac{T_L}{r} - H_L \qquad (6)$$

---

### 9.3. Mô hình Thân xe — Phân hệ Chuyển động Dọc & Giữ Thăng bằng (Forward & Pitch Motion)

Vị trí dịch chuyển ngang $x$ của tâm khung xe $O$ là trung bình cộng quãng đường của hai bánh xe:
$$x = \frac{x_L + x_R}{2} \qquad (7)$$

Cộng hai vế của phương trình $(5)$ và $(6)$ rồi chia cả hai vế cho $2$:
$$\left( m + \frac{I}{r^2} \right) \frac{\ddot{x}_L + \ddot{x}_R}{2} = \frac{T_L + T_R}{2r} - \frac{H_L + H_R}{2} \qquad (8)$$
$$\iff \left( m + \frac{I}{r^2} \right) \ddot{x} = \frac{T_L + T_R}{2r} - \frac{H_L + H_R}{2} \qquad (9)$$

Xét phần thân xe có khối lượng $M$ và trọng tâm $P$ cách trục bánh xe $O$ một đoạn $l$:
* Tọa độ ngang của trọng tâm $P$: $x_P = x + l \sin\theta_P$
* Tọa độ thẳng đứng của trọng tâm $P$: $y_P = l \cos\theta_P$

Áp dụng định luật II Newton cho chuyển động tịnh tiến của trọng tâm thân xe $P$ theo phương ngang, phương thẳng đứng và chuyển động quay quanh trọng tâm $P$:

1. **Phương trình tịnh tiến phương ngang của thân xe:**
   $$M \frac{d^2}{dt^2}\left( x + l \sin\theta_P \right) = H_L + H_R \qquad (10)$$

2. **Phương trình tịnh tiến phương thẳng đứng của thân xe:**
   $$M \frac{d^2}{dt^2}\left( l \cos\theta_P \right) = (V_L + V_R) - M g \qquad (11)$$

3. **Phương trình mô-men quay của thân xe quanh trọng tâm $P$:**
   $$J_P \ddot{\theta}_P = (V_L + V_R) l \sin\theta_P - (H_L + H_R) l \cos\theta_P - (T_L + T_R) \qquad (12)$$

#### Khử nội lực liên kết $(H_L + H_R)$, $(V_L + V_R)$ và Tuyến tính hóa:
Khai triển đạo hàm bậc hai trong $(10)$:
$$H_L + H_R = M \ddot{x} + M l \ddot{\theta}_P \cos\theta_P - M l \dot{\theta}_P^2 \sin\theta_P$$

Thay biểu thức $(H_L + H_R)$ này vào phương trình $(9)$ (nhân 2 cả hai vế của $(9)$), ta được phương trình phi tuyến thứ nhất:
$$\left( M + 2m + \frac{2I}{r^2} \right) \ddot{x} - \frac{T_L + T_R}{r} + M l \ddot{\theta}_P \cos\theta_P - M l \dot{\theta}_P^2 \sin\theta_P = 0 \qquad (13)$$

Tuyến tính hóa quanh điểm cân bằng thẳng đứng ($\theta_P \approx 0$ rad):
$$\begin{cases} \cos\theta_P \approx 1 \\ \sin\theta_P \approx \theta_P \\ \dot{\theta}_P^2 \approx 0 \end{cases}$$

Phương trình $(13)$ sau khi tuyến tính hóa trở thành:
$$\ddot{x} = \frac{T_L + T_R}{\left( M + 2m + \dfrac{2I}{r^2} \right) r} - \frac{M l}{M + 2m + \dfrac{2I}{r^2}} \ddot{\theta}_P \qquad (14)$$

Tiếp theo, thế $(10)$ và $(11)$ vào phương trình mô-men quay $(12)$ rồi rút gọn các thành phần bậc cao $\dot{\theta}_P^2$:
$$\left( \frac{J_P}{M l} + l \right) \ddot{\theta}_P + \ddot{x} \cos\theta_P - g \sin\theta_P + \frac{T_L + T_R}{M l} = 0 \qquad (15)$$

Tuyến tính hóa phương trình $(15)$ với $\cos\theta_P \approx 1, \sin\theta_P \approx \theta_P$:
$$\ddot{\theta}_P = \frac{M l g}{J_P + M l^2} \theta_P - \frac{M l}{J_P + M l^2} \ddot{x} - \frac{T_L + T_R}{J_P + M l^2} \qquad (16)$$

#### Giải hệ phương trình $(14)$ và $(16)$ để tách riêng $\ddot{x}$ và $\ddot{\theta}_P$:
Đặt mẫu số quán tính tương đương chung $Q_{eq}$:
$$Q_{eq} = J_P M + \left( J_P + M l^2 \right) \left( 2m + \frac{2I}{r^2} \right)$$

Thay $(16)$ vào $(14)$ và rút gọn, ta thu được **Hệ phương trình vi phân chuyển động dọc và góc nghiêng Pitch $(17)\text{--}(19)$**:
$$\begin{cases}
\ddot{x} = -\dfrac{M^2 l^2 g}{Q_{eq}} \theta_P + \dfrac{J_P + M l^2 + M l r}{Q_{eq} r} (T_L + T_R) \\
\\
\ddot{\theta}_P = \dfrac{M l g \left( M + 2m + \dfrac{2I}{r^2} \right)}{Q_{eq}} \theta_P - \dfrac{\dfrac{M l}{r} + M + 2m + \dfrac{2I}{r^2}}{Q_{eq}} (T_L + T_R)
\end{cases} \qquad (19)$$

Từ hệ $(19)$, ta định nghĩa các hệ số cơ học gốc theo tổng mô-men $(T_L + T_R)$:
$$A_{23} = -\frac{M^2 l^2 g}{Q_{eq}}, \qquad A_{43} = \frac{M l g \left( M + 2m + \dfrac{2I}{r^2} \right)}{Q_{eq}}$$
$$B_{21,\text{torque}} = \frac{J_P + M l^2 + M l r}{Q_{eq} r}, \qquad B_{41,\text{torque}} = -\frac{\dfrac{M l}{r} + M + 2m + \dfrac{2I}{r^2}}{Q_{eq}}$$

---

### 9.4. Mô hình Thân xe — Phân hệ Chuyển động Xoay ngang & Hướng lái (Steering / Yaw Motion)

Chuyển động xoay quanh trục thẳng đứng (góc lệch hướng $\delta$ - Yaw angle) sinh ra khi hai bánh xe Trái và Phải chịu phản lực dọc $H_L$ và $H_R$ không bằng nhau.

1. **Phương trình mô-men quay của thân xe quanh trục thẳng đứng qua tâm $O$:**
   $$J_\delta \ddot{\delta} = \frac{d}{2} (H_L - H_R) \implies H_L - H_R = \frac{2 J_\delta}{d} \ddot{\delta} \qquad (20)$$

2. **Lấy phương trình động lực học bánh Trái $(6)$ trừ phương trình bánh Phải $(5)$:**
   $$\left( m + \frac{I}{r^2} \right) (\ddot{x}_L - \ddot{x}_R) = \frac{T_L - T_R}{r} - (H_L - H_R) \qquad (21)$$

3. **Quan hệ hình học vi sai giữa quãng đường hai bánh xe và góc xoay $\delta$:**
   Khi xe xoay quanh tâm tức thời với bán kính cong $r_L = r_R + d$:
   $$\begin{cases} \dot{x}_L = \dot{\delta} r_L \\ \dot{x}_R = \dot{\delta} r_R \\ r_L = r_R + d \end{cases} \qquad (22)$$
   Từ $(22)$ suy ra công thức tính trực tiếp **Góc xoay Yaw ($\delta$)**, **Vận tốc góc Yaw ($\dot{\delta}$)** và **Gia tốc góc Yaw ($\ddot{\delta}$)** từ hai bộ đếm Encoder bánh Trái và bánh Phải:
   $$\delta = \frac{x_L - x_R}{d}, \qquad \dot{\delta} = \frac{\dot{x}_L - \dot{x}_R}{d} \qquad (23)$$
   $$\ddot{\delta} = \frac{\ddot{x}_L - \ddot{x}_R}{d} \implies \ddot{x}_L - \ddot{x}_R = d \cdot \ddot{\delta} \qquad (24)$$

4. **Thế $(20)$ và $(24)$ vào $(21)$ để rút ra phương trình vi phân góc xoay $\ddot{\delta}$:**
   $$\left( m + \frac{I}{r^2} \right) d \ddot{\delta} = \frac{T_L - T_R}{r} - \frac{2 J_\delta}{d} \ddot{\delta}$$
   $$\implies \ddot{\delta} = \frac{T_L - T_R}{r \left( m d + \dfrac{I d}{r^2} + \dfrac{2 J_\delta}{d} \right)} = \frac{T_L - T_R}{Q_{\text{yaw,eq}}} \qquad (25)$$
   với mẫu số quán tính xoay tương đương:
   $$Q_{\text{yaw,eq}} = r \left( m d + \frac{I d}{r^2} + \frac{2 J_\delta}{d} \right), \qquad B_{\text{yaw,torque}} = \frac{1}{Q_{\text{yaw,eq}}}$$

Kết hợp $(19)$ và $(25)$, phương trình không gian trạng thái 6 biến cơ học khi đầu vào là mô-men hai bánh $[T_L,\; T_R]^T$ có dạng $(26)$:
$$\frac{d}{dt} \begin{bmatrix} x \\ \dot{x} \\ \theta_P \\ \dot{\theta}_P \\ \delta \\ \dot{\delta} \end{bmatrix} =
\begin{bmatrix}
0 & 1 & 0 & 0 & 0 & 0 \\
0 & 0 & A_{23} & 0 & 0 & 0 \\
0 & 0 & 0 & 1 & 0 & 0 \\
0 & 0 & A_{43} & 0 & 0 & 0 \\
0 & 0 & 0 & 0 & 0 & 1 \\
0 & 0 & 0 & 0 & 0 & 0
\end{bmatrix}
\begin{bmatrix} x \\ \dot{x} \\ \theta_P \\ \dot{\theta}_P \\ \delta \\ \dot{\delta} \end{bmatrix} +
\begin{bmatrix}
0 & 0 \\
B_{21,\text{torque}} & B_{21,\text{torque}} \\
0 & 0 \\
B_{41,\text{torque}} & B_{41,\text{torque}} \\
0 & 0 \\
B_{\text{yaw,torque}} & -B_{\text{yaw,torque}}
\end{bmatrix}
\begin{bmatrix} T_L \\ T_R \end{bmatrix} \qquad (26)$$

---

### 9.5. Mô hình Điện - Cơ Động cơ DC & Quy đổi Đầu vào sang Điện áp $(V_a, V_{\text{yaw}})$

Trên vi điều khiển STM32, đại lượng điều khiển trực tiếp qua cầu H TB6612FNG (băm xung PWM) là **điện áp phần ứng động cơ** $V_L, V_R$ (Volt) chứ không phải mô-men $T_L, T_R$. Bỏ qua điện cảm phần ứng nhỏ ($L_a \approx 0$), phương trình điện áp và mô-men của từng động cơ DC là:
$$V_L = R_a i_{aL} + K_e \phi \, \omega_L = R_a i_{aL} + \frac{K_e \phi}{r} \dot{x}_L \implies T_L = K_m \phi \, i_{aL} = \frac{K_m \phi}{R_a} V_L - \frac{K_m \phi \cdot K_e \phi}{R_a r} \dot{x}_L$$
$$V_R = R_a i_{aR} + K_e \phi \, \omega_R = R_a i_{aR} + \frac{K_e \phi}{r} \dot{x}_R \implies T_R = K_m \phi \, i_{aR} = \frac{K_m \phi}{R_a} V_R - \frac{K_m \phi \cdot K_e \phi}{R_a r} \dot{x}_R$$

Để tách biệt hoàn toàn kênh giữ thăng bằng dọc và kênh xoay ngang, ta định nghĩa **2 đầu vào điều khiển trực giao**:
1. **Điện áp cân bằng & tịnh tiến chung:**
   $$V_a = \frac{V_L + V_R}{2} \implies V_L + V_R = 2 V_a$$
2. **Điện áp vi sai xoay góc Yaw:**
   $$V_{\text{yaw}} = \frac{V_L - V_R}{2} \implies V_L - V_R = 2 V_{\text{yaw}}$$
   *(Khi xuất ra 2 động cơ: $V_L = V_a + V_{\text{yaw}}$ và $V_R = V_a - V_{\text{yaw}}$)*.

#### 1. Thế vào Tổng mô-men tịnh tiến $(T_L + T_R)$ (cho Phương trình 19):
Vì $\dot{x}_L + \dot{x}_R = 2 \dot{x}$:
$$T_L + T_R = \underbrace{\left( \frac{2 K_m \phi}{R_a} \right)}_{k_u} V_a - \underbrace{\left( \frac{2 K_m \phi \cdot K_e \phi}{R_a r} \right)}_{k_v} \dot{x}$$

Thay $(T_L + T_R)$ vào $(19)$, xuất hiện các hệ số cản nhớt điện từ $A_{22}, A_{42}$ và hệ số khuếch đại điện áp $B_{21}, B_{41}$:
$$A_{22} = -B_{21,\text{torque}} \cdot k_v, \qquad A_{42} = -B_{41,\text{torque}} \cdot k_v$$
$$B_{21} = B_{21,\text{torque}} \cdot k_u, \qquad B_{41} = B_{41,\text{torque}} \cdot k_u$$

#### 2. Thế vào Hiệu mô-men xoay $(T_L - T_R)$ (cho Phương trình 25):
Vì $\dot{x}_L - \dot{x}_R = d \cdot \dot{\delta}$ (theo Phương trình 23):
$$T_L - T_R = \underbrace{\left( \frac{2 K_m \phi}{R_a} \right)}_{k_{u,\text{yaw}}} V_{\text{yaw}} - \underbrace{\left( \frac{K_m \phi \cdot K_e \phi \cdot d}{R_a r} \right)}_{k_{v,\text{yaw}}} \dot{\delta}$$

Thay $(T_L - T_R)$ vào $(25)$, ta được phương trình vi phân kênh xoay Yaw theo điện áp vi sai $V_{\text{yaw}}$:
$$\ddot{\delta} = A_{77,\text{yaw}} \, \dot{\delta} + B_{72,\text{yaw}} \, V_{\text{yaw}}$$
với:
$$A_{77,\text{yaw}} = -B_{\text{yaw,torque}} \cdot k_{v,\text{yaw}} = -\frac{K_m \phi \cdot K_e \phi \cdot d}{R_a r \, Q_{\text{yaw,eq}}}, \qquad B_{72,\text{yaw}} = B_{\text{yaw,torque}} \cdot k_{u,\text{yaw}} = \frac{2 K_m \phi}{R_a \, Q_{\text{yaw,eq}}}$$

---

### 9.6. Mở rộng Trạng thái Tích phân Vị trí (Memory State $\text{int\_x}$) & Tổng hợp Hệ Phương trình Trạng thái 7 Biến (7-State MIMO LQI)

Để triệt tiêu hoàn toàn sai số xác lập về vị trí ($e_{ss,x} \to 0$) khi trọng tâm cơ khí bị lệch nhẹ hoặc mặt sàn không phẳng, ta bổ sung biến trạng thái thứ 5 là **tích phân sai số vị trí**:
$$x_5 = \text{int\_x} = \int_{0}^{t} \left( x(\tau) - x_{\text{ref}} \right) d\tau \implies \dot{x}_5 = x - x_{\text{ref}}$$

#### 1. Vector 7 Biến Trạng thái $\mathbf{x}(t) \in \mathbb{R}^{7\times 1}$ và Vector 2 Đầu vào $\mathbf{u}(t) \in \mathbb{R}^{2\times 1}$:
$$\mathbf{x}(t) = \begin{bmatrix} x_1 \\ x_2 \\ x_3 \\ x_4 \\ x_5 \\ \hline x_6 \\ x_7 \end{bmatrix} = \begin{bmatrix} x \\ \dot{x} \\ \theta_P \\ \dot{\theta}_P \\ \int x\,dt \\ \hline \delta \\ \dot{\delta} \end{bmatrix} \begin{array}{l} \text{— Vị trí tịnh tiến khung xe } (x_L + x_R)/2 \text{ [m]} \\ \text{— Vận tốc dài khung xe } (\dot{x}_L + \dot{x}_R)/2 \text{ [m/s]} \\ \text{— Góc nghiêng thân xe Pitch [rad]} \\ \text{— Vận tốc góc nghiêng Pitch [rad/s]} \\ \text{— Tích phân vị trí (Memory state) [m}\cdot\text{s]} \\ \hline \text{— Góc lệch hướng Yaw } \delta = (x_L - x_R)/d \text{ [rad]} \\ \text{— Tốc độ góc xoay Yaw } \dot{\delta} = (\dot{x}_L - \dot{x}_R)/d \text{ [rad/s]} \end{array}, \qquad \mathbf{u}(t) = \begin{bmatrix} V_a \\ V_{\text{yaw}} \end{bmatrix} \begin{array}{l} \text{[V]} \\ \text{[V]} \end{array}$$

#### 2. Hệ Phương trình Không gian Trạng thái Tổng quát ($\dot{\mathbf{x}} = \mathbf{A}\mathbf{x} + \mathbf{B}\mathbf{u}$, $\mathbf{y} = \mathbf{C}\mathbf{x} + \mathbf{D}\mathbf{u}$):

$$\begin{bmatrix} \dot{x} \\ \ddot{x} \\ \dot{\theta}_P \\ \ddot{\theta}_P \\ \frac{d}{dt}(\text{int\_x}) \\ \hline \dot{\delta} \\ \ddot{\delta} \end{bmatrix} =
\underbrace{\left[ \begin{array}{ccccc|cc}
0 & 1 & 0 & 0 & 0 & 0 & 0 \\
0 & A_{22} & A_{23} & 0 & 0 & 0 & 0 \\
0 & 0 & 0 & 1 & 0 & 0 & 0 \\
0 & A_{42} & A_{43} & 0 & 0 & 0 & 0 \\
1 & 0 & 0 & 0 & 0 & 0 & 0 \\
\hline
0 & 0 & 0 & 0 & 0 & 0 & 1 \\
0 & 0 & 0 & 0 & 0 & 0 & A_{77,\text{yaw}}
\end{array} \right]}_{\mathbf{A}\,(7\times 7) = \text{blkdiag}(\mathbf{A}_{\text{long}},\, \mathbf{A}_{\text{yaw}})}
\begin{bmatrix} x \\ \dot{x} \\ \theta_P \\ \dot{\theta}_P \\ \text{int\_x} \\ \hline \delta \\ \dot{\delta} \end{bmatrix} +
\underbrace{\left[ \begin{array}{c|c}
0 & 0 \\
B_{21} & 0 \\
0 & 0 \\
B_{41} & 0 \\
0 & 0 \\
\hline
0 & 0 \\
0 & B_{72,\text{yaw}}
\end{array} \right]}_{\mathbf{B}\,(7\times 2)}
\begin{bmatrix} V_a \\ V_{\text{yaw}} \end{bmatrix}$$

$$\mathbf{y}(t) = \begin{bmatrix} x \\ \theta_P \\ \delta \end{bmatrix} =
\underbrace{\left[ \begin{array}{ccccc|cc}
1 & 0 & 0 & 0 & 0 & 0 & 0 \\
0 & 0 & 1 & 0 & 0 & 0 & 0 \\
0 & 0 & 0 & 0 & 0 & 1 & 0
\end{array} \right]}_{\mathbf{C}\,(3\times 7)} \mathbf{x}(t) + \mathbf{0}_{3\times 2}\,\mathbf{u}(t)$$

**Giá trị số thực tế của ma trận $\mathbf{A}$ và $\mathbf{B}$ (tính từ thông số vật lý trong `lqr_controller.m`):**
* $A_{22} = -7.6853$, $A_{23} = -8.4041$, $B_{21} = +7.2248$
* $A_{42} = +106.5978$, $A_{43} = +232.6435$, $B_{41} = -100.2108$
* $A_{77,\text{yaw}} = -7.9038$, $B_{72,\text{yaw}} = +13.7327$

#### 3. Rời rạc hóa và Luật Điều khiển Phản hồi Trạng thái Tối ưu LQR ($T_s = 0.005\text{ s}$):
Hệ liên tục $(\mathbf{A}, \mathbf{B})$ được rời rạc hóa chính xác theo phương pháp Zero-Order Hold (ZOH) với chu kỳ lấy mẫu $T_s = 5\text{ ms}$:
$$\mathbf{x}[k+1] = \mathbf{A}_d \mathbf{x}[k] + \mathbf{B}_d \mathbf{u}[k], \qquad \mathbf{A}_d = e^{\mathbf{A} T_s}, \quad \mathbf{B}_d = \left( \int_{0}^{T_s} e^{\mathbf{A}\tau} d\tau \right) \mathbf{B}$$

Cực tiểu hóa hàm mục tiêu toàn phương rời rạc:
$$J = \sum_{k=0}^{\infty} \left( \mathbf{x}[k]^T \mathbf{Q} \mathbf{x}[k] + \mathbf{u}[k]^T \mathbf{R} \mathbf{u}[k] \right)$$
với:
* $\mathbf{Q} = \text{diag}(q_1,\, q_2,\, q_3,\, q_4,\, q_5,\, q_6,\, q_7) = \text{diag}(12605.0,\; 10^{-8},\; 17830.0,\; 10^{-10},\; 50.0,\; 180.0,\; 0.50)$
* $\mathbf{R} = \text{diag}(R_{Va},\, R_{V\text{yaw}}) = \text{diag}(15.0,\; 15.0)$

Giải phương trình đại số Riccati rời rạc (DARE) bằng `dlqr(sysd.A, sysd.B, Q, R)`, do cấu trúc tách kênh đường chéo khối (Block-Diagonal), ma trận hệ số phản hồi tối ưu $\mathbf{K}_{\text{mimo}} \in \mathbb{R}^{2\times 7}$ có dạng:
$$\mathbf{u}[k] = \begin{bmatrix} V_a[k] \\ V_{\text{yaw}}[k] \end{bmatrix} = -\mathbf{K}_{\text{mimo}} \left( \mathbf{x}[k] - \mathbf{x}_{\text{ref}}[k] \right) =
-\begin{bmatrix}
K_1 & K_2 & K_3 & K_4 & K_5 & 0 & 0 \\
0 & 0 & 0 & 0 & 0 & K_6 & K_7
\end{bmatrix}
\begin{bmatrix}
x - x_{\text{ref}} \\
\dot{x} - \dot{x}_{\text{ref}} \\
\theta_P - \theta_{\text{ref}} \\
\dot{\theta}_P \\
\text{int\_x} \\
\delta - \delta_{\text{ref}} \\
\dot{\delta} - \dot{\delta}_{\text{ref}}
\end{bmatrix}$$

Tách thành 2 luật điều khiển thực thi trong ngắt thời gian thực `TIM2_IRQHandler` (200 Hz) tại [stm32f4xx_lqr_v2.c](file:///d:/Embedded_Programming/Project/Self-balancing-robot-STM32/Testing/lib/src/stm32f4xx_lqr_v2.c) và [main.c](file:///d:/Embedded_Programming/Project/Self-balancing-robot-STM32/Testing/src/main.c):
1. **Luật điều khiển cân bằng dọc & giữ vị trí (5 trạng thái đầu):**
   $$V_a = -\left[ K_1 (x - x_{\text{ref}}) + K_2 (\dot{x} - \dot{x}_{\text{ref}}) + K_3 (\theta_P - \theta_{\text{ref}}) + K_4 \dot{\theta}_P + K_5 \cdot \text{int\_x} \right]$$
2. **Luật điều khiển khóa góc xoay ngang Yaw (2 trạng thái cuối):**
   $$V_{\text{yaw}} = -\left[ K_6 (\delta - \delta_{\text{ref}}) + K_7 (\dot{\delta} - \dot{\delta}_{\text{ref}}) \right]$$
3. **Điện áp tổng hợp cấp xuống cầu H cho động cơ Trái và Phải:**
   $$\begin{cases}
   V_{\text{left}} = V_a + V_{\text{yaw}} + V_{\text{steering\_joystick}} \\
   V_{\text{right}} = V_a - V_{\text{yaw}} - V_{\text{steering\_joystick}}
   \end{cases}$$

---

### 9.7. Quy chuẩn hóa Đơn vị SI trên Vi điều khiển STM32 (Crucial SI Unit Conversion)
Các hệ số $K = [K_1, K_2, K_3, K_4, K_5, K_6, K_7]$ được tổng hợp trong hệ đơn vị chuẩn SI ($\text{m}, \text{m/s}, \text{rad}, \text{rad/s}, \text{m}\cdot\text{s}, \text{V}$). Trên STM32, dữ liệu thô từ cảm biến được chuẩn hóa về SI trước khi đưa vào `LQR_V2_Compute()` và `LQR_V2_Compute_Yaw()`:

1. **Vị trí dọc khung xe $x$ ($\text{m}$):**
   $$x = \text{Motor\_Get\_Chassis\_Position}() \times 0.001\text{f}$$
2. **Vận tốc dài khung xe $\dot{x}$ ($\text{m/s}$):**
   $$\dot{x} = \text{Motor\_Get\_Chassis\_Linear\_Velocity}(T_s) \times 0.001\text{f}$$
3. **Góc nghiêng thân xe $\theta_P - \theta_{\text{ref}}$ ($\text{rad}$):**
   $$\theta_{\text{err}} = \left( \text{pitch\_deg} - \theta_{\text{offset,deg}} \right) \times \frac{\pi}{180.0\text{f}}$$
4. **Vận tốc góc nghiêng $\dot{\theta}_P$ ($\text{rad/s}$):**
   $$\dot{\theta}_P = \text{gyroY\_dps} \times \frac{\pi}{180.0\text{f}}$$
5. **Tích phân sai số vị trí $\text{int\_x}$ ($\text{m}\cdot\text{s}$):**
   $$\text{int\_x}[k] = \text{clamp}\left( \text{int\_x}[k-1] + (x[k] - x_{\text{ref}}[k]) \cdot T_s,\; -0.50\text{f},\; +0.50\text{f} \right)$$
6. **Góc lệch hướng Yaw $\delta$ ($\text{rad}$) và Tốc độ góc xoay Yaw $\dot{\delta}$ ($\text{rad/s}$):**
   $$\delta = \frac{x_L - x_R}{d}, \qquad \dot{\delta} = \frac{v_L - v_R}{d} \qquad (\text{với } d = 0.185\text{ m})$$

---

### 9.8. Kiến trúc Thực thi Thời gian thực (Real-Time Architecture)

```text
+------------------------------------------------------------------------------------+
|             HARD REAL-TIME INTERRUPT (TIM2 IRQ Handler: 200 Hz / 5 ms)             |
|                      [Mức ưu tiên ngắt cao nhất: NVIC Level 0]                     |
+------------------------------------------------------------------------------------+
  | 1. Đọc IMU (MPU-6050 I2C1) -> Bộ lọc Kalman -> pitch_deg (°), gyroY_dps (°/s)
  | 2. Đọc 2 Encoder (TIM1, TIM4) -> Motor_Encoder_Update() -> x_L, x_R, v_L, v_R
  | 3. Chuẩn hóa 7 trạng thái về đơn vị SI:
  |      x (m), x_dot (m/s), theta (rad), omega (rad/s), int_x (m*s), delta (rad), delta_dot (rad/s)
  | 4. Kiểm tra điều kiện An toàn (Failsafe Guard):
  |      Nếu |pitch_error| > 35°: Xe bị ngã -> TẮT CẦU H (TB6612_Coast), Reset toàn bộ trạng thái & int_x
  | 5. Tính toán LQR kênh dọc (5 trạng thái):
  |      V_bal = - [ K1*(x - x_ref) + K2*(x_dot - v_ref) + K3*theta + K4*omega + K5*int_x ]
  | 6. Tính toán LQR kênh khóa hướng Yaw (2 trạng thái):
  |      - Nếu đang gạt Joystick rẽ (|V_steer| > 0.05V): yaw_ref = delta, V_yaw_lock = 0
  |      - Nếu đứng yên / đi thẳng: V_yaw_lock = - [ K6*(delta - yaw_ref) + K7*delta_dot ]
  | 7. Bộ trộn vi sai 2 bánh (Differential Mixer):
  |      V_Left  = V_bal + V_steer + V_yaw_lock
  |      V_Right = V_bal - V_steer - V_yaw_lock
  | 8. Tuyến tính hóa bù vùng chết động cơ (Voltage_To_PWM) & xuất PWM sang TIM3 (CH1, CH2)
+------------------------------------------------------------------------------------+

+------------------------------------------------------------------------------------+
|                    BACKGROUND SUPERLOOP (main.c - while(1))                        |
|                           [Mức ưu tiên: NVIC Level 1 - 3]                          |
+------------------------------------------------------------------------------------+
  | 1. Nhận gói tin Bluetooth HC-05 (Cập nhật online 7 hệ số K1..K7, SET:theta_offset)
  | 2. Nhận lệnh điều khiển Joystick (J:vel_pct,turn_pct) -> cập nhật target_vel_ref, target_steering
  | 3. Truyền Telemetry 25 Hz (DMA1_Stream6) lên PC: "RESP:setpoint,x,x_dot,theta,theta_dot,Va\r\n"
+------------------------------------------------------------------------------------+
```

---

### 9.9. Tuyến tính hóa Bù Vùng chết Động cơ (Linear Deadband Offset Mapping)
Động cơ DC hộp số JGA25-370 có ngưỡng ma sát tĩnh (stiction). Để giữ nguyên độ dốc khuếch đại tuyến tính của bộ LQR trong vùng tín hiệu nhỏ mà không bị gãy khúc, hàm `Voltage_To_PWM()` ánh xạ tuyến tính $|V| \in [0.05\text{ V},\, V_{\text{bat}}]$ sang dải xung PWM $[\text{PWM}_{\text{deadband}},\, \text{ARR}]$:

$$\text{PWM}(V) = \begin{cases}
0 & \text{nếu } |V| < 0.05\text{ V} \\
\text{sgn}(V) \cdot \left[ \text{PWM}_{\text{deadband}} + \dfrac{|V|}{V_{\text{bat}}} \left( \text{ARR} - \text{PWM}_{\text{deadband}} \right) \right] & \text{nếu } |V| \ge 0.05\text{ V}
\end{cases}$$
*(Với $\text{ARR} = 1999$, $V_{\text{bat}} = 12.0\text{ V}$, $\text{PWM}_{\text{deadband}} = 50 \approx 2.5\%$ duty cycle)*.

---

### 9.10. Giao thức Truyền thông Tune LQR 7 Trạng thái Trực tuyến (Bluetooth Protocol)
Phần mềm GUI `tools/hc05_fast_plotter_ver2.py` giao tiếp với STM32 qua Bluetooth HC-05 theo định dạng khung truyền `{Header}:{Payload}\r\n`:

1. **Gói tin Tune 7 tham số LQR (PC $\rightarrow$ STM32)**:
   - `LQR:K1=-29.2797\r\n` (Gain vị trí $x$)
   - `LQR:K2=-32.6815\r\n` (Gain vận tốc dài $\dot{x}$)
   - `LQR:K3=-48.6290\r\n` (Gain góc nghiêng $\theta_P$)
   - `LQR:K4=-0.5627\r\n` (Gain vận tốc góc nghiêng $\dot{\theta}_P$)
   - `LQR:K5=-1.6922\r\n` (Gain tích phân vị trí $\int x\,dt$)
   - `LQR:K6=3.3374\r\n` (Gain góc lệch hướng Yaw $\delta$)
   - `LQR:K7=0.4832\r\n` (Gain tốc độ góc xoay Yaw $\dot{\delta}$)
2. **Gói tin Chỉnh điểm Cân bằng tĩnh $\theta_{\text{offset}}$ (PC $\rightarrow$ STM32)**:
   - `SET:0.000\r\n` (Độ lệch góc cân bằng tĩnh cơ khí, đơn vị độ)
3. **Gói tin Điều khiển tỉ lệ từ Joystick (ESP32 / PC $\rightarrow$ STM32)**:
   - `J:75,-40\r\n` (`velPercent`, `turnPercent` trong dải $[-100, +100]$)
4. **Gói tin Phản hồi & Telemetry Đáp ứng (STM32 $\rightarrow$ PC)**:
   - `ACK:OK\r\n` hoặc `ACK:FAIL\r\n`
   - `RESP:setpoint,x,x_dot,theta,theta_dot,Va\r\n` (Vẽ đồ thị thời gian thực và lưu log CSV trên `hc05_fast_plotter_ver2.py`)
