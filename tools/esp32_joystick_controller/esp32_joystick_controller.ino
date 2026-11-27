/**
 * =============================================================================
 * @file    esp32_joystick_controller.ino
 * @brief   Tay cầm điều khiển BLE không dây cho Robot Tự Cân Bằng STM32
 * @board   ESP32 DevKit V1
 * =============================================================================
 *
 * 1. SƠ ĐỒ ĐẤU NỐI PHẦN CỨNG (ESP32 DevKit V1 <-> Module Joystick Analog):
 *    - VCC  -> 3.3V của ESP32 (TUYỆT ĐỐI dùng 3.3V để khớp dải đo ADC 0..3.3V)
 *    - GND  -> GND của ESP32
 *    - VRx  -> GPIO 34 (ADC1_CH6 - Trục Tiến / Lùi -> velPercent)
 *    - VRy  -> GPIO 35 (ADC1_CH7 - Trục Rẽ Trái / Phải -> turnPercent)
 *    - SW   -> GPIO 32 (Nút nhấn Joystick - Nhấn để Dừng khẩn cấp / Reset tâm)
 *    - LED  -> GPIO 2  (LED Built-in màu xanh dương trên ESP32 DevKit V1)
 *
 *    *Lưu ý quan trọng trên ESP32: Bộ ADC2 không hoạt động khi bật Bluetooth/BLE.
 *     Vì vậy BẮT BUỘC phải dùng các chân thuộc ADC1 (GPIO 32, 33, 34, 35, 36, 39).
 *
 * 2. TRẠNG THÁI ĐÈN LED BUILT-IN (GPIO 2):
 *    - Nhấp nháy nhanh (150 ms) : Đang quét tìm hoặc đang kết nối lại với HC-05.
 *    - Sáng đứng (Solid ON)     : Đã kết nối BLE thành công với xe STM32.
 *
 * 3. GIAO THỨC TRUYỀN XUỐNG STM32 (Tần số 20 Hz - Chu kỳ 50 ms):
 *    - Khung lệnh: "J:<velPercent>,<turnPercent>\r\n" (VD: "J:75,-40\r\n")
 * =============================================================================
 */

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>

/* ==================== 1. CẤU HÌNH CHÂN PHẦN CỨNG ==================== */
#define PIN_JOY_VRX             34      /* ADC1_CH6: Trục dọc (Tiến/Lùi) */
#define PIN_JOY_VRY             35      /* ADC1_CH7: Trục ngang (Trái/Phải) */
#define PIN_JOY_SW              32      /* Nút nhấn trên cần Joystick (Active LOW) */
#define PIN_LED_BUILTIN         2       /* LED Built-In trên ESP32 DevKit V1 */

/* ==================== 2. CẤU HÌNH BLE MỤC TIÊU (HC-05) ==================== */
#define TARGET_BLE_MAC          "19:36:b9:1a:5b:79"
#define TARGET_BLE_NAME         "HC-05"

static BLEUUID SERVICE_UUID("0000ffe0-0000-1000-8000-00805f9b34fb");
static BLEUUID CHAR_NOTIFY_UUID("0000ffe1-0000-1000-8000-00805f9b34fb"); /* Handle 15: RX + TX */
static BLEUUID CHAR_WRITE_UUID("0000ffe2-0000-1000-8000-00805f9b34fb");  /* Handle 18: TX */

/* ==================== 3. CẤU HÌNH ADC, DEADBAND & TẦN SỐ GỬI ==================== */
#define ADC_MAX_VAL             4095    /* Độ phân giải ADC 12-bit (0..4095) */
#define JOY_DEADBAND_ADC        220     /* Vùng chết quanh tâm (±220 mẫu ADC ~ ±5.4%) */
#define EMA_ALPHA               0.35f   /* Hệ số lọc nhiễu EMA cho ADC */

/* Đảo chiều trục nếu bạn lắp ngược chiều Joystick (1 hoặc -1) */
#define INVERT_VEL_AXIS         1
#define INVERT_TURN_AXIS        1

#define TX_INTERVAL_MS          100     /* Chu kỳ gửi tối đa khi đang gạt cần: 100 ms (10 Hz) */
#define JOY_CHANGE_THRESHOLD    2       /* Chỉ gửi khi giá trị thay đổi >= 2% (chống nghẽn BLE) */
#define LED_BLINK_INTERVAL_MS   150     /* Tốc độ nháy LED khi đang tìm thiết bị */
#define BLE_SCAN_TIME_SEC       3       /* Thời gian mỗi đợt quét BLE (giây) */

/* Đặt = 1 nếu muốn ESP32 nhận cả luồng Telemetry RESP: từ STM32;
 * Đặt = 0 (Khuyên dùng) để dành 100% băng thông BLE cho lệnh điều khiển Joystick, tránh treo HC-05 */
#define ENABLE_TELEMETRY_RX     0

/* ==================== 4. BIẾN TOÀN CỤC ==================== */
static BLEAdvertisedDevice*     pTargetDevice       = nullptr;
static BLEClient*               pBleClient          = nullptr;
static BLERemoteCharacteristic* pWriteChar          = nullptr;
static BLERemoteCharacteristic* pNotifyChar         = nullptr;

static volatile bool            bleConnected        = false;
static volatile bool            doConnect           = false;

/* Giá trị tâm thực tế của Joystick (được tự động đo lúc khởi động) */
static int                      joyCenterX          = 2048;
static int                      joyCenterY          = 2048;
static float                    filteredAdcX        = 2048.0f;
static float                    filteredAdcY        = 2048.0f;

static uint32_t                 lastTxTimeMs        = 0;
static uint32_t                 lastLedToggleMs     = 0;
static bool                     ledState            = false;

/* ==================== 5. CALLBACK NHẬN TELEMETRY TỪ STM32 ==================== */
static void notifyCallback(BLERemoteCharacteristic* pBLERemoteCharacteristic,
                           uint8_t* pData, size_t length, bool isNotify)
{
    /* Chuyển tiếp toàn bộ dữ liệu RESP: / ACK: từ STM32 ra cổng USB Serial của ESP32 */
    Serial.write(pData, length);
}

/* ==================== 6. CALLBACK TRẠNG THÁI KẾT NỐI BLE ==================== */
class MyClientCallback : public BLEClientCallbacks
{
    void onConnect(BLEClient* pclient) override
    {
        bleConnected = true;
    }

    void onDisconnect(BLEClient* pclient) override
    {
        bleConnected = false;
        pWriteChar   = nullptr;
        pNotifyChar  = nullptr;
        digitalWrite(PIN_LED_BUILTIN, LOW);
        Serial.println("\n[BLE] -> Mất kết nối với HC-05! Đang chuẩn bị quét lại...");
    }
};

/* ==================== 7. CALLBACK QUÉT TÌM THIẾT BỊ HC-05 ==================== */
class MyAdvertisedDeviceCallbacks : public BLEAdvertisedDeviceCallbacks
{
    void onResult(BLEAdvertisedDevice advertisedDevice) override
    {
        String devMac  = advertisedDevice.getAddress().toString().c_str();
        String devName = advertisedDevice.haveName() ? advertisedDevice.getName().c_str() : "";
        devMac.toLowerCase();

        /* Kiểm tra khớp địa chỉ MAC hoặc khớp tên "HC-05" */
        if (devMac == TARGET_BLE_MAC || devName == TARGET_BLE_NAME)
        {
            Serial.printf("[BLE] + Đã tìm thấy mục tiêu: %s [%s]\n",
                          devName.c_str(), devMac.c_str());

            BLEDevice::getScan()->stop();
            if (pTargetDevice != nullptr)
            {
                delete pTargetDevice;
            }
            pTargetDevice = new BLEAdvertisedDevice(advertisedDevice);
            doConnect     = true;
        }
    }
};

/* ==================== 8. HÀM THIẾT LẬP KẾT NỐI GATT TỚI HC-05 ==================== */
bool connectToHC05()
{
    if (pTargetDevice == nullptr)
    {
        return false;
    }

    /* BẮT BUỘC: Đợi 200ms sau khi dừng Scan để Bluedroid stack giải phóng hoàn toàn kênh Radio */
    BLEDevice::getScan()->stop();
    delay(200);

    Serial.printf("[BLE] * Đang kết nối tới %s (AddrType: %d)...\n",
                  pTargetDevice->getAddress().toString().c_str(),
                  (int)pTargetDevice->getAddressType());

    /* Luôn tạo mới BLEClient nếu lần trước kết nối lỗi để tránh kẹt trạng thái gattc_if */
    if (pBleClient != nullptr)
    {
        if (pBleClient->isConnected())
        {
            pBleClient->disconnect();
        }
        delete pBleClient;
        pBleClient = nullptr;
    }

    pBleClient = BLEDevice::createClient();
    pBleClient->setClientCallbacks(new MyClientCallback());

    /* Thử kết nối theo Address Type quảng bá; nếu thất bại thử ép kiểu PUBLIC rồi RANDOM */
    bool connected = pBleClient->connect(pTargetDevice);
    if (!connected)
    {
        Serial.println("[BLE] * Thử lại với BLE_ADDR_TYPE_PUBLIC...");
        delay(150);
        connected = pBleClient->connect(pTargetDevice->getAddress(), BLE_ADDR_TYPE_PUBLIC);
    }
    if (!connected)
    {
        Serial.println("[BLE] * Thử lại với BLE_ADDR_TYPE_RANDOM...");
        delay(150);
        connected = pBleClient->connect(pTargetDevice->getAddress(), BLE_ADDR_TYPE_RANDOM);
    }

    if (!connected)
    {
        Serial.println("[BLE] ! Kết nối thất bại.");
        return false;
    }

    /* Đợi 200ms để module HC-05 ổn định kết nối trước khi truy vấn bảng GATT */
    delay(200);

    /* Tìm Service 0xFFE0 */
    BLERemoteService* pRemoteService = pBleClient->getService(SERVICE_UUID);
    if (pRemoteService == nullptr)
    {
        Serial.println("[BLE] ! Không tìm thấy Service 0xFFE0.");
        pBleClient->disconnect();
        return false;
    }

    /* Tìm Characteristic gửi lệnh 0xFFE2 (ưu tiên) hoặc 0xFFE1 */
    pWriteChar = pRemoteService->getCharacteristic(CHAR_WRITE_UUID);
    if (pWriteChar == nullptr)
    {
        pWriteChar = pRemoteService->getCharacteristic(CHAR_NOTIFY_UUID);
    }

    if (pWriteChar == nullptr)
    {
        Serial.println("[BLE] ! Không tìm thấy Characteristic 0xFFE2 / 0xFFE1.");
        pBleClient->disconnect();
        return false;
    }

    /* Chỉ đăng ký nhận Notify từ 0xFFE1 khi ENABLE_TELEMETRY_RX == 1
     * (Tránh việc STM32 bắn 25Hz RESP: làm tràn bộ đệm BLE của HC-05 và ESP32) */
#if ENABLE_TELEMETRY_RX
    pNotifyChar = pRemoteService->getCharacteristic(CHAR_NOTIFY_UUID);
    if (pNotifyChar != nullptr && pNotifyChar->canNotify())
    {
        pNotifyChar->registerForNotify(notifyCallback);
    }
#endif

    bleConnected = true;
    /* Sáng đứng LED Built-in báo hiệu kết nối thành công */
    digitalWrite(PIN_LED_BUILTIN, HIGH);
    Serial.println("[BLE] + ĐÃ KẾT NỐI THÀNH CÔNG! Sẵn sàng gửi lệnh Joystick.");
    return true;
}

/* ==================== 9. HIỆU CHUẨN TÂM JOYSTICK TỰ ĐỘNG ==================== */
void calibrateJoystickCenter()
{
    Serial.println("[JOY] * Đang đo vị trí tâm Joystick (vui lòng thả tay khỏi cần gạt)...");
    long sumX = 0;
    long sumY = 0;
    const int samples = 64;

    for (int i = 0; i < samples; i++)
    {
        sumX += analogRead(PIN_JOY_VRX);
        sumY += analogRead(PIN_JOY_VRY);
        delay(5);
    }

    joyCenterX   = (int)(sumX / samples);
    joyCenterY   = (int)(sumY / samples);
    filteredAdcX = (float)joyCenterX;
    filteredAdcY = (float)joyCenterY;

    Serial.printf("[JOY] + Tâm hiệu chuẩn: CenterX = %d, CenterY = %d (Deadband = ±%d)\n",
                  joyCenterX, joyCenterY, JOY_DEADBAND_ADC);
}

/* ==================== 10. CÔNG THỨC ÁNH XẠ CÓ BÙ VÙNG CHẾT (DEADBAND) ==================== */
/**
 * @brief   Ánh xạ giá trị ADC [0..4095] sang phần trăm [-100..+100] có bù vùng chết (Deadband).
 * @details Công thức ánh xạ tuyến tính từng khúc (Piecewise Linear Mapping):
 *          - Gọi delta = adcVal - center
 *          - Nếu |delta| <= deadband:
 *              output = 0
 *          - Nếu delta > deadband (đẩy tiến):
 *              output = + ((delta - deadband) / (ADC_MAX - (center + deadband))) * 100
 *          - Nếu delta < -deadband (kéo lùi):
 *              output = - ((|delta| - deadband) / (center - deadband)) * 100
 *
 *          Ưu điểm:
 *          1. Loại bỏ hoàn toàn hiện tượng trôi tâm (Stick Drift) khi buông tay.
 *          2. Trừ đi `deadband` ở tử số giúp đầu ra bắt đầu mượt từ 1% ngay tại
 *             mép ngoài vùng chết, không bị giật cục (không nhảy vọt từ 0% lên 15%).
 *          3. Tự động bù bất đối xứng khi tâm thực tế (VD: 1920) lệch khỏi điểm giữa 2048.
 */
int8_t mapJoystickWithDeadband(int adcVal, int center, int deadband)
{
    int delta = adcVal - center;

    /* 1. Nằm trong vùng chết (Deadband) -> Trả về 0% tuyệt đối */
    if (abs(delta) <= deadband)
    {
        return 0;
    }

    float norm = 0.0f;

    /* 2. Nửa dương: Từ (center + deadband) đến 4095 -> Ánh xạ sang (0 .. +100] */
    if (delta > deadband)
    {
        int spanPos = ADC_MAX_VAL - (center + deadband);
        if (spanPos <= 0) spanPos = 1;
        norm = ((float)(delta - deadband) / (float)spanPos) * 100.0f;
    }
    /* 3. Nửa âm: Từ (center - deadband) về 0 -> Ánh xạ sang [-100 .. 0) */
    else
    {
        int spanNeg = center - deadband;
        if (spanNeg <= 0) spanNeg = 1;
        norm = -((float)(abs(delta) - deadband) / (float)spanNeg) * 100.0f;
    }

    /* 4. Bão hòa (Clamp) trong khoảng [-100, 100] */
    if (norm > 100.0f)  norm = 100.0f;
    if (norm < -100.0f) norm = -100.0f;

    return (int8_t)roundf(norm);
}

/* ==================== 11. CẬP NHẬT HIỂN THỊ LED BUILT-IN ==================== */
void updateStatusLed()
{
    if (bleConnected)
    {
        /* Đã kết nối: LED sáng đứng */
        digitalWrite(PIN_LED_BUILTIN, HIGH);
    }
    else
    {
        /* Chưa kết nối: LED nhấp nháy nhanh (150 ms) */
        uint32_t now = millis();
        if (now - lastLedToggleMs >= LED_BLINK_INTERVAL_MS)
        {
            lastLedToggleMs = now;
            ledState = !ledState;
            digitalWrite(PIN_LED_BUILTIN, ledState ? HIGH : LOW);
        }
    }
}

/* ==================== 12. SETUP & MAIN LOOP ==================== */
void setup()
{
    Serial.begin(115200);
    delay(200);
    Serial.println("\n=======================================================");
    Serial.println("  ESP32 BLE JOYSTICK CONTROLLER -> STM32 BALANCING BOT ");
    Serial.println("=======================================================");

    /* Cấu hình GPIO */
    pinMode(PIN_LED_BUILTIN, OUTPUT);
    digitalWrite(PIN_LED_BUILTIN, LOW);
    pinMode(PIN_JOY_SW, INPUT_PULLUP);

    /* Cấu hình độ phân giải ADC 12-bit (0..4095) và độ suy hao 11dB (0..3.3V) */
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);

    /* Đo tâm Joystick lúc khởi động */
    calibrateJoystickCenter();

    /* Khởi tạo BLE Client */
    BLEDevice::init("ESP32_Joy_Controller");
    BLEScan* pBLEScan = BLEDevice::getScan();
    pBLEScan->setAdvertisedDeviceCallbacks(new MyAdvertisedDeviceCallbacks());
    pBLEScan->setInterval(100);
    pBLEScan->setWindow(99);
    pBLEScan->setActiveScan(false); /* Passive scan giúp bắt kết nối với HC-05 BLE ổn định hơn */
}

void loop()
{
    /* 1. Cập nhật trạng thái LED Built-In */
    updateStatusLed();

    /* 2. Xử lý kết nối / tự động kết nối lại BLE */
    if (doConnect)
    {
        doConnect = false;
        if (connectToHC05())
        {
            return;
        }
        delay(500);
    }

    if (!bleConnected)
    {
        Serial.println("[BLE] * Đang quét tìm module HC-05...");
        digitalWrite(PIN_LED_BUILTIN, !digitalRead(PIN_LED_BUILTIN));
        BLEDevice::getScan()->start(BLE_SCAN_TIME_SEC, false);
        BLEDevice::getScan()->clearResults();
        return;
    }

    /* 3. Đọc liên tục và lọc nhiễu EMA cho 2 trục ADC Joystick */
    int rawX = analogRead(PIN_JOY_VRX);
    int rawY = analogRead(PIN_JOY_VRY);

    filteredAdcX = EMA_ALPHA * (float)rawX + (1.0f - EMA_ALPHA) * filteredAdcX;
    filteredAdcY = EMA_ALPHA * (float)rawY + (1.0f - EMA_ALPHA) * filteredAdcY;

    /* 4. Truyền khung lệnh "J:vel,turn\r\n" thông minh (Chống nghẽn & chống treo FIFO của HC-05) */
    uint32_t now = millis();
    if (now - lastTxTimeMs >= TX_INTERVAL_MS)
    {
        lastTxTimeMs = now;

        static int8_t lastSentVel  = 0;
        static int8_t lastSentTurn = 0;
        static uint8_t zeroStopRepeat = 0;

        int8_t velPercent  = 0;
        int8_t turnPercent = 0;

        /* Nếu người dùng nhấn nút SW trên Joystick -> Phanh dừng khẩn cấp (0, 0) */
        if (digitalRead(PIN_JOY_SW) == LOW)
        {
            velPercent  = 0;
            turnPercent = 0;
        }
        else
        {
            velPercent  = INVERT_VEL_AXIS  * mapJoystickWithDeadband((int)filteredAdcX, joyCenterX, JOY_DEADBAND_ADC);
            turnPercent = INVERT_TURN_AXIS * mapJoystickWithDeadband((int)filteredAdcY, joyCenterY, JOY_DEADBAND_ADC);
        }

        bool isZero = (velPercent == 0 && turnPercent == 0);
        bool hasChanged = (abs(velPercent - lastSentVel) >= JOY_CHANGE_THRESHOLD) ||
                          (abs(turnPercent - lastSentTurn) >= JOY_CHANGE_THRESHOLD);

        bool shouldSend = false;

        if (!isZero)
        {
            /* Đang gạt cần: gửi khi có thay đổi góc gạt (>= 2%) */
            if (hasChanged)
            {
                shouldSend = true;
            }
            zeroStopRepeat = 2; /* Khi buông tay về (0,0), sẽ gửi chốt lệnh dừng J:0,0 đúng 2 lần */
        }
        else if (zeroStopRepeat > 0)
        {
            /* Cần vừa trở về tâm (0,0): gửi lệnh dừng J:0,0 rồi ngừng spam để giải phóng BLE */
            shouldSend = true;
            zeroStopRepeat--;
        }

        if (shouldSend && pWriteChar != nullptr)
        {
            lastSentVel  = velPercent;
            lastSentTurn = turnPercent;

            char cmdFrame[20];
            int len = snprintf(cmdFrame, sizeof(cmdFrame), "J:%d,%d\r\n", velPercent, turnPercent);
            if (len > 0)
            {
                pWriteChar->writeValue((uint8_t*)cmdFrame, (size_t)len, true);
                Serial.printf("[TX] -> %s", cmdFrame);
            }
        }
    }
}