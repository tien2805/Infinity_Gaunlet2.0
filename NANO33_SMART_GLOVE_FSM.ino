// ============================================================
// SMART HEALTH GAUNTLET - FSM Architecture v2.0
// Target: Arduino Nano 33 BLE
// Sensors: 5x MPU6050 via TCA9548A + 4x TTP223 + Coin Motor
// ============================================================

#include <ArduinoBLE.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <MadgwickAHRS.h>

// ============================================================
// FINITE STATE MACHINE (FSM) - TRẠNG THÁI HỆ THỐNG
// ============================================================
enum SystemState {
  STATE_INIT,           // Khởi tạo phần cứng, quét I2C
  STATE_CALIBRATING,    // Lấy mẫu tĩnh trừ offset Gyroscope
  STATE_ADVERTISING,    // Phát sóng BLE, chờ Dashboard kết nối
  STATE_STREAMING,      // Truyền dữ liệu real-time 50Hz
  STATE_ERROR           // Lỗi phần cứng nghiêm trọng
};

SystemState currentState = STATE_INIT;

// ============================================================
// CẤU HÌNH PHẦN CỨNG
// ============================================================
Adafruit_MPU6050 mpu;

#define TCAADDR 0x70
#define NUM_SENSORS 5

bool mpu_active[NUM_SENSORS] = {false, false, false, false, false};
int activeSensorCount = 0;

Madgwick filter[NUM_SENSORS];

// BLE
BLEService gauntletService("4fafc201-1fb5-459e-8fcc-c5c9c331914b");
BLEStringCharacteristic dataChar("beb5483e-36e1-4688-b7f5-ea07361b26a8", BLERead | BLENotify, 200);

// Touch Pads (TTP223 - Active HIGH)
// Pin 5 bị bỏ qua vì đã dùng cho motorPin
const int padIndex  = 2;   // TTP223 #1 - Ngón trỏ
const int padMiddle = 3;   // TTP223 #2 - Ngón giữa
const int padRing   = 4;   // TTP223 #3 - Ngón áp út
const int padPinky  = 6;   // TTP223 #4 - Ngón út

// Motor rung (Haptic Feedback)
const int motorPin = 5;

// ============================================================
// TIMING - Non-blocking (FIX #1: Thay thế delay(20) gây sai dt)
// ============================================================
const unsigned long SAMPLE_INTERVAL_MS = 20; // 50Hz
unsigned long previousSampleMillis = 0;

// ============================================================
// CALIBRATION - Trừ offset Gyroscope khi khởi động
// ============================================================
#define CALIBRATION_SAMPLES 100
float gyroOffset[NUM_SENSORS][3];
float gyroSum[NUM_SENSORS][3];
int calibrationCount = 0;

// ============================================================
// LED báo trạng thái (LED_BUILTIN trên Nano 33 BLE)
// ============================================================
unsigned long lastBlinkMillis = 0;
bool ledState = false;



// ============================================================
// HÀM TIỆN ÍCH
// ============================================================

void tcaselect(uint8_t i) {
  if (i > 7) return;
  Wire.beginTransmission(TCAADDR);
  Wire.write(1 << i);
  Wire.endTransmission();
}

// Chuyển Euler → Quaternion (ZYX Convention)
// Dùng khi thư viện Madgwick không expose trực tiếp q0-q3
void eulerToQuaternion(float rollDeg, float pitchDeg, float yawDeg,
                       float &qw, float &qx, float &qy, float &qz) {
  float r = rollDeg  * 0.0174533f;
  float p = pitchDeg * 0.0174533f;
  float y = yawDeg   * 0.0174533f;

  float cr = cos(r * 0.5f); float sr = sin(r * 0.5f);
  float cp = cos(p * 0.5f); float sp = sin(p * 0.5f);
  float cy = cos(y * 0.5f); float sy = sin(y * 0.5f);

  qw = cr * cp * cy + sr * sp * sy;
  qx = sr * cp * cy - cr * sp * sy;
  qy = cr * sp * cy + sr * cp * sy;
  qz = cr * cp * sy - sr * sp * cy;
}

// Chuẩn hóa Quaternion về ||q||=1 (FIX #2: chống sai số tích lũy)
void normalizeQuaternion(float &qw, float &qx, float &qy, float &qz) {
  float norm = sqrt(qw*qw + qx*qx + qy*qy + qz*qz);
  if (norm < 0.0001f) { qw = 1.0f; qx = qy = qz = 0.0f; return; }
  float inv = 1.0f / norm;
  qw *= inv; qx *= inv; qy *= inv; qz *= inv;
}

// ============================================================
// FSM STATE HANDLERS
// ============================================================

// --- STATE_INIT ---
void handleInit() {
  activeSensorCount = 0;

  pinMode(padIndex, INPUT);
  pinMode(padMiddle, INPUT);
  pinMode(padRing, INPUT);
  pinMode(padPinky, INPUT);
  pinMode(motorPin, OUTPUT);
  digitalWrite(motorPin, LOW);
  pinMode(LED_BUILTIN, OUTPUT);

  // Quét 5 kênh TCA9548A tìm MPU6050
  for (uint8_t t = 0; t < NUM_SENSORS; t++) {
    tcaselect(t);
    if (!mpu.begin()) {
      Serial.print("[INIT] MPU6050 FAIL @ ch"); Serial.println(t);
      mpu_active[t] = false;
    } else {
      Serial.print("[INIT] MPU6050 OK   @ ch"); Serial.println(t);
      mpu_active[t] = true;
      activeSensorCount++;
      mpu.setGyroRange(MPU6050_RANGE_500_DEG);
      mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
      mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    }
    filter[t].begin(50);
  }

  if (activeSensorCount == 0) {
    Serial.println("[INIT] CRITICAL: No MPU6050 found!");
    currentState = STATE_ERROR;
    return;
  }

  // Reset calibration accumulators
  calibrationCount = 0;
  for (uint8_t t = 0; t < NUM_SENSORS; t++) {
    for (uint8_t ax = 0; ax < 3; ax++) {
      gyroSum[t][ax]    = 0.0f;
      gyroOffset[t][ax] = 0.0f;
    }
  }

  Serial.print("[INIT] Sensors active: "); Serial.println(activeSensorCount);
  Serial.println("[INIT] -> CALIBRATING");
  currentState = STATE_CALIBRATING;
}

// --- STATE_CALIBRATING ---
void handleCalibrating() {
  // Nháy LED nhanh (100ms) báo đang hiệu chuẩn
  unsigned long now = millis();
  if (now - lastBlinkMillis >= 100) {
    lastBlinkMillis = now;
    ledState = !ledState;
    digitalWrite(LED_BUILTIN, ledState);
  }

  // Non-blocking sampling
  if (now - previousSampleMillis < SAMPLE_INTERVAL_MS) return;
  previousSampleMillis = now;

  if (calibrationCount < CALIBRATION_SAMPLES) {
    for (uint8_t t = 0; t < NUM_SENSORS; t++) {
      if (!mpu_active[t]) continue;
      tcaselect(t);
      sensors_event_t a, g, temp;
      mpu.getEvent(&a, &g, &temp);
      gyroSum[t][0] += g.gyro.x;
      gyroSum[t][1] += g.gyro.y;
      gyroSum[t][2] += g.gyro.z;
    }
    calibrationCount++;
    if (calibrationCount % 25 == 0) {
      Serial.print("[CAL] "); Serial.print(calibrationCount);
      Serial.print("/"); Serial.println(CALIBRATION_SAMPLES);
    }
  } else {
    // Tính trung bình offset
    for (uint8_t t = 0; t < NUM_SENSORS; t++) {
      if (!mpu_active[t]) continue;
      for (uint8_t ax = 0; ax < 3; ax++) {
        gyroOffset[t][ax] = gyroSum[t][ax] / (float)CALIBRATION_SAMPLES;
      }
    }

    // Rung motor 200ms báo hoàn tất
    digitalWrite(motorPin, HIGH);
    delay(200);
    digitalWrite(motorPin, LOW);
    digitalWrite(LED_BUILTIN, LOW);

    Serial.println("[CAL] Done -> ADVERTISING");
    currentState = STATE_ADVERTISING;
  }
}

// --- STATE_ADVERTISING ---
void handleAdvertising() {
  // Nháy LED chậm (500ms) báo đang chờ kết nối
  unsigned long now = millis();
  if (now - lastBlinkMillis >= 500) {
    lastBlinkMillis = now;
    ledState = !ledState;
    digitalWrite(LED_BUILTIN, ledState);
  }

  // Polling non-blocking cho BLE stack
  BLE.poll();
  BLEDevice central = BLE.central();
  if (central && central.connected()) {
    Serial.print("[ADV] Connected: "); Serial.println(central.address());
    digitalWrite(LED_BUILTIN, HIGH); // Sáng liên tục = đã nối
    previousSampleMillis = millis(); // Reset timer
    currentState = STATE_STREAMING;
  }
}

// --- STATE_STREAMING ---
void handleStreaming() {
  BLE.poll();

  BLEDevice central = BLE.central();
  if (!central || !central.connected()) {
    Serial.println("[STREAM] Disconnected -> ADVERTISING");
    digitalWrite(LED_BUILTIN, LOW);
    currentState = STATE_ADVERTISING;
    return;
  }

  // FIX #1: Non-blocking timing thay vì delay(20)
  unsigned long now = millis();
  if (now - previousSampleMillis < SAMPLE_INTERVAL_MS) return;
  previousSampleMillis = now;

  // FIX #3: Dùng char[] cố định thay vì String += (chống Heap Fragmentation)
  char payload[200];
  int pos = 0;

  for (uint8_t t = 0; t < NUM_SENSORS; t++) {
    float qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f;

    if (mpu_active[t]) {
      tcaselect(t);
      sensors_event_t a, g, temp;
      mpu.getEvent(&a, &g, &temp);

      // Trừ offset đã hiệu chuẩn + chuyển rad/s → deg/s
      float gx = (g.gyro.x - gyroOffset[t][0]) * 57.2958f;
      float gy = (g.gyro.y - gyroOffset[t][1]) * 57.2958f;
      float gz = (g.gyro.z - gyroOffset[t][2]) * 57.2958f;

      // Chuyển m/s² → g-force
      float ax = a.acceleration.x / 9.81f;
      float ay = a.acceleration.y / 9.81f;
      float az = a.acceleration.z / 9.81f;

      filter[t].updateIMU(gx, gy, gz, ax, ay, az);

      // Lấy Euler rồi chuyển sang Quaternion
      // TIP: Nếu thư viện của bạn expose q0-q3 public, thay bằng:
      //   qw = filter[t].q0; qx = filter[t].q1;
      //   qy = filter[t].q2; qz = filter[t].q3;
      // để tránh Gimbal Lock hoàn toàn.
      float roll  = filter[t].getRoll();
      float pitch = filter[t].getPitch();
      float yaw   = filter[t].getYaw();
      eulerToQuaternion(roll, pitch, yaw, qw, qx, qy, qz);

      // FIX #2: Chuẩn hóa quaternion chống sai số tích lũy
      normalizeQuaternion(qw, qx, qy, qz);

    } else {
      qw = 1.0f;
      qx = random(-5, 6) / 100.0f;
      qy = random(-5, 6) / 100.0f;
      qz = random(-5, 6) / 100.0f;
    }

    // FIX #4: 4 chữ số thập phân thay vì 2 (giảm jitter 3D)
    // ARM (nRF52840) hỗ trợ float trong snprintf — không cần dtostrf
    pos += snprintf(payload + pos, sizeof(payload) - pos,
                    "%.4f,%.4f,%.4f,%.4f_", qw, qx, qy, qz);
  }

  // Touch pads (4 ngón: Index, Middle, Ring, Pinky)
  pos += snprintf(payload + pos, sizeof(payload) - pos, "|T:%d,%d,%d,%d",
                  digitalRead(padIndex), digitalRead(padMiddle),
                  digitalRead(padRing), digitalRead(padPinky));

  dataChar.writeValue(payload);
}

// --- STATE_ERROR ---
void handleError() {
  // Nháy LED rất nhanh (50ms) báo lỗi nghiêm trọng
  unsigned long now = millis();
  if (now - lastBlinkMillis >= 50) {
    lastBlinkMillis = now;
    ledState = !ledState;
    digitalWrite(LED_BUILTIN, ledState);
  }
}

// ============================================================
// ARDUINO ENTRY POINTS
// ============================================================
void setup() {
  Serial.begin(115200);
  Wire.begin();

  // Khởi tạo BLE ngay trong setup() để luôn phát sóng
  // dù cảm biến có lỗi hay không (giống code gốc)
  if (!BLE.begin()) {To
    Serial.println("[SETUP] BLE init FAILED!");
    while (1); // Dừng nếu BLE hỏng
  }
  BLE.setLocalName("Smart Health Gauntlet");
  BLE.setAdvertisedService(gauntletService);
  gauntletService.addCharacteristic(dataChar);
  BLE.addService(gauntletService);
  BLE.advertise();

  Serial.println("=== Smart Health Gauntlet FSM v2.0 ===");
  Serial.println("[SETUP] BLE Advertising started.");
  currentState = STATE_INIT;
}

void loop() {
  switch (currentState) {
    case STATE_INIT:        handleInit();        break;
    case STATE_CALIBRATING: handleCalibrating(); break;
    case STATE_ADVERTISING: handleAdvertising(); break;
    case STATE_STREAMING:   handleStreaming();    break;
    case STATE_ERROR:       handleError();       break;
  }
}
