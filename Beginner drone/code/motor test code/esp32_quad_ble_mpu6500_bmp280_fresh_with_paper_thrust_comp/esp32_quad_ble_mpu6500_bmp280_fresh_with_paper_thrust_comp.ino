/*
  ESP32 + MPU6500 + BMP280 Quad Flight Controller (BLE control)
  - Quad X mixer
  - Angle mode (default) + Rate mode (optional)
  - Rate PID with:
      * Gyro LPF (PT1)
      * D-term LPF (PT1) on measurement derivative
      * Yaw I-term gating (only integrates when yaw stick centered)
  - Altitude hold (BMP280) with target slew using throttle stick (optional)
  - ESC output via LEDC PWM (50 Hz, 1000–2000 us)

  SAFETY:
  - REMOVE PROPS for first tests.
  - Use a current-limited power supply if possible.
  - Verify motor order and directions before any attempt to fly.
*/

#include <Arduino.h>
#include <Wire.h>

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

#include <Adafruit_BMP280.h>

// ----------------------------- Pins / Frame -----------------------------
static const int M1_PIN = 32; // Front Left  (CW)
static const int M2_PIN = 33; // Front Right (CCW)
static const int M3_PIN = 25; // Rear  Right (CW)
static const int M4_PIN = 26; // Rear  Left  (CCW)

// ----------------------------- User-tunable settings -----------------------------
#define LOOP_HZ                  500.0f
#define LOOP_DT                  (1.0f / LOOP_HZ)

#define ESC_MIN_US               1000
#define ESC_MAX_US               2000
#define ESC_IDLE_US              1080   // idle when armed (tune for your ESCs)
#define ESC_FREQ_HZ              50
#define ESC_RES_BITS             16     // duty resolution

#define RX_TIMEOUT_MS            350    // failsafe: no BLE packet => disarm

// Stick scaling (what the BLE sender should use)
#define THR_MIN                  0      // throttle units
#define THR_MAX                  1000
#define STICK_MAX                500    // roll/pitch/yaw units are -500..+500

#define STICK_DEADBAND           12     // stick deadband (units)
#define YAW_I_GATE_DEADBAND      18     // yaw I integrates only inside this band

// IMU config
#define MPU6500_ADDR             0x68
#define GYRO_FS_DPS              2000.0f   // ±2000 dps
#define ACC_FS_G                 4.0f      // ±4g

#define GYRO_LPF_HZ              80.0f     // PT1 on gyro (helps noise)
#define DTERM_LPF_HZ             35.0f     // PT1 on d(gyro)/dt (D-term)

// Attitude estimation (complementary filter)
#define ATT_TAU_SEC              0.6f      // larger = more gyro, smaller = more accel

// Angle mode limits
#define MAX_TILT_DEG             35.0f
#define ANGLE_TO_RATE_GAIN       6.0f      // converts angle error (deg) -> rate setpoint (deg/s)
#define MAX_RATE_DEG_S           220.0f     // clamps desired rate

// PID gains (START CONSERVATIVE; tune on the bench, then hover)
struct PIDGains { float kp, ki, kd; };

static PIDGains rollG  = { 0.095f, 0.070f, 0.0024f };
static PIDGains pitchG = { 0.095f, 0.070f, 0.0024f };
static PIDGains yawG   = { 0.120f, 0.020f, 0.0000f };

#define ITERM_MAX               180.0f      // output units, clamps integrator
#define PID_OUT_MAX             450.0f      // max correction in "mix units" (mapped to us)

// Altitude hold (BMP280)
#define ENABLE_ALT_HOLD         1
#define ALT_HOLD_ARM_AT_M       1.0f        // only allow engage above this altitude
#define ALT_HOLD_STICK_BAND     80          // throttle must be near mid to engage
#define ALT_TARGET_SLEW_MPS     1.0f        // full stick changes target at this m/s
#define ALT_LPF_HZ              8.0f        // baro altitude smoothing

static PIDGains altG = { 2.2f, 0.7f, 0.0f }; // output is throttle-us offset (see scaling below)
#define ALT_ITERM_MAX_US        250.0f
#define ALT_OUT_MAX_US          350.0f

// ----------------------------- BLE UUIDs -----------------------------
// You can change these, but keep them consistent with your phone/ground-station app.
static const char* BLE_NAME             = "ESP32-QUAD";
static const char* SERVICE_UUID         = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
static const char* CTRL_CHAR_UUID       = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"; // write
static const char* TELEMETRY_CHAR_UUID  = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"; // notify

// Control flags
enum : uint16_t {
  FLAG_ARM        = 1 << 0,
  FLAG_ALT_HOLD   = 1 << 1,
  FLAG_ANGLE_MODE = 1 << 2, // 1=Angle, 0=Rate
};

// Control packet format (little-endian, 10 bytes)
#pragma pack(push, 1)
struct ControlPacket {
  int16_t thr;   // 0..1000
  int16_t roll;  // -500..+500
  int16_t pitch; // -500..+500
  int16_t yaw;   // -500..+500
  uint16_t flags;
};
#pragma pack(pop)

// Telemetry packet (notify)
#pragma pack(push, 1)
struct TelemetryPacket {
  int16_t rollDeg_x10;
  int16_t pitchDeg_x10;
  int16_t yawRateDps_x10;
  int16_t altCm;          // filtered altitude relative to arming, in cm
  uint16_t stateBits;     // bit0=armed, bit1=altHoldActive, bit2=angleMode
  uint16_t rxAgeMs;       // ms since last RX
};
#pragma pack(pop)

// ----------------------------- Math helpers -----------------------------
static inline float clampf(float x, float lo, float hi) { return (x < lo) ? lo : (x > hi) ? hi : x; }
static inline float rad2deg(float r) { return r * 57.2957795f; }

static inline float tiltCompFactor(float rollDeg, float pitchDeg) {
  // Paper uses thrust scaling 1/(cosφ cosθ) to keep vertical lift when tilted.
  // Clamp to avoid blow-up near 90°.
  const float cr = cosf(rollDeg * 0.01745329252f);
  const float cp = cosf(pitchDeg * 0.01745329252f);
  float denom = cr * cp;
  if (denom < 0.35f) denom = 0.35f; // max ~2.86x boost
  return 1.0f / denom;
}

static inline int16_t applyDeadbandI16(int16_t v, int16_t db) {
  if (v > -db && v < db) return 0;
  return v;
}

// PT1 low-pass: y += a*(x - y), with a = dt/(tau+dt), tau = 1/(2πfc)
struct PT1 {
  float y = 0.0f;
  bool inited = false;

  float update(float x, float dt, float cutoffHz) {
    if (!inited) { y = x; inited = true; return y; }
    if (cutoffHz <= 0.0f) { y = x; return y; }
    const float tau = 1.0f / (2.0f * (float)M_PI * cutoffHz);
    const float a = dt / (tau + dt);
    y += a * (x - y);
    return y;
  }
};

// PID controller with:
// - integrator clamp
// - derivative of measurement (avoids kick): d = -kd * d(meas)/dt
// - optional integration enable flag
struct PID {
  PIDGains g{};
  float i = 0.0f;
  float prevMeas = 0.0f;
  PT1 dLpf;
  bool inited = false;

  void reset() { i = 0.0f; prevMeas = 0.0f; dLpf = PT1(); inited = false; }

  float update(float setpoint, float meas, float dt, bool integrate, float iMax, float outMax, float dLpfHz) {
    const float err = setpoint - meas;

    if (!inited) { prevMeas = meas; inited = true; }

    // I
    if (integrate) {
      i += g.ki * err * dt;
      i = clampf(i, -iMax, iMax);
    }

    // D on measurement
    const float dMeas = (meas - prevMeas) / dt;
    prevMeas = meas;
    float dTerm = -g.kd * dMeas;
    dTerm = dLpf.update(dTerm, dt, dLpfHz);

    // P + I + D
    float out = g.kp * err + i + dTerm;
    out = clampf(out, -outMax, outMax);
    return out;
  }
};

// ----------------------------- MPU6500 minimal driver -----------------------------
static void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU6500_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

static uint8_t mpuRead8(uint8_t reg) {
  Wire.beginTransmission(MPU6500_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6500_ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0;
}

static bool mpuReadBytes(uint8_t reg, uint8_t* buf, size_t n) {
  Wire.beginTransmission(MPU6500_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  size_t got = Wire.requestFrom(MPU6500_ADDR, (uint8_t)n);
  if (got != n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

struct ImuRaw { int16_t ax, ay, az, gx, gy, gz; };

// Convert scales
static const float GYRO_LSB_PER_DPS = 32768.0f / GYRO_FS_DPS;   // 2000 dps => 16.4 LSB/dps
static const float ACC_LSB_PER_G    = 32768.0f / ACC_FS_G;     // 4g => 8192 LSB/g

static float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0; // dps bias

static bool mpuInit() {
  // Wake up
  mpuWrite(0x6B, 0x00); // PWR_MGMT_1: wake
  delay(50);

  uint8_t who = mpuRead8(0x75); // WHO_AM_I
  if (who != 0x70 && who != 0x71 && who != 0x68) { // common MPU6500 values; clones vary
    Serial.print("MPU WHO_AM_I unexpected: 0x");
    Serial.println(who, HEX);
  }

  // Gyro FS = ±2000 dps (0x18)
  mpuWrite(0x1B, 0x18);

  // Accel FS = ±4g (0x08)
  mpuWrite(0x1C, 0x08);

  // CONFIG (0x1A): DLPF_CFG=3 ~ 44Hz
  mpuWrite(0x1A, 0x03);

  // Sample rate divider (1kHz/(1+div))
  mpuWrite(0x19, 0x00); // 1kHz

  return true;
}

static bool mpuRead(ImuRaw& r) {
  uint8_t b[14];
  if (!mpuReadBytes(0x3B, b, sizeof(b))) return false;

  r.ax = (int16_t)((b[0] << 8) | b[1]);
  r.ay = (int16_t)((b[2] << 8) | b[3]);
  r.az = (int16_t)((b[4] << 8) | b[5]);
  // temp b[6..7] ignored
  r.gx = (int16_t)((b[8] << 8) | b[9]);
  r.gy = (int16_t)((b[10] << 8) | b[11]);
  r.gz = (int16_t)((b[12] << 8) | b[13]);
  return true;
}

static void calibrateGyro(uint32_t ms = 2000) {
  Serial.println("Calibrating gyro... keep still.");
  const uint32_t start = millis();
  uint32_t n = 0;
  double sx = 0, sy = 0, sz = 0;

  while (millis() - start < ms) {
    ImuRaw r{};
    if (mpuRead(r)) {
      const float gx = (float)r.gx / GYRO_LSB_PER_DPS;
      const float gy = (float)r.gy / GYRO_LSB_PER_DPS;
      const float gz = (float)r.gz / GYRO_LSB_PER_DPS;
      sx += gx; sy += gy; sz += gz;
      n++;
    }
    delay(2);
  }

  if (n > 0) {
    gyroBiasX = (float)(sx / n);
    gyroBiasY = (float)(sy / n);
    gyroBiasZ = (float)(sz / n);
  }

  Serial.print("Gyro bias dps: ");
  Serial.print(gyroBiasX, 3); Serial.print(", ");
  Serial.print(gyroBiasY, 3); Serial.print(", ");
  Serial.println(gyroBiasZ, 3);
}

// ----------------------------- BMP280 -----------------------------
#define ENABLE_ALT_HOLD 1
#if ENABLE_ALT_HOLD
Adafruit_BMP280 bmp;
static bool bmpOk = false;
static float p0 = 101325.0f; // baseline pressure at arming (Pa)
static PT1 altLpf;
static float altM = 0.0f;    // filtered altitude (m), relative
static float altM_raw = 0.0f;

static float pressureToAlt(float p, float p0_) {
  // alt = 44330 * (1 - (p/p0)^(0.1903))
  if (p0_ <= 1.0f) return 0.0f;
  return 44330.0f * (1.0f - powf(p / p0_, 0.1903f));
}

static void bmpInit() {
  bmpOk = bmp.begin(0x76);
  if (!bmpOk) bmpOk = bmp.begin(0x77);

  if (!bmpOk) {
    Serial.println("BMP280 not found; alt hold disabled.");
    return;
  }

  bmp.setSampling(
    Adafruit_BMP280::MODE_NORMAL,
    Adafruit_BMP280::SAMPLING_X2,   // temp
    Adafruit_BMP280::SAMPLING_X16,  // pressure
    Adafruit_BMP280::FILTER_X16,
    Adafruit_BMP280::STANDBY_MS_10
  );

  Serial.println("BMP280 OK.");
}

static void bmpArmBaseline() {
  if (!bmpOk) return;
  double sp = 0;
  const int N = 40;
  for (int i = 0; i < N; i++) {
    sp += bmp.readPressure();
    delay(5);
  }
  p0 = (float)(sp / N);
  altLpf = PT1();
  altM = 0;
  altM_raw = 0;
  Serial.print("BMP baseline p0(Pa)="); Serial.println(p0, 1);
}

static void bmpUpdate(float dt) {
  if (!bmpOk) return;
  const float p = bmp.readPressure();
  altM_raw = pressureToAlt(p, p0);
  altM = altLpf.update(altM_raw, dt, ALT_LPF_HZ);
}
#endif

// ----------------------------- LEDC PWM (ESP32 core v2 + v3 compatible) -----------------------------
static inline uint32_t usToDuty(uint16_t us) {
  const uint32_t top = (1u << ESC_RES_BITS) - 1u;
  const uint32_t periodUs = 1000000u / ESC_FREQ_HZ;
  return (uint32_t)((uint64_t)us * top / periodUs);
}

static void pwmAttach(int pin, int channel) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttachChannel((uint8_t)pin, (uint32_t)ESC_FREQ_HZ, (uint8_t)ESC_RES_BITS, (int8_t)channel);
#else
  ledcSetup(channel, ESC_FREQ_HZ, ESC_RES_BITS);
  ledcAttachPin(pin, channel);
#endif
}

static void pwmWriteUs(int channel, uint16_t us) {
  us = (uint16_t)constrain(us, ESC_MIN_US, ESC_MAX_US);
  const uint32_t duty = usToDuty(us);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWriteChannel((uint8_t)channel, duty);
#else
  ledcWrite(channel, duty);
#endif
}

static void motorsInit() {
  pwmAttach(M1_PIN, 0);
  pwmAttach(M2_PIN, 1);
  pwmAttach(M3_PIN, 2);
  pwmAttach(M4_PIN, 3);

  pwmWriteUs(0, ESC_MIN_US);
  pwmWriteUs(1, ESC_MIN_US);
  pwmWriteUs(2, ESC_MIN_US);
  pwmWriteUs(3, ESC_MIN_US);
}

// ----------------------------- Flight state -----------------------------
static volatile int16_t rxThr = 0, rxRoll = 0, rxPitch = 0, rxYaw = 0;
static volatile uint16_t rxFlags = 0;
static volatile uint32_t rxLastMs = 0;

static bool bleConnected = false;

static bool armed = false;
static bool angleMode = true;

static float rollDeg = 0.0f, pitchDeg = 0.0f;
static float yawRateDps = 0.0f;

static PT1 gyroLpfX, gyroLpfY, gyroLpfZ;

// PIDs
static PID rollPid, pitchPid, yawPid;

#if ENABLE_ALT_HOLD
static PID altPid;
static bool altHoldActive = false;
static bool altHoldRequest = false;
static float altTargetM = 0.0f;
static float hoverThrottleUs = 0.0f;
#endif

// ----------------------------- BLE -----------------------------
BLECharacteristic* telemChar = nullptr;

class ServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override { (void)pServer; bleConnected = true; }
  void onDisconnect(BLEServer* pServer) override {
    (void)pServer;
    bleConnected = false;
    armed = false;
    BLEDevice::startAdvertising();
  }
};

class CtrlCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    std::string v = c->getValue();
    if (v.size() < sizeof(ControlPacket)) return;

    ControlPacket p{};
    memcpy(&p, v.data(), sizeof(ControlPacket));

    p.thr   = (int16_t)constrain(p.thr, THR_MIN, THR_MAX);
    p.roll  = (int16_t)constrain(p.roll, -STICK_MAX, STICK_MAX);
    p.pitch = (int16_t)constrain(p.pitch, -STICK_MAX, STICK_MAX);
    p.yaw   = (int16_t)constrain(p.yaw, -STICK_MAX, STICK_MAX);

    rxThr = p.thr;
    rxRoll = p.roll;
    rxPitch = p.pitch;
    rxYaw = p.yaw;
    rxFlags = p.flags;
    rxLastMs = millis();
  }
};

static void bleInit() {
  BLEDevice::init(BLE_NAME);
  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new ServerCB());

  BLEService* service = server->createService(SERVICE_UUID);

  BLECharacteristic* ctrlChar = service->createCharacteristic(
    CTRL_CHAR_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  ctrlChar->setCallbacks(new CtrlCB());

  telemChar = service->createCharacteristic(
    TELEMETRY_CHAR_UUID,
    BLECharacteristic::PROPERTY_NOTIFY
  );
  telemChar->addDescriptor(new BLE2902());

  service->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  adv->start();

  Serial.println("BLE started. Connect and write ControlPacket(10 bytes).");
}

// ----------------------------- Control helpers -----------------------------
static inline float stickToRateDps(int16_t stick) {
  return ((float)stick / (float)STICK_MAX) * MAX_RATE_DEG_S;
}

static inline float stickToAngleDeg(int16_t stick) {
  return ((float)stick / (float)STICK_MAX) * MAX_TILT_DEG;
}

static inline uint16_t thrToUs(int16_t thr) {
  const int32_t us = map(thr, THR_MIN, THR_MAX, ESC_MIN_US, ESC_MAX_US);
  return (uint16_t)constrain(us, ESC_MIN_US, ESC_MAX_US);
}

// ----------------------------- setup / loop -----------------------------
void setup() {
  Serial.begin(115200);
  delay(200);

  Wire.begin();
  Wire.setClock(400000);

  motorsInit();

  mpuInit();
  calibrateGyro(2000);

  rollPid.g  = rollG;
  pitchPid.g = pitchG;
  yawPid.g   = yawG;

#if ENABLE_ALT_HOLD
  altPid.g = altG;
  bmpInit();
#endif

  bleInit();

  Serial.println("Ready.");
}

static void writeMotors(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4) {
  pwmWriteUs(0, m1);
  pwmWriteUs(1, m2);
  pwmWriteUs(2, m3);
  pwmWriteUs(3, m4);
}

static void disarmNow() {
  armed = false;
  rollPid.reset();
  pitchPid.reset();
  yawPid.reset();
#if ENABLE_ALT_HOLD
  altPid.reset();
  altHoldActive = false;
  altHoldRequest = false;
#endif
  writeMotors(ESC_MIN_US, ESC_MIN_US, ESC_MIN_US, ESC_MIN_US);
}

static void sendTelemetry(uint32_t nowMs) {
  if (!telemChar || !bleConnected) return;

  const uint16_t rxAge = (uint16_t)constrain((int)(nowMs - rxLastMs), 0, 60000);
  TelemetryPacket t{};
  t.rollDeg_x10 = (int16_t)constrain((int)(rollDeg * 10.0f), -32768, 32767);
  t.pitchDeg_x10 = (int16_t)constrain((int)(pitchDeg * 10.0f), -32768, 32767);
  t.yawRateDps_x10 = (int16_t)constrain((int)(yawRateDps * 10.0f), -32768, 32767);
#if ENABLE_ALT_HOLD
  t.altCm = (int16_t)constrain((int)(altM * 100.0f), -32768, 32767);
  t.stateBits = (armed ? 1 : 0) | (altHoldActive ? 2 : 0) | (angleMode ? 4 : 0);
#else
  t.altCm = 0;
  t.stateBits = (armed ? 1 : 0) | (angleMode ? 4 : 0);
#endif
  t.rxAgeMs = rxAge;

  telemChar->setValue((uint8_t*)&t, sizeof(t));
  telemChar->notify();
}

void loop() {
  static uint32_t lastUs = micros();
  const uint32_t nowUs = micros();

  const uint32_t stepUs = (uint32_t)(1000000.0f / LOOP_HZ);
  if ((uint32_t)(nowUs - lastUs) < stepUs) return;
  const float dt = (nowUs - lastUs) * 1e-6f;
  lastUs += stepUs;

  const uint32_t nowMs = millis();

  // Failsafe
  const uint32_t rxAgeMs = nowMs - rxLastMs;
  if (rxAgeMs > RX_TIMEOUT_MS) disarmNow();

  // Snapshot RX
  int16_t thr   = rxThr;
  int16_t rCmd  = applyDeadbandI16(rxRoll, STICK_DEADBAND);
  int16_t pCmd  = applyDeadbandI16(rxPitch, STICK_DEADBAND);
  int16_t yCmd  = applyDeadbandI16(rxYaw, STICK_DEADBAND);
  uint16_t flags = rxFlags;

  angleMode = (flags & FLAG_ANGLE_MODE);

#if ENABLE_ALT_HOLD
  altHoldRequest = (flags & FLAG_ALT_HOLD);
#endif

  // Arm / disarm
  const bool armFlag = (flags & FLAG_ARM);
  const bool thrLow = (thr < 50);

  if (!armed) {
    if (bleConnected && armFlag && thrLow) {
      armed = true;
      rollPid.reset();
      pitchPid.reset();
      yawPid.reset();
#if ENABLE_ALT_HOLD
      altPid.reset();
      altHoldActive = false;
      bmpArmBaseline();
      altTargetM = 0.0f;
      hoverThrottleUs = (float)thrToUs(thr);
#endif
    }
  } else {
    if (!armFlag) disarmNow();
  }

  // Read IMU
  ImuRaw raw{};
  if (!mpuRead(raw)) { disarmNow(); return; }

  // Accel (g)
  const float ax = (float)raw.ax / ACC_LSB_PER_G;
  const float ay = (float)raw.ay / ACC_LSB_PER_G;
  const float az = (float)raw.az / ACC_LSB_PER_G;

  // Gyro (dps) - bias
  float gx = (float)raw.gx / GYRO_LSB_PER_DPS - gyroBiasX;
  float gy = (float)raw.gy / GYRO_LSB_PER_DPS - gyroBiasY;
  float gz = (float)raw.gz / GYRO_LSB_PER_DPS - gyroBiasZ;

  // Gyro LPF
  gx = gyroLpfX.update(gx, dt, GYRO_LPF_HZ);
  gy = gyroLpfY.update(gy, dt, GYRO_LPF_HZ);
  gz = gyroLpfZ.update(gz, dt, GYRO_LPF_HZ);

  yawRateDps = gz;

  // Accel angles (deg) - adjust if your IMU axes are different
  const float accRoll  = rad2deg(atan2f(ay, az));
  const float accPitch = rad2deg(atan2f(-ax, sqrtf(ay * ay + az * az)));

  // Complementary filter
  const float alpha = ATT_TAU_SEC / (ATT_TAU_SEC + dt);
  rollDeg  = alpha * (rollDeg  + gx * dt) + (1.0f - alpha) * accRoll;
  pitchDeg = alpha * (pitchDeg + gy * dt) + (1.0f - alpha) * accPitch;

#if ENABLE_ALT_HOLD
  bmpUpdate(dt);

  if (armed && altHoldRequest) {
    const int mid = 500;
    const bool thrNearMid = (abs(thr - mid) <= ALT_HOLD_STICK_BAND);

    if (!altHoldActive) {
      if (bmpOk && (altM > ALT_HOLD_ARM_AT_M) && thrNearMid) {
        altHoldActive = true;
        altPid.reset();
        altTargetM = altM;
        hoverThrottleUs = (float)thrToUs(thr);
      }
    } else {
      const float thrNorm = ((float)(thr - mid) / 500.0f); // -1..1
      altTargetM += thrNorm * ALT_TARGET_SLEW_MPS * dt;
      altTargetM = clampf(altTargetM, -2.0f, 50.0f);
    }
  } else {
    altHoldActive = false;
  }
#endif

  // Disarmed => motors off
  if (!armed) {
    writeMotors(ESC_MIN_US, ESC_MIN_US, ESC_MIN_US, ESC_MIN_US);
    static uint32_t lastTelem = 0;
    if (nowMs - lastTelem >= 100) { lastTelem = nowMs; sendTelemetry(nowMs); }
    return;
  }

  // Desired rates
  float rSetDps = 0.0f, pSetDps = 0.0f, ySetDps = 0.0f;

  if (angleMode) {
    const float rTargetDeg = stickToAngleDeg(rCmd);
    const float pTargetDeg = stickToAngleDeg(pCmd);
    rSetDps = clampf((rTargetDeg - rollDeg) * ANGLE_TO_RATE_GAIN, -MAX_RATE_DEG_S, MAX_RATE_DEG_S);
    pSetDps = clampf((pTargetDeg - pitchDeg) * ANGLE_TO_RATE_GAIN, -MAX_RATE_DEG_S, MAX_RATE_DEG_S);
    ySetDps = stickToRateDps(yCmd);
  } else {
    rSetDps = stickToRateDps(rCmd);
    pSetDps = stickToRateDps(pCmd);
    ySetDps = stickToRateDps(yCmd);
  }

  // Base throttle (pilot throttle)
  uint16_t baseUs = thrToUs(thr);
  if (baseUs < ESC_IDLE_US) baseUs = ESC_IDLE_US;

  // Angle compensation (feedforward): increase throttle when tilted so the vertical component stays similar.
  // Based on 1/(cosφ cosθ) used in the paper's altitude thrust equation.
  const float tcf = tiltCompFactor(rollDeg, pitchDeg);
  if (angleMode) {
    const float boost = clampf(tcf, 1.0f, 1.35f); // mild for manual flight
    baseUs = (uint16_t)clampf((float)baseUs * boost, (float)ESC_IDLE_US, (float)ESC_MAX_US);
  }

#if ENABLE_ALT_HOLD
  if (altHoldActive && bmpOk) {
    const float errM = altTargetM - altM;
    const bool integrateAlt = true;
    float outUs = altPid.update(0.0f, -errM, dt, integrateAlt, ALT_ITERM_MAX_US, ALT_OUT_MAX_US, 0.0f);
    float thrUsF = hoverThrottleUs + outUs;
    thrUsF = clampf(thrUsF, (float)ESC_IDLE_US, (float)ESC_MAX_US);
    // Stronger angle compensation in altitude-hold.
    const float boost = clampf(tcf, 1.0f, 1.60f);
    thrUsF = thrUsF * boost;
    thrUsF = clampf(thrUsF, (float)ESC_IDLE_US, (float)ESC_MAX_US);
    baseUs = (uint16_t)thrUsF;
  }
#endif

  // Integrator gating
  const bool integrateRP = (thr > 80) && (rxAgeMs < RX_TIMEOUT_MS);
  const bool yawIntegrate = integrateRP && (abs(yCmd) <= YAW_I_GATE_DEADBAND);

  // Rate PIDs
  const float rollOut  = rollPid.update(rSetDps, gx, dt, integrateRP, ITERM_MAX, PID_OUT_MAX, DTERM_LPF_HZ);
  const float pitchOut = pitchPid.update(pSetDps, gy, dt, integrateRP, ITERM_MAX, PID_OUT_MAX, DTERM_LPF_HZ);
  const float yawOut   = yawPid.update(ySetDps, gz, dt, yawIntegrate, ITERM_MAX, PID_OUT_MAX, DTERM_LPF_HZ);

  // Mixer (Quad X)
  // +yawOut => yaw right (CW) => increase CCW motors (M2,M4), decrease CW (M1,M3)
  float m1 = (float)baseUs + (+pitchOut) + (-rollOut) + (-yawOut); // Front Left  (CW)
  float m2 = (float)baseUs + (+pitchOut) + (+rollOut) + (+yawOut); // Front Right (CCW)
  float m3 = (float)baseUs + (-pitchOut) + (+rollOut) + (-yawOut); // Rear  Right (CW)
  float m4 = (float)baseUs + (-pitchOut) + (-rollOut) + (+yawOut); // Rear  Left  (CCW)

  uint16_t u1 = (uint16_t)constrain((int)m1, ESC_MIN_US, ESC_MAX_US);
  uint16_t u2 = (uint16_t)constrain((int)m2, ESC_MIN_US, ESC_MAX_US);
  uint16_t u3 = (uint16_t)constrain((int)m3, ESC_MIN_US, ESC_MAX_US);
  uint16_t u4 = (uint16_t)constrain((int)m4, ESC_MIN_US, ESC_MAX_US);

  writeMotors(u1, u2, u3, u4);

  // Telemetry 20 Hz
  static uint32_t lastTelem = 0;
  if (nowMs - lastTelem >= 50) { lastTelem = nowMs; sendTelemetry(nowMs); }
}
