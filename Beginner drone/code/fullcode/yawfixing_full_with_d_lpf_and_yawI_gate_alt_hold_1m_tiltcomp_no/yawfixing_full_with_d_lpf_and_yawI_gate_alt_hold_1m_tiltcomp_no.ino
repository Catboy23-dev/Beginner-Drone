#include <Arduino.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

struct PID;

// ========================= CONFIG =========================

// ===== Axis mapping (SENSOR -> BODY) =====
// Internal BODY axes used by the math: X forward (nose), Y right, Z up (right‑handed).
// Your physical mounting: X forward, Y left, Z up  -> we flip Y so BODY Y is "right".
#define MAP_BX  1    // bodyX = +ax (forward)
#define MAP_BY  2    // bodyY = -ay (right)
#define MAP_BZ  3    // bodyZ = +az (up)

// If your BLE sender swapped roll/pitch bytes, set 1
#define SWAP_ROLL_PITCH_BLE  0

// ---------- Yaw behavior options ----------
#define ENABLE_YAW_HEADING_HOLD      0   // 1 = heading hold when yaw stick centered
#define YAW_STICK_DEADBAND           15   // deadband in stick units (-100..100)

// ---------- Yaw stick center trim (RX bias) ----------
// Many BLE/keyboard transmitters don't land exactly at 0 for yaw when "centered".
// We measure the yaw channel right when arming (for a short window) and subtract it.
#define ENABLE_YAW_RX_CENTER_TRIM    0
#define YAW_CENTER_CAL_MS            250   // ms after arming to average yaw center
#define YAW_CENTER_MAX_ABS           50    // max abs center offset accepted (stick units)

static int yawRxCenter = 0;              // stick units (-100..100)
static bool yawCenterValid = false;
static bool yawCenterCalibActive = false;
static long yawCenterSum = 0;
static int yawCenterN = 0;
static unsigned long yawCenterStartMs = 0;

// ---------- Roll/Pitch stick center trim (RX bias) ----------
#define ENABLE_RP_RX_CENTER_TRIM     1
#define RP_CENTER_CAL_MS            250
#define RP_CENTER_MAX_ABS           50

static int rollRxCenter = 0;
static int pitchRxCenter = 0;
static bool rpCenterValid = false;
static bool rpCenterCalibActive = false;
static long rollCenterSum = 0;
static long pitchCenterSum = 0;
static int rpCenterN = 0;
static unsigned long rpCenterStartMs = 0;


// --- Yaw stability helpers ---
#define ARM_GYRO_BIAS_SAMPLES        220   // samples to average when arming (keep quad still)
#define ARM_GYRO_BIAS_PREDELAY_MS     60   // ms settle time before sampling at arm
#define YAW_I_ENABLE_DELAY_MS        300   // wait after arming before enabling yaw I-term
#define YAW_I_MIN_THR                 10   // throttle (0..255) required to enable yaw I-term
#define YAW_I_LIMIT                 120.0f  // yaw integral clamp (deg/s equiv)
#define YAW_OUT_LIMIT_US           180.0f  // yaw correction clamp (microseconds)

// PID D-term low-pass filter
#define PID_D_LPF_HZ                30.0f  // 20~40 typical

// ---------- Direction flips (use only if direction is wrong) ----------
// Gyro sign flips (feedback). If an axis fights itself / runs away, flip it to -1.
static const float GYRO_X_SIGN   =  1.0f; // roll rate (gx)
static const float GYRO_Y_SIGN   =  1.0f; // pitch rate (gy)
static const float GYRO_Z_SIGN   =  1.0f; // yaw rate (gz)

static const float ROLL_ERR_SIGN   =  1.0f;
static const float PITCH_ERR_SIGN  =  1.0f;

// YAW_RATE_SIGN flips the yaw command direction (stick/heading -> desired yaw rate)
static const float YAW_RATE_SIGN   =  1.0f;

// YAW_MIX_SIGN flips how yawOut affects motors (rarely needed if above is correct)
static const float YAW_MIX_SIGN    = 1.0f;
static const float ROLL_MIX_SIGN   = 1.0f;
static const float PITCH_MIX_SIGN  = 1.0f;

// If you want a single “quick yaw reverse”, set ONE of these to -1:
//   - YAW_RATE_SIGN OR YAW_MIX_SIGN
// NOT both.


// ---------- Altitude hold (BMP280 barometer) ----------
// NOTE: This holds HEIGHT only. Without GPS/optical-flow, the quad will still drift left/right.
// Auto behavior: once you climb past ALT_HOLD_ACTIVATE_AT_M (≈1m), it locks and tries to hover at ALT_HOLD_TARGET_M.
#define ENABLE_ALT_HOLD          1
#define ALT_HOLD_TARGET_M        1.0f    // desired hover height (meters, relative to arming point)
#define ALT_HOLD_ACTIVATE_AT_M   0.95f   // when height reaches this, lock hover (meters)
#define ALT_HOLD_MIN_THR         25      // throttle raw (0..255) required for hold to engage
#define ALT_HOLD_DISABLE_THR     5       // drop below this to disable hold (lets you land)
#define BARO_UPDATE_MS           20      // baro update period (ms) ~50Hz
#define BARO_ALT_LPF_HZ          5.0f    // altitude LPF cutoff (Hz)
#define ALT_OUT_LIMIT_US         200.0f  // max throttle correction from altitude PID (microseconds)
#define ALT_I_LIMIT_US           150.0f  // clamp on I-term (microseconds)

// ================= BLE UUIDs =================
#define SERVICE_UUID         "12345678-1234-1234-1234-1234567890ab"
#define CHARACTERISTIC_UUID  "abcd1234-5678-90ab-cdef-1234567890ab"  // RX (write)
#define TELEM_CHAR_UUID      "abcd1234-5678-90ab-cdef-1234567890ac"  // Telemetry (notify)
#define PID_CHAR_UUID        "abcd1234-5678-90ab-cdef-1234567890ae"  // PID tuning (write)
#define DEBUG_CHAR_UUID      "abcd1234-5678-90ab-cdef-1234567890ad"  // Debug text (notify)
static BLECharacteristic *telemChar = nullptr;
static BLECharacteristic *pidChar   = nullptr;
static BLECharacteristic *debugChar = nullptr;

// ================= WIRING =================
static const int SDA_PIN = 22;
static const int SCL_PIN = 21;

static const int M1_PIN = 32; // Front Left  (CW)
static const int M2_PIN = 33; // Front Right (CCW)
static const int M3_PIN = 25; // Rear  Right (CW)
static const int M4_PIN = 26; // Rear  Left  (CCW)

// ================= ESC / PWM =================
// If your ESC beeps forever at 400Hz, change to 50Hz.
static const int PWM_FREQ = 400;   // 50 or 400
static const int PWM_RES  = 16;

static const int ESC_MIN_US = 1000;
static const int ESC_MAX_US = 2000;

// idle when armed (keeps motors spinning)
static const int IDLE_US = 1100;

// safety throttle cap while tuning
static const int THROTTLE_MAX_US = 1800;

// ================= Loop timing =================
static const int LOOP_HZ = 250;
static const uint32_t LOOP_US = 1000000UL / LOOP_HZ;

// ================= Gyro LPF =================
static const float GYRO_LPF_CUTOFF_HZ = 40.0f;

// ================= Utility =================
static constexpr float DEG2RAD = 0.01745329252f;
static inline int clampi(int x, int lo, int hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}
static inline float clampf(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}
static inline int applyDeadbandSigned100(int v, int deadband) {
  int a = abs(v);
  if (a <= deadband) return 0;
  int sign = (v < 0) ? -1 : 1;
  int scaled = (a - deadband) * 100 / (100 - deadband);
  if (scaled > 100) scaled = 100;
  return sign * scaled;
}

static inline uint32_t usToDuty(int us) {
  const float period_us = 1000000.0f / (float)PWM_FREQ;
  float dutyFrac = (float)us / period_us;
  dutyFrac = clampf(dutyFrac, 0.0f, 1.0f);
  const uint32_t maxDuty = (1UL << PWM_RES) - 1;
  return (uint32_t)(dutyFrac * maxDuty);
}

// ESP32 core 3.x pin-based
static inline void writeMotorUS(int pin, int us) {
  us = clampi(us, ESC_MIN_US, ESC_MAX_US);
  ledcWrite((uint8_t)pin, usToDuty(us));
}
static inline void writeAllMotorsUS(int us) {
  writeMotorUS(M1_PIN, us);
  writeMotorUS(M2_PIN, us);
  writeMotorUS(M3_PIN, us);
  writeMotorUS(M4_PIN, us);
}

static int motorTrim[4] = {0, 0, 0, 0};

// ================= MPU6500 =================
static const uint8_t MPU_ADDR        = 0x68;
static const uint8_t REG_WHOAMI      = 0x75;
static const uint8_t REG_PWR_MGMT_1  = 0x6B;
static const uint8_t REG_GYRO_CFG    = 0x1B;
static const uint8_t REG_ACCEL_CFG   = 0x1C;
static const uint8_t REG_ACCEL_XOUT  = 0x3B;

static inline int16_t be16(const uint8_t *b) {
  return (int16_t)((b[0] << 8) | b[1]);
}
static void i2cWriteByte(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}
static bool i2cReadBytes(uint8_t reg, uint8_t *buf, size_t n) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom((int)MPU_ADDR, (int)n, (int)true);
  for (size_t i = 0; i < n; i++) {
    if (!Wire.available()) return false;
    buf[i] = Wire.read();
  }
  return true;
}

// ===== Optional BMP280 address auto-detect =====
// Stores detected I2C address (0 = not found). Tries 0x76 then 0x77.
static uint8_t bmp280Addr = 0;

static bool i2cPing(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission(true) == 0);
}

static uint8_t detectBMP280Address() {
  const uint8_t candidates[2] = {0x76, 0x77};
  for (uint8_t i = 0; i < 2; i++) {
    if (i2cPing(candidates[i])) return candidates[i];
  }
  return 0;
}


// ================= BMP280 minimal driver (no external library) =================
// Uses bmp280Addr (auto-detected). Provides pressure (Pa) + relative altitude (m).
// Reference altitude is captured at ARM (ground pressure p0).

// Generic I2C helpers (addressed)
static inline void i2cWriteByteTo(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}
static inline bool i2cReadBytesFrom(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom((int)addr, (int)n, (int)true);
  for (size_t i = 0; i < n; i++) {
    if (!Wire.available()) return false;
    buf[i] = Wire.read();
  }
  return true;
}
static inline uint16_t leu16(const uint8_t *b) { return (uint16_t)(b[0] | (uint16_t)(b[1] << 8)); }
static inline int16_t  les16(const uint8_t *b) { return (int16_t)leu16(b); }

static const uint8_t BMP280_REG_ID        = 0xD0;
static const uint8_t BMP280_REG_RESET     = 0xE0;
static const uint8_t BMP280_REG_STATUS    = 0xF3;
static const uint8_t BMP280_REG_CTRL_MEAS = 0xF4;
static const uint8_t BMP280_REG_CONFIG    = 0xF5;
static const uint8_t BMP280_REG_PRESS_MSB = 0xF7;
static const uint8_t BMP280_CALIB_START   = 0x88;

struct BMP280Calib {
  uint16_t dig_T1;
  int16_t  dig_T2;
  int16_t  dig_T3;

  uint16_t dig_P1;
  int16_t  dig_P2;
  int16_t  dig_P3;
  int16_t  dig_P4;
  int16_t  dig_P5;
  int16_t  dig_P6;
  int16_t  dig_P7;
  int16_t  dig_P8;
  int16_t  dig_P9;
};

static BMP280Calib bmpCal;
static int32_t bmp_t_fine = 0;
static bool bmpOk = false;

// Baro / altitude state (relative to arm point)
static float    baroAlt_m = 0.0f;        // raw relative altitude (m)
static float    baroAlt_f = 0.0f;        // filtered relative altitude (m)
static float    baroVz_f  = 0.0f;        // filtered vertical speed (m/s)
static float    baroP0_Pa = 0.0f;        // baseline pressure at arm (Pa)
static bool     baroBaselineValid = false;
static uint32_t lastBaroMs = 0;
static float    lastBaroAlt_f = 0.0f;
static float    baroDt_s = (BARO_UPDATE_MS * 0.001f);

// Altitude hold state (PID object declared later)
static bool  altHoldActive = false;
static int   hoverBaseUs = 0;
static float altOutUs = 0.0f;

static bool bmp280Init(uint8_t addr) {
  uint8_t id = 0;
  if (!i2cReadBytesFrom(addr, BMP280_REG_ID, &id, 1)) return false;

  // BMP280 ID is typically 0x58
  if (id != 0x58) {
    Serial.printf("BMP280 unexpected ID: 0x%02X (expected 0x58)\n", id);
    // Still allow init if it responds (some clones behave oddly)
  }

  // Soft reset
  i2cWriteByteTo(addr, BMP280_REG_RESET, 0xB6);
  delay(10);

  // Read calibration data (24 bytes)
  uint8_t c[24];
  if (!i2cReadBytesFrom(addr, BMP280_CALIB_START, c, sizeof(c))) return false;

  bmpCal.dig_T1 = leu16(c + 0);
  bmpCal.dig_T2 = les16(c + 2);
  bmpCal.dig_T3 = les16(c + 4);

  bmpCal.dig_P1 = leu16(c + 6);
  bmpCal.dig_P2 = les16(c + 8);
  bmpCal.dig_P3 = les16(c + 10);
  bmpCal.dig_P4 = les16(c + 12);
  bmpCal.dig_P5 = les16(c + 14);
  bmpCal.dig_P6 = les16(c + 16);
  bmpCal.dig_P7 = les16(c + 18);
  bmpCal.dig_P8 = les16(c + 20);
  bmpCal.dig_P9 = les16(c + 22);

  // config: filter=4 (16), t_sb=0.5ms
  i2cWriteByteTo(addr, BMP280_REG_CONFIG, (uint8_t)(4 << 2));

  // ctrl_meas: osrs_t=1x, osrs_p=4x, mode=normal
  uint8_t ctrl_meas = (uint8_t)((1 << 5) | (3 << 2) | 3);
  i2cWriteByteTo(addr, BMP280_REG_CTRL_MEAS, ctrl_meas);

  return true;
}

static bool bmp280ReadPressureTemp(float &pressurePa, float &tempC) {
  if (!bmp280Addr) return false;

  uint8_t b[6];
  if (!i2cReadBytesFrom(bmp280Addr, BMP280_REG_PRESS_MSB, b, 6)) return false;

  int32_t adc_P = ((int32_t)b[0] << 12) | ((int32_t)b[1] << 4) | ((int32_t)b[2] >> 4);
  int32_t adc_T = ((int32_t)b[3] << 12) | ((int32_t)b[4] << 4) | ((int32_t)b[5] >> 4);

  // Temperature compensation (datasheet)
  int32_t var1 = ((((adc_T >> 3) - ((int32_t)bmpCal.dig_T1 << 1))) * ((int32_t)bmpCal.dig_T2)) >> 11;
  int32_t var2 = (((((adc_T >> 4) - ((int32_t)bmpCal.dig_T1)) * ((adc_T >> 4) - ((int32_t)bmpCal.dig_T1))) >> 12) *
                   ((int32_t)bmpCal.dig_T3)) >> 14;
  bmp_t_fine = var1 + var2;
  int32_t T = (bmp_t_fine * 5 + 128) >> 8; // 0.01 C
  tempC = (float)T / 100.0f;

  // Pressure compensation (datasheet, int64 math)
  int64_t v1 = ((int64_t)bmp_t_fine) - 128000;
  int64_t v2 = v1 * v1 * (int64_t)bmpCal.dig_P6;
  v2 = v2 + ((v1 * (int64_t)bmpCal.dig_P5) << 17);
  v2 = v2 + (((int64_t)bmpCal.dig_P4) << 35);
  v1 = ((v1 * v1 * (int64_t)bmpCal.dig_P3) >> 8) + ((v1 * (int64_t)bmpCal.dig_P2) << 12);
  v1 = (((((int64_t)1) << 47) + v1) * (int64_t)bmpCal.dig_P1) >> 33;
  if (v1 == 0) return false;

  int64_t p = 1048576 - adc_P;
  p = (((p << 31) - v2) * 3125) / v1;
  v1 = ((int64_t)bmpCal.dig_P9 * (p >> 13) * (p >> 13)) >> 25;
  v2 = ((int64_t)bmpCal.dig_P8 * p) >> 19;
  p = ((p + v1 + v2) >> 8) + (((int64_t)bmpCal.dig_P7) << 4);

  pressurePa = (float)p / 256.0f; // Pa
  return isfinite(pressurePa) && pressurePa > 1000.0f;
}

static bool bmp280CaptureBaseline(uint16_t samples = 40) {
  if (!bmpOk) return false;

  float sumP = 0.0f;
  uint16_t good = 0;

  for (uint16_t i = 0; i < samples; i++) {
    float p, t;
    if (bmp280ReadPressureTemp(p, t)) {
      sumP += p;
      good++;
    }
    delay(10);
  }

  if (good < 5) return false;
  baroP0_Pa = sumP / (float)good;
  baroBaselineValid = isfinite(baroP0_Pa) && baroP0_Pa > 10000.0f;

  // Reset filters
  baroAlt_m = 0.0f;
  baroAlt_f = 0.0f;
  baroVz_f  = 0.0f;
  lastBaroAlt_f = 0.0f;
  lastBaroMs = millis();

  return baroBaselineValid;
}

static bool mpuInit() {
  Wire.begin(SDA_PIN, SCL_PIN);
  delay(100);

  uint8_t who = 0;
  if (!i2cReadBytes(REG_WHOAMI, &who, 1)) return false;
  Serial.printf("MPU WHO_AM_I = 0x%02X\n", who);

  i2cWriteByte(REG_PWR_MGMT_1, 0x00);
  delay(50);

  i2cWriteByte(REG_GYRO_CFG, 0x18);   // ±2000 dps
  i2cWriteByte(REG_ACCEL_CFG, 0x08);  // ±4g
  return true;
}
static bool readIMU(float &ax_g, float &ay_g, float &az_g,
                    float &gx_dps, float &gy_dps, float &gz_dps) {
  uint8_t b[14];
  if (!i2cReadBytes(REG_ACCEL_XOUT, b, 14)) return false;

  int16_t ax = be16(&b[0]);
  int16_t ay = be16(&b[2]);
  int16_t az = be16(&b[4]);
  int16_t gx = be16(&b[8]);
  int16_t gy = be16(&b[10]);
  int16_t gz = be16(&b[12]);

  ax_g = (float)ax / 8192.0f;
  ay_g = (float)ay / 8192.0f;
  az_g = (float)az / 8192.0f;

  gx_dps = (float)gx / 16.4f;
  gy_dps = (float)gy / 16.4f;
  gz_dps = (float)gz / 16.4f;

  return true;
}

// ===== Axis remap helpers =====
static inline float pickAxis(int sel, float ax, float ay, float az) {
  float v = (abs(sel) == 1) ? ax : (abs(sel) == 2) ? ay : az;
  return (sel < 0) ? -v : v;
}
static inline void mapIMUtoBody(float &ax, float &ay, float &az,
                               float &gx, float &gy, float &gz) {
  float sax = ax, say = ay, saz = az;
  float sgx = gx, sgy = gy, sgz = gz;

  ax = pickAxis(MAP_BX, sax, say, saz);
  ay = pickAxis(MAP_BY, sax, say, saz);
  az = pickAxis(MAP_BZ, sax, say, saz);

  gx = pickAxis(MAP_BX, sgx, sgy, sgz);
  gy = pickAxis(MAP_BY, sgx, sgy, sgz);
  gz = pickAxis(MAP_BZ, sgx, sgy, sgz);
}

// ================= Filters / attitude =================
static float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;

static float gx_f = 0, gy_f = 0, gz_f = 0;

static float rollDeg = 0, pitchDeg = 0;
static float roll0 = 0, pitch0 = 0;
static bool levelCaptured = false;
static uint32_t armTimeMs = 0;

// Yaw integration for heading hold (no magnetometer -> will drift slowly)
static float yawDeg = 0;
static float yawTargetDeg = 0;

static float rollAccArm = 0.0f;
static float pitchAccArm = 0.0f;
static bool accOkArm = false;

static inline float wrap180(float x) {
  while (x > 180.0f) x -= 360.0f;
  while (x < -180.0f) x += 360.0f;
  return x;
}

static void calibrateGyro(int samples = 800, bool quick = false) {
  Serial.println("Calibrating gyro... keep drone still");
  delay(quick ? ARM_GYRO_BIAS_PREDELAY_MS : 500);
  float sumX = 0, sumY = 0, sumZ = 0;
  int good = 0;

  for (int i = 0; i < samples; i++) {
    float ax, ay, az, gx, gy, gz;
    float rollAccArm = 0.0f, pitchAccArm = 0.0f;
    bool accOkArm = false;
    if (readIMU(ax, ay, az, gx, gy, gz)) {
      mapIMUtoBody(ax, ay, az, gx, gy, gz);
      sumX += gx; sumY += gy; sumZ += gz;
      good++;
    }
    delay(2);
  }
  if (good > 0) {
    gyroBiasX = sumX / good;
    gyroBiasY = sumY / good;
    gyroBiasZ = sumZ / good;
  }
  Serial.printf("Gyro bias: %.3f %.3f %.3f\n", gyroBiasX, gyroBiasY, gyroBiasZ);
}

// ================= PID =================
struct PID {
  float kp, ki, kd;
  float iTerm;
  float lastErr;
  float dFilt;   // filtered derivative
};
static inline void pidReset(PID &p) { p.iTerm = 0; p.lastErr = 0; p.dFilt = 0; }

static float pidUpdate(PID &p, float err, float dt, float iLimit, float outLimit, bool integrate = true) {
  if (integrate) {
    p.iTerm += err * p.ki * dt;
    p.iTerm = clampf(p.iTerm, -iLimit, iLimit);
  } else {
    p.iTerm = 0.0f;
  }

  float dRaw = (dt > 0) ? (err - p.lastErr) / dt : 0.0f;
  p.lastErr = err;

  float RC = 1.0f / (2.0f * 3.1415926f * PID_D_LPF_HZ);
  float alpha = dt / (dt + RC);
  p.dFilt += alpha * (dRaw - p.dFilt);

  float out = p.kp * err + p.iTerm + p.kd * p.dFilt;
  return clampf(out, -outLimit, outLimit);
}

// ===== Two-loop gains (start conservative) =====
static PID pidAngRoll    = { 3.0f, 0.00f, 0.06f,    0, 0, 0 };
static PID pidAngPitch   = { 3.0f, 0.00f, 0.06f,    0, 0, 0 };
static PID pidYawHeading = { 2.0f, 0.00f, 0.00f,    0, 0, 0 };

static PID pidRateRoll   = { 0.65f, 0.02f, 0.0015f, 0, 0, 0 };
static PID pidRatePitch  = { 0.10f, 0.02f, 0.0015f, 0, 0, 0 };
static PID pidRateYaw    = { 0.30f, 0.05f, 0.0000f, 0, 0, 0 };

// Altitude hold PID (BMP280). Output is throttle correction in microseconds.
// Start conservative; you will likely need to tune for your frame/props/weight.
static PID pidAlt        = { 140.0f, 40.0f, 90.0f,  0, 0, 0 };

static PID* pidById(uint8_t id) {
  switch (id) {
    case 0: return &pidAngRoll;
    case 1: return &pidAngPitch;
    case 2: return &pidYawHeading;
    case 3: return &pidRateRoll;
    case 4: return &pidRatePitch;
    case 5: return &pidRateYaw;
    default: return nullptr;
  }
}

static const char* pidNameById(uint8_t id) {
  switch (id) {
    case 0: return "pidAngRoll";
    case 1: return "pidAngPitch";
    case 2: return "pidYawHeading";
    case 3: return "pidRateRoll";
    case 4: return "pidRatePitch";
    case 5: return "pidRateYaw";
    default: return "unknown";
  }
}

static const float ANGLE_OUT_RATE_LIMIT_DPS = 200.0f;
static const float RATE_OUT_LIMIT_US        = 250.0f;
static const float I_LIMIT_ANGLE            = 100.0f;
static const float I_LIMIT_RATE             = 200.0f;

static void resetAllPIDs() {
  pidReset(pidAngRoll);
  pidReset(pidAngPitch);
  pidReset(pidYawHeading);
  pidReset(pidRateRoll);
  pidReset(pidRatePitch);
  pidReset(pidRateYaw);
  pidReset(pidAlt);
}

// ================= BLE inputs =================
volatile uint8_t throttle_raw = 0;                   // 0..255
volatile int8_t  roll_raw = 0, pitch_raw = 0, yaw_raw = 0; // -100..100
volatile bool    armed_cmd = false;
volatile unsigned long lastPacketTime = 0;
volatile bool bleConnected = false;
volatile bool calibOnConnectPending = false;

static bool armed = false;
static portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;

// ================= BLE callbacks =================
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    bleConnected = true;
    Serial.println("BLE connected");
    calibOnConnectPending = true;
  }
  void onDisconnect(BLEServer* s) override {
    bleConnected = false;
    Serial.println("BLE disconnected (advertising again)");
    s->startAdvertising();
  }
};

class ControlCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    size_t len = c->getLength();
    uint8_t *data = c->getData();
    if (!data || len != 10) return;
    if (data[0] != 0xAA || data[9] != 0x55) return;

    uint8_t crc = 0;
    for (int i = 0; i < 8; i++) crc ^= data[i];
    if (crc != data[8]) return;

    portENTER_CRITICAL(&bleMux);
    throttle_raw = data[1];

#if SWAP_ROLL_PITCH_BLE
    pitch_raw = (int8_t)data[2];
    roll_raw  = (int8_t)data[3];
#else
    roll_raw  = (int8_t)data[2];
    pitch_raw = (int8_t)data[3];
#endif

    yaw_raw   = (int8_t)data[4];
    armed_cmd = (data[5] == 1);
    lastPacketTime = millis();
    portEXIT_CRITICAL(&bleMux);
  }
};

class PIDCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    size_t len = c->getLength();
    uint8_t *data = c->getData();
    if (!data || len != 16) return;
    if (data[0] != 0xB1 || data[15] != 0xB2) return;

    uint8_t crc = 0;
    for (int i = 0; i < 14; i++) crc ^= data[i];
    if (crc != data[14]) return;

    if (armed || armed_cmd) return;

    uint8_t id = data[1];
    PID *p = pidById(id);
    if (!p) return;

    float kp, ki, kd;
    memcpy(&kp, data + 2, 4);
    memcpy(&ki, data + 6, 4);
    memcpy(&kd, data + 10, 4);

    if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd)) return;
    if (kp < 0 || ki < 0 || kd < 0) return;

    portENTER_CRITICAL(&bleMux);
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    pidReset(*p);
    portEXIT_CRITICAL(&bleMux);

    Serial.print("PID updated: ");
    Serial.print(pidNameById(id));
    Serial.print(" kp="); Serial.print(kp, 6);
    Serial.print(" ki="); Serial.print(ki, 6);
    Serial.print(" kd="); Serial.println(kd, 6);
  }
};

// ================= Mixer scaling (prevents yaw clipping) =================
static inline float computeMixScale(float base, float minUs, float maxUs,
                                    float m1, float m2, float m3, float m4) {
  float hi = m1, lo = m1;
  if (m2 > hi) hi = m2; if (m3 > hi) hi = m3; if (m4 > hi) hi = m4;
  if (m2 < lo) lo = m2; if (m3 < lo) lo = m3; if (m4 < lo) lo = m4;

  float s = 1.0f;

  if (hi > 0.0001f) s = (maxUs - base) / hi;

  if ((base - minUs) > 10.0f && lo < -0.0001f) {
    float s2 = (base - minUs) / (-lo);
    if (s2 < s) s = s2;
  }

  if (s > 1.0f) s = 1.0f;
  if (s < 0.0f) s = 0.0f;
  return s;
}

// ================= Telemetry (BLE notify) =================
static inline void put16_le(uint8_t *b, int idx, int16_t v) {
  b[idx]   = (uint8_t)(v & 0xFF);
  b[idx+1] = (uint8_t)((v >> 8) & 0xFF);
}
static inline void putu16_le(uint8_t *b, int idx, uint16_t v) {
  b[idx]   = (uint8_t)(v & 0xFF);
  b[idx+1] = (uint8_t)((v >> 8) & 0xFF);
}

static void sendTelemetry(bool linkOk, uint8_t thr, float rollMeas, float pitchMeas, float gz,
                          int m1, int m2, int m3, int m4) {
  if (!telemChar || !bleConnected) return;

  uint8_t t[19];
  t[0] = 0xAB;
  t[1] = (armed ? 1 : 0) | (linkOk ? 2 : 0);
  t[2] = thr;

  int16_t r10  = (int16_t)clampi((int)roundf(rollMeas * 10.0f),  -32768, 32767);
  int16_t p10  = (int16_t)clampi((int)roundf(pitchMeas * 10.0f), -32768, 32767);
  int16_t gz10 = (int16_t)clampi((int)roundf(gz * 10.0f),        -32768, 32767);

  put16_le(t, 3, r10);
  put16_le(t, 5, p10);
  put16_le(t, 7, gz10);

  putu16_le(t,  9,  (uint16_t)clampi(m1, 0, 65535));
  putu16_le(t, 11,  (uint16_t)clampi(m2, 0, 65535));
  putu16_le(t, 13,  (uint16_t)clampi(m3, 0, 65535));
  putu16_le(t, 15,  (uint16_t)clampi(m4, 0, 65535));

  uint8_t crc = 0;
  for (int i = 0; i <= 16; i++) crc ^= t[i];
  t[17] = crc;
  t[18] = 0xBA;

  telemChar->setValue(t, sizeof(t));
  telemChar->notify();
}

static void sendDebugBLE(const char* line) {
  if (!debugChar || !bleConnected || !line) return;

  static uint8_t msgId = 0;
  const uint8_t START = 0xD1;
  const size_t  PAYLOAD = 16;
  size_t len = strlen(line);

  uint8_t total = (uint8_t)((len + PAYLOAD - 1) / PAYLOAD);
  if (total == 0) total = 1;
  uint8_t id = msgId++;

  for (uint8_t i = 0; i < total; i++) {
    uint8_t frame[20];
    frame[0] = START;
    frame[1] = id;
    frame[2] = i;
    frame[3] = total;

    size_t off = (size_t)i * PAYLOAD;
    size_t n = (off < len) ? (len - off) : 0;
    if (n > PAYLOAD) n = PAYLOAD;

    memset(frame + 4, 0, PAYLOAD);
    if (n) memcpy(frame + 4, line + off, n);

    debugChar->setValue(frame, sizeof(frame));
    debugChar->notify();
    delay(1);
  }
}

// ================= Setup =================
void setup() {
  Serial.begin(115200);
  delay(800);

  bool ok1 = ledcAttach(M1_PIN, PWM_FREQ, PWM_RES);
  bool ok2 = ledcAttach(M2_PIN, PWM_FREQ, PWM_RES);
  bool ok3 = ledcAttach(M3_PIN, PWM_FREQ, PWM_RES);
  bool ok4 = ledcAttach(M4_PIN, PWM_FREQ, PWM_RES);
  Serial.printf("LEDC attach ok: %d %d %d %d\n", ok1, ok2, ok3, ok4);
  if (!(ok1 && ok2 && ok3 && ok4)) {
    Serial.println("LEDC attach failed!");
    while (true) delay(1000);
  }

  writeAllMotorsUS(ESC_MIN_US);
  delay(2000);

  if (!mpuInit()) {
    Serial.println("MPU init failed. Check SDA/SCL and addr 0x68.");
    while (true) delay(1000);
  }
  calibrateGyro();

  // Optional: auto-detect BMP280 I2C address (0x76 / 0x77)
  // If you use a BMP280 library later, pass bmp280Addr to its begin() call.
bmp280Addr = detectBMP280Address();
if (bmp280Addr) {
  Serial.printf("BMP280 detected at 0x%02X\n", bmp280Addr);
  bmpOk = bmp280Init(bmp280Addr);
  if (bmpOk) {
    Serial.println("BMP280 init OK (altitude hold ready).");
  } else {
    Serial.println("BMP280 init failed (altitude hold disabled).");
  }
} else {
  Serial.println("BMP280 not detected at 0x76 or 0x77 (optional).");
  bmpOk = false;
}


  // init filter state
  {
    float ax, ay, az, gx, gy, gz;
    if (readIMU(ax, ay, az, gx, gy, gz)) {
      mapIMUtoBody(ax, ay, az, gx, gy, gz);
      gx_f = gx - gyroBiasX;
      gy_f = gy - gyroBiasY;
      gz_f = gz - gyroBiasZ;
      // capture level reference from accelerometer at arm (quad should be level)
      rollAccArm  = atan2f(ay, az) * 57.29578f;
      pitchAccArm = atan2f(-ax, sqrtf(ay*ay + az*az)) * 57.29578f;
      accOkArm = true;
    }
  }

  // BLE
  BLEDevice::init("ESP32-DRONE");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  BLEService *service = server->createService(SERVICE_UUID);
  BLECharacteristic *ch = service->createCharacteristic(
    CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  ch->setCallbacks(new ControlCallbacks());

  pidChar = service->createCharacteristic(
    PID_CHAR_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  pidChar->setCallbacks(new PIDCallbacks());

  telemChar = service->createCharacteristic(
    TELEM_CHAR_UUID,
    BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ
  );
  telemChar->addDescriptor(new BLE2902());

  debugChar = service->createCharacteristic(
    DEBUG_CHAR_UUID,
    BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ
  );
  debugChar->addDescriptor(new BLE2902());

  service->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->start();

  Serial.println("Ready.");
}

// ================= Main loop =================
void loop() {
  static uint32_t nextTick = micros();
  uint32_t now = micros();
  if ((int32_t)(now - nextTick) < 0) return;
  nextTick += LOOP_US;
  const float dt = (float)LOOP_US / 1000000.0f;

  // copy BLE inputs
  uint8_t thr;
  int8_t rr, pr, yr;
  bool armCmd;
  unsigned long pktTime;

  portENTER_CRITICAL(&bleMux);
  thr = throttle_raw;
  rr = roll_raw;
  pr = pitch_raw;
  yr = yaw_raw;
  armCmd = armed_cmd;
  pktTime = lastPacketTime;
  portEXIT_CRITICAL(&bleMux);

  // BLE connect gyro calibration (runs ONLY when disarmed)
  bool doCalib = false;
  portENTER_CRITICAL(&bleMux);
  doCalib = calibOnConnectPending;
  if (doCalib) calibOnConnectPending = false;
  portEXIT_CRITICAL(&bleMux);

  if (doCalib && !armed && thr == 0) {
    Serial.println("BLE connect: calibrating gyro bias... keep quad still");
    writeAllMotorsUS(ESC_MIN_US);
    resetAllPIDs();
    calibrateGyro(ARM_GYRO_BIAS_SAMPLES, true);

    float ax, ay, az, gx, gy, gz;
    if (readIMU(ax, ay, az, gx, gy, gz)) {
      mapIMUtoBody(ax, ay, az, gx, gy, gz);
      gx_f = gx - gyroBiasX;
      gy_f = gy - gyroBiasY;
      gz_f = gz - gyroBiasZ;
    }
  }

  // failsafe
  static const unsigned long FAILSAFE_MS = 600;
  const unsigned long age = millis() - pktTime;
  const bool linkOk = (age < FAILSAFE_MS);
  if (!linkOk) {
    armed = false;
    resetAllPIDs();
#if ENABLE_ALT_HOLD
    altHoldActive = false;
    hoverBaseUs = 0;
    altOutUs = 0.0f;
    pidReset(pidAlt);
    baroBaselineValid = false;
#endif
    writeAllMotorsUS(ESC_MIN_US);
    return;
  }

  // arm/disarm: requires thr==0
  if (!armed && armCmd && thr == 0) {
    Serial.println("Arming: calibrating gyro bias... keep quad still");
    calibrateGyro(ARM_GYRO_BIAS_SAMPLES, true);

    float ax, ay, az, gx, gy, gz;
    if (readIMU(ax, ay, az, gx, gy, gz)) {
      mapIMUtoBody(ax, ay, az, gx, gy, gz);
      gx_f = gx - gyroBiasX;
      gy_f = gy - gyroBiasY;
      gz_f = gz - gyroBiasZ;
    }

#if ENABLE_YAW_RX_CENTER_TRIM
    yawCenterCalibActive = true;
    yawCenterSum = 0;
    yawCenterN = 0;
    yawCenterStartMs = millis();
    yawCenterValid = false;
#endif
#if ENABLE_RP_RX_CENTER_TRIM
    rpCenterCalibActive = true;
    rollCenterSum = 0;
    pitchCenterSum = 0;
    rpCenterN = 0;
    rpCenterStartMs = millis();
    rpCenterValid = false;
#endif

    armed = true;
    resetAllPIDs();
    levelCaptured = false;
    armTimeMs = millis();
    yawDeg = 0.0f;
    yawTargetDeg = 0.0f;

    if (accOkArm) {
      rollDeg = rollAccArm;
      pitchDeg = pitchAccArm;
      roll0 = rollAccArm;
      pitch0 = pitchAccArm;
      levelCaptured = true;
    }
    Serial.println("ARMED");

#if ENABLE_ALT_HOLD
    // Altitude hold: capture baro baseline at arm (ground) so height is relative to takeoff point
    altHoldActive = false;
    hoverBaseUs = 0;
    altOutUs = 0.0f;
    pidReset(pidAlt);

    if (bmpOk) {
      Serial.println("BARO: capturing baseline (keep quad still)...");
      if (bmp280CaptureBaseline(40)) {
        Serial.printf("BARO baseline p0=%.1f Pa\n", baroP0_Pa);
      } else {
        Serial.println("BARO baseline failed -> altitude hold OFF");
      }
    } else {
      baroBaselineValid = false;
    }
#endif
  }

  if (armed && !armCmd) {
    armed = false;
    resetAllPIDs();
    writeAllMotorsUS(ESC_MIN_US);
    Serial.println("DISARMED");

#if ENABLE_ALT_HOLD
    altHoldActive = false;
    hoverBaseUs = 0;
    altOutUs = 0.0f;
    pidReset(pidAlt);
    baroBaselineValid = false;
#endif
#if ENABLE_YAW_RX_CENTER_TRIM
    yawCenterCalibActive = false;
    yawCenterValid = false;
    yawRxCenter = 0;
    yawCenterSum = 0;
    yawCenterN = 0;
#endif
#if ENABLE_RP_RX_CENTER_TRIM
    rpCenterCalibActive = false;
    rpCenterValid = false;
    rollRxCenter = 0;
    pitchRxCenter = 0;
    rollCenterSum = 0;
    pitchCenterSum = 0;
    rpCenterN = 0;
#endif
    return;
  }

  // IMU
  float ax, ay, az, gx, gy, gz;
  if (!readIMU(ax, ay, az, gx, gy, gz)) {
    armed = false;
    resetAllPIDs();
#if ENABLE_ALT_HOLD
    altHoldActive = false;
    hoverBaseUs = 0;
    altOutUs = 0.0f;
    pidReset(pidAlt);
    baroBaselineValid = false;
#endif
    writeAllMotorsUS(ESC_MIN_US);
    Serial.println("IMU FAIL -> DISARM");
    return;
  }

  mapIMUtoBody(ax, ay, az, gx, gy, gz);

  gx -= gyroBiasX; gy -= gyroBiasY; gz -= gyroBiasZ;

  gx *= GYRO_X_SIGN;
  gy *= GYRO_Y_SIGN;
  gz *= GYRO_Z_SIGN;

  // gyro LPF
  {
    const float RC = 1.0f / (2.0f * 3.1415926f * GYRO_LPF_CUTOFF_HZ);
    const float alpha = dt / (dt + RC);
    gx_f += alpha * (gx - gx_f);
    gy_f += alpha * (gy - gy_f);
    gz_f += alpha * (gz - gz_f);
  }

  yawDeg = wrap180(yawDeg + gz_f * dt);

  float rollAcc  = atan2f(ay, az) * 57.29578f;
  float pitchAcc = atan2f(-ax, sqrtf(ay*ay + az*az)) * 57.29578f;

  rollDeg  += gx_f * dt;
  pitchDeg += gy_f * dt;
  const float compA = 0.98f;
  rollDeg  = compA * rollDeg  + (1.0f - compA) * rollAcc;
  pitchDeg = compA * pitchDeg + (1.0f - compA) * pitchAcc;

  if (armed && !levelCaptured && thr == 0 && (abs(rr) <= 10) && (abs(pr) <= 10) && (millis() - armTimeMs) > 300) {
    roll0 = rollDeg;
    pitch0 = pitchDeg;
    levelCaptured = true;
    yawTargetDeg = yawDeg;
    Serial.printf("LEVEL CAPTURED roll0=%.2f pitch0=%.2f yaw0=%.2f\n", roll0, pitch0, yawTargetDeg);
}

  float rollMeas  = rollDeg  - roll0;
  float pitchMeas = pitchDeg - pitch0;

#if ENABLE_YAW_RX_CENTER_TRIM
  if (yawCenterCalibActive) {
    yawCenterSum += (long)yr;
    yawCenterN++;
    if ((millis() - yawCenterStartMs) >= (unsigned long)YAW_CENTER_CAL_MS) {
      int c = (yawCenterN > 0) ? (int)roundf((float)yawCenterSum / (float)yawCenterN) : (int)yr;
      c = clampi(c, -YAW_CENTER_MAX_ABS, YAW_CENTER_MAX_ABS);
      yawRxCenter = c;
      yawCenterValid = true;
      yawCenterCalibActive = false;
    }
  }
#endif
#if ENABLE_RP_RX_CENTER_TRIM
  if (rpCenterCalibActive) {
    rollCenterSum += (long)rr;
    pitchCenterSum += (long)pr;
    rpCenterN++;
    if ((millis() - rpCenterStartMs) >= (unsigned long)RP_CENTER_CAL_MS) {
      int rc = (rpCenterN > 0) ? (int)roundf((float)rollCenterSum / (float)rpCenterN) : (int)rr;
      int pc = (rpCenterN > 0) ? (int)roundf((float)pitchCenterSum / (float)rpCenterN) : (int)pr;
      rc = clampi(rc, -RP_CENTER_MAX_ABS, RP_CENTER_MAX_ABS);
      pc = clampi(pc, -RP_CENTER_MAX_ABS, RP_CENTER_MAX_ABS);
      rollRxCenter = rc;
      pitchRxCenter = pc;
      rpCenterValid = true;
      rpCenterCalibActive = false;
    }
  }
#endif


  // ================= Altitude hold (BMP280) =================
  bool altHoldRequest = false;  // becomes true when we first reach ~1m (activation point)
  bool altHoldWanted  = false;  // active OR requesting activation (used to force level setpoints)

#if ENABLE_ALT_HOLD
  if (bmpOk && baroBaselineValid) {
    // Update baro at ~50Hz (BARO_UPDATE_MS). Keeping it slower reduces I2C load and noise.
    uint32_t msNow = millis();
    if ((uint32_t)(msNow - lastBaroMs) >= (uint32_t)BARO_UPDATE_MS) {
      uint32_t dtMs = msNow - lastBaroMs;
      lastBaroMs = msNow;
      baroDt_s = (dtMs > 0) ? (dtMs * 0.001f) : (BARO_UPDATE_MS * 0.001f);

      float pPa = 0.0f, tC = 0.0f;
      if (bmp280ReadPressureTemp(pPa, tC)) {
        float ratio = pPa / baroP0_Pa;
        ratio = clampf(ratio, 0.1f, 10.0f);

        // Relative altitude from baseline pressure (m)
        baroAlt_m = 44330.0f * (1.0f - powf(ratio, 0.190295f));

        // LPF altitude + vertical speed
        const float RC = 1.0f / (2.0f * 3.1415926f * BARO_ALT_LPF_HZ);
        const float alpha = baroDt_s / (baroDt_s + RC);

        baroAlt_f += alpha * (baroAlt_m - baroAlt_f);

        float vz = (baroAlt_f - lastBaroAlt_f) / baroDt_s;
        lastBaroAlt_f = baroAlt_f;
        baroVz_f += alpha * (vz - baroVz_f);

        // Update altitude PID only when active (keeps I-term clean)
        if (altHoldActive) {
          float errAlt = ALT_HOLD_TARGET_M - baroAlt_f;
          altOutUs = pidUpdate(pidAlt, errAlt, baroDt_s, ALT_I_LIMIT_US, ALT_OUT_LIMIT_US, true);
        } else {
          altOutUs = 0.0f;
        }
      }
    }

    // Engage hold automatically when we climb to ~1m
    if (!altHoldActive && armed && (thr > ALT_HOLD_MIN_THR) && (baroAlt_f >= ALT_HOLD_ACTIVATE_AT_M)) {
      altHoldRequest = true;
    }
    altHoldWanted = altHoldActive || altHoldRequest;
  } else {
    altHoldActive = false;
    altOutUs = 0.0f;
    altHoldWanted = false;
  }
#endif
  int rrCentered = rr;
  int prCentered = pr;
#if ENABLE_RP_RX_CENTER_TRIM
  if (rpCenterValid) { rrCentered -= rollRxCenter; prCentered -= pitchRxCenter; }
#endif
  rrCentered = constrain(rrCentered, -100, 100);
  prCentered = constrain(prCentered, -100, 100);

  float rollSP_deg  = ((float)rrCentered / 100.0f) * 20.0f;
  float pitchSP_deg = ((float)prCentered / 100.0f) * 20.0f;
  if (altHoldWanted) { rollSP_deg = 0.0f; pitchSP_deg = 0.0f; }


  int yrCentered = yr;
#if ENABLE_YAW_RX_CENTER_TRIM
  if (yawCenterValid) yrCentered -= yawRxCenter;
#endif
  yrCentered = constrain(yrCentered, -100, 100);

  int yrDb = applyDeadbandSigned100(yrCentered, YAW_STICK_DEADBAND);
  float yawStickRateSP = ((float)yrDb / 100.0f) * 120.0f;
  if (altHoldWanted) { yrDb = 0; yawStickRateSP = 0.0f; }


  float rollErr_deg  = ROLL_ERR_SIGN  * (rollSP_deg  - rollMeas);
  float pitchErr_deg = PITCH_ERR_SIGN * (pitchSP_deg - pitchMeas);

  float desRollRate_dps  = pidUpdate(pidAngRoll,  rollErr_deg,  dt, I_LIMIT_ANGLE, ANGLE_OUT_RATE_LIMIT_DPS);
  float desPitchRate_dps = pidUpdate(pidAngPitch, pitchErr_deg, dt, I_LIMIT_ANGLE, ANGLE_OUT_RATE_LIMIT_DPS);

  float desYawRate_dps = YAW_RATE_SIGN * yawStickRateSP;

  float errRateRoll  = desRollRate_dps  - gx_f;
  float errRatePitch = desPitchRate_dps - gy_f;
  float errRateYaw   = desYawRate_dps   - gz_f;

  float rollOut  = pidUpdate(pidRateRoll,  errRateRoll,  dt, I_LIMIT_RATE, RATE_OUT_LIMIT_US);
  float pitchOut = pidUpdate(pidRatePitch, errRatePitch, dt, I_LIMIT_RATE, RATE_OUT_LIMIT_US);

  bool yawIEnabledBase = armed &&
                         (millis() - armTimeMs) > YAW_I_ENABLE_DELAY_MS &&
                         (thr > YAW_I_MIN_THR);
  bool yawIntegrate = yawIEnabledBase && (yrDb == 0);

  float yawOut = pidUpdate(pidRateYaw, errRateYaw, dt,
                           YAW_I_LIMIT, YAW_OUT_LIMIT_US,
                           yawIntegrate);

  yawOut *= YAW_MIX_SIGN;
  rollOut *= ROLL_MIX_SIGN;
  pitchOut *= PITCH_MIX_SIGN;

  int baseUs = ESC_MIN_US + (int)((thr / 255.0f) * (ESC_MAX_US - ESC_MIN_US));
  baseUs = clampi(baseUs, ESC_MIN_US, THROTTLE_MAX_US);
  if (armed && baseUs < IDLE_US) baseUs = IDLE_US;


#if ENABLE_ALT_HOLD
  // If we just reached ~1m, lock hover now using current throttle as the baseline "hover" throttle.
  if (altHoldRequest) {
    altHoldActive = true;
    hoverBaseUs = baseUs;
    pidReset(pidAlt);
    altOutUs = 0.0f;
    Serial.println("ALT HOLD: engaged (target 1.0m)");
  }

  // When active, replace pilot throttle with hoverBaseUs + altitude correction.
  if (altHoldActive) {
    if (!baroBaselineValid || (thr <= ALT_HOLD_DISABLE_THR)) {
      altHoldActive = false;
      pidReset(pidAlt);
      altOutUs = 0.0f;
      Serial.println("ALT HOLD: disengaged");
    } else {
      // Tilt compensation (Luukkonen 2011 Eq. (23) style: divide by cos(phi)*cos(theta)):
      // when the craft tilts, vertical thrust decreases, so we add a small boost.
      float cphi = cosf(rollMeas * DEG2RAD);
      float ctheta = cosf(pitchMeas * DEG2RAD);
      float denom = cphi * ctheta;
      denom = clampf(denom, 0.5f, 1.0f);      // avoid crazy boost at high tilt
      float tiltComp = 1.0f / denom;
      tiltComp = clampf(tiltComp, 1.0f, 1.35f);

      int hoverAboveMin = hoverBaseUs - ESC_MIN_US; // throttle above minimum
      int tiltUs = ESC_MIN_US + (int)roundf((float)hoverAboveMin * tiltComp);

      int holdUs = tiltUs + (int)roundf(altOutUs);
      baseUs = clampi(holdUs, ESC_MIN_US, THROTTLE_MAX_US);
      if (baseUs < IDLE_US) baseUs = IDLE_US;
    }
  }
#endif

  float mix0 = (-pitchOut + rollOut - yawOut);//cw
  float mix1 = (-pitchOut - rollOut + yawOut);//ccw
  float mix2 = (pitchOut - rollOut - yawOut);//cw
  float mix3 = (pitchOut + rollOut + yawOut);//ccw

  float minUs = armed ? (float)IDLE_US : (float)ESC_MIN_US;
  float maxUs = (float)ESC_MAX_US;

  float scale = computeMixScale((float)baseUs, minUs, maxUs, mix0, mix1, mix2, mix3);

  int m1 = (int)(baseUs + mix0 * scale) + motorTrim[0];
  int m2 = (int)(baseUs + mix1 * scale) + motorTrim[1];
  int m3 = (int)(baseUs + mix2 * scale) + motorTrim[2];
  int m4 = (int)(baseUs + mix3 * scale) + motorTrim[3];

  m1 = clampi(m1, (int)minUs, ESC_MAX_US);
  m2 = clampi(m2, (int)minUs, ESC_MAX_US);
  m3 = clampi(m3, (int)minUs, ESC_MAX_US);
  m4 = clampi(m4, (int)minUs, ESC_MAX_US);

  if (!armed) {
    writeAllMotorsUS(ESC_MIN_US);
    m1 = m2 = m3 = m4 = ESC_MIN_US;
  } else {
    writeMotorUS(M1_PIN, m1);
    writeMotorUS(M2_PIN, m2);
    writeMotorUS(M3_PIN, m3);
    writeMotorUS(M4_PIN, m4);
  }

  static unsigned long lastTelem = 0;
  if (millis() - lastTelem >= 100) {
    lastTelem = millis();
    sendTelemetry(linkOk, thr, rollMeas, pitchMeas, gz_f, m1, m2, m3, m4);
  }

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
   // Serial.print("ARM="); Serial.print(armed);
   // Serial.print(" linkOk="); Serial.print(linkOk);
    Serial.print(" THR="); Serial.print(thr);
#if ENABLE_ALT_HOLD
    if (bmpOk && baroBaselineValid) {
      Serial.print(" ALT="); Serial.print(baroAlt_f, 2);
      Serial.print(" AH="); Serial.print(altHoldActive ? 1 : 0);
    }
#endif

    Serial.print(" ANG(R,P,Y)=");
    Serial.print(rollMeas, 1); Serial.print(",");
    Serial.print(pitchMeas, 1); Serial.print(",");
    Serial.print(yawDeg, 1);

    Serial.print(" desRate(R,P,Y)=");
    Serial.print(desRollRate_dps, 1); Serial.print(",");
    Serial.print(desPitchRate_dps, 1); Serial.print(",");
    Serial.print(desYawRate_dps, 1);

   // Serial.print(" gyro(R,P,Y)=");
   // Serial.print(gx_f, 1); Serial.print(",");
   // Serial.print(gy_f, 1); Serial.print(",");
   // Serial.print(gz_f, 1);

    Serial.print(" yawOut="); Serial.print(yawOut, 1);
    Serial.print(" scale="); Serial.print(scale, 2);

    Serial.print(" M:");
    Serial.print(m1); Serial.print(" ");
    Serial.print(m2); Serial.print(" ");
    Serial.print(m3); Serial.print(" ");
    Serial.println(m4);

    Serial.print(" yr="); Serial.print((int)yr);
Serial.print(" yrDb="); Serial.print(yrDb);
Serial.print(" desYaw="); Serial.print(desYawRate_dps, 1);

    char dbg[240];
    snprintf(dbg, sizeof(dbg),
      "ARM=%d linkOk=%d THR=%u ALT=%.2f AH=%d ANG(R,P,Y)=%.1f,%.1f,%.1f desRate(R,P,Y)=%.1f,%.1f,%.1f "
      "gyro(R,P,Y)=%.1f,%.1f,%.1f yawOut=%.1f scale=%.2f M:%d %d %d %d",
      (armed ? 1 : 0), (linkOk ? 1 : 0), (unsigned)thr, baroAlt_f, (altHoldActive ? 1 : 0),
      rollMeas, pitchMeas, yawDeg,
      desRollRate_dps, desPitchRate_dps, desYawRate_dps,
      gx_f, gy_f, gz_f,
      yawOut, scale,
      m1, m2, m3, m4);
    sendDebugBLE(dbg);
  }
}
