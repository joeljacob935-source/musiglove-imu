/*
 * MusiGlove — FK Geometry Test (Test 1: Geometry Gate)  ·  REAL HARDWARE
 * ---------------------------------------------------------------------
 * Measures the best-case fingertip position error of a 2-link forward-
 * kinematics model.
 *
 * Two IMUs on ONE I2C bus (Wire, SDA=GPIO21 / SCL=GPIO22):
 *   - Link 1 (phi1) = upper arm       -> BNO8X  @ 0x4B  (fused quaternion -> pitch)
 *   - Link 2 (phi2) = forearm+finger  -> MPU6050 @ 0x68 (accel gravity -> pitch)
 * BNO reset on GPIO4. BOOT button (GPIO0) drives CALIBRATE then SAMPLE.
 *
 * Flow:
 *   1. Hold both links HORIZONTAL, press BOOT -> captures the two 0-deg offsets.
 *   2. Rest fingertip on a known grid dot, hold still, press BOOT -> one CSV row.
 *   3. Repeat across near/mid/extended poses, ~5 reps each.
 * In a spreadsheet: error = hypot(x - true_x, y - true_y); keys = error / 23.5.
 * Pass < 0.5 key (~12 mm).
 *
 * Libraries (Library Manager):
 *   - "Adafruit BNO08x" (pulls in Adafruit BusIO, Adafruit Unified Sensor)
 *   - "Adafruit MPU6050" — PATCHED locally to accept WHO_AM_I 0x68 or 0x70.
 *     A genuine MPU6050 answers 0x68 and works unchanged.
 *
 * NOTE ON THE BNO PITCH AXIS: which Euler angle tracks the link's tilt depends
 * on how the BNO is physically mounted on the stick. This uses body-Y pitch.
 * If, during bring-up, phi1 doesn't change as you raise/lower the upper arm,
 * switch quatToPitchDeg() to the roll form (commented below) — the calibration
 * offset handles any fixed mounting angle, but the *axis* must match the motion.
 */

#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <sh2.h>

// ---------------- config ----------------
const float   L1_MM = 300.0;          // link 1: upper arm  (shoulder -> elbow)  — MEASURE YOURS
const float   L2_MM = 400.0;          // link 2: forearm+finger (elbow -> tip)   — MEASURE YOURS
const int     SAMPLES_PER_READ = 100; // static average per capture
const int     BTN_PIN     = 0;        // BOOT button, active LOW
const int     BNO_RESET   = 4;        // GPIO4 -> BNO RST
const uint8_t BNO_ADDR    = 0x4B;     // confirmed by I2C scan (this board is 0x4B, not 0x4A)
const uint8_t MPU_ADDR    = 0x68;     // AD0 -> GND
// ----------------------------------------

Adafruit_BNO08x   bno08x(BNO_RESET);
Adafruit_MPU6050  mpu;
sh2_SensorValue_t bnoValue;

float    offA = 0, offB = 0;          // calibration offsets (deg)
bool     calibrated = false;
uint32_t sampleN = 0;

// -- BNO report setup (re-called after any reset) --
void enableBnoReports() {
  // GAME rotation vector: fused, drift-free, no magnetometer needed for planar pitch.
  bool ok = bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 10000);  // 100 Hz
  Serial.print("# enableReport(GAME_ROTATION_VECTOR) -> ");
  Serial.println(ok ? "OK" : "FAILED");
}

// DIAGNOSTIC: try several report types, see which ones this module streams.
void bnoSelfTest(uint32_t ms) {
  const uint8_t ids[]  = { SH2_ACCELEROMETER, SH2_ROTATION_VECTOR,
                           SH2_GAME_ROTATION_VECTOR, SH2_GRAVITY };
  const char*   name[] = { "ACCEL(0x01)", "ROT_VEC(0x05)",
                           "GAME_RV(0x08)", "GRAVITY(0x06)" };
  const int NR = 4;
  int count[NR] = {0,0,0,0};

  // absorb the startup reset first so it doesn't wipe the reports we enable
  uint32_t d0 = millis();
  while (millis() - d0 < 300) { bno08x.wasReset(); bno08x.getSensorEvent(&bnoValue); }

  // Print product IDs — confirms whether this is genuine BNO08x firmware.
  sh2_ProductIds_t pid;
  memset(&pid, 0, sizeof(pid));
  if (sh2_getProdIds(&pid) == SH2_OK) {
    Serial.print("# BNO prodIds: numEntries="); Serial.println(pid.numEntries);
    for (int i = 0; i < pid.numEntries; i++) {
      Serial.print("#   part="); Serial.print(pid.entry[i].swPartNumber);
      Serial.print(" ver=");   Serial.print(pid.entry[i].swVersionMajor);
      Serial.print(".");        Serial.print(pid.entry[i].swVersionMinor);
      Serial.print(".");        Serial.print(pid.entry[i].swVersionPatch);
      Serial.print(" build=");  Serial.println(pid.entry[i].swBuildNumber);
    }
  } else {
    Serial.println("# BNO prodIds: sh2_getProdIds FAILED");
  }

  Serial.println("# BNO self-test: enabling candidate reports...");
  for (int i = 0; i < NR; i++) {
    bool ok = bno08x.enableReport(ids[i], 20000);   // 50 Hz
    Serial.print("#   enable "); Serial.print(name[i]);
    Serial.print(" -> "); Serial.println(ok ? "OK" : "FAILED");
    delay(30);
  }

  uint32_t t0 = millis(); int total = 0, resets = 0;
  while (millis() - t0 < ms) {
    if (bno08x.wasReset()) {           // reset wiped reports -> re-arm all
      resets++;
      for (int i = 0; i < NR; i++) bno08x.enableReport(ids[i], 20000);
    }
    if (bno08x.getSensorEvent(&bnoValue)) {
      total++;
      for (int i = 0; i < NR; i++) if (bnoValue.sensorId == ids[i]) count[i]++;
    }
  }
  Serial.print("# BNO self-test results ("); Serial.print(ms); Serial.print(" ms): total=");
  Serial.print(total); Serial.print("  resets="); Serial.println(resets);
  for (int i = 0; i < NR; i++) {
    Serial.print("#   "); Serial.print(name[i]); Serial.print(" = "); Serial.println(count[i]);
  }
}

// Quaternion -> pitch (deg), body-Y axis.
float quatToPitchDeg(float qr, float qi, float qj, float qk) {
  float s = 2.0 * (qr * qj - qk * qi);        // pitch (body Y)
  // float s = 2.0 * (qr * qi + qj * qk);     // <-- roll form; use if pitch axis is wrong
  s = constrain(s, -1.0f, 1.0f);
  return asin(s) * 180.0 / PI;
}

// Average N BNO pitch readings (deg). Re-enables reports if the BNO reset.
float readPitchBNO(int n) {
  float sum = 0; int got = 0; uint32_t t0 = millis();
  while (got < n && millis() - t0 < 1500) {
    if (bno08x.wasReset()) enableBnoReports();
    if (bno08x.getSensorEvent(&bnoValue) &&
        bnoValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
      sum += quatToPitchDeg(bnoValue.un.gameRotationVector.real,
                            bnoValue.un.gameRotationVector.i,
                            bnoValue.un.gameRotationVector.j,
                            bnoValue.un.gameRotationVector.k);
      got++;
    }
  }
  return got ? sum / got : NAN;
}

// Average N MPU pitch readings (deg) from the gravity vector.
float readPitchMPU(int n) {
  float sum = 0;
  for (int i = 0; i < n; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    sum += atan2(-a.acceleration.x,
                 sqrt(a.acceleration.y * a.acceleration.y +
                      a.acceleration.z * a.acceleration.z)) * 180.0 / PI;
    delay(2);
  }
  return sum / n;
}

// List every device on the I2C bus. Expected: 0x4A/0x4B (BNO8X), 0x68 (MPU6050).
void scanI2C() {
  int found = 0;
  Serial.println("# I2C scan (SDA=21 SCL=22)...");
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print("#   found 0x");
      if (addr < 16) Serial.print("0");
      Serial.println(addr, HEX);
      found++;
    }
  }
  if (found == 0) Serial.println("#   (nothing found — check power/SDA/SCL/ground)");
}

// Debounced one-shot button press (waits for release).
bool buttonPressed() {
  if (digitalRead(BTN_PIN) == LOW) {
    delay(20);
    if (digitalRead(BTN_PIN) == LOW) {
      while (digitalRead(BTN_PIN) == LOW) delay(5);
      return true;
    }
  }
  return false;
}

void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(BTN_PIN, INPUT_PULLUP);
  Wire.begin(21, 22);
  scanI2C();   // lists what's actually on the bus before we try to open the sensors

  if (!bno08x.begin_I2C(BNO_ADDR, &Wire)) {
    Serial.println("# ERROR: BNO8X not found — check address/mode/RST"); while (1) delay(10);
  }
  bnoSelfTest(2000);   // DIAGNOSTIC: prints what the BNO actually streams

  if (!mpu.begin(MPU_ADDR, &Wire)) {
    Serial.println("# ERROR: MPU6050 not found @0x68"); while (1) delay(10);
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);       // best resolution for static tilt
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  Serial.println("# MusiGlove FK Geometry Test (real hardware)");
  Serial.print  ("# L1="); Serial.print(L1_MM); Serial.print(" mm  L2="); Serial.print(L2_MM); Serial.println(" mm");
  Serial.println("# BNO8X=phi1 (upper arm), MPU6050=phi2 (forearm+finger)");
  Serial.println("# Hold both links HORIZONTAL, then press BOOT to CALIBRATE.");
}

void loop() {
  if (!buttonPressed()) return;

  if (!calibrated) {
    offA = readPitchBNO(SAMPLES_PER_READ);
    offB = readPitchMPU(SAMPLES_PER_READ);
    if (isnan(offA)) { Serial.println("# ERROR: no BNO data during calibrate"); return; }
    calibrated = true;
    Serial.print("# calibrated: offA="); Serial.print(offA, 2);
    Serial.print(" deg  offB="); Serial.print(offB, 2); Serial.println(" deg");
    Serial.println("sample,phi1_deg,phi2_deg,x_mm,y_mm,amp1_mm_per_deg,amp2_mm_per_deg");
    return;
  }

  float phi1 = readPitchBNO(SAMPLES_PER_READ) - offA;   // deg
  float phi2 = readPitchMPU(SAMPLES_PER_READ) - offB;   // deg
  if (isnan(phi1)) { Serial.println("# ERROR: no BNO data during sample"); return; }
  float r1 = phi1 * PI / 180.0;
  float r2 = phi2 * PI / 180.0;

  // 2-link planar forward kinematics
  float x = L1_MM * cos(r1) + L2_MM * cos(r2);
  float y = L1_MM * sin(r1) + L2_MM * sin(r2);

  // Jacobian magnitudes: mm of fingertip movement per 1 deg of angle error
  const float d = PI / 180.0;
  float amp1 = sqrt(pow(-L1_MM * sin(r1) - L2_MM * sin(r2), 2) +
                    pow( L1_MM * cos(r1) + L2_MM * cos(r2), 2)) * d;
  float amp2 = sqrt(pow(-L2_MM * sin(r2), 2) +
                    pow( L2_MM * cos(r2), 2)) * d;

  sampleN++;
  Serial.print(sampleN); Serial.print(",");
  Serial.print(phi1, 2); Serial.print(",");
  Serial.print(phi2, 2); Serial.print(",");
  Serial.print(x, 1);    Serial.print(",");
  Serial.print(y, 1);    Serial.print(",");
  Serial.print(amp1, 2); Serial.print(",");
  Serial.println(amp2, 2);
}
