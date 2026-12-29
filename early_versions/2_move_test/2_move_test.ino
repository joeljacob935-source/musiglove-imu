/*
 * 2. Move test
 * --------------------------------------------------------------------------
 * Question this answers: can we measure how far the hand moves BETWEEN taps,
 * accurately enough (~one piano key = 3-5 cm) to later pick a note?
 *
 * Technique: ZUPT (zero-velocity update).
 *   - Track orientation with a complementary filter (reused from the visualizer).
 *   - Rotate the accelerometer into the world frame and subtract gravity ->
 *     linear acceleration.
 *   - Integrate linear accel -> velocity -> position.
 *   - Whenever the hand is momentarily STILL (and on every tap), force
 *     velocity = 0. This kills the integration drift that otherwise explodes.
 *   - On each piezo tap, print how far the hand moved since the previous tap.
 *
 * LIBRARIES: Adafruit MPU6050 (patched for MPU6500) + Unified Sensor + BusIO.
 *
 * WIRING: piezo center -> GPIO34 (+ 68k to GND);  MPU on I2C (SDA21/SCL22, 3V3).
 *
 * HOW TO EVALUATE (Serial Monitor @115200):
 *   1. Lay hand flat & still on the table. Tap once  -> this is the "home" (0,0).
 *   2. Slide the hand a KNOWN distance (e.g. 5 cm to the right), pause, tap.
 *   3. Read "dx/dy/dist" - does it match ~5 cm? Repeat for 10 cm.
 *   4. Do 15-20 taps moving back and forth; watch how much "home" drifts.
 *   Press the BOOT button any time to reset the origin to (0,0).
 *
 *   Goal: steps of ~3-5 cm are clearly distinguishable and drift stays small.
 *   Tune ACC_STILL / GYRO_STILL / ACC_DEADBAND / VEL_DAMP if needed.
 * --------------------------------------------------------------------------
 */

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

Adafruit_MPU6050 mpu;

// ---- pins ----
const int PIEZO = 34;   // ADC1, input-only
const int BTN   = 0;    // onboard BOOT button -> reset origin

// ---- orientation (complementary filter, radians) ----
const float ALPHA = 0.98f;
float roll = 0, pitch = 0, yaw = 0;
unsigned long lastMicros = 0;

// ---- motion integration (world frame, metres) ----
float velX = 0, velY = 0;     // horizontal velocity (m/s)
float posX = 0, posY = 0;     // horizontal position (m)
float lastTapX = 0, lastTapY = 0;

// ---- ZUPT / noise tuning ----
const float G            = 9.80665f;
const float ACC_STILL    = 0.35f;  // |accel|-g below this = candidate "still" (m/s^2)
const float GYRO_STILL   = 0.12f;  // gyro magnitude below this = "still" (rad/s)
const uint16_t STILL_MS  = 60;     // must be still this long before zeroing velocity
const float ACC_DEADBAND = 0.18f;  // ignore tiny linear-accel noise (m/s^2)
const float VEL_DAMP     = 0.98f;  // bleed slow velocity drift each step

unsigned long stillSince = 0;
bool wasStill = false;

// ---- piezo tap detection (from Stage 2) ----
const int THRESHOLD = 40;
const unsigned long REFRACTORY_MS = 90;
unsigned long readyAt = 0;

// ---- optional live stream for debugging ----
const bool DEBUG_STREAM = false;
unsigned long lastDbg = 0;

void resetOrigin() {
  posX = posY = velX = velY = 0;
  lastTapX = lastTapY = 0;
  Serial.println(">> origin reset to (0,0)");
}

void setup() {
  Serial.begin(115200);
  pinMode(BTN, INPUT_PULLUP);

  Wire.begin(21, 22);
  Wire.setClock(400000);

  if (!mpu.begin()) {
    Serial.println("MPU not found - check wiring.");
    while (1) delay(100);
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);

  Serial.println("Move test ready. Tap = print displacement since last tap.");
  Serial.println("BOOT button = reset origin.");
  lastMicros = micros();
}

void loop() {
  // reset origin on BOOT press
  static bool btnPrev = HIGH;
  bool btn = digitalRead(BTN);
  if (btn == LOW && btnPrev == HIGH) resetOrigin();
  btnPrev = btn;

  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);

  unsigned long now = micros();
  float dt = (now - lastMicros) / 1e6f;
  lastMicros = now;
  if (dt <= 0 || dt > 0.2f) dt = 0.005f;

  // --- orientation (complementary filter) ---
  float ax = a.acceleration.x, ay = a.acceleration.y, az = a.acceleration.z;
  float gx = g.gyro.x, gy = g.gyro.y, gz = g.gyro.z; // rad/s
  float rollAcc  = atan2f(ay, az);
  float pitchAcc = atan2f(-ax, sqrtf(ay * ay + az * az));
  roll  = ALPHA * (roll  + gx * dt) + (1 - ALPHA) * rollAcc;
  pitch = ALPHA * (pitch + gy * dt) + (1 - ALPHA) * pitchAcc;
  yaw  += gz * dt;

  // --- rotate accel into world frame, then subtract gravity ---
  float cr = cosf(roll),  sr = sinf(roll);
  float cp = cosf(pitch), sp = sinf(pitch);
  float cy = cosf(yaw),   sy = sinf(yaw);
  // R = Rz(yaw) * Ry(pitch) * Rx(roll); world = R * sensor
  float wax = (cy*cp)*ax + (cy*sp*sr - sy*cr)*ay + (cy*sp*cr + sy*sr)*az;
  float way = (sy*cp)*ax + (sy*sp*sr + cy*cr)*ay + (sy*sp*cr - cy*sr)*az;
  // world Z not needed for horizontal displacement
  float linX = wax;           // gravity has no X/Y component in world frame
  float linY = way;

  // deadband to suppress noise drift
  if (fabsf(linX) < ACC_DEADBAND) linX = 0;
  if (fabsf(linY) < ACC_DEADBAND) linY = 0;

  // --- stationary detection (ZUPT) ---
  float accMag  = sqrtf(ax*ax + ay*ay + az*az);
  float gyroMag = sqrtf(gx*gx + gy*gy + gz*gz);
  bool still = (fabsf(accMag - G) < ACC_STILL) && (gyroMag < GYRO_STILL);
  if (still) {
    if (!wasStill) { stillSince = millis(); wasStill = true; }
    if (millis() - stillSince > STILL_MS) { velX = 0; velY = 0; } // ZUPT
  } else {
    wasStill = false;
  }

  // --- integrate: accel -> velocity -> position ---
  velX = (velX + linX * dt) * VEL_DAMP;
  velY = (velY + linY * dt) * VEL_DAMP;
  posX += velX * dt;
  posY += velY * dt;

  // --- piezo tap detection (also a hard ZUPT anchor) ---
  if (millis() >= readyAt) {
    int v = analogRead(PIEZO);
    if (v > THRESHOLD) {
      // capture peak briefly (kept for parity with the piano sketch)
      int peak = v;
      unsigned long t0 = millis();
      while (millis() - t0 < 6) { int r = analogRead(PIEZO); if (r > peak) peak = r; }

      float dx = (posX - lastTapX) * 100.0f; // cm
      float dy = (posY - lastTapY) * 100.0f;
      float dist = sqrtf(dx*dx + dy*dy);
      Serial.printf("TAP  dx=%6.1f cm  dy=%6.1f cm  dist=%6.1f cm | cum: x=%6.1f y=%6.1f | peak=%d\n",
                    dx, dy, dist, posX*100.0f, posY*100.0f, peak);

      lastTapX = posX; lastTapY = posY;
      velX = 0; velY = 0;                 // hard ZUPT on the strike
      readyAt = millis() + REFRACTORY_MS;
    }
  }

  if (DEBUG_STREAM && millis() - lastDbg > 100) {
    lastDbg = millis();
    Serial.printf("pos x=%.1f y=%.1f  vel x=%.2f y=%.2f  still=%d\n",
                  posX*100, posY*100, velX, velY, still);
  }
}
