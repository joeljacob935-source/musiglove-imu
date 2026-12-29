/*
 * MusiGlove arm tracker
 * --------------------------------------------------------------------------
 * Reads three motion sensors (upper arm, forearm, hand), turns each into an
 * angle, and streams the angles over USB. visualizer/bridge.py passes them to
 * the browser, which works out where the fingertip is.
 *
 * Wiring: hardware/README.md
 *
 * The BNO08x has its own I2C bus. It holds the clock line low while it is
 * busy, and on a shared bus it would stream briefly and then go silent while
 * the other sensors carried on. A bus of its own rules that out.
 *
 * Serial at 460800 baud: setup messages start with #, then JSON lines.
 */

#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include "7Semi_BMI323.h"

// ---------------------------------------------------------------------------
// CONFIG
// ---------------------------------------------------------------------------
const uint8_t BNO_ADDR = 0x4B;
const int8_t  BNO_RESET = 4; // GPIO4 -> BNO RST — see header note

// TEMPORARY upper-arm stand-in. The BNO08x on this rig was diagnosed faulty:
// it ACKs at 0x4B, begin_I2C() and enableReport() both succeed, wasReset()
// fires, and then it emits zero SH2 reports indefinitely — across a full cold
// power cycle, with the wiring and RST line all verified good. Until a
// replacement arrives, a spare MPU6050 sits on Wire1 in its place so the arm
// chain stays complete and the rig is usable.
//
// Set back to 0 when the new BNO arrives; nothing else needs touching.
//
// Wire1 is otherwise empty, so BOTH MPU addresses are free here (the other
// MPU at 0x68 is on Wire, a different bus). The address is probed rather than
// fixed: the perfboard is already soldered, so AD0 cannot be tied to GND, and
// whether a floating AD0 reads as 0x68 or 0x69 depends on which pull the
// breakout carries. Probing both removes the question entirely.
// GPIO4/RST goes unused and can stay wired.
#define UPPER_ARM_MPU 1
const uint8_t UPPER_MPU_ADDRS[] = {0x68, 0x69};
const int     BNO_SDA = 25, BNO_SCL = 26; // BNO's own bus (Wire1)
// Addresses MEASURED on this hardware by bench_tests/bmi323_bench, not taken
// from datasheets. The 7Semi BMI323 breakout ties SDO high and answers at
// 0x69 despite its README documenting 0x68, so the MPU keeps its default
// 0x68 and its AD0 pin goes to GND. An earlier revision of the design had
// this backwards and called an AD0->3V3 jumper mandatory; that jumper would
// have moved the MPU onto the BMI323's address and created the very
// collision it was meant to prevent.
//
// A bus scan also reports a phantom at 0x7E whenever the BMI323 is attached.
// It never initialises. Identify this part by reading a plausible 1 g
// magnitude, never by a bare I2C ACK.
const uint8_t MPU_ADDR = 0x68;
const uint8_t BMI_ADDR = 0x69;

const uint16_t STREAM_INTERVAL_MS = 5;  // 200 Hz over serial (BNO stays 200 Hz)
const uint16_t MPU_INTERVAL_MS = 10;    // 100 Hz — MPU sampled independently
const float YAW_DEADBAND = 1.2f;

// Single fingertip piezo. Constants and detection logic carried over from
// an earlier tap-only sketch, which proved them on this hardware. GPIO34 is
// input-only ADC1 and collides with neither I2C bus.
//
// The piezo answers WHEN a tap happened; forward kinematics answers WHICH
// key. Keeping those separate is what stops a fingertip hovering at the key
// plane from chattering out several triggers per physical tap.
//
// Set to 1 once the piezo is actually wired to GPIO34. While it is not, the
// pin floats: calibration measured a noise floor of 1535/4095 and the
// detector fired continuous phantom taps, which is what an unconnected
// high-impedance ADC input looks like. The "tap"/"vel" JSON fields are still
// emitted (as 0) either way, so the browser contract does not change.
#define PIEZO_ENABLED 0
const int PIEZO_PIN       = 34;
const int PEAK_MAX        = 1500;  // raw peak mapping to max velocity
const int PIEZO_MARGIN    = 60;    // threshold sits this far above noise
const int MIN_THRESHOLD   = 50;    // floor for a quiet sensor
const int CONFIRM_SAMPLES = 3;     // a real tap rings; reject a 1-sample EMI blip
const unsigned long REFRACTORY_MS = 90;
#define R2D_F 57.29578f

// ---------------------------------------------------------------------------
// 1D Kalman filter (angle + gyro-bias estimate), one instance per axis.
// Standard formulation (Lauszus/TKJElectronics) — fuses gyro rate (process
// model: angle += rate*dt) with an absolute angle measurement (here, the
// accelerometer's tilt angle) to track both the angle and the gyro's slowly-
// drifting bias, rather than just low-pass-blending gyro and accel like the
// complementary filter this replaces. Result: smooths accelerometer jitter
// out of roll/pitch without the update lag a heavier low-pass would add.
// ---------------------------------------------------------------------------
struct Kalman {
  float Q_angle = 0.001f;  // process noise: how much we trust the gyro's rate
  float Q_bias  = 0.003f;  // process noise: how fast the gyro bias can drift
  float R_measure = 0.03f; // measurement noise: how much we trust the accel angle
  float angle = 0, bias = 0;
  float P[2][2] = {{0, 0}, {0, 0}};

  void setAngle(float a) { angle = a; }

  float getAngle(float newAngle, float newRate, float dt) {
    // --- predict ---
    float rate = newRate - bias;
    angle += dt * rate;
    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += Q_bias * dt;

    // --- update (accelerometer measurement) ---
    float S = P[0][0] + R_measure;
    float K0 = P[0][0] / S, K1 = P[1][0] / S;
    float y = newAngle - angle;
    angle += K0 * y;
    bias  += K1 * y;
    float P00 = P[0][0], P01 = P[0][1];
    P[0][0] -= K0 * P00; P[0][1] -= K0 * P01;
    P[1][0] -= K1 * P00; P[1][1] -= K1 * P01;

    return angle;
  }
};

// ---------------------------------------------------------------------------
// Zero-rate tracker: decides when a gyro is genuinely at rest, and re-measures
// its bias from that rest.
//
// Yaw has no absolute reference on any of these parts (no magnetometer), so it
// is pure integration and any residual bias accumulates forever. Resting the
// arm on a desk is where that is most visible — and most fixable, because the
// true yaw rate is then exactly zero.
//
// Stillness is judged by how much the gyro VARIES between samples, not by how
// close the corrected rate is to zero. That distinction matters: the previous
// magnitude test deadlocked. A bias larger than its threshold makes the
// corrected rate look fast forever, so the sensor never reads as "still", so
// the bias is never re-measured, so it never reads as still. Sample-to-sample
// variation is immune to any constant offset, so it escapes that trap.
// ---------------------------------------------------------------------------
// Comparison is between BLOCK MEANS, not consecutive samples. A single-sample
// test was measured failing badly on the BMI323: its sample-to-sample change
// alternated between ~0.2 and ~5.7 deg/s, because we poll at 100Hz
// asynchronously to the sensor's own output rate, so some reads return a stale
// sample and the next carries the whole accumulated change. One such read reset
// the entire run, so the hand never once reached "at rest" and drifted 81
// degrees in 42 seconds. Averaging a block first divides that noise by sqrt(N)
// and makes a stale read harmless.
const uint32_t REST_BLOCK_N      = 20;    // samples per block (~200ms at 100Hz)
const float    REST_BLOCK_TOL    = 1.0f;  // deg/s change allowed between blocks
const uint32_t REST_BLOCKS_STILL = 3;     // ~0.6s of quiet before freezing yaw
const uint32_t REST_BLOCKS_SNAP  = 10;    // ~2s before re-measuring the bias

struct ZeroRate {
  uint32_t n = 0;                       // samples in the block being filled
  double bx = 0, by = 0, bz = 0;        // block sums
  float px = 0, py = 0, pz = 0;         // previous block means
  bool primed = false, accOK = true;
  uint32_t quietBlocks = 0;
  double sx = 0, sy = 0, sz = 0;        // rest-average accumulator
  uint32_t sN = 0;
  float lastAcc = 0, lastDelta = 0;     // diagnostics only

  // Feed RAW (un-corrected) gyro in deg/s, the accel magnitude, and what
  // gravity should read in this sensor's units. Returns true when at rest.
  bool update(float gx, float gy, float gz, float accMag, float grav, float gravTol) {
    lastAcc = accMag;
    // A single off-gravity reading anywhere in the block disqualifies it —
    // the sensor was accelerating, so it was not at rest.
    if (fabsf(accMag - grav) > gravTol) accOK = false;
    bx += gx; by += gy; bz += gz; n++;
    if (n < REST_BLOCK_N) return quietBlocks >= REST_BLOCKS_STILL;

    float mx = bx / n, my = by / n, mz = bz / n;
    float d = fmaxf(fmaxf(fabsf(mx - px), fabsf(my - py)), fabsf(mz - pz));
    lastDelta = primed ? d : 0;
    bool q = primed && d < REST_BLOCK_TOL && accOK;
    if (q) { quietBlocks++; sx += bx; sy += by; sz += bz; sN += n; }
    else   { quietBlocks = 0; sx = sy = sz = 0; sN = 0; }

    px = mx; py = my; pz = mz; primed = true;
    n = 0; bx = by = bz = 0; accOK = true;
    return quietBlocks >= REST_BLOCKS_STILL;
  }

  // Overwrite the bias with the average measured across this whole rest
  // period — one step, rather than an exponential leak that needed many
  // seconds and never fully arrived.
  bool snap(float &ox, float &oy, float &oz) {
    if (quietBlocks < REST_BLOCKS_SNAP || sN == 0) return false;
    ox = sx / sN; oy = sy / sN; oz = sz / sN;
    sx = sy = sz = 0; sN = 0;
    quietBlocks = REST_BLOCKS_STILL;   // still at rest; just re-armed
    return true;
  }
};

// ---------------------------------------------------------------------------
// GLOBALS
// ---------------------------------------------------------------------------
Adafruit_BNO08x   bno08x(BNO_RESET);
Adafruit_MPU6050  mpu;
sh2_SensorValue_t bnoValue;
TwoWire bnoWire = TwoWire(1); // BNO's own hardware I2C peripheral
Kalman kalmanRoll, kalmanPitch;
BMI323_7Semi bmi;                        // hand, on Wire alongside the MPU
Kalman kalmanHandRoll, kalmanHandPitch;
ZeroRate mpuRest, handRest;

#if UPPER_ARM_MPU
// Upper-arm stand-in. Gets exactly the treatment the forearm MPU gets:
// Kalman on roll/pitch against gravity, gyro integration for yaw through
// azimuthRate(), and rest-detected bias re-estimation.
Adafruit_MPU6050 upperMpu;
Kalman   kalmanUpRoll, kalmanUpPitch;
ZeroRate upRest;
float ugxBias = 0, ugyBias = 0, ugzBias = 0;
float uroll = 0, upitch = 0, uyaw = 0;
uint32_t lastUpperMicros = 0;
// Mounting-offset reference. The BNO had a known mounting that the browser's
// qj/qk swap was tuned around; this stand-in sits at whatever angle the
// perfboard allowed (measured ~79 deg of roll). Capturing the resting
// orientation once and reporting relative to it makes "arm at rest" read as
// neutral regardless of how the breakout happens to be mounted.
float uroll0 = 0, upitch0 = 0, uyaw0 = 0;
bool  upperZeroed = false;
uint32_t upperZeroAt = 0;
#endif

float qw = 1, qi = 0, qj = 0, qk = 0;
float mroll = 0, mpitch = 0, myaw = 0;
float gxBias = 0, gyBias = 0, gzBias = 0;
bool  bnoOK = false, mpuOK = false, bmiOK = false;
// Hand orientation. The BMI323 has no magnetometer and no onboard fusion, so
// it gets the same treatment the MPU does: Kalman on roll/pitch against the
// accelerometer, gyro-integrated yaw that drifts.
float hroll = 0, hpitch = 0, hyaw = 0;
float hgxBias = 0, hgyBias = 0, hgzBias = 0;
unsigned long lastHandMicros = 0;
int piezoThreshold = MIN_THRESHOLD;
unsigned long piezoReadyAt = 0;
bool tapEdge = false;   // true for exactly ONE outgoing JSON line per tap
int  tapVel = 0;
uint16_t bnoHz = 0, bnoEvtCount = 0;
unsigned long lastMicros = 0;
uint32_t lastBnoEventMs = 0; // watchdog: BNO can silently stop producing
                              // reports while still ACKing its I2C address —
                              // wasReset() doesn't catch this, so track
                              // elapsed time since the last real event too.

void calibrateGyro() {
  const int N = 400;
  double sx = 0, sy = 0, sz = 0;
  for (int i = 0; i < N; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    sx += g.gyro.x * R2D_F; sy += g.gyro.y * R2D_F; sz += g.gyro.z * R2D_F;
    delay(2);
  }
  gxBias = sx / N; gyBias = sy / N; gzBias = sz / N;
  Serial.print("# Gyro bias (deg/s): ");
  Serial.print(gxBias, 3); Serial.print(", ");
  Serial.print(gyBias, 3); Serial.print(", ");
  Serial.println(gzBias, 3);
}

// Measure the resting noise floor and set the trigger threshold above it.
// A fixed threshold either misses soft taps or fires on the sensor's own
// noise; this is what kills phantom taps.
void calibratePiezo() {
  Serial.println("# Calibrating piezo — DO NOT touch the sensor...");
  int noiseMax = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 1000) {
    int r = analogRead(PIEZO_PIN);
    if (r > noiseMax) noiseMax = r;
  }
  piezoThreshold = max(MIN_THRESHOLD, noiseMax + PIEZO_MARGIN);
  Serial.printf("# piezo (GPIO%d): noise=%d -> threshold=%d\n",
                PIEZO_PIN, noiseMax, piezoThreshold);
  if (noiseMax > 800)
    Serial.println("# WARNING: high resting noise. If the pin is floating, the "
                   "68k bleed resistor is probably in series with the piezo "
                   "instead of across it.");
}

// Detects a tap and captures its peak. The 6ms sampling window is a blocking
// busy-loop carried over from the 4-piezo sketch; at 200Hz streaming that
// costs about one frame per tap, well inside the BNO's 2s stall watchdog.
void servicePiezo() {
  unsigned long now = millis();
  if (now < piezoReadyAt) return;

  int v = analogRead(PIEZO_PIN);
  if (v <= piezoThreshold) return;

  int peak = v, hot = 1;
  unsigned long t0 = millis();
  while (millis() - t0 < 6) {
    int r = analogRead(PIEZO_PIN);
    if (r > peak) peak = r;
    if (r > piezoThreshold / 2) hot++;
  }
  if (hot < CONFIRM_SAMPLES) { piezoReadyAt = now + 10; return; }  // looked like noise

  tapVel = map(constrain(peak, piezoThreshold, PEAK_MAX),
               piezoThreshold, PEAK_MAX, 25, 127);
  tapEdge = true;
  piezoReadyAt = now + REFRACTORY_MS;
  Serial.printf("# tap vel=%d (peak=%d)\n", tapVel, peak);
}

void enableBnoReports() {
  bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 5000); // 200 Hz (spec max is 400Hz)
}

// Re-inits the BNO's I2C peripheral itself, not just the sensor. A stall
// that survives a plain begin_I2C() retry (still "I2C address not found"
// afterwards, even though begin_I2C drives RST) points at the ESP32's I2C
// peripheral being left in a bad state after the stretch-timeout that
// caused the stall in the first place, not just the sensor needing a
// reset — re-running bnoWire.begin() clears that.
void initBnoBus() {
  bnoWire.begin(BNO_SDA, BNO_SCL);
#if UPPER_ARM_MPU
  // With the BNO gone, Wire1 carries a plain MPU6050 and gets exactly the
  // treatment Wire gives the forearm MPU. The 100kHz clock and the 250ms
  // timeout below existed only to tolerate the BNO holding SCL low while
  // internally busy; an MPU never clock-stretches, so keeping them just made
  // this bus behave differently from the one that works.
  bnoWire.setClock(400000);
#else
  bnoWire.setClock(100000);   // conservative — 400kHz didn't survive a stall+retry
  bnoWire.setTimeOut(250);    // tolerate the BNO stretching SCL
#endif
}

void setup() {
  // 460800, not 115200: at 200Hz each ~109-byte JSON line needs ~21.8kB/s;
  // 115200 baud only provides ~11.5kB/s (caps real throughput well under
  // 100Hz regardless of sensor rate). 460800 gives comfortable headroom.
  Serial.begin(460800);
  delay(300);

  Wire.begin(21, 22);
  Wire.setClock(400000);    // fast-mode I2C — default 100kHz was the real cap
  initBnoBus();

#if UPPER_ARM_MPU
  // bnoOK carries "is the upper-arm segment live" for the JSON flag and the
  // browser badge, whichever sensor is actually filling that role.
  uint8_t upperAddr = UPPER_MPU_ADDRS[0];
  bnoOK = upperMpu.begin(upperAddr, &bnoWire);
  if (!bnoOK) {                       // only if AD0 floated high
    upperAddr = UPPER_MPU_ADDRS[1];
    bnoOK = upperMpu.begin(upperAddr, &bnoWire);
  }
  if (bnoOK) {
    Serial.printf("# Upper arm MPU found at 0x%02X on Wire1.\n", upperAddr);
    upperMpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    upperMpu.setGyroRange(MPU6050_RANGE_500_DEG);
    // 21Hz, not the forearm's 94Hz. This stand-in is a cheaper part than the
    // MPU6500 and measured 6-8x the roll/pitch jitter at rest with matched
    // sampling. Human arm motion lives well under 20Hz, so the narrower DLPF
    // discards only noise -- nothing the FK chain needs.
    upperMpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    Serial.println("# Upper arm: MPU6050 stand-in on Wire1 (BNO substitute).");
    Serial.println("# Keep the UPPER ARM still — calibrating gyro...");

    const int N = 300;
    double sx = 0, sy = 0, sz = 0;
    for (int i = 0; i < N; i++) {
      sensors_event_t a, g, t;
      upperMpu.getEvent(&a, &g, &t);
      sx += g.gyro.x * R2D_F; sy += g.gyro.y * R2D_F; sz += g.gyro.z * R2D_F;
      delay(2);
    }
    ugxBias = sx / N; ugyBias = sy / N; ugzBias = sz / N;
    Serial.printf("# Upper arm gyro bias (deg/s): %.3f, %.3f, %.3f\n",
                  ugxBias, ugyBias, ugzBias);
    // A resting MPU6050 reads single-digit deg/s. Anything larger means the
    // arm was moving through the calibration window, and that error is then
    // subtracted from every sample -- which looks exactly like the model
    // spinning on its own. Rest detection re-zeroes it once the arm is still,
    // but say so rather than leaving it to be discovered from the behaviour.
    float worstBias = fabsf(ugxBias);
    if (fabsf(ugyBias) > worstBias) worstBias = fabsf(ugyBias);
    if (fabsf(ugzBias) > worstBias) worstBias = fabsf(ugzBias);
    if (worstBias > 10.0f)
      Serial.printf("# WARNING: upper arm bias %.1f deg/s is implausible — the arm "
                    "was moving during calibration. Hold still; rest detection "
                    "will re-zero it.\n", worstBias);

    sensors_event_t a0, g0, t0;
    upperMpu.getEvent(&a0, &g0, &t0);
    kalmanUpRoll.setAngle(atan2f(a0.acceleration.y, a0.acceleration.z) * R2D_F);
    kalmanUpPitch.setAngle(atan2f(-a0.acceleration.x,
                                   sqrtf(a0.acceleration.y * a0.acceleration.y +
                                         a0.acceleration.z * a0.acceleration.z)) * R2D_F);
    lastUpperMicros = micros();
    upperZeroAt = millis() + 1500;   // latch the mounting offset shortly after boot
  } else {
    Serial.println("# Upper arm MPU6050 NOT found at 0x68 or 0x69 on Wire1.");
  }
#else
  for (int i = 0; i < 5 && !bnoOK; i++) {
    bnoOK = bno08x.begin_I2C(BNO_ADDR, &bnoWire);
    if (!bnoOK) { Serial.println("# BNO8X begin failed, retrying..."); delay(250); }
  }
  if (bnoOK) { enableBnoReports(); lastBnoEventMs = millis(); Serial.println("# BNO8X initialised."); }
  else       Serial.println("# BNO8X not found @0x4B — will keep retrying in loop.");
#endif

  mpuOK = mpu.begin(MPU_ADDR, &Wire);
  if (mpuOK) {
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);
    Serial.println("# MPU6050 initialised. Keep sensors STILL — calibrating gyro...");
    calibrateGyro();

    sensors_event_t a0, g0, t0;
    mpu.getEvent(&a0, &g0, &t0);
    float rollAcc0  = atan2f(a0.acceleration.y, a0.acceleration.z) * R2D_F;
    float pitchAcc0 = atan2f(-a0.acceleration.x,
                              sqrtf(a0.acceleration.y * a0.acceleration.y +
                                    a0.acceleration.z * a0.acceleration.z)) * R2D_F;
    kalmanRoll.setAngle(rollAcc0);
    kalmanPitch.setAngle(pitchAcc0);
  } else Serial.println("# MPU6050 not found @0x68.");

  // ---- BMI323 (hand) ----
  // Explicit address: beginI2C() defaults to 0x76, a BMP280 address, so
  // omitting it silently talks to nothing.
  bmiOK = bmi.beginI2C(BMI_ADDR, Wire) && bmi.configureSensor();
  if (bmiOK) {
    Serial.println("# BMI323 initialised @0x69. Keep the HAND still — calibrating gyro...");
    // One-shot bias capture, as the MPU gets. readGyro returns deg/s already,
    // so unlike the MPU path there is no rad/s conversion here.
    const int N = 300;
    double sx = 0, sy = 0, sz = 0;
    int got = 0;
    for (int i = 0; i < N; i++) {
      float gx, gy, gz;
      if (bmi.readGyro(gx, gy, gz)) { sx += gx; sy += gy; sz += gz; got++; }
      delay(2);
    }
    if (got > 0) { hgxBias = sx / got; hgyBias = sy / got; hgzBias = sz / got; }
    Serial.printf("# Hand gyro bias (deg/s): %.3f, %.3f, %.3f  (%d samples)\n",
                  hgxBias, hgyBias, hgzBias, got);

    float ax, ay, az;
    if (bmi.readAccel(ax, ay, az)) {
      kalmanHandRoll.setAngle(atan2f(ay, az) * R2D_F);
      kalmanHandPitch.setAngle(atan2f(-ax, sqrtf(ay * ay + az * az)) * R2D_F);
    }
  } else Serial.println("# BMI323 not found @0x69 — hand segment will not move.");
  lastHandMicros = micros();

  analogReadResolution(12);   // 0..4095
#if PIEZO_ENABLED
  calibratePiezo();
#else
  Serial.println("# Piezo DISABLED (PIEZO_ENABLED 0) — GPIO34 not wired yet.");
#endif

  // Re-arm the BNO stall watchdog at the very end of setup(). It was armed
  // when the BNO initialised, but the MPU (~1.2s) and BMI323 (~0.9s) gyro
  // calibrations run after that and block. By the time loop() first polls,
  // more than the watchdog's 2s has already elapsed, so it fires instantly
  // and declares a perfectly healthy BNO dead -- which then cascades into
  // the retry loop and the ESP.restart() escape hatch, forever.
  //
  // Before the BMI323 was added, MPU calibration alone stayed just under 2s
  // and this was invisible. The watchdog must measure silence while we are
  // actually polling, not wall-clock time that includes blocking setup.
  if (bnoOK) lastBnoEventMs = millis();

  Serial.println("# MusiGlove arm tracker — streaming JSON at 200 Hz");
  lastMicros = micros();
}

// True azimuth (heading) rate from body-frame gyro rates.
//
// `myaw += gz * dt` is wrong whenever the limb is rolled. For ZYX Euler angles
// the body rates are
//     gy = dPitch*cos(roll) + dYaw*cos(pitch)*sin(roll)
//     gz = -dPitch*sin(roll) + dYaw*cos(pitch)*cos(roll)
// so gz carries a -dPitch*sin(roll) term that has nothing to do with heading.
// Integrating gz raw therefore manufactures yaw out of pure pitching whenever
// roll is non-zero.
//
// The error is PATH-DEPENDENT: over a closed loop it cancels only if roll is
// constant, so it stays invisible during simple motions and rectifies hard
// during motions that roll and pitch together. An elbow swivel with the hand
// planted on a key is exactly that case — simulation puts the invented heading
// at 27-71 deg per swivel for 20-60 deg of roll. analysis/simulate.js
// reproduces it. That is the "moving my elbow
// moves the model's hand" bug.
//
// Inverting the two equations for dYaw gives the correct rate. Roll and pitch
// come from the Kalman filters, which the accelerometer holds drift-free.
static float azimuthRate(float gyDps, float gzDps, float rollDeg, float pitchDeg) {
  const float sr = sinf(rollDeg / R2D_F), cr = cosf(rollDeg / R2D_F);
  float cp = cosf(pitchDeg / R2D_F);
  // cos(pitch) -> 0 is the Euler singularity: limb pointing straight up or
  // down, where heading is genuinely undefined. Clamp instead of dividing by
  // ~0 and flinging yaw to infinity. 0.17 is ~80 deg of pitch, well outside
  // any pose reachable while playing on a table.
  if (fabsf(cp) < 0.17f) cp = (cp < 0 ? -0.17f : 0.17f);
  return (gyDps * sr + gzDps * cr) / cp;
}

void loop() {
#if !UPPER_ARM_MPU
  if (!bnoOK) {
    static uint32_t lastTry = 0;
    static uint8_t failStreak = 0;
    if (millis() - lastTry > 1000) {
      lastTry = millis();
      initBnoBus();
      bnoOK = bno08x.begin_I2C(BNO_ADDR, &bnoWire);
      if (bnoOK) {
        enableBnoReports(); lastBnoEventMs = millis(); failStreak = 0;
        Serial.println("# BNO8X connected (loop retry).");
      } else {
        failStreak++;
        // The BNO's own RST pin sometimes isn't enough to bring it back —
        // observed empirically: every recovery from a stall has come from
        // the ESP32 itself rebooting, never from begin_I2C() alone. Formalize
        // that as an explicit escape hatch instead of waiting on it by
        // accident: past ~10s of failed retries, force what actually works.
        Serial.printf("# BNO8X retry %d failed (I2C found but SH2 handshake dead)\n", failStreak);
        if (failStreak >= 10) {
          Serial.println("# BNO8X unrecoverable after 10 retries — restarting ESP32.");
          delay(50); // let the Serial.println above actually flush
          ESP.restart();
        }
      }
    }
  }

  if (bnoOK) {
    if (bno08x.wasReset()) enableBnoReports();
    int guard = 0;
    while (bno08x.getSensorEvent(&bnoValue)) {
      if (bnoValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
        qw = bnoValue.un.gameRotationVector.real;
        qi = bnoValue.un.gameRotationVector.i;
        qj = bnoValue.un.gameRotationVector.j;
        qk = bnoValue.un.gameRotationVector.k;
        bnoEvtCount++;
        lastBnoEventMs = millis();
      }
      if (++guard >= 12) break;
    }
    // Watchdog: if it's gone quiet for 2s despite bnoOK, the chip has gone
    // silent without tripping wasReset() — force a full reconnect.
    if (millis() - lastBnoEventMs > 2000) {
      Serial.println("# BNO8X stalled (no events for 2s) — forcing reconnect.");
      bnoOK = false;
    }
  }
#else
  // ---- upper arm: MPU6050 stand-in ---------------------------------------
  // Mirrors the forearm block below. There is no onboard fusion here, so the
  // quaternion the browser expects is synthesised from Kalman roll/pitch plus
  // integrated yaw rather than read off the chip.
  // Rate-limited to MPU_INTERVAL_MS exactly like the forearm. Running this
  // free at loop speed (~235Hz) sampled the same chip 2.4x faster than the
  // Kalman constants were tuned for: dt shrinks, the gyro term dominates each
  // step, and proportionally less accelerometer correction gets applied -- so
  // the segment tracked gyro noise instead of gravity and read as twitchy.
  static uint32_t lastUpperMs = 0;
  if (bnoOK && millis() - lastUpperMs >= MPU_INTERVAL_MS) {
    lastUpperMs = millis();
    sensors_event_t ua, ug, ut;
    upperMpu.getEvent(&ua, &ug, &ut);

    uint32_t nowU = micros();
    float dtU = (nowU - lastUpperMicros) / 1e6f;
    lastUpperMicros = nowU;
    if (dtU <= 0 || dtU > 0.5f) dtU = 0.02f;

    float gx = ug.gyro.x * R2D_F - ugxBias;
    float gy = ug.gyro.y * R2D_F - ugyBias;
    float gz = ug.gyro.z * R2D_F - ugzBias;
    float ax = ua.acceleration.x, ay = ua.acceleration.y, az = ua.acceleration.z;

    float accMag = sqrtf(ax * ax + ay * ay + az * az);
    bool still = upRest.update(ug.gyro.x * R2D_F, ug.gyro.y * R2D_F,
                               ug.gyro.z * R2D_F, accMag, 9.8f, 0.5f);
    if (still && upRest.snap(ugxBias, ugyBias, ugzBias))
      Serial.printf("# upper arm bias re-measured at rest: %.3f, %.3f, %.3f\n",
                    ugxBias, ugyBias, ugzBias);

    uroll  = kalmanUpRoll.getAngle(atan2f(ay, az) * R2D_F, gx, dtU);
    upitch = kalmanUpPitch.getAngle(
                 atan2f(-ax, sqrtf(ay * ay + az * az)) * R2D_F, gy, dtU);
    if (!still) {
      float yawRate = azimuthRate(gy, gz, uroll, upitch);
      if (fabsf(yawRate) < YAW_DEADBAND) yawRate = 0;
      uyaw += yawRate * dtU;
      if (uyaw > 180) uyaw -= 360;
      if (uyaw < -180) uyaw += 360;
    }

    // ZYX Euler -> quaternion, so the wire format and the browser's FK are
    // unchanged from the BNO. The page applies its own qj/qk axis swap on top
    // (update() in visualizer/arm.html); that swap was tuned for the BNO's
    // mounting, so the stand-in's axes may need re-checking once it moves.
    // Latch the mounting offset once the Kalman filters have settled. Doing
    // it in setup() would capture the filters mid-convergence.
    // Gate on genuine stillness, not just elapsed time. A pure timer latched
    // the reference mid-settle right after a replug, baking the arm's transient
    // pose in as "neutral".
    if (!upperZeroed && upperZeroAt && millis() > upperZeroAt && still) {
      uroll0 = uroll; upitch0 = upitch; uyaw0 = uyaw;
      upperZeroed = true;
      Serial.printf("# Upper arm mounting offset latched: roll=%.2f pitch=%.2f yaw=%.2f\n",
                    uroll0, upitch0, uyaw0);
    }

    float rRel = uroll - uroll0, pRel = upitch - upitch0, yRel = uyaw - uyaw0;
    if (yRel > 180) yRel -= 360;
    if (yRel < -180) yRel += 360;

    const float hr = rRel * 0.5f / R2D_F;
    const float hp = pRel * 0.5f / R2D_F;
    const float hy = yRel * 0.5f / R2D_F;
    const float cr = cosf(hr), sr = sinf(hr);
    const float cp = cosf(hp), sp = sinf(hp);
    const float cy = cosf(hy), sy = sinf(hy);
    qw = cr * cp * cy + sr * sp * sy;
    qi = sr * cp * cy - cr * sp * sy;
    qj = cr * sp * cy + sr * cp * sy;
    qk = cr * cp * sy - sr * sp * cy;

    bnoEvtCount++;
  }
#endif
  static uint32_t bnoWin = 0;
  if (millis() - bnoWin >= 1000) { bnoWin = millis(); bnoHz = bnoEvtCount; bnoEvtCount = 0; }

  static uint32_t lastMpuMs = 0;
  if (mpuOK && millis() - lastMpuMs >= MPU_INTERVAL_MS) {
    lastMpuMs = millis();
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    unsigned long now = micros();
    float dt = (now - lastMicros) / 1e6f;
    lastMicros = now;
    if (dt <= 0 || dt > 0.5f) dt = 0.02f;

    float gx = g.gyro.x * R2D_F - gxBias;
    float gy = g.gyro.y * R2D_F - gyBias;
    float gz = g.gyro.z * R2D_F - gzBias;
    float ax = a.acceleration.x, ay = a.acceleration.y, az = a.acceleration.z;

    // Continuous bias re-estimation during detected stillness. Yaw has no
    // absolute reference (no magnetometer), so any residual gyro-Z bias left
    // over from the one-shot startup calibration integrates forever — over a
    // long session this is what "yaw going crazy" actually is: slow, steady
    // drift compounding into a full spin. Re-checking the bias any time the
    // sensor looks stationary (all 3 axes near-zero rotation, accel magnitude
    // near 1g) keeps nudging it back toward true zero instead of drifting
    // away between the one calibration at boot and now.
    float accMag = sqrtf(ax * ax + ay * ay + az * az);
    bool still = mpuRest.update(g.gyro.x * R2D_F, g.gyro.y * R2D_F, g.gyro.z * R2D_F,
                                accMag, 9.8f, 0.5f);
    if (still && mpuRest.snap(gxBias, gyBias, gzBias))
      Serial.printf("# forearm bias re-measured at rest: %.3f, %.3f, %.3f\n",
                    gxBias, gyBias, gzBias);

    float rollAcc  = atan2f(ay, az) * R2D_F;
    float pitchAcc = atan2f(-ax, sqrtf(ay * ay + az * az)) * R2D_F;
    mroll  = kalmanRoll.getAngle(rollAcc, gx, dt);
    mpitch = kalmanPitch.getAngle(pitchAcc, gy, dt);
    // Yaw has no accelerometer reference (gravity can't observe heading), so
    // it stays plain gyro integration — a Kalman filter needs an absolute
    // measurement to correct toward, which isn't available here.
    //
    // Zero-velocity update: while the sensor is genuinely at rest the true
    // yaw rate is zero, so integrating ANYTHING is pure error accumulation.
    // Freeze it outright rather than leaning on the deadband, which only
    // suppresses rates below its threshold and lets a larger residual bias
    // straight through. This is what stops yaw walking while the arm rests
    // on the desk.
    if (!still) {
      // Deadband the ACTUAL integrand, not gz — see azimuthRate(). Applying it
      // to gz let a rolled limb slip a large invented rate straight through.
      float yawRate = azimuthRate(gy, gz, mroll, mpitch);
      if (fabsf(yawRate) < YAW_DEADBAND) yawRate = 0;
      myaw += yawRate * dt;
      if (myaw > 180) myaw -= 360;
      if (myaw < -180) myaw += 360;
    }
  }

  // ---- hand fusion (BMI323) ----------------------------------------------
  static uint32_t lastBmiMs = 0;
  if (bmiOK && millis() - lastBmiMs >= MPU_INTERVAL_MS) {
    lastBmiMs = millis();
    float ax, ay, az, rgx, rgy, rgz;
    if (bmi.readAccel(ax, ay, az) && bmi.readGyro(rgx, rgy, rgz)) {
      unsigned long now = micros();
      float dt = (now - lastHandMicros) / 1e6f;
      lastHandMicros = now;
      if (dt <= 0 || dt > 0.5f) dt = 0.02f;

      float gx = rgx - hgxBias, gy = rgy - hgyBias, gz = rgz - hgzBias;

      // Continuous bias re-estimation while the hand is still. Yaw here is
      // pure gyro integration with no absolute reference, so any residual
      // bias integrates forever — this is what stops "yaw slowly spins" over
      // a long session.
      //
      // NOTE the 1.0 threshold: readAccel returns g, NOT m/s^2. Comparing
      // against 9.8 like the MPU path does would make `still` never true and
      // silently disable bias correction.
      float accMag = sqrtf(ax * ax + ay * ay + az * az);
      // 1.0, not 9.8: readAccel returns g. Comparing against 9.8 like the MPU
      // path does would make "at rest" never true and silently disable bias
      // correction entirely.
      bool still = handRest.update(rgx, rgy, rgz, accMag, 1.0f, 0.05f);
      if (still && handRest.snap(hgxBias, hgyBias, hgzBias))
        Serial.printf("# hand bias re-measured at rest: %.3f, %.3f, %.3f\n",
                      hgxBias, hgyBias, hgzBias);

      float rollAcc  = atan2f(ay, az) * R2D_F;
      float pitchAcc = atan2f(-ax, sqrtf(ay * ay + az * az)) * R2D_F;
      hroll  = kalmanHandRoll.getAngle(rollAcc, gx, dt);
      hpitch = kalmanHandPitch.getAngle(pitchAcc, gy, dt);
      // Zero-velocity update — see the forearm's yaw block for the rationale.
      if (!still) {
        float yawRate = azimuthRate(gy, gz, hroll, hpitch);
        if (fabsf(yawRate) < YAW_DEADBAND) yawRate = 0;
        hyaw += yawRate * dt;
        if (hyaw > 180) hyaw -= 360;
        if (hyaw < -180) hyaw += 360;
      }
    }
  }

  // Rest-detector diagnostics. Prints which condition is holding each sensor
  // out of "at rest", so a sensor that never converges can be diagnosed
  // instead of guessed at. quiet = consecutive quiet samples (needs
  // QUIET_STILL_N to freeze yaw, QUIET_SNAP_N to re-measure bias).
  static uint32_t lastDiag = 0;
  if (millis() - lastDiag >= 2000) {
    lastDiag = millis();
    Serial.printf("# rest: forearm blocks=%lu acc=%.2f dmax=%.2f | hand blocks=%lu acc=%.2f dmax=%.2f\n",
                  (unsigned long)mpuRest.quietBlocks, mpuRest.lastAcc, mpuRest.lastDelta,
                  (unsigned long)handRest.quietBlocks, handRest.lastAcc, handRest.lastDelta);
  }

#if PIEZO_ENABLED
  servicePiezo();
#endif

  static unsigned long lastSend = 0;
  if (millis() - lastSend >= STREAM_INTERVAL_MS) {
    lastSend = millis();
    // ~150 bytes at 200Hz is 30kB/s against the 46kB/s available at 460800.
    char buf[320];
    snprintf(buf, sizeof(buf),
             "{\"qw\":%.4f,\"qi\":%.4f,\"qj\":%.4f,\"qk\":%.4f,"
             "\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
             "\"hr\":%.2f,\"hp\":%.2f,\"hy\":%.2f,"
             "\"tap\":%d,\"vel\":%d,"
             "\"bno\":%d,\"mpu\":%d,\"bmi\":%d,\"bhz\":%d}",
             qw, qi, qj, qk, mroll, mpitch, myaw, hroll, hpitch, hyaw,
             tapEdge ? 1 : 0, tapVel,
             bnoOK ? 1 : 0, mpuOK ? 1 : 0, bmiOK ? 1 : 0, bnoHz);
    Serial.println(buf);
    // One-frame edge, not a level: the browser cannot miss it or see it twice
    // by sampling at the wrong moment.
    tapEdge = false;
  }
}
