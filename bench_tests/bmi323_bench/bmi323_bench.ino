/*
 * BMI323 bench test
 * --------------------------------------------------------------------------
 * Bring-up sketch for the 7Semi BMI323 nano breakout (the hand IMU), run in
 * ISOLATION before the part is added to the working three-sensor visualizer
 * firmware. Debugging a new I2C device inside a three-sensor sketch is far
 * harder than proving it alone first.
 *
 * It answers three questions the main firmware depends on:
 *   1. Does the address split work? Wire must show BOTH 0x68 (BMI323) and
 *      0x69 (MPU6500, AD0 pulled to 3V3). Seeing only 0x68 means the AD0
 *      jumper isn't seated and the two devices are colliding.
 *   2. Does Wire1 still show 0x4B (the BNO08x) on its own bus?
 *   3. What units does the library return? Confirmed from the library source:
 *      readAccel -> g, readGyro -> DPS. This sketch prints the accel
 *      magnitude so it can be seen directly: ~1.0 at rest, not ~9.8.
 *
 * LIBRARY: "7Semi BMI323" (arduino-cli lib install "7Semi BMI323").
 * NOT SparkFun -- no SparkFun BMI323 library exists in the Arduino index.
 * 7Semi is the vendor of this actual breakout.
 *
 * API GOTCHA: beginI2C()'s default address argument is 0x76, which is a
 * BMP280 address, not a BMI323 one. It must be passed 0x68 explicitly or
 * init silently talks to nothing.
 *
 * Wiring:
 *   BMI323  -> Wire,  SDA GPIO21 / SCL GPIO22, 3V3, GND   @0x68 (Qwiic)
 *   MPU6500 -> Wire,  same pins, AD0 -> 3V3                @0x69
 *   BNO08x  -> Wire1, SDA GPIO25 / SCL GPIO26, RST GPIO4   @0x4B
 * --------------------------------------------------------------------------
 */

#include <Wire.h>
#include "7Semi_BMI323.h"

const uint8_t BMI_ADDR = 0x68;
const int BNO_SDA = 25, BNO_SCL = 26;

BMI323_7Semi imu;
TwoWire bnoWire = TwoWire(1);

// Reports what it found rather than just printing, so setup() can comment on
// whether the address split actually worked.
int scanBus(TwoWire &bus, const char *name, uint8_t *found, int maxFound) {
  Serial.printf("# I2C scan on %s:\n", name);
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    bus.beginTransmission(a);
    if (bus.endTransmission() == 0) {
      Serial.printf("#   found 0x%02X\n", a);
      if (n < maxFound) found[n] = a;
      n++;
    }
  }
  if (n == 0) Serial.println("#   (nothing responded)");
  return n;
}

bool has(const uint8_t *f, int n, uint8_t addr) {
  for (int i = 0; i < n; i++) if (f[i] == addr) return true;
  return false;
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println();
  Serial.println("# === MusiGlove BMI323 bench ===");

  Wire.begin(21, 22);
  Wire.setClock(400000);
  bnoWire.begin(BNO_SDA, BNO_SCL);
  bnoWire.setClock(100000);   // the BNO clock-stretches; keep it slow
  bnoWire.setTimeOut(250);

  uint8_t f0[16], f1[16];
  int n0 = scanBus(Wire, "Wire (GPIO21/22)", f0, 16);
  int n1 = scanBus(bnoWire, "Wire1 (GPIO25/26)", f1, 16);

  // --- verdicts on the address split -------------------------------------
  bool bmi = has(f0, n0, 0x68), mpu = has(f0, n0, 0x69);
  if (bmi && mpu) {
    Serial.println("# OK: 0x68 (BMI323) and 0x69 (MPU6500) both present.");
  } else if (bmi && !mpu) {
    Serial.println("# PROBLEM: 0x68 present, 0x69 missing.");
    Serial.println("#   Either the MPU's AD0 is not tied to 3V3, or the MPU");
    Serial.println("#   is not powered. With AD0 low both parts sit at 0x68");
    Serial.println("#   and collide -- this scan cannot tell them apart.");
  } else if (!bmi && mpu) {
    Serial.println("# PROBLEM: 0x69 present, 0x68 missing -- BMI323 not seen.");
    Serial.println("#   Check the Qwiic cable: black GND, red 3V3, blue SDA,");
    Serial.println("#   yellow SCL. Reversed power is the usual cause.");
  } else {
    Serial.println("# PROBLEM: neither 0x68 nor 0x69 responded on Wire.");
  }
  if (!has(f1, n1, 0x4B))
    Serial.println("# NOTE: 0x4B (BNO08x) not seen on Wire1 -- check GPIO25/26 and RST.");

  // --- find and bring up the BMI323 ---------------------------------------
  // Measured on this hardware: the 7Semi nano breakout answers at 0x7E, NOT
  // the 0x68 its README documents. Confirmed by unplugging it and rescanning
  // -- 0x7E vanished, 0x69 (the MPU) stayed. 0x78-0x7F is nominally reserved
  // in the I2C spec, so an ACK alone is not proof: this probes every address
  // that responded, skipping the MPU, and only accepts one that returns a
  // plausible accelerometer magnitude. An ACK proves something is listening;
  // ~1 g proves it is actually a BMI323.
  //
  // Probing rather than hardcoding also guards against a floating SDO pin,
  // which would let the address wander between power cycles.
  // Every responding address is tried, including the MPU's. Assuming which
  // address belongs to which chip is what made the first diagnosis wrong --
  // the ~1 g check below is the only thing trusted to identify a live BMI323.
  // Probing the MPU's address is harmless: configureSensor writes BMI323
  // registers it will not accept, so it fails out, and the next reset
  // restores it.
  bool up = false;
  for (int i = 0; i < n0 && !up; i++) {
    Serial.printf("# trying BMI323 at 0x%02X...\n", f0[i]);
    if (!imu.beginI2C(f0[i], Wire)) { Serial.println("#   beginI2C failed"); continue; }
    if (!imu.configureSensor())     { Serial.println("#   configureSensor failed"); continue; }
    float ax, ay, az;
    delay(50);
    if (!imu.readAccel(ax, ay, az)) { Serial.println("#   readAccel failed"); continue; }
    float mag = sqrtf(ax * ax + ay * ay + az * az);
    Serial.printf("#   |a| = %.3f\n", mag);
    if (mag < 0.5f || mag > 1.6f) {
      Serial.println("#   REJECTED: not ~1 g, so this is not a live BMI323.");
      continue;
    }
    Serial.printf("# BMI323 CONFIRMED at 0x%02X (|a| = %.3f g)\n", f0[i], mag);
    up = true;
  }
  if (!up) {
    Serial.println("# No working BMI323 found on Wire.");
    while (1) delay(1000);
  }
  Serial.println("# Hold it STILL: |a| should sit near 1.00 (g), not 9.8 (m/s^2).");
  Serial.println("# ax,ay,az are g -- gx,gy,gz are deg/s.");
}

void loop() {
  float ax, ay, az, gx, gy, gz;
  if (imu.readAccel(ax, ay, az) && imu.readGyro(gx, gy, gz)) {
    float mag = sqrtf(ax * ax + ay * ay + az * az);
    Serial.printf("a=%6.3f %6.3f %6.3f g  |a|=%5.3f   g=%8.2f %8.2f %8.2f dps\n",
                  ax, ay, az, mag, gx, gy, gz);
  } else {
    Serial.println("# read failed");
  }
  delay(100);
}
