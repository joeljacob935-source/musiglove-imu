/*
 * BNO08x bench test
 * --------------------------------------------------------------------------
 * ISOLATION test for the BNO08x. Nothing else runs: no MPU, no BMI323, no
 * gyro calibration, no streaming. Its only job is to answer one question --
 * does the BNO produce SH2 reports on this hardware right now?
 *
 * Why: in the full firmware the BNO's begin_I2C() succeeds but zero reports
 * ever arrive, and the ESP32 reboots forever. Two candidate causes:
 *   H1 the BNO's SH2 stack is wedged and needs a real reset / power cycle
 *      (ESP.restart() does NOT power-cycle the sensor)
 *   H2 setup() starves it -- reports are enabled at 200Hz, then ~1.4s of
 *      MPU + BMI323 gyro calibration runs before anything drains the queue
 *
 * This sketch removes H2 entirely by draining immediately. If reports still
 * never arrive, H2 is disproved and the problem is the sensor or its reset
 * line. If they DO arrive, H2 is the prime suspect.
 *
 * It also exercises the RST pin directly, because a disturbed RST wire is the
 * difference between "begin_I2C can genuinely reset it" and "begin_I2C can
 * only retry a handshake that will keep failing".
 * --------------------------------------------------------------------------
 */

#include <Wire.h>
#include <Adafruit_BNO08x.h>

const uint8_t BNO_ADDR = 0x4B;
const int8_t  BNO_RESET = 4;
const int     BNO_SDA = 25, BNO_SCL = 26;

Adafruit_BNO08x bno08x(BNO_RESET);
sh2_SensorValue_t val;
TwoWire bnoWire = TwoWire(1);

uint32_t events = 0, lastReport = 0, firstEventMs = 0;

// Does anything ACK at 0x4B? Separates "sensor absent / miswired" from
// "sensor present but its SH2 stack is not answering".
bool ackAt(uint8_t addr) {
  bnoWire.beginTransmission(addr);
  return bnoWire.endTransmission() == 0;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("# === BNO08x ISOLATION bench ===");

  bnoWire.begin(BNO_SDA, BNO_SCL);
  bnoWire.setClock(100000);
  bnoWire.setTimeOut(250);

  Serial.printf("# ACK at 0x4B before reset: %s\n", ackAt(BNO_ADDR) ? "YES" : "no");

  // Drive RST manually and watch whether the ACK state changes across it.
  // If the sensor never stops ACKing while RST is held low, RST is not
  // actually reaching the chip -- which would explain why no amount of
  // retrying (or ESP32 rebooting) ever recovers it.
  pinMode(BNO_RESET, OUTPUT);
  digitalWrite(BNO_RESET, LOW);
  delay(20);
  bool ackWhileHeldInReset = ackAt(BNO_ADDR);
  digitalWrite(BNO_RESET, HIGH);
  delay(300);
  Serial.printf("# ACK while RST held LOW:    %s   <-- expect 'no' if RST is wired\n",
                ackWhileHeldInReset ? "YES" : "no");
  Serial.printf("# ACK after RST released:    %s\n", ackAt(BNO_ADDR) ? "YES" : "no");
  if (ackWhileHeldInReset)
    Serial.println("# WARNING: still ACKing while held in reset -> RST (GPIO4) is NOT "
                   "reaching the sensor. Check that wire.");

  if (!bno08x.begin_I2C(BNO_ADDR, &bnoWire)) {
    Serial.println("# begin_I2C FAILED.");
    while (1) delay(1000);
  }
  Serial.println("# begin_I2C OK.");

  if (!bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 5000)) {
    Serial.println("# enableReport FAILED.");
  } else {
    Serial.println("# enableReport OK (GAME_ROTATION_VECTOR @200Hz).");
  }

  // H2 test. The full firmware enables reports and then spends ~1.4s in MPU
  // and BMI323 gyro calibration before anything drains the queue. Set
  // STARVE_MS to reproduce that gap here, with every other variable removed.
  //   STARVE_MS 0    -> drains immediately (control; known to give 200Hz)
  //   STARVE_MS 1400 -> mimics the real firmware's calibration delay
  const uint32_t STARVE_MS = 1400;
  if (STARVE_MS) {
    Serial.printf("# STARVING the BNO for %lu ms (no draining) to reproduce\n", STARVE_MS);
    Serial.println("# the calibration gap in the full firmware...");
    delay(STARVE_MS);
    Serial.println("# ...starve over, draining now.");
  } else {
    Serial.println("# Draining immediately (control run).");
  }
  lastReport = millis();
}

void loop() {
  if (bno08x.wasReset()) {
    Serial.println("# wasReset() -> re-enabling reports");
    bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 5000);
  }

  while (bno08x.getSensorEvent(&val)) {
    if (val.sensorId == SH2_GAME_ROTATION_VECTOR) {
      if (events == 0) {
        firstEventMs = millis();
        Serial.printf("# FIRST EVENT at %lu ms after boot.\n", firstEventMs);
      }
      events++;
    }
  }

  if (millis() - lastReport >= 1000) {
    lastReport = millis();
    if (events == 0) {
      Serial.printf("# %lus: 0 events -- ACK=%s\n",
                    millis() / 1000, ackAt(BNO_ADDR) ? "yes" : "no");
    } else {
      Serial.printf("# %lus: %lu events   q=%.3f %.3f %.3f %.3f\n",
                    millis() / 1000, events,
                    val.un.gameRotationVector.real, val.un.gameRotationVector.i,
                    val.un.gameRotationVector.j, val.un.gameRotationVector.k);
    }
    events = 0;
  }
}
