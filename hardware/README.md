# Wiring and parts

![Wiring](../images/wiring.png)

| Part | On | Address | Pins |
|---|---|---|---|
| ESP32 DevKit V1, 30 pins | Upper arm | | |
| BNO08x | Upper arm | `0x4B` on bus 2 | SDA 25, SCL 26, RST 4 |
| MPU6500, sold as an MPU6050 | Forearm | `0x68` on bus 1, AD0 to GND | SDA 21, SCL 22 |
| 7Semi BMI323 | Hand | `0x69` on bus 1 | SDA 21, SCL 22 |

Every sensor runs from 3V3.

**The BNO08x needs its own bus.** It holds the clock line low while it is busy. Sharing a bus with the MPU6500, it would send data briefly and then go silent.

**The BNO08x stopped working in August 2026.** It answered at its address but sent no data, even after a full power cycle. The firmware now uses a spare MPU6050 in its place, on the same bus 2 pins. To go back to a BNO08x, set `UPPER_ARM_MPU` to 0 in `firmware/arm_tracker/arm_tracker.ino`.

## Two chips that weren't what they said

- The board sold as an MPU6050 is really an **MPU6500**. It answers `0x70` when asked which chip it is, so the Adafruit library refuses to start. The two chips share the registers used here. To fix it, open `Adafruit_MPU6050.cpp` in your Arduino libraries folder and let `begin()` accept `0x70` as well as `0x68`. A real MPU6050 needs no change.
- The BMI323's own instructions give its address as `0x68`. This board answers at **`0x69`**, which I only found by reading a sensible 1 g from it.

## Libraries

| Library | Used by |
|---|---|
| Adafruit BNO08x, Adafruit MPU6050 (with the change above) | `firmware`, `bench_tests`, `early_versions` |
| 7Semi BMI323 | `firmware`, `bench_tests/bmi323_bench` |
| WebSockets by Markus Sattler | `early_versions` 1, 3, 4 and 6 |
| SparkFun BNO08x | `early_versions/6_two_sensor_arm` |
