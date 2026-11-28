// Quick BNO086 check: gravity magnitude + roll/pitch/yaw over I2C via the mux.
//
// Wiring (module off the board): J8 pin 8 -> 3V3 and RST, pin 7 -> GND,
// pin 5 (SD7) -> SDA, pin 6 (SC7) -> SCL. PS0/PS1 open (SparkFun pull-downs
// select I2C). INT is not wired, so the sketch polls.
//
// Pass: |accel| ~ 9.81 m/s^2 in EVERY orientation, and roll/pitch follow tilt.

#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_BNO08x_Arduino_Library.h>
#include "jupiter_pins.h"

namespace {

constexpr uint8_t  kMuxAddress     = 0x70;
constexpr uint8_t  kImuMuxChannel  = 7;
constexpr uint8_t  kImuAddress     = 0x4B;      // SparkFun default (ADR jumper)
constexpr uint32_t kI2cClockHz     = 100000;    // flying leads: stay conservative
constexpr uint16_t kReportPeriodMs = 50;        // 20 Hz
constexpr uint32_t kPrintPeriodMs  = 250;
constexpr float    kRadToDeg       = 57.2957795f;

BNO08x imu;

float accel_x = 0, accel_y = 0, accel_z = 0;
float roll_deg = 0, pitch_deg = 0, yaw_deg = 0;
uint8_t accel_accuracy = 0;
bool have_accel = false, have_rotation = false;
uint32_t last_print_ms = 0;

bool select_mux_channel(uint8_t channel) {
    Wire.beginTransmission(kMuxAddress);
    Wire.write(static_cast<uint8_t>(1u << channel));
    return Wire.endTransmission() == 0;
}

bool enable_reports() {
    bool accel_ok    = imu.enableAccelerometer(kReportPeriodMs);
    bool rotation_ok = imu.enableRotationVector(kReportPeriodMs);
    Serial.printf("enable accelerometer: %s, rotation vector: %s\n",
                  accel_ok ? "ok" : "FAILED", rotation_ok ? "ok" : "FAILED");
    return accel_ok && rotation_ok;
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(2000);  // let USB CDC enumerate
    Serial.printf("\n=== Jupiter BNO086 quick test (I2C, mux ch%u, 0x%02X) ===\n",
                  kImuMuxChannel, kImuAddress);

    pinMode(PIN_MX_RST, OUTPUT);
    digitalWrite(PIN_MX_RST, HIGH);  // release the TCA9548A (active-low reset)
    delay(5);

    Wire.begin(PIN_MX_SDA, PIN_MX_SCL, kI2cClockHz);

    if (!select_mux_channel(kImuMuxChannel)) {
        Serial.printf("mux 0x%02X did not ACK -- bus problem, stopping\n", kMuxAddress);
        while (true) delay(1000);
    }

    // INT and RST not wired: -1 makes the library poll and skip hardware reset.
    while (!imu.begin(kImuAddress, Wire, -1, -1)) {
        Serial.printf("BNO086 not found at 0x%02X -- check wiring, retrying\n", kImuAddress);
        delay(1000);
    }
    Serial.println("BNO086 found");
    enable_reports();
    Serial.println("tilt the module: |a| must stay ~9.81 m/s^2 in every orientation\n");
}

void loop() {
    if (imu.wasReset()) {
        Serial.println("IMU reported a reset -- re-enabling reports");
        enable_reports();
    }

    if (imu.getSensorEvent()) {
        switch (imu.getSensorEventID()) {
            case SENSOR_REPORTID_ACCELEROMETER:
                accel_x = imu.getAccelX();
                accel_y = imu.getAccelY();
                accel_z = imu.getAccelZ();
                accel_accuracy = imu.getAccelAccuracy();
                have_accel = true;
                break;
            case SENSOR_REPORTID_ROTATION_VECTOR:
                roll_deg  = imu.getRoll()  * kRadToDeg;
                pitch_deg = imu.getPitch() * kRadToDeg;
                yaw_deg   = imu.getYaw()   * kRadToDeg;
                have_rotation = true;
                break;
            default:
                break;
        }
    }

    uint32_t now_ms = millis();
    if (now_ms - last_print_ms >= kPrintPeriodMs && have_accel && have_rotation) {
        last_print_ms = now_ms;
        float magnitude = sqrtf(accel_x * accel_x + accel_y * accel_y + accel_z * accel_z);
        Serial.printf("a = %+6.2f %+6.2f %+6.2f  |a| = %5.2f m/s^2 %s  acc %u   "
                      "roll %+7.1f  pitch %+7.1f  yaw %+7.1f deg\n",
                      accel_x, accel_y, accel_z, magnitude,
                      (magnitude > 9.3f && magnitude < 10.3f) ? "OK " : "BAD",
                      accel_accuracy, roll_deg, pitch_deg, yaw_deg);
    }
}
