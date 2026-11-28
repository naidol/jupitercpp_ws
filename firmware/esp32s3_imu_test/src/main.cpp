// Quick BNO086 check: gravity magnitude + roll/pitch/yaw.
//
// Two builds of this one file:
//
//   env:imu_test      I2C through the mux. Module OFF the board:
//                     J8 pin 8 -> 3V3 and RST, pin 7 -> GND, pin 5 (SD7) -> SDA,
//                     pin 6 (SC7) -> SCL. PS0/PS1 open (SparkFun pull-downs
//                     select I2C). INT not wired, so the library polls.
//
//   env:imu_test_spi  SPI with the module IN the U9 SIL socket (IMU_USE_SPI=1).
//                     PS1 is hard-tied high by the board (via L3). PS0 is held
//                     high by R36 (reworked to 1.8k) AND driven high here on
//                     GPIO9 before the reset pulse, so the chip latches SPI.
//                     PS0/PS1 solder jumpers on the breakout must stay OPEN.
//
// Pass: |accel| ~ 9.81 m/s^2 in EVERY orientation, and roll/pitch follow tilt.

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SparkFun_BNO08x_Arduino_Library.h>
#include "jupiter_pins.h"

#ifndef IMU_USE_SPI
#define IMU_USE_SPI 0
#endif

namespace {

constexpr uint8_t  kMuxAddress     = 0x70;
constexpr uint8_t  kImuMuxChannel  = 7;
constexpr uint8_t  kImuAddress     = 0x4B;      // SparkFun default (ADR jumper)
constexpr uint32_t kI2cClockHz     = 100000;    // flying leads: stay conservative
// Distinct periods: same-period reports get batched into one SHTP packet, and
// SparkFun 1.0.6 decodes a whole packet into ONE shared slot, so all but the
// last report in a packet are silently lost.
constexpr uint16_t kAccelPeriodMs    = 50;
constexpr uint16_t kRotationPeriodMs = 60;
constexpr uint16_t kMagPeriodMs      = 90;
constexpr uint32_t kPrintPeriodMs  = 250;
constexpr float    kRadToDeg       = 57.2957795f;
constexpr uint32_t kSpiClockHz     = 1000000;   // BNO08x max is 3 MHz; 1 MHz for bring-up

BNO08x imu;

float accel_x = 0, accel_y = 0, accel_z = 0;
float roll_deg = 0, pitch_deg = 0, yaw_deg = 0;
uint8_t accel_accuracy = 0, mag_accuracy = 0, rotation_accuracy = 0;
bool have_accel = false, have_rotation = false;
uint32_t last_print_ms = 0;
uint8_t  calibration_saves = 0;   // auto-saves of the DCD this boot
bool     calibration_saved_at_three = false;

// Euler angles (deg) from a unit quaternion, ZYX convention (yaw about Z).
void quaternion_to_euler_deg(float real, float qi, float qj, float qk,
                             float &roll_out, float &pitch_out, float &yaw_out) {
    float norm = sqrtf(real * real + qi * qi + qj * qj + qk * qk);
    if (norm <= 0.0f) return;
    real /= norm; qi /= norm; qj /= norm; qk /= norm;
    roll_out  = atan2f(2.0f * (real * qi + qj * qk), 1.0f - 2.0f * (qi * qi + qj * qj)) * kRadToDeg;
    float sin_pitch = 2.0f * (real * qj - qk * qi);
    sin_pitch = sin_pitch > 1.0f ? 1.0f : (sin_pitch < -1.0f ? -1.0f : sin_pitch);
    pitch_out = asinf(sin_pitch) * kRadToDeg;
    yaw_out   = atan2f(2.0f * (real * qk + qi * qj), 1.0f - 2.0f * (qj * qj + qk * qk)) * kRadToDeg;
}

bool select_mux_channel(uint8_t channel) {
    Wire.beginTransmission(kMuxAddress);
    Wire.write(static_cast<uint8_t>(1u << channel));
    return Wire.endTransmission() == 0;
}

#if IMU_USE_SPI
// SparkFun lib 1.0.6 waits up to 500 ms for INT before every SPI transfer and
// HARDWARE-RESETS the chip if INT never comes. On SPI the BNO08x only asserts
// INT when it has data queued, or when the host pulls WAK low. The library
// never touches WAK, so a command sent while the chip is idle times out and
// resets it -- an endless reset/re-enable loop. Fix: the documented host-wake
// handshake. WAK low -> wait for INT -> send -> WAK high.
// WAK is the same net as PS0, but PS0 only latches at reset release, and no
// reset happens while INT is asserted, so a brief low here cannot change mode.
template <typename Command>
bool with_host_wake(Command command) {
    constexpr uint32_t kWakeTimeoutMs = 200;
    delay(5);  // WAK must be seen HIGH between requests, or no new falling edge
    digitalWrite(PIN_BN_WAK, LOW);
    uint32_t start_ms = millis();
    while (digitalRead(PIN_BN_INT) == HIGH && millis() - start_ms < kWakeTimeoutMs) {}
    bool woke = digitalRead(PIN_BN_INT) == LOW;
    bool result = woke && command();
    digitalWrite(PIN_BN_WAK, HIGH);
    if (!woke) Serial.printf("WAK asserted but INT did not follow within %lu ms\n",
                             static_cast<unsigned long>(kWakeTimeoutMs));
    return result;
}
#else
template <typename Command>
bool with_host_wake(Command command) { return command(); }  // I2C: no handshake
#endif

bool enable_reports() {
    bool accel_ok    = with_host_wake([] { return imu.enableAccelerometer(kAccelPeriodMs); });
    bool rotation_ok = with_host_wake([] { return imu.enableGameRotationVector(kRotationPeriodMs); });
    // Mag report is enabled only for its calibration-accuracy field. NO gyro
    // report: the chip ignored the 70 ms period and sent ~210 Hz, flooding out
    // the accel reports (the shared-slot loss above). The gyro still
    // calibrates internally (SH2_CAL_GYRO below) without the report.
    bool mag_ok      = with_host_wake([] { return imu.enableMagnetometer(kMagPeriodMs); });
    Serial.printf("enable accelerometer: %s, rotation vector: %s, mag: %s\n",
                  accel_ok ? "ok" : "FAILED", rotation_ok ? "ok" : "FAILED",
                  mag_ok ? "ok" : "FAILED");
    // Dynamic calibration for all three sensors, on every boot/reset, so a
    // calibration session never depends on a serial command being sent.
    uint8_t sensors = SH2_CAL_ACCEL | SH2_CAL_GYRO | SH2_CAL_MAG;
    bool cal_ok = with_host_wake([sensors] { return imu.setCalibrationConfig(sensors); });
    Serial.printf("enable calibration accel+gyro+mag: %s\n", cal_ok ? "ok" : "FAILED");
    return accel_ok && rotation_ok && mag_ok && cal_ok;
}

// Save the DCD to the chip's flash as soon as accel AND mag reach accuracy 3,
// so the session survives a reset or power loss. Re-arms if accuracy drops.
void autosave_calibration() {
    bool calibrated = accel_accuracy == 3 && mag_accuracy == 3;
    if (!calibrated) {
        calibration_saved_at_three = false;
        return;
    }
    if (calibration_saved_at_three) return;
    bool ok = with_host_wake([] { return imu.saveCalibration(); });
    if (ok) {
        calibration_saved_at_three = true;
        calibration_saves++;
    }
    Serial.printf("\n>>> AUTO-SAVE calibration (A=3, M=3): %s\n", ok ? "ok" : "FAILED");
}

// Single-key calibration commands over the USB serial port.
//   !x clear stored calibration (DCD) and reset -> factory state
//   !c enable dynamic calibration: accel + gyro + mag
//   !s save calibration (DCD) to the chip's flash now
//   !q query which calibrations are enabled
// Commands must be prefixed with '!' (e.g. "!s"): stray bytes on the port
// (ModemManager probes, line noise) must never clear or save calibration.
void handle_serial_command() {
    static bool armed = false;
    if (!Serial.available()) return;
    char received = static_cast<char>(Serial.read());
    if (!armed) {
        armed = (received == '!');
        return;
    }
    armed = false;
    char command = received;
    switch (command) {
        case 'x': {
            bool sent = with_host_wake([] { return sh2_clearDcdAndReset() == SH2_OK; });
            Serial.printf("\n>>> clear calibration + reset: %s\n", sent ? "sent" : "FAILED");
            break;
        }
        case 'c': {
            uint8_t sensors = SH2_CAL_ACCEL | SH2_CAL_GYRO | SH2_CAL_MAG;
            bool ok = with_host_wake([sensors] { return imu.setCalibrationConfig(sensors); });
            Serial.printf("\n>>> enable calibration accel+gyro+mag: %s\n", ok ? "ok" : "FAILED");
            break;
        }
        case 's': {
            bool ok = with_host_wake([] { return imu.saveCalibration(); });
            Serial.printf("\n>>> save calibration: %s\n", ok ? "ok" : "FAILED");
            break;
        }
        case 'q': {
            uint8_t sensors = 0;
            bool ok = with_host_wake([&sensors] { return sh2_getCalConfig(&sensors) == SH2_OK; });
            Serial.printf("\n>>> calibration enabled: %s  accel=%d gyro=%d mag=%d\n",
                          ok ? "query ok" : "query FAILED",
                          (sensors & SH2_CAL_ACCEL) != 0, (sensors & SH2_CAL_GYRO) != 0,
                          (sensors & SH2_CAL_MAG) != 0);
            break;
        }
        default:
            break;
    }
}

}  // namespace

#if IMU_USE_SPI
void setup() {
    Serial.begin(115200);
    delay(2000);  // let USB CDC enumerate
    Serial.printf("\n=== Jupiter BNO086 quick test (SPI, U9 socket, %lu Hz) ===\n",
                  static_cast<unsigned long>(kSpiClockHz));

    // PS0 shares the WAK pin. Drive it high BEFORE the library's reset pulse,
    // because the BNO08x latches its protocol (PS1,PS0)=(1,1)=SPI at reset release.
    pinMode(PIN_BN_WAK, OUTPUT);
    digitalWrite(PIN_BN_WAK, HIGH);
    pinMode(PIN_BN_CS, OUTPUT);
    digitalWrite(PIN_BN_CS, HIGH);

    // The library calls SPI.begin() with no pins. On ESP32 that returns early
    // once the bus is up, so bring it up here on the board's pins first.
    SPI.begin(PIN_BN_SCK, PIN_BN_SO, PIN_BN_SI, -1);  // SCK, MISO, MOSI; CS by GPIO

    // beginSPI pulses RST (GPIO15) and waits on INT (GPIO14) for the chip to boot.
    while (!imu.beginSPI(PIN_BN_CS, PIN_BN_INT, PIN_BN_RST, kSpiClockHz, SPI)) {
        Serial.printf("BNO086 not answering on SPI (CS %d, INT %d, RST %d, WAK %d) -- retrying\n",
                      PIN_BN_CS, PIN_BN_INT, PIN_BN_RST, PIN_BN_WAK);
        delay(1000);
    }
    Serial.println("BNO086 found on SPI");
    enable_reports();
    Serial.println("tilt the board: |a| must stay ~9.81 m/s^2 in every orientation\n");
}
#else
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
#endif

void loop() {
    handle_serial_command();

    if (imu.wasReset()) {
        Serial.println("IMU reported a reset -- re-enabling reports");
        enable_reports();
    }

    // Events received per report type since the last print: proves each report
    // actually arrives (batched reports can be lost, see the period comment).
    static uint16_t count_accel = 0, count_rotation = 0, count_mag = 0;

    if (imu.getSensorEvent()) {
        switch (imu.getSensorEventID()) {
            case SENSOR_REPORTID_ACCELEROMETER:
                count_accel++;
                accel_x = imu.getAccelX();
                accel_y = imu.getAccelY();
                accel_z = imu.getAccelZ();
                accel_accuracy = imu.getAccelAccuracy();
                have_accel = true;
                break;
            // GAME rotation vector: gyro + accel only, NO magnetometer. This is
            // what Jupiter uses indoors (design doc 2.5) -> /imu/data.
            case SENSOR_REPORTID_GAME_ROTATION_VECTOR:
                count_rotation++;
                quaternion_to_euler_deg(imu.getGameQuatReal(), imu.getGameQuatI(),
                                        imu.getGameQuatJ(), imu.getGameQuatK(),
                                        roll_deg, pitch_deg, yaw_deg);
                rotation_accuracy = imu.getQuatAccuracy();
                have_rotation = true;
                break;
            case SENSOR_REPORTID_MAGNETIC_FIELD:
                count_mag++;
                mag_accuracy = imu.getMagAccuracy();
                break;
            default:
                break;
        }
    }

    autosave_calibration();

    uint32_t now_ms = millis();
    if (now_ms - last_print_ms >= kPrintPeriodMs && have_accel) {
        last_print_ms = now_ms;
        float magnitude = sqrtf(accel_x * accel_x + accel_y * accel_y + accel_z * accel_z);
        // "acc" stays the accelerometer accuracy (older log parsers rely on it).
        // "cal A/M/R" = accel / mag / rotation-vector accuracy, 0..3.
        Serial.printf("a = %+6.2f %+6.2f %+6.2f  |a| = %5.2f m/s^2 %s  acc %u   "
                      "roll %+7.1f  pitch %+7.1f  yaw %+8.2f deg   cal A/M/R %u/%u/%u  saved %u"
                      "   ev A/R/M %u/%u/%u\n",
                      accel_x, accel_y, accel_z, magnitude,
                      (magnitude > 9.3f && magnitude < 10.3f) ? "OK " : "BAD",
                      accel_accuracy, roll_deg, pitch_deg, yaw_deg,
                      accel_accuracy, mag_accuracy, rotation_accuracy,
                      calibration_saves, count_accel, count_rotation, count_mag);
        count_accel = count_rotation = count_mag = 0;
    }
}
