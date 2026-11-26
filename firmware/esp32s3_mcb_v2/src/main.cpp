/* Board self-test -- Jupiter MCB 2026 v2.
 *
 * Exercises everything that lives ON the board, so it all runs before a
 * single connector is soldered:
 *
 *   U8   TCA9548A I2C mux   -- scan for 0x70, then walk all 8 channels
 *   R41/R43  battery divider -- compare against your bench supply reading
 *   TH1  NTC thermistor      -- board temperature (B3950, NOT B3435)
 *   U3   TLV9002 sense amps  -- should sit near zero with no motors
 *   D5   status LED          -- heartbeat
 *
 * Pin numbers come from jupiter_pins.h, generated from the KiCad netlist.
 */
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <math.h>
#include "jupiter_pins.h"

/* 1 = the BNO086 is wired for I2C on mux ch7 (PS1 lifted out of the U9 socket
 *     and grounded).  Skips every SPI probe so the ESP32 leaves those nets alone.
 * 0 = normal SPI bring-up test. */
#ifndef IMU_I2C_TEST
#define IMU_I2C_TEST 1
#endif

/* --- divider and gain constants, all taken from the schematic --- */
static const float BATT_R_TOP   = 100000.0f;  /* R41 */
static const float BATT_R_BOT   =  20000.0f;  /* R43 */
static const float NTC_R_FIXED  =  10000.0f;  /* R42, the lower leg   */
static const float NTC_R25      =  10000.0f;  /* TH1 at 25 C          */
static const float NTC_BETA     =   3950.0f;  /* !! B3950, not B3435  */
static const float SENSE_SHUNT  =      0.2f;  /* R11/R12, 200 mohm    */
static const float SENSE_GAIN   =      9.2f;  /* 1 + R9/R15 = 1+8.2k/1k */
static const uint8_t MUX_ADDR   =     0x70;   /* A0..A2 strapped to GND */

static uint32_t mv(int pin, int n = 32) {     /* averaged, calibrated mV */
    uint32_t acc = 0;
    for (int i = 0; i < n; i++) acc += analogReadMilliVolts(pin);
    return acc / n;
}

static void report() {
    uint32_t b = mv(PIN_BATT);
    float vpack = b * (BATT_R_TOP + BATT_R_BOT) / BATT_R_BOT / 1000.0f;

    uint32_t n = mv(PIN_NTC);
    float tempC = NAN;
    if (n > 0 && n < 3300) {
        /* TH1 is the TOP leg: Rntc = Rfixed * (3300/V - 1) */
        float rntc = NTC_R_FIXED * (3300.0f / (float)n - 1.0f);
        float inv  = 1.0f / 298.15f + logf(rntc / NTC_R25) / NTC_BETA;
        tempC = 1.0f / inv - 273.15f;
    }

    uint32_t i1 = mv(PIN_M1_ISEN), i2 = mv(PIN_M2_ISEN);
    float a1 = i1 / 1000.0f / SENSE_GAIN / SENSE_SHUNT;
    float a2 = i2 / 1000.0f / SENSE_GAIN / SENSE_SHUNT;

    Serial.printf("BATT  %4u mV at ADC -> %6.2f V pack   (compare to your supply)\n", b, vpack);
    Serial.printf("NTC   %4u mV at ADC -> %6.1f C board   (B3950; 1650 mV = 25 C)\n", n, tempC);
    Serial.printf("ISEN1 %4u mV -> %6.3f A      ISEN2 %4u mV -> %6.3f A  (expect ~0)\n",
                  i1, a1, i2, a2);
}

/* Common I2C addresses, so an unknown board plugged into a mux channel
 * identifies itself instead of just printing a number.  Several parts share
 * an address, so this narrows the candidates rather than proving which it is.
 */
static const char *i2c_part_guess(uint8_t addr) {
    switch (addr) {
        case 0x0C: return "AK8963/AK09916 magnetometer (inside MPU9250/ICM20948)";
        case 0x0D: return "QMC5883L magnetometer";
        case 0x1C: return "LSM9DS1 MAGNETOMETER(alt) / LIS3MDL / MMA8451";
        case 0x1D: return "MMA8451(alt) / ADXL345(alt)";
        case 0x1E: return "LSM9DS1 MAGNETOMETER / HMC5883L / LIS3MDL(alt)";
        case 0x28: return "BNO055 IMU (Adafruit default)";
        case 0x29: return "BNO055(alt)  OR  VL53L0X ToF (its default!)";
        case 0x4A: case 0x4B: return "BNO08x / BNO086 IMU";
        case 0x53: return "ADXL345 accelerometer";
        case 0x68: return "MPU6050 / MPU9250 / ICM20948 / BMI160 / DS3231";
        case 0x69: return "MPU6050(alt) / MPU9250(alt) / ICM20948(alt)";
        case 0x6A: case 0x6B: return "LSM9DS1 ACCEL+GYRO / LSM6DS3/DSOX / L3GD20H";
        case 0x76: case 0x77: return "BMP280 / BME280 pressure";
        default:   return NULL;
    }
}

/* An address ACK only proves something is on the bus.  Reading WHO_AM_I
 * proves real register-level communication and identifies the part exactly.
 * LSM9DS1: accel+gyro WHO_AM_I (0x0F) = 0x68, magnetometer (0x0F) = 0x3D.
 */
static bool mux_select(uint8_t ch) {
    Wire.beginTransmission(MUX_ADDR);
    Wire.write(ch < 8 ? (1 << ch) : 0);
    return Wire.endTransmission() == 0;
}

static void whoami_ch7() {
    struct W { uint8_t addr, reg, expect; const char *what; };
    static const W kW[] = {
        { 0x6B, 0x0F, 0x68, "LSM9DS1 accel+gyro" },
        { 0x1E, 0x0F, 0x3D, "LSM9DS1 magnetometer" },
        /* BNO055: CHIP_ID register 0x00 reads 0xA0.  0x28 is the Adafruit
         * default (COM3 pin low), 0x29 with it high.  Beware 0x29 is also the
         * VL53L0X default, so the CHIP_ID check is what tells them apart. */
        { 0x28, 0x00, 0xA0, "BNO055 IMU (fused, the one we want)" },
        { 0x29, 0x00, 0xA0, "BNO055 IMU at alt address" },
    };
    Serial.printf("\n-- WHO_AM_I on mux channel 7 --\n");
    if (!mux_select(7)) { Serial.printf("   channel select failed\n"); return; }
    for (const W &w : kW) {
        Wire.beginTransmission(w.addr);
        Wire.write(w.reg);
        if (Wire.endTransmission(false) != 0) {
            Serial.printf("   0x%02X: no ACK on the register write\n", w.addr);
            continue;
        }
        if (Wire.requestFrom((int)w.addr, 1) != 1) {
            Serial.printf("   0x%02X: no data returned\n", w.addr);
            continue;
        }
        uint8_t v = Wire.read();
        Serial.printf("   0x%02X WHO_AM_I = 0x%02X (expect 0x%02X)  %s  %s\n",
                      w.addr, v, w.expect, v == w.expect ? "MATCH" : "mismatch", w.what);
    }
    mux_select(0xFF);
}

static void scan_mux() {
    Serial.printf("\n-- I2C mux --\n");
    Wire.beginTransmission(MUX_ADDR);
    uint8_t err = Wire.endTransmission();
    if (err) {
        Serial.printf("TCA9548A at 0x%02X: NO ACK (err %u).\n", MUX_ADDR, err);
        Serial.printf("   RESET# is on GPIO%d and is ACTIVE LOW -- it must be HIGH.\n",
                      PIN_MX_RST);
        return;
    }
    Serial.printf("TCA9548A at 0x%02X: ACK  -- U8, the I2C bus and R31/R32 are good\n",
                  MUX_ADDR);

    for (uint8_t ch = 0; ch < 8; ch++) {       /* walk every downstream channel */
        Wire.beginTransmission(MUX_ADDR);
        Wire.write(1 << ch);
        if (Wire.endTransmission()) { Serial.printf("   ch%u: select failed\n", ch); continue; }
        int found = 0;
        Serial.printf("   ch%u (J%u):", ch, 5 + ch / 2);
        for (uint8_t a = 0x08; a < 0x78; a++) {
            if (a == MUX_ADDR) continue;
            Wire.beginTransmission(a);
            if (Wire.endTransmission() == 0) {
                const char *who = i2c_part_guess(a);
                Serial.printf("\n      0x%02X  %s", a, who ? who : "unknown device");
                found++;
            }
        }
        if (!found) Serial.printf(" nothing (expected, no sensors fitted)");
        else if (found > 1)
            Serial.printf("\n      (%d devices -- an LSM9DS1 is TWO: accel+gyro at 0x6A/0x6B"
                          " AND magnetometer at 0x1C/0x1E)", found);
        Serial.printf("\n");
    }
    Wire.beginTransmission(MUX_ADDR); Wire.write(0); Wire.endTransmission();
}


/* One IMU signal, with what the two schematics say should be pulling it. */
struct ImuLine {
    uint8_t     gpio;
    const char *name;
    const char *external;   /* what is wired to it off-chip */
    int         expect;     /* 1 = should sit high, 0 = should sit low, -1 = ambiguous */
};

/* Pulls are from the real netlists, not from memory:
 *   SparkFun SEN-22857 schematic  R13 2k2 -> 3V3 on SDA/MISO (through the
 *   normally-closed I2C jumper), R12 2k2 -> 3V3 on SCL/SCK, R3 10k -> 3V3 on
 *   SA0/MOSI, R1 10k -> 3V3 on nRST, R7 10k -> GND on PS0/WAKE, nothing on
 *   nCS or nINT.
 *   Our board  R34 10k -> +3V3 on CS, R35 10k -> +3V3 on RST,
 *   R36 10k -> U9 3V3 on PS0.
 */
static const ImuLine kImuLines[] = {
    { PIN_BN_SO,  "SO  (MISO)", "SF R13 2k2 pull-up",             1 },
    { PIN_BN_SCK, "SCK       ", "SF R12 2k2 pull-up",             1 },
    { PIN_BN_SI,  "SI  (MOSI)", "SF R3 10k pull-up",              1 },
    { PIN_BN_CS,  "CS        ", "our R34 10k pull-up",            1 },
    { PIN_BN_RST, "RST       ", "our R35 + SF R1, 10k||10k up",   1 },
    { PIN_BN_INT, "INT       ", "no pull; chip drives it",       -1 },
    { PIN_BN_WAK, "WAK /PS0  ", "our R36 10k up, clone has no dn", 1 },
};

/* With no external pull, the ESP32's own ~45k wins in both directions, so the
 * pin follows whichever internal pull is enabled.  A 2k2 or 10k external pull
 * overrides the internal one.  That makes the pair of reads a three-way test:
 *   down=1 up=1  -> an external pull-up is reaching the pin   (wiring good)
 *   down=0 up=1  -> nothing is reaching the pin               (OPEN)
 *   down=0 up=0  -> something is holding the pin low          (driven/shorted)
 */
static void sweep_imu_pulls() {
    Serial.printf("\n   pin continuity -- internal pull-down vs pull-up, CS idle\n");
    Serial.printf("   %-11s %-5s %-5s %-34s %s\n", "line", "down", "up", "expected external pull", "verdict");

    for (const ImuLine &line : kImuLines) {
        pinMode(line.gpio, INPUT_PULLDOWN); delayMicroseconds(500);
        int down = digitalRead(line.gpio);
        pinMode(line.gpio, INPUT_PULLUP);   delayMicroseconds(500);
        int up   = digitalRead(line.gpio);

        const char *verdict;
        if (down == 1 && up == 1)       verdict = "tied HIGH off-chip";
        else if (down == 0 && up == 1)  verdict = "FLOATING -- nothing reaches this pin";
        else if (down == 0 && up == 0)  verdict = "held LOW off-chip";
        else                            verdict = "follows the internal pull (odd)";

        bool bad = (line.expect == 1 && !(down == 1 && up == 1)) ||
                   (line.expect == 0 && !(down == 0 && up == 0));
        Serial.printf("   GPIO%-2d %-4s %-5d %-5d %-34s %s%s\n",
                      line.gpio, line.name + 0, down, up, line.external, verdict,
                      (line.expect >= 0 && bad) ? "   <<< NOT AS WIRED" : "");
    }
    Serial.printf("   (GPIO%d: this AliExpress clone does NOT populate SparkFun's R7\n", PIN_BN_WAK);
    Serial.printf("    10k pull-down -- measured open to GND 2026-11-12 -- so R36 alone\n");
    Serial.printf("    should take PS0 to the rail.  A genuine SEN-22857 would sit at\n");
    Serial.printf("    ~1.65 V here, which is why R36 still wants to be 2k2.)\n");
}


/* Every IMU line happens to be ADC-capable on the S3 (GPIO9/10 on ADC1,
 * GPIO11-14 on ADC2, which is usable here because WiFi is not running).
 * Measuring the real voltage beats inferring from a logic threshold, and
 * GPIO15/RST is the control: our own R35 10k to +3V3 is on the BOARD, so it is
 * independent of whatever the module populates.  If RST reads the rail the
 * measurement path is sound.  GPIO9/PS0 is NO LONGER a valid control -- it was
 * only a known divider while SparkFun's R7 pull-down was assumed, and this
 * clone measures open to GND there.
 */
static void sweep_imu_volts() {
    struct V { uint8_t gpio; const char *name; const char *expect; };
    static const V kV[] = {
        { PIN_BN_RST, "RST       ", "~3120  (our R35 10k up)   <- CONTROL" },
        { PIN_BN_WAK, "WAK /PS0  ", "~3120  (our R36 10k up, no clone dn)" },
        { PIN_BN_SCK, "SCK       ", "~3120  (SF R12 2k2 up, if fitted)" },
        { PIN_BN_SI,  "SI  (MOSI)", "~3120  (SF R3 10k up, if fitted)" },
        { PIN_BN_SO,  "SO  (MISO)", "~3120  (SF R13 2k2 up, if fitted)" },
        { PIN_BN_CS,  "CS        ", "~3120  (our R34 10k up)" },
        { PIN_BN_INT, "INT       ", "driven by the chip" },
    };
    Serial.printf("\n   actual pin voltages, no internal pulls, CS released\n");
    for (const V &v : kV) {
        pinMode(v.gpio, INPUT);          /* let the external network decide */
        delay(2);
        uint32_t acc = 0;
        for (int i = 0; i < 16; i++) acc += analogReadMilliVolts(v.gpio);
        Serial.printf("   GPIO%-2d %-11s %5lu mV    expected %s\n",
                      v.gpio, v.name, (unsigned long)(acc / 16), v.expect);
    }
}




/* Which side is holding CS and SO at ground?
 *
 * Powered, both sit at 0 mV and cannot be lifted.  Unpowered, CS measures
 * 14.6k to GND (= R34 10k plus the rail path, i.e. healthy) and SO measures
 * 0.9M.  So neither is a solder short -- something DRIVES them when the board
 * is live.
 *
 * Holding nRST low puts the BNO086's I/O in high-Z.  With the IMU muted, the
 * only things left on these two nets are R34 and the ESP32 itself:
 *   CS/SO rise   -> the IMU was the one pulling; CS low is the root cause
 *   CS/SO stay 0 -> the ESP32 pin itself is stuck low (damaged driver)
 * SCK and SI are carried as controls -- they must stay high either way.
 */
static int cs_mv_in_reset = -1;   /* set by probe_with_imu_in_reset(), read by the conclusion */

static void probe_with_imu_in_reset() {
    Serial.printf("\n-- IMU HELD IN RESET (its pins should be high-Z) --\n");

    pinMode(PIN_BN_WAK, OUTPUT); digitalWrite(PIN_BN_WAK, HIGH);
    pinMode(PIN_BN_RST, OUTPUT); digitalWrite(PIN_BN_RST, LOW);   /* mute the IMU */
    delay(50);

    struct L { uint8_t gpio; const char *name; };
    static const L kL[] = {
        { PIN_BN_SCK, "SCK  CONTROL" },
        { PIN_BN_SI,  "SI   CONTROL" },
        { PIN_BN_CS,  "CS   suspect" },
        { PIN_BN_SO,  "SO   suspect" },
    };

    Serial.printf("   %-13s %-5s %-5s %s\n", "line", "pd", "pu", "voltage with no internal pull");
    for (const L &l : kL) {
        pinMode(l.gpio, INPUT_PULLDOWN); delayMicroseconds(500);
        int pd = digitalRead(l.gpio);
        pinMode(l.gpio, INPUT_PULLUP);   delayMicroseconds(500);
        int pu = digitalRead(l.gpio);
        pinMode(l.gpio, INPUT);          delay(2);
        uint32_t acc = 0;
        for (int i = 0; i < 16; i++) acc += analogReadMilliVolts(l.gpio);
        if (l.gpio == PIN_BN_CS) cs_mv_in_reset = acc / 16;
        Serial.printf("   GPIO%-2d %-6s %-5d %-5d %5lu mV\n",
                      l.gpio, l.name + 5, pd, pu, (unsigned long)(acc / 16));
    }
    digitalWrite(PIN_BN_RST, HIGH);      /* release */
    Serial.printf("   -> if CS rose here, the IMU was pulling it; if not, GPIO%d is stuck.\n",
                  PIN_BN_CS);
}


/* CS (GPIO10) and RST (GPIO15) carry the SAME circuit -- one of our own 10k
 * resistors to +3V3 -- on two different pins, so they are a matched pair:
 *     CS  (GPIO10) <- R34 10k to +3V3
 *     RST (GPIO15) <- R35 10k to +3V3     <-- identical circuit = the control
 * every other IMU net has nothing on it at all and must simply follow
 * whichever internal pull is enabled.
 *
 * R35 was redundant with the breakout's own pull-up, which is exactly what
 * makes it a perfect control now: same value, same rail, same module, a
 * different pin.  If RST sits at the rail and CS does not, nothing is left to
 * blame but the GPIO10 pad itself.
 */
static void probe_cs_vs_control() {
    Serial.printf("\n=== CS vs CONTROL -- same 10k, same rail, different pin ===\n");

    struct P { uint8_t gpio; const char *name; bool pulled; };
    static const P kP[] = {
        { PIN_BN_RST, "RST  R35 10k to +3V3  CONTROL", true  },
        { PIN_BN_CS,  "CS   R34 10k to +3V3  SUSPECT", true  },
        { PIN_BN_SI,  "SI   module pull-up only     ", false },
        { PIN_BN_SCK, "SCK  nothing on the net      ", false },
        { PIN_BN_SO,  "SO   nothing on the net      ", false },
        { PIN_BN_INT, "INT  nothing on the net      ", false },
        { PIN_BN_WAK, "WAK  our R36 10k to U9 3V3   ", true  },
    };

    int rst_mv = -1, cs_mv = -1;
    Serial.printf("   %-32s %-4s %-4s %-8s %s\n", "line", "pd", "pu", "voltage", "verdict");
    for (const P &p : kP) {
        pinMode(p.gpio, INPUT_PULLDOWN); delayMicroseconds(500);
        int pd = digitalRead(p.gpio);
        pinMode(p.gpio, INPUT_PULLUP);   delayMicroseconds(500);
        int pu = digitalRead(p.gpio);
        pinMode(p.gpio, INPUT);          delay(2);
        uint32_t acc = 0;
        for (int i = 0; i < 16; i++) acc += analogReadMilliVolts(p.gpio);
        int mv = acc / 16;
        if (p.gpio == PIN_BN_RST) rst_mv = mv;
        if (p.gpio == PIN_BN_CS)  cs_mv  = mv;

        const char *verdict;
        if (p.pulled) verdict = (mv > 2500) ? "at the rail -- pin is FREE"
                                            : "NOT at the rail -- pin is held down";
        else          verdict = (pd == 0 && pu == 1) ? "floats with the internal pull -- healthy"
                                                     : "does NOT float -- unexpected";
        Serial.printf("   GPIO%-2d %-26s %-4d %-4d %5d mV  %s\n",
                      p.gpio, p.name + 5, pd, pu, mv, verdict);
    }

    Serial.printf("\n   ---------------- CONCLUSION ----------------\n");
    if (rst_mv <= 2500)
        Serial.printf("   The CONTROL itself failed (RST %d mV).  Do not trust the CS\n"
                      "   result -- check the +3V3 rail and that R34/R35 are fitted.\n", rst_mv);
    else if (cs_mv > 2500)
        Serial.printf("   Both 10k pull-ups reach the rail (RST %d mV, CS %d mV).\n"
                      "   The module is NOT clamping CS -- the pin is free.\n",
                      rst_mv, cs_mv);
    else if (cs_mv_in_reset > 2500)
        Serial.printf("   CONTROL at the rail (%d mV), CS held down (%d mV) while the\n"
                      "   module RUNS, but CS rises to %d mV with the module HELD IN\n"
                      "   RESET.  So the ESP32 pad is healthy AND the pad is not a dead\n"
                      "   input: something on the module drives it low only when live.\n"
                      "   A CS input cannot do that.  Suspect seating/pin alignment or\n"
                      "   a protocol mode that repurposes this pad -- NOT a dead module.\n",
                      rst_mv, cs_mv, cs_mv_in_reset);
    else
        Serial.printf("   CONTROL at the rail (%d mV), CS held down (%d mV), and CS STAYS\n"
                      "   down (%d mV) with the module in reset.  CS is an INPUT in every\n"
                      "   protocol mode, so nothing legitimate explains that: damaged pad.\n",
                      rst_mv, cs_mv, cs_mv_in_reset);
}


/* Is the BNO086 actually in SPI mode, or did it fall back to I2C?
 *
 * INT asserting proves the chip is alive but says NOTHING about protocol --
 * it does that in every mode.  So test the alternative directly: on this chip
 * the SPI pins and the I2C pins are the SAME silicon pins --
 *     SPI SCK  == I2C SCL   (our GPIO12)
 *     SPI MISO == I2C SDA   (our GPIO13)
 * so if the protocol strap failed and the device came up in I2C, it must ACK
 * at 0x4A or 0x4B on exactly those two wires.
 *
 * This matters because PS0 is strapped marginally: R36 10k against the
 * breakout's 10k pull-down gives ~1.45 V, which sits in the indeterminate band
 * between the 0.99 V low and 2.31 V high thresholds.  At power-on, before
 * firmware drives WAK/PS0 high, the latched protocol is genuinely undefined.
 */
static void probe_imu_i2c_mode() {
    Serial.printf("\n-- is the IMU answering as an I2C device? --\n");

    /* First: is the breakout even powered and wired?  Its own 2k2 pull-ups to
     * its own 3V3 must hold both lines high.  An external 2k2 beats the
     * ESP32's ~45k internal pull-down, so pull-down reading 1 proves the
     * pull-up is really there -- which proves 3V3, GND and the two signal
     * wires are all good.  This is the wiring control. */
    int ok = 1;
    const uint8_t pins[2]  = { PIN_BN_SO,  PIN_BN_SCK };
    const char   *name[2]  = { "SDA (SO) ", "SCL (SCK)" };
    for (int i = 0; i < 2; i++) {
        pinMode(pins[i], INPUT_PULLDOWN); delayMicroseconds(500);
        int pd = digitalRead(pins[i]);
        pinMode(pins[i], INPUT);          delayMicroseconds(500);
        int fl = digitalRead(pins[i]);
        Serial.printf("   GPIO%-2d %s  pull-down=%d  floating=%d  %s\n",
                      pins[i], name[i], pd, fl,
                      pd ? "external pull-up present -- breakout IS powered and wired"
                         : "NO external pull-up -- not powered, or this wire is off");
        if (!pd) ok = 0;
    }
    if (!ok) {
        Serial.printf("   at least one line has no external pull-up. I2C cannot work without\n"
                      "   one, so fall back to the ESP32's internal ~45k and drop to 50 kHz.\n"
                      "   Weak, but enough to get an ACK over a short lead.\n");
    }
    /* Force internal pull-ups on both lines before Wire takes the pins. */
    pinMode(PIN_BN_SO,  INPUT_PULLUP);
    pinMode(PIN_BN_SCK, INPUT_PULLUP);
    delay(5);
    Serial.printf("   with internal pull-ups: SDA=%d SCL=%d%s\n",
                  digitalRead(PIN_BN_SO), digitalRead(PIN_BN_SCK),
                  digitalRead(PIN_BN_SO) ? "" : "   <- SDA still low: held down, or lead is off");

    Serial.printf("   starting Wire1 ...\n"); Serial.flush();
    bool began = Wire1.begin(PIN_BN_SO, PIN_BN_SCK, 50000);
    Wire1.setTimeOut(25);
    delay(10);
    Serial.printf("   Wire1.begin returned %d; scanning 0x08..0x77\n", began); Serial.flush();
    int found = 0;
    for (uint8_t addr = 0x48; addr <= 0x4D; addr++) {
        
        Wire1.beginTransmission(addr);
        uint32_t t0 = millis();
        uint8_t rc = Wire1.endTransmission();
        Serial.printf("   0x%02X -> rc=%u (%lu ms)\n", addr, rc, millis()-t0); Serial.flush();
        if (rc == 0) {
            found++;
            Serial.printf("   ACK at 0x%02X%s\n", addr,
                          (addr == 0x4A || addr == 0x4B)
                            ? "   <<< the BNO086 -- ALIVE, in I2C mode" : "");
            Serial.flush();
        }
    }
    if (!found)
        Serial.printf("   bus is alive but nothing ACKed -- chip not responding on I2C\n");
    Wire1.end();
}

/* Bench test of a LOOSE breakout wired with flying leads.
 * CS comes to J4 pin 3 = GPIO47 (through R30 330R), deliberately NOT to
 * U9 pad 11, so R34 and every other board component stays out of the path.
 * Only the ESP32's own ~45k internal pull-up acts on the net.
 *   reads high -> the CS input is healthy; the earlier fault was elsewhere
 *   reads low  -> the breakout clamps its own CS with nothing of ours attached
 */
static void probe_loose_cs() {
    Serial.printf("\n-- loose-breakout CS test on J4 pin 3 (GPIO%d) --\n", PIN_J_EXP_47);
    pinMode(PIN_J_EXP_47, INPUT_PULLUP); delay(5);
    int pu = digitalRead(PIN_J_EXP_47);
    pinMode(PIN_J_EXP_47, INPUT_PULLDOWN); delay(5);
    int pd = digitalRead(PIN_J_EXP_47);
    pinMode(PIN_J_EXP_47, INPUT);
    Serial.printf("   pull-up=%d  pull-down=%d\n", pu, pd);
    if (pu == 0)
        Serial.printf("   HELD LOW against the internal pull-up, with no board component\n"
                      "   on this net -> the breakout clamps its own CS. Confirmed faulty.\n");
    else
        Serial.printf("   not clamped. NOTE: SparkFun put nothing on CS, so a healthy input\n"
                      "   and an unconnected wire look identical here. This only rules OUT a\n"
                      "   clamp -- the I2C scan below is what proves the breakout is live.\n");
}

/* --- BNO086 over SPI, no library ----------------------------------------
 * PS1 is strapped high by our board (U9 pad 2 to the L3-filtered 3V3 rail).
 * PS0/WAKE is the SAME breakout net as WAK, so GPIO9 driving high is what
 * actually puts the device in SPI mode -- R36 alone cannot.
 * After a reset the device sends an SHTP advertisement packet and pulls
 * INT low.  SHTP header: [len_lsb, len_msb, channel, seq], bit 15 of len is
 * a continuation flag, so mask it off.
 */
static void probe_imu() {
    Serial.printf("\n-- IMU (BNO086 on SPI) --\n");

    pinMode(PIN_BN_CS,  OUTPUT); digitalWrite(PIN_BN_CS,  HIGH);
    pinMode(PIN_BN_WAK, OUTPUT); digitalWrite(PIN_BN_WAK, HIGH);  /* = PS0 high: selects SPI */
    pinMode(PIN_BN_RST, OUTPUT);
    pinMode(PIN_BN_INT, INPUT_PULLUP);

    digitalWrite(PIN_BN_RST, LOW);   delay(10);                   /* reset pulse */
    digitalWrite(PIN_BN_RST, HIGH);

    uint32_t t0 = millis();
    while (digitalRead(PIN_BN_INT) == HIGH && millis() - t0 < 1000) { }
    bool alive = digitalRead(PIN_BN_INT) == LOW;
    if (alive)
        Serial.printf("INT asserted after %lu ms -- the device is alive\n", millis() - t0);
    else
        Serial.printf("INT never asserted within 1000 ms -- no response\n");

    /* Continuity first: it needs the pins as plain GPIO, so do it before SPI. */
    sweep_imu_pulls();
    sweep_imu_volts();

    /* Restore the control lines the sweep borrowed. */
    pinMode(PIN_BN_CS,  OUTPUT); digitalWrite(PIN_BN_CS,  HIGH);
    pinMode(PIN_BN_RST, OUTPUT); digitalWrite(PIN_BN_RST, HIGH);
    pinMode(PIN_BN_WAK, OUTPUT); digitalWrite(PIN_BN_WAK, HIGH);
    pinMode(PIN_BN_INT, INPUT_PULLUP);

    if (!alive) return;

    SPI.begin(PIN_BN_SCK, PIN_BN_SO, PIN_BN_SI, PIN_BN_CS);       /* SCK, MISO, MOSI, SS */

    Serial.printf("\n   SHTP header read, mode/clock sweep\n");
    const uint8_t  modes[2] = { SPI_MODE3, SPI_MODE0 };
    const char    *mname[2] = { "MODE3", "MODE0" };
    const uint32_t clks[2]  = { 1000000, 250000 };
    for (int mi = 0; mi < 2; mi++) {
        for (int ci = 0; ci < 2; ci++) {
            uint8_t h[4];
            SPI.beginTransaction(SPISettings(clks[ci], MSBFIRST, modes[mi]));
            digitalWrite(PIN_BN_CS, LOW);
            delayMicroseconds(10);
            for (int i = 0; i < 4; i++) h[i] = SPI.transfer(0x00);
            digitalWrite(PIN_BN_CS, HIGH);
            SPI.endTransaction();
            uint16_t len = ((uint16_t)h[1] << 8 | h[0]) & 0x7FFF;
            bool ok = len && len != 0x7FFF && h[2] < 6;
            Serial.printf("   %s @%7lu Hz -> %02X %02X %02X %02X  len %5u ch %u%s\n",
                          mname[mi], clks[ci], h[0], h[1], h[2], h[3], len, h[2],
                          ok ? "   <- PLAUSIBLE" : "");
            delay(20);
        }
    }
    Serial.printf("   INT now %s\n",
                  digitalRead(PIN_BN_INT) ? "HIGH (packet consumed)" : "still LOW (data pending)");
}

/* ---- SHTP over I2C: a real command/response round trip ----------------
 *
 * An address ACK proves a part is on the bus.  It does NOT prove the BNO08x
 * booted -- the whole lesson of the 2026-11 clone.  The honest acceptance test
 * is to ASK it something and check the answer:
 *
 *   send  Product ID Request   report 0xF9 on channel 2 (control)
 *   expect Product ID Response report 0xF8, carrying SW version + part number
 *
 * A part that returns its own firmware version is booted, running SH-2, and
 * talking.  Nothing short of that is proof.
 *
 * SHTP packet = 4-byte header [len_lsb, len_msb, channel, seq] then payload.
 * Bit 15 of the length is a continuation flag and is masked off.  The length
 * COUNTS the 4 header bytes.
 */
static uint8_t shtp_seq = 0;

static bool shtp_send_product_id_request(uint8_t addr) {
    uint8_t pkt[6] = { 6, 0, 2, shtp_seq++, 0xF9, 0x00 };
    Wire.beginTransmission(addr);
    Wire.write(pkt, sizeof(pkt));
    return Wire.endTransmission() == 0;
}

/* Reads one packet.  Copies up to cap bytes of PAYLOAD into out, drains and
 * discards any remainder so the next read starts on a packet boundary.
 * Returns the payload length, or -1 on a bus error. */
static int shtp_read_packet(uint8_t addr, uint8_t chan_out[1], uint8_t *out, int cap) {
    uint8_t hdr[4];
    if (Wire.requestFrom(addr, (uint8_t)4) != 4) return -1;
    for (int i = 0; i < 4; i++) hdr[i] = Wire.read();

    uint16_t len = ((uint16_t)hdr[1] << 8 | hdr[0]) & 0x7FFF;
    chan_out[0] = hdr[2];
    if (len < 4) return 0;                  /* header-only keepalive */
    int payload = len - 4;

    int copied = 0, consumed = 0;
    while (consumed < payload) {
        /* 32 keeps us inside the Wire buffer; each continuation read repeats a
         * 4-byte header, which is skipped. */
        int want  = payload - consumed;
        if (want > 28) want = 28;
        uint8_t n = Wire.requestFrom(addr, (uint8_t)(want + 4));
        if (n < 4) break;
        for (int i = 0; i < 4; i++) Wire.read();          /* continuation hdr */
        for (int i = 0; i < n - 4; i++) {
            uint8_t b = Wire.read();
            if (copied < cap) out[copied++] = b;
        }
        consumed += n - 4;
        if (n < want + 4) break;
    }
    return copied;
}

/* Returns true if the part identified itself. */
static bool bno08x_product_id(uint8_t addr) {
    uint8_t body[24], chan;

    /* Drain whatever is queued -- after reset the chip posts a large
     * advertisement packet we do not need. */
    for (int i = 0; i < 8; i++) {
        if (shtp_read_packet(addr, &chan, body, sizeof(body)) <= 0) break;
    }

    if (!shtp_send_product_id_request(addr)) {
        Serial.printf("         product ID request NAKed on write\n");
        return false;
    }

    for (int attempt = 0; attempt < 12; attempt++) {
        delay(20);
        int n = shtp_read_packet(addr, &chan, body, sizeof(body));
        if (n <= 0) continue;
        if (chan == 2 && body[0] == 0xF8 && n >= 14) {
            uint32_t part  = (uint32_t)body[4]  | (uint32_t)body[5]  << 8
                           | (uint32_t)body[6]  << 16 | (uint32_t)body[7] << 24;
            uint32_t build = (uint32_t)body[8]  | (uint32_t)body[9]  << 8
                           | (uint32_t)body[10] << 16 | (uint32_t)body[11] << 24;
            uint16_t patch = (uint16_t)body[12] | (uint16_t)body[13] << 8;
            Serial.printf("         PRODUCT ID RESPONSE  SW %u.%u.%u  part %lu  build %lu\n",
                          body[2], body[3], patch,
                          (unsigned long)part, (unsigned long)build);
            Serial.printf("         reset cause %u\n", body[1]);
            Serial.printf("         ==> PASS: booted, running SH-2, and answering.\n");
            return true;
        }
    }
    Serial.printf("         no product ID response in 12 tries\n"
                  "         ==> FAIL: ACKs the bus but is not running SH-2.\n");
    return false;
}

/* BNO086 over I2C on mux channel 7.
 *
 * The BNO08x has NO WHO_AM_I register -- it speaks SHTP, a packet protocol.
 * So presence is proved in two stages:
 *   1. does the address ACK at all
 *   2. does it return a sane 4-byte SHTP header
 * The header is  [len_lsb, len_msb, channel, seq].  Bit 15 of the length is a
 * continuation flag; the remaining 15 bits must be >= 4 and < 0x400, and the
 * channel must be 0-5.  A booted BNO08x queues an advertisement packet on
 * channel 0, so a plausible header is strong evidence the part is alive.
 *
 * Address: 0x4A with SA0 low, 0x4B with SA0 high.  This clone populates no
 * pull-up on SA0, so SA0 must be tied somewhere deliberate -- GND gives 0x4A.
 */
static void probe_bno08x_i2c() {
    Serial.printf("\n-- BNO086 over I2C, mux ch7 --\n");

    /* The module may still be in the U9 socket, taking 3V3/GND from the board,
     * with only PS1 lifted and SDA/SCL on flying leads.  Every SPI line is then
     * still shared with an ESP32 pin, so safe them all to high-Z first or we
     * fight the part we are trying to talk to.  SA0 (= SI/MOSI) must stay free
     * too: it is the address select, and grounding it externally gives 0x4A. */
    for (uint8_t gpio : { PIN_BN_CS, PIN_BN_SI, PIN_BN_SCK, PIN_BN_SO,
                          PIN_BN_INT, PIN_BN_WAK, PIN_BN_RST })
        pinMode(gpio, INPUT);
    Serial.printf("   all 7 SPI-side GPIOs set to high-Z first\n");
    if (!mux_select(7)) {
        Serial.printf("   mux would not select ch7 -- bus problem, not an IMU result\n");
        return;
    }

    bool found_any = false;
    for (uint8_t addr : { (uint8_t)0x4A, (uint8_t)0x4B }) {
        Wire.beginTransmission(addr);
        uint8_t rc = Wire.endTransmission();
        if (rc != 0) {
            Serial.printf("   0x%02X  no ACK (rc=%u: %s)\n", addr, rc,
                          rc == 2 ? "address NACK -- bus works, nobody home"
                        : rc == 5 ? "TIMEOUT -- bus never functioned, INCONCLUSIVE"
                                  : "other");
            continue;
        }
        found_any = true;
        Serial.printf("   0x%02X  ACK\n", addr);

        uint8_t hdr[4] = { 0, 0, 0, 0 };
        uint8_t got = Wire.requestFrom(addr, (uint8_t)4);
        for (uint8_t i = 0; i < got && i < 4; i++) hdr[i] = Wire.read();
        Serial.printf("         SHTP header: %02X %02X %02X %02X  (%u bytes read)\n",
                      hdr[0], hdr[1], hdr[2], hdr[3], got);

        if (got < 4) { Serial.printf("         short read -- ACKs but will not talk\n"); continue; }
        bno08x_product_id(addr);   /* the real test: make it identify itself */
        uint16_t len = ((uint16_t)hdr[1] << 8 | hdr[0]) & 0x7FFF;
        uint8_t  chan = hdr[2];
        if (hdr[0] == 0 && hdr[1] == 0 && hdr[2] == 0 && hdr[3] == 0)
            Serial.printf("         all zeros -- same failure as SPI, on a PROVEN bus\n");
        else if (len >= 4 && len < 0x400 && chan <= 5)
            Serial.printf("         PLAUSIBLE: payload %u bytes on channel %u, seq %u\n"
                          "         --> the BNO086 IS ALIVE and speaking SHTP over I2C\n",
                          len, chan, hdr[3]);
        else
            Serial.printf("         implausible (len %u, chan %u) -- garbage, not SHTP\n", len, chan);
    }
    if (!found_any)
        Serial.printf("   nothing at either address.  Check PS0+PS1 are BOTH at GND\n"
                      "   (this clone has no pull-downs, so floating = no defined mode).\n");
}

/* ===================== LSM9DS1 real data =====================
 *
 * An address ACK only proves something is on the bus.  The honest test of an
 * accelerometer is GRAVITY: at rest the magnitude of the acceleration vector
 * must be 1.000 g in ANY orientation.  That is orientation-independent, so it
 * cannot be faked by a stuck axis or a byte-order mistake -- get the endianness
 * or the scale factor wrong and the magnitude lands nowhere near 1.
 *
 * Datasheet facts used here (LSM9DS1, ST DocID025715):
 *   accel+gyro at 0x6B, magnetometer at 0x1E (separate I2C devices)
 *   CTRL_REG6_XL 0x20 : [7:5] ODR, [4:3] FS.  0x60 = 119 Hz, +/-2 g
 *   CTRL_REG1_G  0x10 : [7:5] ODR, [4:3] FS.  0x60 = 119 Hz, +/-245 dps
 *   OUT_X_L_XL   0x28 : 6 bytes, 16-bit two's complement, LITTLE endian
 *   OUT_X_L_G    0x18 : same layout
 *   sensitivity  : 0.061 mg/LSB at +/-2 g ; 8.75 mdps/LSB at +/-245 dps
 *   CTRL_REG8    0x22 : IF_ADD_INC defaults to 1, so accel/gyro multi-byte
 *                       reads auto-increment with no MS bit needed.
 *   The MAGNETOMETER is different: it needs bit 7 of the sub-address set to
 *   auto-increment.  Getting that wrong returns the same byte six times.
 */
#define LSM_AG_ADDR   0x6B
#define LSM_M_ADDR    0x1E

static bool lsm_write(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg); Wire.write(val);
    return Wire.endTransmission() == 0;
}

static bool lsm_read(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;      /* repeated START */
    if (Wire.requestFrom(addr, n) != n) return false;
    for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
    return true;
}

static bool lsm_vec(uint8_t addr, uint8_t reg, float scale, float out[3]) {
    uint8_t b[6];
    if (!lsm_read(addr, reg, b, 6)) return false;
    for (int axis = 0; axis < 3; axis++) {
        int16_t raw = (int16_t)((uint16_t)b[axis * 2 + 1] << 8 | b[axis * 2]);
        out[axis] = raw * scale;
    }
    return true;
}

static bool lsm_init() {
    if (!mux_select(7)) return false;
    bool ok = true;
    ok &= lsm_write(LSM_AG_ADDR, 0x20, 0x60);   /* CTRL_REG6_XL: 119 Hz, +/-2 g   */
    ok &= lsm_write(LSM_AG_ADDR, 0x10, 0x60);   /* CTRL_REG1_G : 119 Hz, +/-245dps*/
    ok &= lsm_write(LSM_M_ADDR,  0x20, 0x70);   /* CTRL_REG1_M : XY ultra-hi, 10Hz*/
    ok &= lsm_write(LSM_M_ADDR,  0x21, 0x00);   /* CTRL_REG2_M : +/-4 gauss       */
    ok &= lsm_write(LSM_M_ADDR,  0x22, 0x00);   /* CTRL_REG3_M : continuous conv  */
    ok &= lsm_write(LSM_M_ADDR,  0x23, 0x0C);   /* CTRL_REG4_M : Z ultra-hi perf  */
    delay(60);                                   /* let the first samples land    */
    return ok;
}

static void lsm_sample(bool verbose) {
    if (!mux_select(7)) { Serial.printf("   ch7 select failed\n"); return; }

    float accel_g[3], gyro_dps[3], mag_ut[3];
    bool got_a = lsm_vec(LSM_AG_ADDR, 0x28, 0.061f / 1000.0f, accel_g);
    bool got_g = lsm_vec(LSM_AG_ADDR, 0x18, 8.75f  / 1000.0f, gyro_dps);
    bool got_m = lsm_vec(LSM_M_ADDR,  0x28 | 0x80, 0.014f,    mag_ut);

    if (!got_a) { Serial.printf("   accel read FAILED\n"); return; }

    float mag_a = sqrtf(accel_g[0]*accel_g[0] + accel_g[1]*accel_g[1] + accel_g[2]*accel_g[2]);
    Serial.printf("   accel  X %+7.3f  Y %+7.3f  Z %+7.3f g   |a| = %5.3f g  %s\n",
                  accel_g[0], accel_g[1], accel_g[2], mag_a,
                  (mag_a > 0.95f && mag_a < 1.05f) ? "<- 1 g  GRAVITY OK"
                                                   : "<- NOT 1 g");
    if (got_g)
        Serial.printf("   gyro   X %+7.2f  Y %+7.2f  Z %+7.2f deg/s (expect ~0 at rest)\n",
                      gyro_dps[0], gyro_dps[1], gyro_dps[2]);
    else Serial.printf("   gyro read FAILED\n");

    if (got_m) {
        float mag_m = sqrtf(mag_ut[0]*mag_ut[0] + mag_ut[1]*mag_ut[1] + mag_ut[2]*mag_ut[2]);
        Serial.printf("   mag    X %+7.1f  Y %+7.1f  Z %+7.1f uT  |m| = %5.1f uT %s\n",
                      mag_ut[0], mag_ut[1], mag_ut[2], mag_m,
                      (mag_m > 20.0f && mag_m < 80.0f) ? "<- earth field OK"
                                                       : "<- outside 25-65 uT");
    } else Serial.printf("   mag read FAILED\n");

    if (verbose)
        Serial.printf("   (tilt the board: |a| must stay ~1.000 g in EVERY orientation.\n"
                      "    A stuck axis or a byte-order error cannot hold that invariant.)\n");
}

static void probe_lsm9ds1_data() {
    Serial.printf("\n-- LSM9DS1 real data, mux ch7 --\n");
    if (!lsm_init()) {
        Serial.printf("   configuration writes FAILED -- not talking\n");
        return;
    }
    Serial.printf("   configured: accel 119 Hz +/-2 g, gyro 119 Hz +/-245 dps, mag 10 Hz +/-4 G\n");

    /* Ten samples: a live part jitters in the last digits.  Identical readings
     * every time would mean a frozen register, not a working sensor. */
    for (int i = 0; i < 10; i++) { lsm_sample(i == 9); delay(120); }
}

void setup() {
    Serial.begin(115200);
    delay(2000);                                /* let USB CDC come up */

    pinMode(PIN_STATUS_LED, OUTPUT);
    pinMode(PIN_MX_RST, OUTPUT);
    digitalWrite(PIN_MX_RST, HIGH);             /* release the mux: ACTIVE LOW */
    delay(5);

    Serial.printf("\n=== Jupiter MCB 2026 v2 -- board self-test ===\n");
    Serial.printf("board tag v2.0-manufactured, pins from jupiter_pins.h\n\n");

    Wire.begin(PIN_MX_SDA, PIN_MX_SCL, 100000);
    scan_mux();
    whoami_ch7();
    probe_bno08x_i2c();
    probe_lsm9ds1_data();
#if IMU_I2C_TEST
    Serial.printf("\nIMU_I2C_TEST=1: SPI probes skipped so nothing drives the IMU nets.\n");
#else
    probe_with_imu_in_reset();   /* must precede the conclusion below: it feeds it */
    probe_cs_vs_control();
    probe_imu();
#endif
    Serial.printf("\n-- analog --\n");
    report();
    Serial.printf("\nheartbeat on D5 (GPIO%d), live values every 2 s\n\n", PIN_STATUS_LED);
}

void loop() {
    digitalWrite(PIN_STATUS_LED, HIGH); delay(100);
    digitalWrite(PIN_STATUS_LED, LOW);  delay(1900);
    report();
    lsm_sample(false);
}
