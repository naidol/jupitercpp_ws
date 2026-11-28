# Jupiter MCB 2026 v2 — wiring guide

How to wire the ESP32-S3 motion control board into Jupiter, replacing the old
ESP32 DevKit board.

**Source:** the manufactured PCB (`naidol/jupiter-mcb-2026-v2`, tag
`v2.0-manufactured`), with each pin traced to its net. The silkscreen labels
should agree. If they ever disagree with this file, the PCB is the authority;
re-check before connecting.

Related: design decisions are in [NEW_MOTION_CONTROL_BOARD_2026.md](NEW_MOTION_CONTROL_BOARD_2026.md).
Bench results are in [../firmware/esp32s3_mcb_v2/BRINGUP_NOTES.md](../firmware/esp32s3_mcb_v2/BRINGUP_NOTES.md).

---

## Before you start

- **Disconnect the battery** before removing the old board.
- **Check J1 polarity with a meter** before the first power-up.
- The board is currently flashed with the IMU test sketch (`firmware/esp32s3_imu_test`).
  That sketch never drives the motor pins, so powering up with the motors
  wired cannot make the robot move.
- First motor test: **wheels off the ground**.

---

## J1 — power input

| Pin | Net | Connect |
|---|---|---|
| 1 | GND | Battery **−** |
| 2 | → F1 (8 A fuse) | Battery **+** (16.8 V 4S5P pack) |

---

## J2 / J3 — motors and encoders

J2 = motor 1, J3 = motor 2.

| Pin | J2 (M1) | J3 (M2) | Connect |
|---|---|---|---|
| 1 | M1+ | M2+ | Motor terminal |
| 2 | M1− | M2− | Motor terminal |
| 3 | +3.3 V | +3.3 V | Encoder Vcc |
| 4 | GND | GND | Encoder GND |
| 5 | M1_ENC_A → **IO39** | M2_ENC_A → **IO36** | Encoder channel A |
| 6 | M1_ENC_B → **IO40** | M2_ENC_B → **IO37** | Encoder channel B |

- ⚠ **Power the encoders from pin 3 (3.3 V) only, never 5 V.** ESP32-S3 GPIOs
  are not 5 V tolerant.
- **Left / right:** on the old board motor 1 was most likely the **left**
  wheel. Its trim comment reads "if robot drifts right, reduce MOTOR1_TRIM".
  Keep each wheel on the same motor number as before.
- If a wheel spins backwards, or its encoder counts backwards, **do not
  rewire**. It is corrected in firmware during the motor test.

---

## J9 — dock proximity sensors (2× LJ18A3-8-Z/BX, 12 V NPN)

| Pin | Net | Connect |
|---|---|---|
| 1 | +12 V | **Left** sensor brown |
| 2 | GND | **Left** sensor blue |
| 3 | → R38 10k → **IO6** (PRX_L) | **Left** sensor black (signal) |
| 4 | +12 V | **Right** sensor brown |
| 5 | GND | **Right** sensor blue |
| 6 | → R39 10k → **IO7** (PRX_R) | **Right** sensor black (signal) |

The signal side is protected on the board: a 4.7k pull-up to 3.3 V (R37/R40),
10k in series, and a BAT54S clamp (D6/D7). The output goes LOW when metal is
detected.

---

## J10 — dock IR emitter (TSAL6400)

| Pin | Net | Connect |
|---|---|---|
| 2 | +12 V through R44 100 Ω | LED **anode** (longer leg) |
| 1 | Q1 (2N7002) drain → GND when on | LED **cathode** (shorter leg, flat side) |

IO8 drives Q1 through R45.

---

## J5–J8 — I2C mux channels (ToF sensors, IMU fallback)

Each connector carries two TCA9548A channels. **Power: pins 1 and 8 = 3.3 V
(`i2c_3v3`, fused by F2); pins 2 and 7 = GND** on every connector.

| Connector | Pin 3 | Pin 4 | Pin 5 | Pin 6 |
|---|---|---|---|---|
| J5 | SD0 | SC0 | SD1 | SC1 |
| J6 | ⚠ **SC3** | ⚠ **SD3** | ⚠ **SC2** | ⚠ **SD2** |
| J7 | SD4 | SC4 | SD5 | SC5 |
| J8 | SD6 | SC6 | SD7 | SC7 |

(SDx = data for channel x, SCx = clock for channel x.)

- ⚠ **J6 is reversed: clock comes before data, and ch3 comes before ch2.**
  Follow the silkscreen on J6.
- **Front ToF (VL53L0X) → J5 ch0** (pins 3/4). The robot firmware will
  expect it there.
- **ch7 (J8 pins 5/6)** is the proven I2C fallback path for the BNO086. In
  normal use the IMU sits in the **U9** socket on SPI.
- VL53L0X mounting: matte black, aperture ≥ 6–7 mm, never recessed (see
  CLAUDE.md).

---

## U9 — BNO086 IMU (SparkFun 22857) socket

- **PS0 on pad 1.** The breakout's left column (PS0…INT) goes in pads 1–8.
- The right side uses the **outer 8-hole column** (GND…RST), not the inner
  6-hole column.
- PS0/PS1 solder jumpers on the breakout stay **open**.
- R36 is reworked to 1.8k (a 2k2 soldered on top of the 10k), so PS0 sits at
  about 2.8 V.
- Mount the board so the module sits **square to the chassis**.

---

## J4 — expansion (spare)

| Pin | Net |
|---|---|
| 1 | +3.3 V |
| 2 | IO35 (via R29 330 Ω) |
| 3 | IO47 (via R30 330 Ω) |
| 4 | GND |

Nothing to connect for now.

---

## USB

Native USB-C (IO19/20) for flashing and the micro-ROS link. VBUS is not
connected, so the board **must be powered from J1** to enumerate as
`/dev/ttyACM0`.
