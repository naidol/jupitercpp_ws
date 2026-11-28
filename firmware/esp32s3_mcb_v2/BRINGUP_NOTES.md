# Jupiter MCB 2026 v2 — hardware bring-up notes

Board: `v2.0-manufactured` (repo `naidol/jupiter-mcb-2026-v2`, commit 4e07941).
Firmware tree: `firmware/esp32s3_mcb_v2`, pins generated into `include/jupiter_pins.h`.

Each claim below says how it is known. **Measured** = read off this board.
**Derived** = computed from a netlist or datasheet. Anything neither is marked open.

---

## Verified working

| Block | Result | How known |
|---|---|---|
| Power tree | 12 V and 3.3 V rails stable, 0.01–0.02 A idle at Vbatt 12–16.8 V | Measured, bench supply + multimeter |
| USB | Native USB-CDC enumerates as `/dev/ttyACM0`; flash + serial both work | Measured, `pio run -t upload` |
| U8 TCA9548A mux | ACKs at 0x70; I2C bus and R31/R32 good | Measured, self-test |
| Battery sense | Divider reads true pack voltage | Measured against a multimeter at 3 points |
| Board NTC | ~29 C, plausible | Measured, self-test |
| ESP32 pin map | All 31 defines match the official ESP32-S3-WROOM-1 pinout pad-by-pad | Derived, checked against the module datasheet pin list |
| U9 footprint | Row spacing 0.900 in, pitch 2.540 mm, both 8-pin rows match the breakout silkscreen in order AND end-alignment | Derived from the PCB + read off the vendor photos |

## Open / unresolved

### BNO086 IMU — CLOSED: module faulty (earned on a controlled test). Board is good

`U9` powers up and responds (INT asserts 112 ms after reset, repeatably), but
every SHTP header read returns `00 00 00 00`.

Measured, two independent tests, each with a control that passed:

| line | ESP32 | pull that should hold it high | measured |
|---|---|---|---|
| SO (MISO) | GPIO13 | 2k2 on the breakout | **0 mV** |
| CS        | GPIO10 | our R34 10k            | **0 mV** |
| SCK       | GPIO12 | 2k2 on the breakout | 3120 mV (= rail) |
| SI (MOSI) | GPIO11 | 10k on the breakout | 3120 mV |
| RST       | GPIO15 | our R35 ‖ breakout 10k | 3120 mV |
| WAK/PS0   | GPIO9  | 10k up vs 10k down → midpoint | 1452 mV ← CONTROL, predicted ~1650 |

The GPIO9 control is what makes the rest trustworthy: a value predicted purely
from the two schematics came back correct, so the ADC path and the resistor
model are both sound. Note the ESP32 ADC floors around 100 mV, so "0 mV" means
*below ~100 mV*, not literally zero.

CS stuck low = the IMU is permanently selected; SO stuck low = nothing can come
back. The `00 00 00 00` is a symptom, not a firmware bug. Mode and clock were
swept (MODE0/MODE3 × 1 MHz/250 kHz) — no change, as expected.

**Not our PCB:** all seven BN_ nets are routed in copper, nearest ground copper
to either faulty net is 3.2 mm, and the footprint is verified above.

**Resolved to CS alone.** Multimeter, power off (measured by Logan):
CS->GND **14.6 kOhm** (= R34 10k + the rail path, i.e. healthy), SO->GND
**0.9 MOhm**. Neither is a solder short. Diode mode read ~0.8 V on both, but
that is meaningless here -- with the board unpowered EVERY CMOS pin reads a
junction to ground through its ESD clamp. That criterion needed a known-good
control pin and did not have one.

Then, holding nRST low to put the BNO086's I/O in high-Z (measured):

| line | normal | IMU held in reset |
|---|---|---|
| SCK  control | 3120 mV | 3120 mV |
| SI   control | 3120 mV | 3120 mV |
| SO           | 0 mV    | **2145 mV — recovered** |
| CS           | 0 mV    | **0 mV — unchanged** |

SO recovering proves the reset actually muted the chip, which validates the
test. So **SO was only ever low because the IMU was driving it** -- the
consequence of CS being stuck, exactly as predicted: CS low = permanently
selected = the chip drives MISO, whose idle bit is 0.

**CS is held low by something that is not the IMU.** Ruled out:
* solder short -- 14.6 kOhm unpowered
* the IMU -- muted by reset, and CS is an *input* on it with no output driver
* firmware -- all 31 pin defines are distinct, nothing else in main.cpp
  references GPIO10, and the reset probe runs before SPI.begin()

Quantified: with R34 10k plus the ESP32's internal ~45k pull-up, holding the
node below 100 mV means sinking about **400 uA at under 0.1 V**. An ESD or
leakage clamp cannot do that -- it needs ~0.5 V before it conducts. That is a
transistor turned on, i.e. a low-impedance driver.

The only driver left on that net is the ESP32's own GPIO10.

**RESOLVED 2026-11-12 — the breakout was the faulty part.**

U9 was unsoldered. That leaves only our own resistors on two of the nets,
giving a perfect built-in control: R35 10k to +3V3 on RST is the *identical*
circuit to R34 10k to +3V3 on CS — same value, same rail, same module, a
different pin. Measured with U9 absent:

| pin | left on the net | measured |
|---|---|---|
| GPIO15 RST **control** | R35 10k to +3V3 | 3120 mV — at the rail |
| GPIO10 CS **suspect**  | R34 10k to +3V3 | **3123 mV — at the rail** |
| GPIO9/11/12/13/14      | nothing         | all float and follow the internal pull |

**GPIO10 is healthy. All seven module pins are healthy.** The breakout's CS
input was clamping the net to ground — consistent with ESD damage or a bad
part, on a clone of unknown provenance. Replace the IMU; **no board rework and
no firmware change.**

Incidental: the ESP32 also survived hot-air rework of the breakout. Verified
after the fact — USB enumerates, esptool reads chip rev v0.2 with WiFi+BLE,
40 MHz crystal, 16 MB quad flash, MAC e0:72:a1:b4:98:c4; flash write+verify
passes; the TCA9548A still ACKs (so GPIO16/17/18 are fine); the NTC read
31.5 C against 29.2 C before the rework, i.e. the board was still warm — which
is itself a working NTC.

**Positive control, 2026-11-12 (this is what makes the verdict safe).**
An LSM9DS1 from the parts box was wired to mux channel 7 on J8
(SDA->pin5 SD7, SCL->pin6 SC7, GND->pin7, 3V3->pin8) and answered:

```
ch7 (J8):
   0x1E  LSM9DS1 MAGNETOMETER      WHO_AM_I = 0x3D (expect 0x3D)  MATCH
   0x6B  LSM9DS1 ACCEL+GYRO        WHO_AM_I = 0x68 (expect 0x68)  MATCH
```

So the whole downstream path -- TCA9548A, the R61/R62 4k7 pull-ups, the J8
connector, the 3V3 feed and the leads -- is proven good by a known-working
device. The BNO086 was tested on that SAME channel and stayed silent. Before
this, "nothing on ch7" could have meant a dead bus; now it is a real result.

> ⚠ **2026-11-13: THE REASONING BELOW IS WITHDRAWN** (the conclusion happened to
> be right, the evidence for it was not). Refitting the module on SIL headers
> reversed its load-bearing measurement. The verdict was re-established properly
> under "I2C RETEST" further down. Everything from here to there is kept only as
> the record of how the wrong call was reached.

**Verdict on the BNO086 breakout: faulty.** It fails on BOTH interfaces --
no SPI (CS clamped to ground while fitted, MISO never returned a byte) and no
I2C response on a channel proven to work minutes later with another part.

*SPI mode WAS genuinely selected -- this is now proven, not inferred.*
`probe_imu()` (`src/main.cpp:467-473`) drives WAK/PS0 **high before** the reset
pulse, and PS1 is hard tied to the U9 3V3 rail through L3 (board netlist:
`Net-(U9-PS1)` carries `L3.2`, `R36.1`, `U9.2(PS1)`, `U9.4(3V3)`). The BNO08x
latches its protocol at reset deassertion, so (PS1,PS0) = (1,1) = SPI was
latched. The earlier "mode is undefined at 1.45 V" worry applies only to a
power-on with no firmware strapping, not to the probe that was actually run.
The board's hard tie also overrides the breakout's own 10k on PS1, so the clone's
PS1 pull-down is irrelevant while the module is fitted.

#### The I2C result is WITHDRAWN -- the clone has no PS0/PS1 pull-downs

Measured on the removed module (ohmmeter, 2026-11-12): **PS0 and PS1 both read
open to GND.** No ~10k. This clone does **not** populate SparkFun's R7/R8
pull-downs, so with its jumpers open the protocol pins **float** -- they are not
pulled low, and the chip is in no defined mode.

During the flying-lead I2C scan on mux ch7, PS0 and PS1 were therefore floating.
**That test proved nothing about I2C and is withdrawn from the verdict.** It is
also why generic advice for clone boards says "pull PS0/PS1 high" rather than
"bridge the jumpers" -- on a clone there is nothing to fight.

#### ...but the same measurement turns 1452 mV into evidence FOR the fault

With no pull-down on the module, `R36` (10k to +3.3V) and nothing else should put
PS0/WAK at ~3.3 V. It measured **1452 mV**. Solving the divider, something inside
the module was sinking through an effective **~7.8k to ground**. Unpowered, that
same pad reads open -- exactly the signature CS showed (14.6k / 0.9M unpowered,
clamped to 0 mV once powered). Two separate input pins pulling low only under
power is a damage signature, not a strapping problem.

This is inference, not measurement of the die. The load-bearing evidence remains
the SPI test above: CS sat at 0 mV against R34's 10k pull-up **with the chip held
in reset**, and CS is an **input in every mode**, so no protocol selection can
explain it.

To close I2C properly if it is ever worth it: wire PS0 and PS1 to GND (forcing
I2C), rewire SDA/SCL to J8 ch7, re-run the scan with the LSM9DS1 as the control.

**The mux-channel approach is now the preferred architecture for the IMU**,
not a workaround: no CS, no SPI, no R34/R35/R36, and the marginal PS0 strap
becomes irrelevant because I2C needs no protocol pin at all. Seven ToFs fit on
ch0-ch6, leaving ch7 permanently free for the IMU.

#### REFIT ON SIL HEADERS — 2026-11-13 — the fault did NOT reproduce

The module was desoldered, then refitted on removable SIL connectors, and the
self-test re-run. The result that condemned it reversed:

| condition | GPIO10 / CS |
|---|---|
| module **running** | **0 mV** |
| module **held in reset** | **3123 mV** — at the rail |

While it was *soldered*, CS stayed at 0 mV in reset too. That was the whole basis
for "damaged pad", because CS is an input in every protocol mode and an input
cannot clamp while the chip is in reset. On the socket it releases. So:

* the ESP32 GPIO10 pad is healthy (that part was right, control = 3120 mV), **and**
* the module's CS pad is not a dead input either.

**The chip is demonstrably alive**, which the earlier verdict also got wrong:

* it drives **INT high at 3120 mV**, overriding both internal pulls — the correct
  idle for an active-low interrupt;
* it drives **SO to 2925 mV** out of reset, and SO *changes state* when reset is
  asserted (1826 mV, floating). This clone populates no SO pull-up either, so
  that 2925 mV is the chip driving, not a resistor.

CS held at 0 V is by itself enough to explain the `00 00 00 00` and the silent
INT: SH-2 over SPI never sees a clean chip-select edge, so the protocol cannot
start. CS remains THE fault to chase — but as a live behaviour, not as damage.

**What changed is the mechanical connection**, so the original soldered joint is
now a live suspect.

GPIO9 / PS0 reads **650 mV** where R36's 10k alone should put it at the rail.
Two readings, not yet separated:

* a **forward-biased ESD clamp** to ground: R36 feeds 0.33 mA into a junction =
  ~0.65 V. 650 mV is suspiciously exactly a diode drop.
* or ~**2.4k** resistive to ground. But soldered, the same node implied ~7.9k,
  and a resistance that changes with reseating is a connection, not silicon.

A one-pin seating offset is the *weaker* hypothesis: an offset in that row would
land 3V3/GND on the wrong pads and the chip would be dead. It is not. Both rows
of the footprint carry 3V3 and GND, so it is not fully excluded.

**Next check (cheap, decisive), board powered down:** continuity from **U9 pad 11**
(CS net, = R34's far end) to the module pad silk-marked **CS**, and from **U9 pad
10** (WAK net) to the pad marked **PS0**/**WAK**. Both should be dead shorts. If
either is not, the socket is mis-seated and no pin reading means what its label
says.

#### I2C RETEST, straps all known-good — 2026-11-13 — address NACK

Module fully off the board: 3V3/GND/SDA/SCL on four wires to J8 (pins 8/7/5/6,
= SD7/SC7 with R61/R62 4k7 pull-ups), plus four jumpers on the module itself --
PS0 to GND, PS1 to GND, RST to 3V3, SI/MOSI (= SA0) to GND. Firmware built with
`IMU_I2C_TEST=1`, which skips every SPI probe and sets all seven IMU GPIOs
high-Z, so nothing on the board touched those nets.

```
0x4A  no ACK (rc=2: address NACK -- bus works, nobody home)
0x4B  no ACK (rc=2: address NACK -- bus works, nobody home)
```

**`rc=2`, not `rc=5` — that is the point of this run.** The withdrawn attempt
returned rc=5 (timeout): the bus never functioned, so silence proved nothing.
rc=2 means the address was clocked out, SDA released, and the acknowledge slot
came back empty. The bus worked; nobody answered. First BNO086 test with every
input at a known level.

**One failure mode explains all four symptoms: the BNO086's internal firmware
never boots.**

* INT never asserts -- a chip that does not boot never queues the SHTP
  advertisement packet.
* SPI returns `00 00 00 00` -- nothing drives MISO with content.
* I2C never ACKs -- the I2C slave peripheral is brought up *by* that firmware,
  so a core that does not run never claims its address.
* Yet the pads still drive (INT high, SO 2925 mV, state change on reset) -- the
  I/O ring is powered and alive, the core is not running.

That reconciles the "it is alive" evidence with the "it answers nothing"
evidence. Powered silicon, non-functioning part.

**CONTROL PASSED — verdict confirmed.** The LSM9DS1 was put back on the *same
four wires*, same screw terminals, same channel, same pull-ups; only the part on
the end changed:

```
0x6B WHO_AM_I = 0x68 (expect 0x68)  MATCH  LSM9DS1 accel+gyro
0x1E WHO_AM_I = 0x3D (expect 0x3D)  MATCH  LSM9DS1 magnetometer
```

So the rc=2 above is a real negative, not a wiring artifact. **The BNO086
breakout is faulty: it fails SPI and I2C with every strap at a known level, on a
bus proven working minutes either side of the test.** Bin it.

Note for the record: the first time this verdict was reached it was wrong --
built on CS staying low in reset, which did not reproduce once the module was on
a socket (see above). What makes it stand now is the matched control on the
identical physical path, not the strength of the symptom.

#### Stand-alone power test — 2026-11-17 — CLOSES the file

The onboard LED did not light on 3.3 V, which raised a serious alternative: that
the chip's VDD pad was never bonded to the board's 3V3 net, and that everything
which looked like life (INT driven high, SO at 2925 mV, PS0 at a 650 mV diode
drop) was the die being **phantom-powered through its ESD clamps** from the
ESP32-driven SPI lines. That would have meant the part was never actually under
test, and a reflow might have revived it.

Chased to the end:

1. **The LED jumper was open from the factory** — bridging it made the LED light
   on 3.3 V. In character for this clone, which also skipped R7, R8 and the I2C
   pull-ups. The board's 3V3 net was live all along; the LED was a red herring.
2. **Supply current, measured properly** with a 10 ohm shunt in the 3.3 V lead:
   **0.0952 V / 10 = 9.52 mA**. Less the LED (1.3-4 mA for a green LED through
   SparkFun's R10), the chip itself draws **~6-8 mA**.

A part drawing 6-8 mA is powered and consuming. There is no dry VDD joint, and
phantom-powering is ruled out on a measurement rather than an argument. **A
reflow could not have helped and was not done.**

**Final: the chip has power, draws current, and still does not boot** — no SHTP
advertisement, no INT assert, no SPI data, no I2C ACK with every strap at a known
level on a bus proven by the LSM9DS1 either side of the test. Dead silicon.
PS0 sitting at 650 mV (a silicon diode drop) against R36's 10 k pull-up is a
damaged-input signature that now has no benign explanation left.

Replacements ordered 2026-11-17: 3x genuine SparkFun 22857 (DigiKey
1568-22857-ND) plus 2x ESP32-S3-WROOM-1U-N16 spares (exact variant match -- an
-N16R8 would claim GPIO35/36/37, which this design uses).

#### Genuine SparkFun 22857 — 2026-11-28 — PASS over I2C, off the board

The same rig as the clone's I2C retest: the module off the board, four wires
to J8 (pins 8/7/5/6 = 3V3/GND/SD7/SC7), RST wired straight to 3V3, and PS0/PS1
left unconnected so SparkFun's own pull-downs select I2C. Built with
`IMU_I2C_TEST=1`. PWR LED lit.

```
ch7 (J8):  0x4B  BNO08x / BNO086 IMU
0x4A  no ACK (rc=2: address NACK -- bus works, nobody home)
0x4B  ACK
      SHTP header: 1C 81 00 01  (4 bytes read)
      PRODUCT ID RESPONSE  SW 3.12.6  part 10004563  build 62
      reset cause 5
      ==> PASS: booted, running SH-2, and answering.
      PLAUSIBLE: payload 284 bytes on channel 0, seq 1
```

The clone never got past step one. This part ACKs, posts its 284-byte
advertisement packet, and answers a product-ID request with its firmware
version. A part that does that is booted and running SH-2. **The part is
good.** 0x4B is SparkFun's default address (ADR jumper). This run did not
test SPI, the U9 socket or the R36 strap; those come next.

**Real data, same rig, 2026-11-28.** The sketch is `firmware/esp32s3_imu_test`
(SparkFun BNO08x library 1.0.6, polled, no INT): accelerometer and rotation
vector at 20 Hz. 60 s recorded (242 samples) while the module was tilted by
hand:

| held | accel (m/s^2) | angle |
|---|---|---|
| Z up (flat) | (-0.04, +0.05, +9.69), abs 9.71 | roll +0.8, pitch +0.3 |
| Y up | (0.00, +9.52, +0.48), abs 9.71 | roll +84.6 |
| Y down | (-2.85, -9.23, -1.03), abs 9.81 | roll -96.2 |
| X down | (-9.57, -0.02, +1.28), abs 9.83 | pitch +78.3 |

abs(a) held 9.7-9.8 in every orientation. That is the invariant a stuck axis
or a byte-order bug cannot fake. The 19 samples outside 9.3-10.3 were all
taken mid-motion (8.45-10.39). Yaw tracked the full +/-180. The module settled
back to roll -0.2, pitch +0.1 at rest. Accel accuracy stayed at 2 of 3:
calibration needs still holds in several orientations, and that is left to the
robot firmware. **Verdict: the BNO086 works over I2C via mux ch7.**

#### Genuine SparkFun 22857 IN the U9 socket — 2026-11-28 — PASS over SPI

Fitted on the SIL socket: PS0 on pad 1, right side in the OUTER 8-hole column,
PS0/PS1 jumpers open, and R36 at 1.8k (piggyback). The sketch is
`firmware/esp32s3_imu_test`, env `imu_test_spi`, at 1 MHz MODE3, with GPIO9
(WAK/PS0) driven high before the reset pulse.

**Library trap, found on the first run.** SparkFun BNO08x 1.0.6 waits up to
500 ms for INT before every SPI transfer (`hal_wait_for_int`). If INT never
comes, it HARDWARE-RESETS the chip. On SPI the BNO08x asserts INT only when it
has data queued, or when the host pulls WAK low, and the library never touches
WAK. A command sent to an idle chip therefore reset it: an endless
reset/re-enable loop, with "enable accelerometer: FAILED". The fix is the
documented host-wake handshake around every command: WAK high for 5 ms (so
there is a fresh falling edge), WAK low, wait for INT (up to 200 ms), send, WAK
high. A 20 ms wait with no high gap failed on the second command. **The robot
firmware must do the same, or use its own SH-2 SPI HAL.**

With the handshake: both reports enable, there is one reset at power-up
(normal), and none after that. 60 s recorded with an auto-reconnecting reader:
238 samples, 0 USB drops. (An earlier attempt lost USB to a wobbling USB-C
plug, `error -71`, while the board was being handled; tape the cable down.)

| check | result |
|---|---|
| flat, 226 samples | a = (+1.59, +0.29, +9.77), abs 9.91 m/s^2 |
| outside 9.3-10.3 | 8, all mid-motion |
| rotated flat | yaw tracked ~87 deg |
| at rest | roll +1.5, pitch -9.6, stable |

The ~9 deg pitch at rest is physical. Accel alone gives atan(1.59/9.77) = 9.2
deg, and the fused rotation vector independently gives -9.1. Either the board
sat at an angle or the module leans in the socket; it must sit square in the
robot. **Verdict: socket pinout, R36 strap, SPI wiring, INT and RST all work.
SPI on U9 is good.**

#### IMU VERIFIED FOR JUPITER — 2026-11-28 — Game Rotation Vector

Per design doc §2.5, indoors Jupiter uses the **Game Rotation Vector** (gyro +
accel, no magnetometer) for `/imu/data`. Magnetic heading is unreliable in an
8-storey apartment block anyway. So magnetometer accuracy is **not** an
acceptance criterion. It reads 0 on the board (the power parts and socket pins
sit right under it), and that is expected and irrelevant.

Test: board flat and untouched, 10 s settle, then 2 min recorded (472
samples, no resets):

| | result |
|---|---|
| yaw drift | **-0.02 deg net, fit -0.003 deg/min** (doc target < 0.5; BNO055 ~1-2) |
| yaw noise | 0.02 deg peak-to-peak |
| roll / pitch | +0.90 / -5.20, constant |
| Game RV accuracy | 3 throughout |

Caveat: that is drift **at rest**. The BNO086 recalibrates gyro bias while
stationary, so a still board flatters it. Drift while driving will be higher;
judge it on the robot, where AMCL corrects absolute heading.

**The -5 deg pitch.** The accel X axis reads +0.85 m/s^2 (~0.09 g) with the
board level (phone level 0 on both axes). The module is NOT leaning: calipers
gave 12.95 / 12.81 mm at its two ends, about 0.3 deg. Clearing the DCD
(`sh2_clearDcdAndReset`) did not change it, and two dynamic-calibration
sessions left accel accuracy at 2. So it is a fixed sensor offset. **It does
not matter for 2D navigation** (the EKF ignores roll and pitch). If wanted, an
edge test (X up, then X down; average X) measures the constant for the firmware
to subtract.

**SparkFun BNO08x 1.0.6 pitfalls for the robot firmware, all hit today:**
1. **SPI: no WAK handshake.** It resets the chip when an idle-time command
   times out on INT (see the SPI section above). Wrap every command.
2. **One shared event slot.** `sensorHandler` decodes every report in an SHTP
   packet into the same `sensorValue`, so batched reports overwrite each other
   and only the last survives. Give each report a distinct period. Better: the
   robot firmware should use its own SH-2 sensor callback that handles every
   event.
3. **The gyro report ignored a 70 ms period** and arrived at ~210 Hz, flooding
   out the accel reports. Request only what `/imu/data` needs.
4. **Serial reset trap.** Setting pyserial `dtr=False` before `rts=False`
   resets the ESP32-S3 (DTR low with RTS high). Open the port plainly.
   ModemManager also probes new ttyACM ports; it is disabled on X870E.

**Conclusion: the BNO086 on U9 (SPI) is fit for Jupiter as-is.** The I2C path
on J8 is also proven, as a fallback.

#### Harness bug found and fixed — it manufactured false confidence

`probe_cs_vs_control()` printed its CONCLUSION *before* `probe_with_imu_in_reset()`
ran, so it never saw the in-reset reading and printed "Module is faulty" directly
above the data contradicting it. The calls are now ordered so the reset reading
feeds the conclusion, and the conclusion distinguishes "drives CS low only when
live" from "CS stays down in reset = damaged pad". Also corrected: the expected
voltages said ~3300 mV, which the ADC cannot reach — it saturates at ~3120 mV
with 11 dB attenuation, so every healthy pin reads 3120 and that is the rail.

### PS0 strapping is marginal by design  ⚠ carry into the firmware port

`R36` (10k, pulling PS0 up) is sized against SparkFun's 10k pull-down, which
splits the rail to ~1.65 V -- *not* a valid logic high for a 3.3 V part. (This
AliExpress clone omits that pull-down, so on *this* module 10k would have been
fine; a genuine SEN-22857 populates it and would not be. Size R36 for the one
that is worse.)

The BNO08x latches its protocol at reset: PS1=1, PS0=1 selects SPI. PS1 is hard
tied to the U9 rail so that one is fine. PS0 is only high because PS0 and WAK
are the **same net on the breakout**, so the firmware driving GPIO9 high is what
actually selects SPI mode.

**Therefore: any firmware path that leaves GPIO9 floating when RST is released
puts the IMU in UART mode instead.** `probe_imu()` drives it high before the
reset pulse and the real driver must do the same. **Fix now, before fitting the replacement IMU: change R36 from 10k to 2k2.**
Against a 10k pull-down that gives 3.3 x 10/12.2 = **2.705 V**, comfortably above
the 2.31 V (0.7 x VDDIO) input-high threshold; against no pull-down it gives the
full rail. Valid either way, which is the point -- you cannot tell from the
outside whether a given clone populates it. PS0 is then strapped in hardware and
the WAKE function still works. 1k gives 3.00 V and
more margin. Do **not** use 4k7 — it lands at 2.245 V, just *below* threshold.
2k2 is already fitted on this board at R31/R32, so there should be spares.

**Do NOT close the PS0/PS1 solder jumpers on a breakout destined for this
board.** General BNO086 advice (correctly) says bridge both pads to get SPI --
that is for a module on a breadboard. On *this* board it is wrong twice over:

* PS1 is already strapped high by the L3 hard tie, so the PS1 bridge is
  redundant.
* The PS0 bridge ties PS0/WAKE to the breakout's 3V3 with 0 ohm. GPIO9 drives
  that net (`src/main.cpp:468`), and a real SH-2 SPI driver pulls WAKE **low** to
  request a transfer -- straight into a solder bridge to the rail. R36 at 2k2
  could not override a bridge either.

Changing R36 to 2k2 is the fix: it straps PS0 high in hardware *and* leaves
GPIO9 able to pull it low for WAKE. Leave both jumpers open.

**DONE 2026-11-28 by piggyback, not replacement.** A 2k2 0805 was soldered on
top of the fitted 10k R36. Together they make **1.80k**. Removing R36 with hot
air would have damaged the U9 SIL socket beside it. Expected PS0 against the
genuine SparkFun's 10k pull-down: 3.3 x 10/11.8 = **2.80 V**, above the 2.31 V
threshold. With no module fitted, PS0 should read the full 3V3 rail. Reported
good by Logan. The KiCad project (`jupiter-mcb-2026-v2`) now says R36 = 2.2k,
LCSC C17520, for the next board run. This board stays 10k + 2k2 on top until
reworked properly.

### Battery sense — one point VERIFIED, range still uncalibrated
**2026-11-13:** bench supply set to **14.00 V** (CV, 0.3 A CC limit, never entered
CC — so total board draw is under 300 mA). Firmware reported **13.99 V**, stable
over ten 2-second samples. The plain divider ratio is therefore good to ~10 mV
(0.07%) at this point, which is better than the 3-point fit was assumed to be
needed for.

**2026-11-28:** a second point, at the top of the range. The bench supply read
**16.81 V** on its own display, and the firmware reported **16.81 V** (ADC
2801-2802 mV), stable over six 2-second samples. The plain ratio holds to
within display resolution at full charge as well. The low end (~12.5 V) is
still unchecked.

`src/main.cpp` still uses that plain ratio (R_TOP 100k / R_BOT 20k) and the
least-squares fit was never written in. One verified point does not prove
linearity across 12.0-16.8 V, where ADC non-linearity is worst near the top of
the range. Take points at ~12.5 V, ~14 V and ~16.8 V before trusting it for
low-battery dock-return decisions.

### U3 current-sense amps unproven
ISEN1/ISEN2 read 0 mV with the motors idle, which is the right answer but proves
nothing — the TLV9002's offset through gain 9.2 is ~15 mV, below the ADC's floor.
Needs real motor current (~920 mV at 0.5 A) to confirm.

Separately, the sense chain saturates at **1.68 A** against the DRV8870's 3.6 A
rating: fine for stall detection, limiting for torque estimation. Widening it
means R9 8k2 → ~3k9 in a future revision.
