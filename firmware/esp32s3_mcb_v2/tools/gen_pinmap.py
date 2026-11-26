#!/usr/bin/env python3
"""Generate jupiter_pins.h from the Jupiter MCB 2026 v2 KiCad netlist.

    kicad-cli sch export netlist -o /tmp/v2.net "Jupiter Robot 2026 v2.kicad_sch"
    ./tools/gen_pinmap.py /tmp/v2.net > include/jupiter_pins.h

WHY GENERATE IT: moving from the old ESP32-WROOM board to this one, every
single one of the twelve pins the old firmware used changed number, and
sixteen new signals appeared. Transcribing that by eye is exactly the sort
of job that produces one silent error you find with a scope three weeks
later. The board is the source of truth; this reads it.

The GPIO number comes from the module's PIN FUNCTION (e.g. "IO21_23" =
GPIO21 on module pin 23), not from the net name, because the pin function
is set by the symbol and cannot drift. The net name only supplies the
human-readable label.

Author: Logan Naidoo <naidoo.logan@gmail.com>   Licence: Apache-2.0
"""
import re, subprocess, sys, datetime

MCU_REF = "U7"
MODULE_PINS = 41       # ESP32-S3-WROOM-1U castellated pins
SPECIAL = {                      # nets with no usable name of their own
    "Net-(U7-IO38)": "STATUS_LED",
    "Net-(U7-IO0)":  "BOOT_BTN",
}
RESERVED = {"USB_D+", "USB_D-"}  # native USB; documented, never a define
ANALOG   = {"M1_ISEN", "M2_ISEN", "BATT", "NTC"}  # the real ADC inputs
GROUPS = [
    ("MOTOR 1",            ["M1_PWM", "M1_DIR", "M1_ECA", "M1_ECB", "M1_ISEN"]),
    ("MOTOR 2",            ["M2_PWM", "M2_DIR", "M2_ECA", "M2_ECB", "M2_ISEN"]),
    ("ANALOG (all ADC1)",  ["BATT", "NTC"]),
    ("PROXIMITY + IR",     ["PRX_L", "PRX_R", "IR_EMIT"]),
    ("I2C MUX  TCA9548A",  ["MX_SDA", "MX_SCL", "MX_RST"]),
    ("IMU  BNO086 on SPI", ["BN_CS", "BN_SCK", "BN_SI", "BN_SO", "BN_INT",
                            "BN_RST", "BN_WAK"]),
    ("CONSOLE UART0",      ["CON_TX", "CON_RX"]),
    ("EXPANSION J4",       ["J_EXP_35", "J_EXP_47"]),
    ("BOARD",              ["STATUS_LED", "BOOT_BTN"]),
]

def board_provenance():
    """Record which board commit this map came from, if we can see the repo."""
    import os
    for d in ("/home/logan/Documents/Kicad_Projects/Jupiter Robot - Sept 2026/"
              "Jupiter Robot 2026 v2",):
        if not os.path.isdir(d):
            continue
        def g(*a):
            return subprocess.run(["git", "-C", d, *a], capture_output=True,
                                  text=True).stdout.strip()
        commit, tag = g("rev-parse", "--short", "HEAD"), g("tag", "--points-at", "HEAD")
        dirty = "dirty" if g("status", "--porcelain") else "clean"
        return f"commit {commit}" + (f", tag {tag}" if tag else "") + f", tree {dirty}"
    return "board repo not found"

def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    text = open(sys.argv[1], encoding="utf-8").read()
    nets = text[text.index("(nets"):]

    pins = {}            # label -> (gpio, module_pin, raw net)
    spare, nongpio, reserved = [], [], []
    for blk in re.split(r"\n\t\t\(net\n", nets):
        m = re.search(r'\(name "([^"]*)"', blk)
        if not m:
            continue
        net = m.group(1)
        for pm in re.finditer(r'\(ref "%s"\)\s*\(pin "([^"]+)"\)\s*'
                              r'\(pinfunction "([^"]*)"\)' % MCU_REF, blk):
            modpin, fn = int(pm.group(1)), pm.group(2)
            g = re.match(r"IO(\d+)_", fn)
            short = net.split("/")[-1]
            if not g:                                   # GND, 3V3, EN, RXD0, TXD0
                g2 = re.search(r"_IO(\d+)$", short)
                if not g2:
                    nongpio.append((modpin, fn, short)); continue
                gpio = int(g2.group(1))
            else:
                gpio = int(g.group(1))
            if short.startswith("unconnected-"):
                spare.append((gpio, modpin)); continue
            if short in RESERVED:
                reserved.append((gpio, modpin, short)); continue
            label = SPECIAL.get(short) or re.sub(r"_IO\d+$", "", short)
            label = re.sub(r"[^A-Za-z0-9_]", "_", label)
            if label in pins:          # two nets sanitise to one name
                prev_g = pins[label][0]
                pins[f"{label}_{prev_g}"] = pins.pop(label)
                label = f"{label}_{gpio}"
            pins[label] = (gpio, modpin, short)

    placed, out = set(), []
    w = max((len(k) for k in pins), default=8) + 10
    for title, keys in GROUPS:
        rows = [(k, pins[k]) for k in keys if k in pins]
        if not rows:
            continue
        out.append(f"\n/* --- {title} {'-' * max(0, 56 - len(title))} */")
        for k, (gpio, modpin, net) in rows:
            out.append(f"#define PIN_{k:<{w - 4}} {gpio:<3}"
                       f"  /* module pin {modpin:<2}  net {net} */")
            placed.add(k)
    leftover = sorted(set(pins) - placed)
    if leftover:
        out.append("\n/* --- UNGROUPED (add to GROUPS in gen_pinmap.py) "
                   + "-" * 10 + " */")
        for k in leftover:
            gpio, modpin, net = pins[k]
            out.append(f"#define PIN_{k:<{w - 4}} {gpio:<3}"
                       f"  /* module pin {modpin:<2}  net {net} */")

    adc1 = {k: v for k, v in pins.items() if k in ANALOG}
    adc_lines = "\n".join(f" *   {k:<9} GPIO{v[0]:<2} = ADC1_CH{v[0]-1}"
                          for k, v in sorted(adc1.items(), key=lambda x: x[1][0]))
    hdr = f"""/* jupiter_pins.h -- ESP32-S3 pin map for Jupiter MCB 2026 v2.
 *
 * GENERATED by tools/gen_pinmap.py from the KiCad netlist. DO NOT EDIT.
 * Regenerate instead:
 *   kicad-cli sch export netlist -o /tmp/v2.net "Jupiter Robot 2026 v2.kicad_sch"
 *   ./tools/gen_pinmap.py /tmp/v2.net > include/jupiter_pins.h
 *
 * Board:     {board_provenance()}
 * Generated: {datetime.date.today().isoformat()}
 * Module:    ESP32-S3-WROOM-1U-N16  (16 MB quad flash, NO PSRAM, U.FL antenna)
 *
 * THIS IS NOT THE OLD BOARD. Every pin the previous ESP32-WROOM firmware
 * used has a different number here, and the IMU moved from a BNO055 on I2C
 * to a BNO086 on SPI. Do not carry defines across by hand.
 */
#ifndef JUPITER_PINS_H
#define JUPITER_PINS_H

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "jupiter_pins.h is for the ESP32-S3 on MCB 2026 v2. Wrong target."
#endif
"""
    foot = f"""

/* --- ADC notes {'-' * 55} */
/* All {len(adc1)} analog inputs sit on ADC1 (GPIO1-10 on the S3), so they keep
 * working while WiFi is up. ADC2 is unusable with the radio on.
 *
{adc_lines}
 */

/* --- spare GPIO {'-' * 53} */
/* Unconnected on the board: {', '.join(f"GPIO{g}" for g, _ in sorted(spare))}.
 * All three are ESP32-S3 strapping pins, which is why they were left free.
 * GPIO46 is input-only. Think before using any of them.
 */

/* --- reserved, do not reassign {'-' * 39} */
/* GPIO19/20  native USB D-/D+ (USB-Serial-JTAG). The board has NO UART
 *            bridge chip, so these are the only programming path.
 * GPIO43/44  UART0 console.
 * GPIO35/36/37 are usable ONLY because this module is -N16 (quad flash, no
 *            PSRAM). On an -N16R8 the octal PSRAM bus claims them.
 *            Confirmed on the fitted part: esptool reports 16MB, quad.
 */

#endif /* JUPITER_PINS_H */
"""
    # Every module pin must be accounted for exactly once: a signal we define,
    # a reserved net, an unconnected spare, or a power/EN pin. If the totals
    # disagree, two nets collided onto one label and a pin was silently lost.
    total = len(pins) + len(reserved) + len(spare) + len(nongpio)
    if total != MODULE_PINS:
        sys.exit(f"REFUSING: accounted for {total} of {MODULE_PINS} module pins "
                 f"({len(pins)} defined, {len(reserved)} reserved, "
                 f"{len(spare)} spare, {len(nongpio)} power/EN). "
                 f"A pin was lost or double-counted.")
    print(hdr + "\n".join(out) + foot, file=sys.stderr if False else sys.stdout)

if __name__ == "__main__":
    main()
