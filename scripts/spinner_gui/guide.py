"""Wiring / build / configuration guide text, from motors/*.md."""

STAGES = {
    "X-NUCLEO-IHM16M1": dict(shield="ihm16m1", fs=6.545, vbus="measured (PA0)"),
    "X-NUCLEO-IHM07M1": dict(shield="ihm07m1", fs=None, vbus="not measured: set cloop/vbus"),
}

SENSOR_WIRING = {
    "halls": [
        ("Motor wire", "Connect to", "MCU pin", "NUCLEO morpho"),
        ("Hall A (H1)", "J3 H1/A", "PA15 (TIM2_CH1)", "CN7-17"),
        ("Hall B (H2)", "J3 H2/B", "PB3 (TIM2_CH2)", "CN10-31"),
        ("Hall C (H3)", "J3 H3/Z", "PB10 (TIM2_CH3)", "CN10-25"),
        ("Hall supply +", "J3 supply pin", "", ""),
        ("Hall ground", "J3 GND", "", ""),
    ],
    "encoder": [
        ("Encoder wire", "Connect to", "MCU pin", "NUCLEO morpho"),
        ("A", "J3 H1/A", "PA15 (TIM2_CH1)", "CN7-17"),
        ("B", "J3 H2/B", "PB3 (TIM2_CH2)", "CN10-31"),
        ("Z (index)", "not needed", "", ""),
        ("Supply +", "J3 supply pin", "", ""),
        ("Ground", "J3 GND", "", ""),
    ],
    "analog": [
        ("Sensor wire", "Connect to", "MCU pin", "NUCLEO morpho"),
        ("VCC", "3.3 V (not 5 V!)", "", "CN7-16"),
        ("GND", "GND", "", "CN10-20"),
        ("OUT", "sensor input", "PB2 (ADC2_IN12)", "CN10-22"),
    ],
    "as5600": [
        ("Sensor wire", "Connect to", "MCU pin", "NUCLEO morpho"),
        ("VCC / GND / SDA / SCL", "an I2C bus described in your overlay", "", ""),
    ],
    "sensorless": [
        ("", "No sensor wire: only the 3 motor phases.", "", ""),
    ],
}

CHECKS = {
    "halls": "Turn the shaft slowly by hand: PA15, PB3 and PB10 must each switch "
             "0 V / 3.3 V, shifted by a third of a period, never all low or all high.\n"
             "First start without fb/hall1..6 calibrates them (needs current): "
             "keep the result with Save to flash.",
    "encoder": "Turn the shaft by hand: PA15 and PB3 switch 0 V / 3.3 V a quarter of "
               "a period apart. Set fb/enc_cpr (lines per turn = counts / 4).",
    "analog": "Turn the shaft by hand: OUT must move over one turn (C2208-100T: "
              "0.6 V .. 3.2 V). Set fb/an_min / fb/an_max to the measured span "
              "(fraction of 3.3 V).",
    "as5600": "The NUCLEO-G431RB shields in this repository do not describe an "
              "AS5600 on I2C: add a 'spinner,as5600-feedback' node in an overlay "
              "(see dts/bindings/feedback/spinner,as5600-feedback.yaml), or use "
              "its analog OUT with fb/type analog.",
    "sensorless": "Needs motor/rs, motor/ls, motor/flux and pole pairs. The motor "
                  "starts open-loop (obs/ramp_ms, obs/ramp_hz) then hands over to "
                  "the observer: it does not work at standstill or very low speed.",
}


def table(rows):
    w = [max(len(r[i]) for r in rows) for i in range(len(rows[0]))]
    out = []
    for n, r in enumerate(rows):
        out.append("    " + "  ".join(c.ljust(w[i]) for i, c in enumerate(r)).rstrip())
        if n == 0 and len(rows) > 1 and r[0]:
            out.append("    " + "  ".join("-" * x for x in w))
    return "\n".join(out)


HYBRID = ("HIGH SPEED FEEDBACK (hybrid)\n"
          "   fb/hs_type sensorless: the sensor ({fb}) runs the motor at low speed and the\n"
          "   sensorless observer, which tracks it all the time, takes over above\n"
          "   fb/hs_rpm (mech.). The angle and speed are blended over the band\n"
          "   fb/hs_band (% of fb/hs_rpm) below it, at most obs/blend_ms per hand-over;\n"
          "   back to the sensor when the speed drops or the observer loses lock.\n"
          "   Needs motor/pole_pairs, motor/rs, motor/ls, motor/flux (the observer\n"
          "   model){vbus}. No extra wiring. Watch 'High speed fb' in the Run tab:\n"
          "   the weight goes 0 % -> 100 % while the speed crosses the band.")


def build_guide(stage_name, fb, config_cmds, hs="none"):
    st = STAGES[stage_name]
    shields = st["shield"] + (";c2208_100t" if fb == "analog" else "")
    shield_arg = f'"-DSHIELD={shields}"' if ";" in shields else f"-DSHIELD={shields}"
    fs = (f"1.0 full scale = {st['fs']} A (0.1 fs = {st['fs'] * 0.1:.2f} A)"
          if st["fs"] else "current full scale not described: use cloop/cur_bw 0 "
                           "and hand-tuned cloop/cur_kp, cloop/cur_ki")
    warn = ""
    if fb == "sensorless" and not st["fs"]:
        warn = ("\n  !! Sensorless needs the IHM16M1 (current full scale and bus "
                "voltage): not available with the IHM07M1.\n")

    s = []
    s.append(f"1. BOARD STACK\n"
             f"   NUCLEO-G431RB + {stage_name} plugged on the Arduino/morpho headers.\n"
             f"   Currents: {fs}.\n   Bus voltage: {st['vbus']}.{warn}\n"
             f"   (NUCLEO-F302R8 cannot fit the shell: it cannot be configured.)")
    s.append("2. POWER AND MOTOR PHASES (supply OFF while wiring)\n"
             "   - 3 motor phases -> power stage outputs U/V/W (OUT1..3), any order:\n"
             "     Hall calibration / encoder alignment find it; otherwise a swapped\n"
             "     pair only reverses the direction.\n"
             "   - DC supply -> power stage power input (bench guides: 12 V).\n"
             "     Set a LOW current limit for the first run (e.g. 1 A).\n"
             "   - NUCLEO USB -> PC: powers the MCU, flashes it, and carries the\n"
             "     shell (ST-LINK virtual COM port, 115200 baud) used by this tool.")
    s.append(f"3. SENSOR WIRING ({fb})\n" + table(SENSOR_WIRING[fb]))
    s.append("4. BUILD AND FLASH (once; the same image drives every motor)\n"
             f"   west build -b nucleo_g431rb spinner -- {shield_arg} "
             f'-DEXTRA_CONF_FILE="shell.conf;telemetry.conf"\n'
             "   west flash\n"
             "   telemetry.conf enables 'cloop stream' (live telemetry in the Run tab).")
    s.append("5. CONNECT THIS TOOL\n"
             "   Close PuTTY / CubeMonitor / the 'shell' MCP server (they lock the\n"
             "   port), pick the STLink Virtual COM Port above and press Connect.\n"
             "   Configuration tab -> 'Read from board' shows the stored settings.")
    s.append("6. CONFIGURE\n"
             "   Enter the motor values and feedback in the Configuration tab,\n"
             "   'Write to board' (RAM), test in the Run tab, then 'Save to flash'.\n"
             "   Equivalent shell commands for the current form:\n"
             + "\n".join("     " + c for c in config_cmds))
    s.append("7. FIRST RUN\n   " + CHECKS[fb].replace("\n", "\n   ") +
             "\n   Start with a small current (torque 0.05 fs) or a low speed; Stop\n"
             "   (or Esc) cuts the PWM. Cloop start fails with a message when the\n"
             "   configuration is incomplete (see the Console tab).")
    if hs != "none":
        vbus = "" if st["fs"] else " and the IHM16M1 (Vbus, current full scale)"
        s.append("8. " + HYBRID.format(fb=fb, vbus=vbus) +
                 "\n   Test it first with fb/type sensorless alone (fb/hs_type none),\n"
                 "   then with the sensor, then hybrid, raising the speed across\n"
                 "   fb/hs_rpm in speed mode.")
    elif fb in ("halls", "encoder", "analog", "as5600"):
        s.append("8. HIGH SPEED FEEDBACK (optional)\n"
                 "   Set fb/hs_type sensorless to hand over to the observer above\n"
                 "   fb/hs_rpm: useful when the sensor gets coarse or slow at speed.")
    return "\n\n".join(s)
