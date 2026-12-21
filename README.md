# BQ25628E Driver for ESP-IDF

```
 * Driver         : TI BQ25628E 1-cell battery charger, ESP-IDF component
 * Developer      : Eric Mulwa (embedcod)
 * Date           : 21 Dec 2026
 * Last Modified  : 21 Dec 2026
 * Reference      : TI datasheet SLUSFA4C (June 2023, revised February 2025)
```

This is a C driver for the Texas Instruments BQ25628E, a 1-cell 2 A buck charger with NVDC power-path management. It is intended as a reusable library for ESP32-based projects. The driver is exactly two files, `bq25628e.c` and `bq25628e.h`. `main.c` is a separate demo application that shows how to use it.

Register addresses, bit fields, reset values, ranges, step sizes and ADC scalings follow Section 8.6 of the datasheet. Where the datasheet and the real chip disagree, the driver follows the chip, and the difference is noted in §10.

---

## Status

**Hardware tested.** The driver has been run on an ESP32 board on which the BQ25628E shares the I2C bus with a MAX17055 fuel gauge. The following were confirmed on real silicon (PN = 4, REV = 2):

- Device identification, the register dump and decoding the configuration back from the chip
- Applying the full configuration with write verification
- Continuous ADC telemetry on all 8 channels
- Charge state reporting (CC → CV taper)
- Charge disable/enable
- INT-pin events
- Watchdog kicking
- Operating from both a 5 V and a 12 V input

**Build.** The project builds with ESP-IDF v5.3.2 without warnings, including with `-Wshadow -Wconversion -Wformat=2 -Wmissing-prototypes` on the driver.

**Simulation.** Before hardware testing, the driver was run against a register-level simulator of the chip on a PC. The 97 checks covered:

- ADC scaling and sign handling
- Reserved-bit preservation
- 16-bit write atomicity
- Flag latching
- Detection of BATFET requests the chip ignores
- One-shot ADC
- Configuration round trips

The field masks, shifts, writable masks and reset values in the header were also cross-checked against the datasheet tables (28 registers, 72 fields).

**Still to verify on hardware:** natural charge termination at ITERM, ship mode, shutdown, system power reset, one-shot ADC, and the JEITA zones outside TS_NORMAL.

---

## 1. Project layout and integration

```
your_project/
├── CMakeLists.txt                 (standard ESP-IDF top level)
├── components/
│   └── bq25628e/
│       ├── CMakeLists.txt
│       ├── bq25628e.c             ← driver
│       └── bq25628e.h             ← driver
└── main/
    ├── CMakeLists.txt
    └── main.c                     ← demo application
```

`components/bq25628e/CMakeLists.txt`:
```cmake
idf_component_register(SRCS "bq25628e.c" INCLUDE_DIRS "." REQUIRES driver esp_timer)
```

`main/CMakeLists.txt`:
```cmake
idf_component_register(SRCS "main.c" INCLUDE_DIRS "." REQUIRES bq25628e driver)
```

Then build and flash as usual:
```
idf.py set-target esp32      # or esp32s3, esp32c3, esp32c6, ...
idf.py build flash monitor
```

**ESP-IDF version.** The driver uses the new I2C master API (`driver/i2c_master.h`), which first appeared in ESP-IDF v5.2. It won't build on v5.0 or v5.1.

**sdkconfig.** No changes are needed. The driver uses a statically allocated recursive mutex, and ESP-IDF enables both features by default.

---

## 2. Features

| Area | What's covered |
|---|---|
| Low-level register access | Covers 8- and 16-bit reads and writes, `update_bits` for both widths, burst reads and a full register dump.<br>The driver enforces the access type of each register:<br>• it refuses writes to read-only or undocumented addresses<br>• it refuses single-byte writes into 16-bit registers<br>• it refuses values that set reserved bits<br>Reserved bits are always written back exactly as they were read. |
| Charging | VREG, ICHG, IPRECHG, ITERM, ITRICKLE, VRECHG, EN_TERM, top-off timer, safety timers (enable, pre-charge and fast-charge period, 2× slow-down) and EN_CHG. `bq25628e_configure_charging()` applies all of it in one call, in a fixed safe order, and can read it back. |
| Input / power path | IINDPM, VINDPM, VINDPM battery tracking, EN_EXTILIM, VBUS_OVP, VSYSMIN, HIZ, Q1_FULLON (RBFET) and Q4_FULLON (BATFET). It also has clamped "step" functions for adjusting IINDPM and VINDPM at runtime. |
| Protection / converter | IBAT_PK, VBAT_UVLO, EN_AUTO_IBATDIS, FORCE_IBATDIS, FORCE_PMID_DIS, TREG, switching frequency, gate-drive strength, PFM disable and STAT-pin disable. |
| Temperature (TS / JEITA) | TS_IGNORE, the TH1–TH6 threshold sets, per-zone charge current and voltage, TS_VSET_SYM and CHG_RATE. Helpers return the comparator thresholds (as % of bias) and convert a TS reading to thermistor resistance, so any NTC can be used. |
| ADC | Enable, continuous or one-shot mode, resolution, averaging, average-init and per-channel enable. All eight channels (IBUS, IBAT, VBUS, VPMID, VBAT, VSYS, TS, TDIE) are read in a single I2C burst. A selected-channel read covers only the span it needs. |
| Status / faults / interrupts | Decoded status, faults, TS zone and charge state, all three mask registers, and an interrupt-service helper. Flags are latched in software so routine polling never loses an event (§6). |
| Power modes | Ship mode, cancelling a pending ship-mode request, shutdown, system power reset, BATFET_DLY and BATFET_CTRL_WVBUS. The driver detects when the chip ignores a request. |
| Device management | Watchdog period and kick, register reset with a bounded wait, part-number check (PN = 4h), and a full decoded configuration snapshot. |

**Units and rounding.** All values are in mV and mA, and every range is checked. You choose at init how values that fall between two steps are handled:

- `BQ25628E_QUANT_ROUND_DOWN` (default): an in-range value that isn't on a step is rounded down to the next step.
- `BQ25628E_QUANT_REJECT`: such a value returns `ESP_ERR_INVALID_ARG`.

Out-of-range values are always rejected, never clamped. The only exceptions are the two `step_*` functions, which are meant to clamp.

---

## 3. What's deliberately not implemented

- **OTG / boost.** The BQ25628E doesn't have a boost converter, so there's nothing to drive. For a power bank, use an external 5 V boost converter controlled by your application.
- **D+/D- USB detection.** This chip doesn't have it. VBUS_STAT only reports "no input" (`000`) or "unknown adapter" (`100`).
- **MPPT.** The chip has no MPPT algorithm. The driver gives you the building blocks to write one (§8).
- **PMID_GD pin.** This pin exists on the BQ25628 and BQ25629, not the E variant.
- **PG, STAT, INT, CE, QON.** These are hardware pins with no matching register bits; PG, for example, has no status bit. The driver doesn't touch GPIOs. `main.c` shows one way to wire INT, PG and CE.
- **Leaving ship mode or shutdown over I2C.** I2C is off in both modes.
  - Ship mode ends when QON is held low for 0.55–0.93 s, or when an adapter is plugged in.
  - Shutdown ends only when an adapter is plugged in.
  - `bq25628e_exit_ship_mode()` can only cancel a request that hasn't taken effect yet.
- **ILIM-pin current monitoring.** This needs an MCU ADC on the ILIM pin. The IBUS ADC channel gives the same information.
- **Arbitrary JEITA temperatures.** The chip only offers 8 fixed threshold sets for TH1–TH3 and 8 for TH4–TH6. The driver exposes exactly those.
- **Fixed chip behaviours.** The +400 mV VINDPM tracking offset, the 1 h trickle timer and the IINDPM soft-start aren't configurable.

---

## 4. Initialisation sequence

1. Create the I2C bus in your application with `i2c_new_master_bus()`. The driver never creates or owns a bus.
2. Call `bq25628e_init()`. It does three things:
   - attaches the device to your bus (`cfg.i2c_bus`), or uses a device handle you created (`cfg.i2c_dev`)
   - creates its mutex
   - checks the part number

   It does **not** write anything. The chip stays in default mode and its watchdog doesn't start.
3. The first write to the chip starts the watchdog, which defaults to 50 s. So set the watchdog period first with `bq25628e_set_watchdog()`. After that, either kick it regularly or disable it.
4. Apply the configuration in this order:
   1. `bq25628e_configure_input()`
   2. `bq25628e_configure_protection()`
   3. `bq25628e_configure_charging()`, with `enable_charging = false`
   4. `bq25628e_configure_adc()`
   5. `bq25628e_set_interrupt_mask()`
   6. `bq25628e_clear_flags()`
5. Turn charging on explicitly with `bq25628e_enable_charging()`. The CE pin must also be LOW.
6. Run a monitor task that:
   - kicks the watchdog
   - services events
   - re-applies settings after the events listed in §7

**Inside `bq25628e_configure_charging()`:**

1. Validate everything. If anything is invalid, nothing is sent to the chip.
2. Check the Q4_FULLON minimums.
3. Set EN_CHG = 0.
4. Write the timers.
5. Write VREG, then ICHG, then IPRECHG, then ITERM.
6. Write the charge-control bits.
7. Write the TS profile, if requested.
8. Set EN_CHG = 1, only if requested.

If any write fails, it stops there, returns the error and leaves charging off. Note that toggling EN_CHG restarts the charge cycle and its safety timers; that's how the chip works.

---

## 5. API overview

**Device context.** You provide the storage for `bq25628e_t` (static or long-lived). Every call is thread-safe for one device. Don't call driver functions from an ISR.

**Low level:** `read_reg`, `write_reg`, `read_reg16`, `write_reg16`, `update_bits`, `update_bits16`, `read_regs`, `dump_registers`, plus the `BQ25628E_FIELD_GET` / `BQ25628E_FIELD_PREP` macros with the `*_MASK` / `*_SHIFT` definitions.

**Charging:** `configure_charging`, `get_charging_config`, `get_default_charge_config`, `set/get_charge_voltage`, `set/get_charge_current`, `set/get_precharge_current`, `set/get_termination_current`, `set_trickle_current`, `set_recharge_offset`, `set_termination_enable`, `set_topoff_timer`, `set_safety_timers_enable`, `set_precharge_timer`, `set_fastcharge_timer`, `set_timer_half_rate`, `set/get_charge_enable`, `enable_charging`, `disable_charging`.

**Input / power path:** `configure_input`, `get_input_config`, `set/get_input_current_limit`, `step_input_current_limit`, `set/get_input_voltage_limit`, `step_input_voltage_limit`, `set_vindpm_bat_track`, `set_ext_ilim_enable`, `set_vbus_ovp`, `set/get_min_system_voltage`, `set_hiz`, `enable_hiz`, `disable_hiz`, `set_rbfet_full_on`, `set_batfet_full_on`, `ilim_resistor_to_ma`.

**Protection / converter:** `configure_protection`, `get_protection_config`, `set_ibat_peak_limit`, `set_vbat_uvlo`, `set_auto_bat_discharge`, `set_force_bat_discharge`, `set_force_pmid_discharge`, `set_thermal_regulation`, `set_converter_frequency`, `set_converter_drive_strength`, `set_pfm_disable`, `set_stat_pin_disable`.

**ADC:** `configure_adc`, `get_adc_config`, `set_adc_enable`, `set_adc_channels`, `adc_oneshot`, `adc_conversion_time_us`, `read_telemetry`, `read_adc_channels`, `read_input_power`, `read_ibus_ma`, `read_ibat_ma`, `read_vbus_mv`, `read_vpmid_mv`, `read_vbat_mv`, `read_vsys_mv`, `read_ts_percent_x100`, `read_die_temp_c_x10`.

**Thermistor:** `configure_ts`, `get_ts_config`, `set_ts_ignore`, `get_ts_thresholds`, `ts_percent_to_ntc_ohm`.

**Status:** `read_status`, `read_faults`, `read_flags`, `clear_flags`, `service_interrupt`, `set/get_interrupt_mask`, plus string helpers for logging.

**Power modes:** `set_batfet_delay`, `set_batfet_ctrl_with_vbus`, `get_batfet_mode`, `enter_ship_mode`, `exit_ship_mode`, `enter_shutdown_mode`, `system_power_reset`.

**Device:** `init`, `deinit`, `set/get_watchdog`, `kick_watchdog`, `register_reset`, `check_device_id`, `read_device_config`.

**Return codes:**

| Code | Meaning |
|---|---|
| `ESP_OK` | Success |
| `ESP_ERR_INVALID_ARG` | Bad pointer, out-of-range value, reserved code or reserved bits |
| `ESP_ERR_INVALID_STATE` | The chip refused: ADC not allowed, BATFET request ignored, or channel disabled |
| `ESP_ERR_INVALID_RESPONSE` | Write verification failed, or the IBAT conversion was aborted |
| `ESP_ERR_NOT_FOUND` | Wrong part number |
| `ESP_ERR_TIMEOUT` | A bounded wait expired |
| I2C driver errors | Passed through unchanged |

A few pure helper functions return a value directly instead.

---

## 6. Flags, status and interrupts

- **Status registers (0x1D–0x1F)** show the live state. Reading them never clears anything.
- **Flag registers (0x20–0x22)** clear when they're read, and a read clears every bit in the register. To avoid losing events, the driver copies every flag byte it reads into a software copy, whether the read was a burst, a single read or a one-shot ADC poll. Only `read_flags`, `clear_flags` and `service_interrupt` hand those events to your application and clear the copy.
- **The watchdog flag** reads as 1 only once, so the same latch catches it.
- **INT is a 256 µs low pulse, not a level.** Use a falling-edge GPIO interrupt that just notifies a task, then call `bq25628e_service_interrupt()` from that task. Masking an event only stops its INT pulse; its flag is still latched. The power-on interrupt can't be masked.
- **`bq25628e_faults_t.any`** is true for a VBUS, BAT or SYS fault, thermal shutdown, or a TS zone of COLD, HOT or bias fault.

---

## 7. Settings the chip changes on its own

| Trigger | What happens |
|---|---|
| Watchdog expiry | ICHG is **halved**. EN_TERM, EN_SAFETY_TMRS, FORCE_IBATDIS, **EN_CHG (→ 1)**, EN_HIZ (→ 0), FORCE_PMID_DIS, EN_EXTILIM (→ 1), TS_IGNORE (→ 0) and **ADC_EN (→ 0)** return to their power-on values. |
| Register reset (REG_RST) | Every field marked "reset by REG_RESET" returns to default, and the timers reset. The datasheet doesn't list VINDPM, Q1_FULLON, Q4_FULLON or BATFET_CTRL_WVBUS as affected. |
| Adapter removed | IINDPM goes back to 3.2 A. |
| Adapter plugged in | EN_HIZ is cleared. This also wakes the chip from ship mode or shutdown, with all registers at default. |
| Leaving ship mode, battery UVLO recovery, power-on | All registers return to default. |
| One-shot ADC conversion finishes | ADC_EN clears. |
| TS_IGNORE = 1 | The TS ADC channel is forced off. |
| Writing ADC_AVG_INIT = 1 | Reads back as 0 (seen on REV 2 silicon). |

`main.c` handles the important cases:

- After a watchdog event, it re-applies the whole configuration.
- After an input re-attaches, it re-applies the input limits and ADC settings.

---

## 8. Application notes

### Charge disabled vs HIZ vs shutdown vs ship mode

- **Charge disabled** (EN_CHG = 0 or CE high):
  - The converter still powers SYS from VBUS.
  - The BATFET is off but can switch on to supplement SYS from the battery.
  - IBAT reads 0 in this state. On the test board SYS sat at VBAT + 50 mV, matching the datasheet.
- **HIZ** (EN_HIZ = 1):
  - The input FETs are off and VBUS is high impedance.
  - The battery runs SYS through the BATFET.
  - REGN and the ADC are suspended. I2C still works.
- **Battery only:**
  - There is no valid input, and the BATFET is on.
  - Quiescent current is about 1.5 µA with the ADC off, or about 260 µA with it on.
- **Ship mode:**
  - The BATFET is off, SYS has no power and I2C is off.
  - Battery drain is about 0.15 µA.
  - It ends with QON or an adapter plug-in, and registers come back at their defaults.
- **Shutdown:**
  - The BATFET is off and I2C is off.
  - Battery drain is about 0.1 µA.
  - The chip only accepts it with no input present. QON is ignored, and only an adapter plug-in wakes the chip.
- **System power reset:**
  - The BATFET switches off for about 430 ms, which power-cycles SYS.
  - With an adapter present, it's ignored unless BATFET_CTRL_WVBUS = 1.

### Solar input

- The chip holds the input at a set voltage (VINDPM) and current (IINDPM). Setting VINDPM near the panel's maximum-power voltage gives a reasonable fixed-voltage operating point. It isn't MPPT.
- To do proper MPPT, run the algorithm in your application:
  - read VBUS and IBUS in one burst with `bq25628e_read_input_power()`
  - adjust with `bq25628e_step_input_voltage_limit()` or `bq25628e_step_input_current_limit()`
  - use `vindpm_regulation` and `iindpm_regulation` in the status to tell when the chip is limiting the input
- Use 10- to 12-bit ADC resolution for this. Each channel takes 7.5–30 ms.
- Limits to design around:
  - **Input voltage.** The input range is 3.9–18 V, with a 26 V absolute maximum. VBUS_OVP trips at 18.5 V by default, or 6.4 V on the low setting. **The panel's open-circuit voltage must stay below the OVP threshold at the coldest temperature you expect.**
  - **Weak sources.** The chip checks the source by pulling 10 mA, and needs VBUS > 3.7 V to accept it.
  - **Low input.** The converter stops if VBUS drops below VBAT + V_SLEEP.
  - **VINDPM tracking.** With tracking on, VINDPM never goes below VBAT + 400 mV.
  - **Panel dropout.** When the panel output collapses (night, heavy shade), the chip treats it as an adapter removal and resets IINDPM to 3.2 A. Re-apply your limits when the input comes back.
  - **Minimum current limit.** The lowest IINDPM is 100 mA.

### Power bank

- **The BQ25628E handles:**
  - charging
  - the NVDC power path (SYS held at VSYSMIN, or VBAT + 50 mV)
  - battery voltage and current readings (IBAT is negative when discharging)
  - discharge over-current protection (IBAT_PK 6 or 12 A, plus a fixed 6 A BATFET limit)
  - battery UVLO
  - BATFET control and the low-power modes
- **You need external hardware for:** the 5 V boost converter, its enable and current limit, and USB port and load detection.
- **Discharge current** only shows on IBAT while the ADC is running and EN_CHG = 1. IBAT reads 0 when charging is disabled. A fuel gauge such as the MAX17055 gives a better discharge measurement.

### Thermistor

- The TS comparators compare the TS voltage against a percentage of the TS_BIAS reference.
- The temperatures in the enum names assume a 103AT NTC with RT1 ≈ 5.24 kΩ and RT2 ≈ 30.3 kΩ.
- To use a different NTC:
  1. Calculate RT1 and RT2 with datasheet equations (1) and (2), using the 0 °C and 60 °C points.
  2. Get the threshold percentages from `bq25628e_get_ts_thresholds()`.
  3. Convert each percentage to thermistor resistance with `bq25628e_ts_percent_to_ntc_ohm()`.
  4. Look up the temperature in your thermistor's R-T table.
- The same helper converts live TS ADC readings to thermistor resistance.

---

## 9. Hardware notes and limitations

- **I2C clock.** Run the bus at **100 kHz**.
  - The chip needs at least 90 µs between any two START conditions, and longer setup times for repeated STARTs at 400 kHz and 1 MHz. Register reads always use a repeated START, and ESP-IDF can't stretch that setup time.
  - The driver enforces a gap (100 µs by default) between its own transactions and warns if SCL is above 100 kHz.
  - Other devices on the same bus (such as the MAX17055 on the test board) also generate STARTs the charger sees, so keep the whole bus at 100 kHz.
- **Addresses.** The charger is fixed at 0x6A, so one per bus. The MAX17055 is at 0x36 in ESP-IDF's 7-bit addressing (0x6C is the 8-bit form), so there's no conflict.
- **Pull-ups.** Fit 10 kΩ pull-ups on SDA, SCL, INT, PG and STAT.
- **CE pin.** CE must be driven or strapped; never leave it floating.
- **ADC availability.**
  - The ADC won't start unless VBUS > V_POORSRC or VBAT > VBAT_LOWV. In that case `configure_adc()` returns `ESP_ERR_INVALID_STATE`.
  - On battery alone, with the TS channel on, the ADC also needs VBAT > 3.2 V.
- **Q4_FULLON.** While it's set, the chip enforces ICHG ≥ 80 mA, IPRECHG ≥ 80 mA and ITERM ≥ 60 mA. The driver rejects lower values.
- **Termination at low currents.** The ITERM comparator is only accurate to about ±17 % at 50 mA, and the IBAT ADC has 4 mA steps with no accuracy figure in the datasheet. In testing, the charger stayed in CV taper with IBAT reading just under ITERM, so treat values near the threshold as approximate. The top-off timer, or a slightly higher ITERM, helps if termination matters.
- **Typical values.** ADC conversion times, timer durations and TS threshold percentages are the datasheet's typical figures.
- **Battery settings in `main.c`.** These match the test cell only. Take VREG, ICHG and the JEITA settings from your own cell's datasheet.

---

## 10. Register verification checklist

Each register below was checked against the datasheet's field table. The masks, shifts, writable masks and reset values were also cross-checked with a script against the datasheet text. An asterisk (*) marks a reset value that disagrees with the datasheet's own field table; see the notes below.

| Addr | Register | Width | Access | Reset | Fields / encoding |
|---|---|---|---|---|---|
| 0x02 | Charge Current Limit | 16 LE | R/W | 0100h | ICHG[10:5], 40 mA/LSB, 40–2000 mA; halved on watchdog expiry; min 80 mA with Q4_FULLON |
| 0x04 | Charge Voltage Limit | 16 LE | R/W | 0D20h | VREG[11:3], 10 mV/LSB, 3500–4800 mV |
| 0x06 | Input Current Limit | 16 LE | R/W | 0A00h | IINDPM[11:4], 20 mA/LSB, 100–3200 mA; reset on adapter removal |
| 0x08 | Input Voltage Limit | 16 LE | R/W | 0E60h | VINDPM[13:5], 40 mV/LSB, 3800–16800 mV |
| 0x0E | Minimal System Voltage | 16 LE | R/W | 0B00h | VSYSMIN[11:6], 80 mV/LSB, 2560–3840 mV |
| 0x10 | Pre-charge Control | 16 LE | R/W | 0018h | IPRECHG[7:3], 10 mA/LSB, 10–310 mA; min 80 mA with Q4_FULLON |
| 0x12 | Termination Control | 16 LE | R/W | 0010h | ITERM[7:2], 5 mA/LSB, 5–310 mA; min 60 mA with Q4_FULLON |
| 0x14 | Charge Control | 8 | R/W | 06h | Q1_FULLON 7, Q4_FULLON 6, ITRICKLE 5, TOPOFF_TMR 4:3, EN_TERM 2, VINDPM_BAT_TRACK 1, VRECHG 0 |
| 0x15 | Charge Timer Control | 8 | R/W | 0Ch | DIS_STAT 7, reserved 6:4, TMR2X_EN 3, EN_SAFETY_TMRS 2, PRECHG_TMR 1, CHG_TMR 0 |
| 0x16 | Charger Control 0 | 8 | R/W | A1h | EN_AUTO_IBATDIS 7, FORCE_IBATDIS 6, EN_CHG 5, EN_HIZ 4, FORCE_PMID_DIS 3, WD_RST 2 (self-clearing), WATCHDOG 1:0 |
| 0x17 | Charger Control 1 | 8 | R/W | 4Fh* | REG_RST 7 (self-clearing), TREG 6, SET_CONV_FREQ 5:4, SET_CONV_STRN 3:2, reserved 1, VBUS_OVP 0 |
| 0x18 | Charger Control 2 | 8 | R/W | 04h | reserved 7:5, PFM_FWD_DIS 4, BATFET_CTRL_WVBUS 3, BATFET_DLY 2, BATFET_CTRL 1:0 |
| 0x19 | Charger Control 3 | 8 | R/W | C4h | IBAT_PK 7:6 (00/01 reserved), VBAT_UVLO 5, reserved 4:3, EN_EXTILIM 2, CHG_RATE 1:0 |
| 0x1A | NTC Control 0 | 8 | R/W | 0Dh | TS_IGNORE 7, reserved 6:4, TS_ISET_WARM 3:2, TS_ISET_COOL 1:0 |
| 0x1B | NTC Control 1 | 8 | R/W | 25h | TS_TH1_TH2_TH3 7:5, TS_TH4_TH5_TH6 4:2, TS_VSET_WARM 1:0 |
| 0x1C | NTC Control 2 | 8 | R/W | 3Fh | reserved 7, TS_VSET_SYM 6, TS_VSET_PREWARM 5:4, TS_ISET_PREWARM 3:2, TS_ISET_PRECOOL 1:0 |
| 0x1D | Charger Status 0 | 8 | R | 00h | ADC_DONE 6, TREG 5, VSYS 4, IINDPM 3, VINDPM 2, SAFETY_TMR 1, WD 0 |
| 0x1E | Charger Status 1 | 8 | R | 00h | CHG_STAT 4:3, VBUS_STAT 2:0 |
| 0x1F | FAULT Status 0 | 8 | R | 00h | VBUS_FAULT 7, BAT_FAULT 6, SYS_FAULT 5, TSHUT 3, TS_STAT 2:0 |
| 0x20 | Charger Flag 0 | 8 | R, clear-on-read | 00h | same layout as 0x1D |
| 0x21 | Charger Flag 1 | 8 | R, clear-on-read | 00h | CHG_FLAG 3, VBUS_FLAG 0 |
| 0x22 | FAULT Flag 0 | 8 | R, clear-on-read | 00h | VBUS 7, BAT 6, SYS 5, TSHUT 3, TS 0 |
| 0x23–0x25 | Mask registers | 8 | R/W | 00h | same layout as the flag registers |
| 0x26 | ADC Control | 8 | R/W | 30h | ADC_EN 7, ADC_RATE 6, ADC_SAMPLE 5:4, ADC_AVG 3, ADC_AVG_INIT 2 |
| 0x27 | ADC Function Disable 0 | 8 | R/W | 00h | IBUS 7, IBAT 6, VBUS 5, VBAT 4, VSYS 3, TS 2, TDIE 1, VPMID 0 (1 = disabled) |
| 0x28 | IBUS ADC | 16 LE | R | 0 | [15:1] signed, 2 mA/LSB, ±4000 mA |
| 0x2A | IBAT ADC | 16 LE | R | 0 | [15:2] signed, 4 mA/LSB, −7500 to +4000 mA; 0x8000 = conversion aborted |
| 0x2C / 0x2E | VBUS / VPMID ADC | 16 LE | R | 0 | [14:2], 3.97 mV/LSB, 0–18000 mV |
| 0x30 / 0x32 | VBAT / VSYS ADC | 16 LE | R | 0 | [12:1], 1.99 mV/LSB, 0–5572 mV |
| 0x34 | TS ADC | 16 LE | R | 0 | [11:0], 0.0961 % of bias per LSB |
| 0x36 | TDIE ADC | 16 LE | R | 0 | [11:0] signed, 0.5 °C/LSB, −40 to 140 °C |
| 0x38 | Part Information | 8 | R | 02h* | PN 5:3 (4h = BQ25628E), DEV_REV 2:0 |

16-bit registers are little-endian and are always written as one 2-byte transaction. Fields that span both bytes are updated with a 16-bit read-modify-write, so neighbouring bits are never disturbed.

### Datasheet discrepancies and how they are handled

1. **REG0x17 reset value.** The datasheet prints 4Fh, but the field table adds up to 4Dh. The driver never writes the reserved bit 1.
2. **REG0x38 reset value.** The datasheet prints 02h, but the part-number field for the BQ25628E is 4h. The ID check looks at PN only.
3. **VBUS_OVP low setting.** The register description says 6.3 V; the electrical table says 6.4 V typical.
4. **TS_BIAS short.** The text says TS_STAT = 0x3 on a TS_BIAS short. In the register table, 011 is "cool" and 111 is "bias fault". The driver decodes per the register table.
5. **TS_VSET_SYM.** It's a 1-bit field documented with 2-bit codes. The driver treats it as one bit.
6. **RT1 / RT2.** Section 8.3.5.4.2 gives 5.23 kΩ / 30.1 kΩ; the register tables give 5.24 kΩ / 30.31 kΩ.
7. **Multi-read example.** It starts at 0x01, but the documented map starts at 0x02. The driver never accesses 0x00 or 0x01.
8. **EN_EXTILIM.** The description names the BQ25628 and BQ25629. It works on the BQ25628E, which also has the ILIM pin.
9. **ADC_AVG_INIT.** It's documented as a normal read/write bit, but on REV 2 silicon a written 1 reads back as 0. It is excluded from write verification, after it caused verify failures on hardware.
10. **Reserved bits.** On REV 2 silicon, REG0x15 bit 4 and REG0x1A bits 6:4 read as 1, although the datasheet says 0. The driver writes them back unchanged, so this doesn't cause problems.
