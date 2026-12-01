# pa_ctl backend — technical documentation

*Русская версия: [DOCUMENTATION.ru.md](DOCUMENTATION.ru.md)*

This document describes the firmware of the **pa_ctl backend**: the controller that sits inside
an HF solid-state power amplifier (kW class), measures everything that matters, protects the
transistors and the LPF, drives cooling, selects the low-pass filter and talks to the
frontend (ESP32 display / web UI) over a UART JSON protocol.

Everything below is taken from the source code in `Core/Src` / `Core/Inc`. When the code and
this document disagree, the code wins — please fix the document.

- Hardware: <https://oshwlab.com/enthru/pa_ctl>
- Frontend: <https://github.com/enthru/pa_ctl_frontend>

---

## Contents

1. [Overview](#1-overview)
2. [Hardware interface](#2-hardware-interface)
3. [Firmware architecture](#3-firmware-architecture)
4. [Measurements](#4-measurements)
5. [Operating states and the key-up sequence](#5-operating-states-and-the-key-up-sequence)
6. [Protection system](#6-protection-system)
7. [Band detection and LPF selection](#7-band-detection-and-lpf-selection)
8. [Cooling and temperature sensors](#8-cooling-and-temperature-sensors)
9. [UART protocol](#9-uart-protocol)
10. [Settings and calibration reference](#10-settings-and-calibration-reference)
11. [Calibration procedure](#11-calibration-procedure)
12. [Persistent storage (FLASH)](#12-persistent-storage-flash)
13. [Building and flashing](#13-building-and-flashing)
14. [Known limitations](#14-known-limitations)

---

## 1. Overview

| | |
|---|---|
| MCU | STM32F405RGTx, Cortex-M4F @ 168 MHz |
| Protection loop | 50 kHz ISR (every 20 µs) |
| Measured | forward / reflected output power, exciter (input) power, SWR, supply voltage, supply current, DC input power, efficiency, plate (heatsink) and water temperature, exciter frequency |
| Controlled | PTT to the PA, antenna/PTT relay, PA power (`PWR_CTL`), LPF band (4-bit BCD), pump and fan PWM |
| Link | USART3, 115200 8N1, JSON, one object per line |

The backend works on its own — all protections run without a frontend. The frontend is needed
to arm the amplifier (`enabled`), change settings / calibration, select a band manually and
reset alarms.

Design principles:

- **Fail safe.** Any doubt about a measurement (dead sensor, frozen ADC, stale temperature,
  unknown band) is an alarm, not a guess.
- **Protection first.** The protection loop is preempted only by the ≤ 2 µs 1-Wire bit
  interrupts, never waits for anything, and nothing in the firmware masks interrupts for
  longer than a few instructions.
- **No RF into the wrong filter.** Full drive is held off on every key-up until the exciter
  frequency has been verified against the selected LPF.

---

## 2. Hardware interface

### Analog inputs (ADC1, continuous scan, circular DMA)

| ADC buffer index | Pin | Signal |
|---|---|---|
| 0 | PA0 | FWD — forward power detector |
| 1 | PA1 | REV — reflected power detector |
| 2 | PA2 | IFWD — exciter (input) forward power detector |
| 3 | PA3 | VOLTAGE — supply voltage divider |
| 4 | PA4 | CURRENT — ACS hall current sensor output |
| 5 | PA5 | RESERVED — spare, only reported in debug mode |

### Digital I/O

| Pin | Name | Direction | Function |
|---|---|---|---|
| PC4 | PTT_IN | in | PTT from the exciter / footswitch (active high as read by the firmware) |
| PC6 | HF_IN | in | RF sample, squared, clocks TIM8 (frequency counter) |
| PB4 | PTT_OUT | out | PTT to the PA |
| PB6 | PTT_RELAY | out | antenna (TX/RX) relay |
| PB5 | PWR_CTL | out | PA power enable |
| PA9 / PA10 / PA11 / PA12 | BCD1 / BCD2 / BCD4 / BCD8 | out | LPF band code |
| PA15 | PWM_FAN | out | fan PWM (TIM2 CH1, 10 kHz) |
| PB3 | PWM_PUMP | out | pump PWM (TIM2 CH2, 10 kHz) |
| PB13 | DS1 | 1-Wire | DS18B20 plate (heatsink) sensor |
| PB12 | DS2 | 1-Wire | DS18B20 water sensor |
| PB10 / PB11 | USART3 TX / RX | — | frontend link |
| PC10 | UART4 TX | — | boot message (`pa_ctl_light started`) |
| PC0…PC3 | BCD*_IN | in | band code input from the exciter (configured, not used yet) |
| PC13 | BTN | in | button (configured, not used yet) |

### LPF band code (BCD lines, BCD1 = LSB)

| Band | 160m | 80m | 60m | 40m | 30m | 20m | 17m | 15m | 12m | 10m | 6m |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Code | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 8 | 9 |

12 m and 10 m share one filter (code 8). An unknown band outputs code 0.

---

## 3. Firmware architecture

### Timers

| Timer | Rate | Role |
|---|---|---|
| TIM5 | 50 kHz | protection ISR → `process_data()` |
| TIM4 | ~2.22 Hz | telemetry flag every tick, temperature-sensor step every second tick (~1.1 Hz) |
| TIM8 | free-running | 16-bit counter of HF_IN edges, sampled by the TIM5 ISR |
| TIM2 | 10 kHz | PWM for fan (CH1) and pump (CH2) |
| TIM9 / TIM12 | 1 µs tick | 1-Wire bit timing for the plate / water sensor |
| IWDG | ~1 s | independent watchdog |

### Interrupt priorities (preemption, group 4)

| Priority | IRQ | Why |
|---|---|---|
| 0 (highest) | TIM9, TIM12 | 1-Wire bit timing (µs accuracy) |
| 1 | TIM5 | protection |
| 2 | USART3, its RX DMA, TIM4 | housekeeping |
| 3 | ADC DMA | error interrupt only |

`TIM5_IRQHandler` is a bare handler: it clears the update flag and calls `process_data()`
directly (no HAL dispatch), to keep the 50 000 entries/s cheap and jitter-free. TIM9/TIM12 do
the same for the 1-Wire driver.

1-Wire is above protection on purpose. The 1-Wire slot edges are driven from the TIM9/TIM12
interrupts and must land within ~1 µs. When TIM5 was on top, `process_data()` (~5 µs)
delayed them by its whole duration: measured read-slot sampling up to 16.9 µs after the
falling edge (spec < 15 µs), read-low pulses of 0.5…10 µs, write-1 low up to 15.8 µs. The water
sensor (long cable, slow rise) then read `1` bits as `0`, failing about half of its reads and
causing false `water_sensor` / `plate_sensor` alarms. With 1-Wire on top every slot stays
within ±0.5 µs and the CRC failures are gone. The 1-Wire interrupt body takes ≤ 2 µs and runs
only during a transfer (a few ms every ~0.9 s), so a protection tick is delayed by at most
~4 µs — no tick is lost (20 µs period), and this is negligible next to the 60 µs trip
confirmation and the 200 µs filter.

### Data flow

```
ADC1 scan ──circular DMA──► adc_dma_buffer[6]        (hardware, no interrupt)
                                   │
TIM5 50 kHz ──► process_data() ────┤ scale → EMA filter → protection → PTT/relay/PWR_CTL
                                   └ HF_IN count → 100 µs ring for band detection
main loop ──► band detection, temperature sensors, liveness checks, UART commands,
              telemetry (TIM4 flag)
USART3 RX (DMA + IDLE) ──► command parser ──► settings / calibration / state
```

The ADC DMA transfer-complete interrupt is disabled: the DMA refreshes the buffer on its own
and the protection ISR reads it directly at 50 kHz.

### Main loop (each iteration)

1. Refresh the watchdog.
2. 2 s after boot set `startup_complete` (protection and arming are blocked before that).
3. Send telemetry if TIM4 asked for it.
4. If a band check is pending (`getfreq_flag`) — run the band detector (section 7).
5. Every second TIM4 tick — advance both DS18B20 state machines; on a good reading update the
   temperature and auto-PWM.
6. Temperature-sensor liveness check.
7. ADC liveness recovery (restart the ADC after an overrun, only when TX is off).
8. Process a received UART frame.

---

## 4. Measurements

All values are computed in the 50 kHz ISR.

### Raw input

```
V_pin = adc_count × 3.3 × 1.03 / 4095          (1.03 = fixed ADC reference correction)
```

### Power (forward, reflected, input)

Diode detectors are treated as square-law, with a separate coefficient **per band**:

```
P_fwd = V_fwd² × <band>_fwd
P_rev = V_rev² × <band>_rev
P_inp = V_ifwd² × <band>_ifwd
```

On an unknown band all coefficients are 0, so all powers read 0.

### Supply voltage and current

```
voltage = V_pin3 × voltage_coeff
current = (acs_zero − V_pin4 × current_coeff) / acs_sens
psu_power = voltage × current
```

Note the sign: the current sensor output **falls** as current rises (`acs_zero` is the
sensor output at 0 A, `acs_sens` its sensitivity in V/A).

### Filtering

Every quantity goes through a one-pole EMA, `y += 0.1 × (x − y)` at 50 kHz, i.e. time
constant ≈ 200 µs. After filtering: powers below 0.1 W are forced to 0, input power is
capped at 100 W.

### Derived values

- **Efficiency** `coeff = forward_power / psu_power × 100 %` (0 when `psu_power ≤ 1 W`).
  Reflected power is deliberately **not** subtracted — see [6.6](#66-efficiency-coeff).
- **SWR** is computed only for telemetry, in the main loop:
  `Γ = √(P_rev / P_fwd)`, `SWR = (1 + Γ)/(1 − Γ)`, clamped to 1.00…99.99, reported as 1.0 when
  either power is ≤ 0.1 W. The protection uses an equivalent threshold without square roots
  (section 6.3).

---

## 5. Operating states and the key-up sequence

### State flags

| Flag | Set by | Meaning |
|---|---|---|
| `startup_complete` | main loop, 2 s after boot | before it nothing can be armed and protections are idle |
| `enabled` | frontend (`{"state":{"enabled":true}}`) | amplifier armed; accepted only when no alarm and after startup; cleared by every alarm |
| `protection_enabled` | frontend | protections on (default **on**, RAM-only — every reset turns it back on). Switching **on** is accepted in any state, also while keyed; switching **off** is refused while `enabled` or `ptt` |
| `alarm` | any protection | latched until reset by the frontend |
| `ptt` | ISR | PTT request is active and allowed (shown in telemetry; may be true before the relay closes) |
| `autoband` | setting | LPF follows the measured exciter frequency — with protection on **or off** |
| `band_mask` | calibration | enabled bands; a disabled band is never selected |

`PWR_CTL` (PA power) is on exactly while `enabled && startup_complete`. Any alarm clears
`enabled`, so it also removes PA power.

### PTT sources

- `PTT_IN` pin (exciter / footswitch);
- `force_ptt` — `{"state":{"ptt":true}}` from the frontend (accepted only when `enabled` and no
  alarm; cleared by every alarm).

PTT is honoured only if `enabled && !alarm && !flash_busy`; otherwise PTT_OUT and the relay are
held low.

### Key-up sequence

```
PTT asserted (rising edge)
 ├─ ptt_edge_seq++, tx_start = now (TX time-out starts)
 ├─ getfreq_flag = protection_enabled || autoband → main loop starts band detection
 ├─ 30 ms relay/LPF settle timer starts
 │
 │  … relay held OPEN while getfreq_flag is set …
 │
 ├─ band locked (or manual band + protection off) → getfreq_flag cleared
 │     (if autoband switched the LPF, the 30 ms timer restarts now)
 ├─ 30 ms elapsed and getfreq_flag clear
 │     → PTT_OUT = 1, PTT_RELAY = 1
 │     → efficiency and "no output" checks are blanked for 50 ms
 ▼
TX
PTT released → PTT_OUT = 0, PTT_RELAY = 0 immediately, pending band search abandoned
```

The exciter therefore sees the antenna relay open until the band is verified: on SSB the
first syllable may go out unamplified while the band is being locked. This is intended.

---

## 6. Protection system

### 6.1 Overview

Most checks live in `process_data()` (50 kHz). They run only while
**`protection_enabled && !alarm && startup_complete`**. When a check trips,
`trigger_alarm()`:

1. drops `PTT_OUT` and `PTT_RELAY`, clears `ptt` and `force_ptt`;
2. clears `enabled` (→ `PWR_CTL` goes low at the end of the same ISR tick);
3. sets `alarm = true`, records the time, writes `alert_reason`.

While `alarm` is set, every ISR tick re-asserts PTT off, so the amplifier cannot be keyed
until the alarm is reset **and** the amplifier is re-armed. If several checks trip in the same
tick, the reason of the last one evaluated is reported.

### 6.2 Summary table

| `alert_reason` | Condition | Confirmation | Active when |
|---|---|---|---|
| `swr` | `P_rev > ((max_swr−1)/(max_swr+1))² × P_fwd` | 3 samples (60 µs); first 20 ms after relay command: 1 ms unless `P_rev > 0.5 × P_fwd` | `P_fwd ≥ swr_min_power` |
| `current` | `current > max_current` | 3 samples | always* |
| `voltage` | `voltage > max_voltage` | 3 samples | always* |
| `ipower` | `input_power > max_input_power` | 3 samples | always* |
| `plate_temp` | `plate_temp > max_plate_temp` | immediate | always*, amp `enabled` |
| `water_temp` | `water_temp > max_water_temp` | immediate | always*, amp `enabled` |
| `band` | current band is unknown | immediate | always* |
| `adc` | ADC overrun (conversions stopped) | immediate | always* |
| `coeff` (fast) | efficiency `< min_coeff` | 3 samples | TX, relay closed, `P_fwd > 100 W`, after 50 ms blank, `psu_power > 1 W` |
| `coeff` (window) | `ΣP_fwd / ΣP_dc < 12 %` over ticks with `P_dc > 600 W` | 2 windows of 100 ms | TX, relay closed, ≥ 1 ms of such ticks in the window |
| `cur_sensor` | peak `current < 2 A` in a window | 3 windows of 100 ms | TX, relay closed, window peak `P_fwd > 100 W` |
| `volt_sensor` | `voltage < 30 V` | 10 samples (200 µs) | TX, relay closed, `P_fwd > 100 W`, after 50 ms key-up blank |
| `eff_high` | `Σ(P_fwd − P_rev) / ΣP_dc > 90 %` over a window | 3 windows of 100 ms | same as `cur_sensor`, window peak `current ≥ 2 A` |
| `no_output` | `P_fwd < 5 W` and `current > 2 A` | 300 ms | TX, relay closed, after 50 ms blank |
| `plate_sensor` / `water_sensor` | no good reading for 15 s | — | always*, amp `enabled` (main loop) |
| `wrong_band` | autoband off, measured band ≠ selected band | pair lock | key-up band check |
| `band` (autoband on) / `unk_freq_on_tx` (autoband off) | exciter frequency stable and outside every ham band | 16 pairs | key-up band check |
| `band_off` | exciter frequency locked in a band disabled in `band_mask` | pair lock | key-up band check, **also with protection off** if autoband is on |
| `tx_timeout` | PTT held ≥ `tx_timeout` s | — | **always, even with protection off** |

\* "always" = whenever `protection_enabled && startup_complete` and no alarm yet. "TX, relay
closed" = `ptt` set and the 30 ms key-up delay is over.

When protection is switched on (also in the middle of a transmission) or the protection block
re-arms after an alarm reset, all counters, windows and blanks start clean and the per-sample
sensor checks / fast `coeff` get a fresh 50 ms settle; SWR, current, voltage, input power,
temperature and band checks act from the first tick. With a manual band, an over that was
keyed with protection off is not band-checked retroactively — the next key-up is.

### 6.3 Over-limit checks (SWR, current, voltage, input power)

These catch fast overloads. A value must exceed its limit on **3 consecutive 20 µs samples**;
any sample within limits resets the counter. Reaction time is ≈ 60 µs after the filtered value
crosses the threshold (the 200 µs EMA adds a little for a marginal overload, much less for a
hard step).

**SWR.** `SWR > N` is equivalent to `P_rev/P_fwd > ((N−1)/(N+1))²`. The threshold is
precomputed when settings change, and compared as `P_rev > thr × P_fwd`, so the ISR needs no
square root and no division. Examples: `max_swr = 2` → reflected > 11.1 % of forward;
`max_swr = 3` → > 25 %.

The SWR check runs only while `P_fwd ≥ swr_min_power` (default 100 W, settable 10…500 W).
Below that the REV detector offset / noise floor dominates the ratio and would trip
falsely at key-up and in quiet SSB passages. The counter is reset whenever power is below the
gate.

**Relay make.** The output relay always closes under the exciter's RF (the band check needs
it). RF reaches the coupler 9.4…11.5 ms after the relay command, and at that instant a short
reflection burst can appear on any band — measured `P_rev/P_fwd` 0.15…0.27 (SWR 2.2…3.1),
decaying below 0.1 within ~0.3 ms — which used to trip `swr` falsely now and then. For the
first **20 ms after the relay command** a moderate mismatch must therefore persist **1 ms**
(≈ 3× the burst). A severe one (`P_rev > 0.5 × P_fwd`, SWR > ~5.8; an open or shorted antenna
gives 0.8…1.0) still trips on the normal 3 samples. The MRFE6VP61K25H is rated for 65:1 at
full power, so 1 ms of moderate mismatch is harmless. Outside the window nothing changes.

### 6.4 Temperature limits

`plate_temp > max_plate_temp` or `water_temp > max_water_temp` trips immediately (the values
themselves change only on a validated sensor reading, every ~1.8 s, see section 8) — **while
the amplifier is enabled**. A disabled amplifier cannot transmit; checking it then made the
alarm re-trip the instant it was reset (the temperature is still high), so the operator could
not leave the alarm screen even to change the limit. Now the reset sticks while the amp is
off; enabling it while still too hot trips again in the same tick, before `PWR_CTL` / PTT
come on.

### 6.5 Band and ADC

- **`band`** — `current_band_id` is unknown. Protects against running with zero power
  coefficients (all powers would read 0, blinding the SWR/efficiency checks). Resetting this
  alarm also restores `default_band`.
- **`adc`** — the ISR checks the sticky `OVR` flag of ADC1 on every tick. An overrun (or a DMA
  error, which leads to one) stops conversions and freezes `adc_dma_buffer`; every other check
  would then silently work on stale data. The fault is latched; the main loop restarts the ADC
  only once TX is guaranteed off (alarm raised, or protection off / still starting).

### 6.6 Efficiency (`coeff`)

`coeff = P_fwd / P_dc`. A broken LPF, a wrong-band LPF or a damaged output stage makes the
transistors draw DC while little RF gets through → low efficiency → alarm `coeff`. This is the
backstop for the band interlock. Two checks raise it:

**Fast (per sample)** — below `min_coeff` (default 50 %, settable 30…90 %) for 3 samples.
Effective on a steady carrier (tune, CW, digital modes). On SSB voice its 100 W gate flaps on
every syllable and the 50 ms blank keeps re-arming, so it practically never runs there.

**Windowed (SSB-capable)** — over each 100 ms of relay-closed time, the sums `ΣP_fwd` and
`ΣP_dc` are taken **only over samples where the PA draws more than 600 W DC**. If such samples
add up to ≥ 1 ms and `ΣP_fwd / ΣP_dc < 12 %` in 2 such windows in a row → `coeff`. Windows
without enough driven samples (pauses) are neutral. Sums of energy are not affected by the
current sensor's lag (~3 ms) or by the envelope shape, and the gate is on DC input rather than
on output, so a fault that collapses the output does not switch the check off. Measured
healthy minimum on SSB: 22 % (80 m), 25 % (17 m), 27 % (30 m), 43 % (10 m); carrier 57…59 %; a
wrong or broken LPF gives a few %. The 12 % floor and the 600 W gate are compile-time
constants (`COEFF_WIN_*` in `process_data.c`).

Reflected power is not subtracted: antenna mismatch is the SWR check's job, and should not
push efficiency down as well.

Fast-check gating:
- only during TX with the relay closed and `P_fwd > 100 W` (at low power efficiency is
  meaningless);
- a **50 ms blank** after the relay closes and every time `P_fwd` rises through 100 W (bias,
  rails and filters settle);
- only while `P_dc > 1 W` — if the DC measurement collapses, the specific sensor checks below
  report the cause instead of a vague `coeff`.

### 6.7 Sensor plausibility checks

These detect a **dead or lying sensor**, which would otherwise disable other protections
without any symptom. They use their own counters and never delay the main checks.
`cur_sensor` and `eff_high` run on the same 100 ms windows as the windowed `coeff`, so they
work on SSB; `volt_sensor` and `no_output` are per-sample after the 50 ms key-up blank only.

They are gated on real output (`P_fwd > 100 W`, for the window checks: window peak), *not* on
`P_dc`: a dead current or voltage sensor makes `P_dc ≈ 0`, and a gate on `P_dc` would skip
exactly the case to be caught.

| Reason | Fault it catches | Why the confirmation time |
|---|---|---|
| `cur_sensor` | window with real RF output but peak `current < 2 A` → ACS sensor dead / disconnected | 3 windows (300 ms); measured healthy peak in such windows ≥ 8 A |
| `volt_sensor` | transmitting but `voltage < 30 V` → voltage sensor dead or supply collapsed | 10 samples (200 µs): no lag problem |
| `eff_high` | net efficiency over a window `Σ(P_fwd − P_rev)/ΣP_dc > 90 %` — physically impossible (average efficiency never exceeds the peak one), so current or voltage reads low | 3 windows (300 ms); energy sums are immune to the ACS lag; measured max 75.5 % (10 m carrier). Skipped when `cur_sensor` applies |
| `no_output` | `current > 2 A` but `P_fwd < 5 W` during TX → dead FWD detector, transistor conducting without RF (bias / thermal runaway), shorted output device | 300 ms: exciter drops RF a few ms before releasing PTT while the current reading decays; own 50 ms settle after relay close |

`eff_high` uses net power `P_fwd − P_rev`: only the power that leaves through the coupler is
bounded by DC input. Forward power alone also includes the wave bouncing between a mismatched
antenna and the PA, so `P_fwd / P_dc` can exceed 90 % with healthy sensors under high SWR.

`no_output`'s 2 A floor must stay above the PA's keyed quiescent current, so that SSB pauses
(bias on, no drive) do not trip it. All these thresholds are compile-time constants in
`process_data.c` and depend on the installation.

**Not detected:** a REV detector that fails *low*. "No reflection" is indistinguishable from
a dead REV channel. That needs detector liveness monitoring or an independent hardware SWR
trip.

### 6.8 Temperature-sensor liveness

A DS18B20 that stops answering would freeze the last temperature and blind the
over-temperature checks. If either sensor has no accepted reading for **15 s** (~8 missed
reads):

- auto-PWM drives pump and fan to 100 % (always, independent of protection);
- alarm `plate_sensor` or `water_sensor` is raised (when `protection_enabled &&
  startup_complete` and the amp is `enabled` — same reasoning as 6.4).

The check runs on every main-loop pass, so enabling the amp while the sensor stays dead
trips again at once. **Both sensors are mandatory.**

### 6.9 TX time-out timer

Counts from every PTT rising edge (pin or `force_ptt`). If PTT is still held after
`tx_timeout` seconds (default 180, 10…1800) → alarm `tx_timeout`. This check runs
**regardless of `protection_enabled`**: a stuck footswitch or a hung / rebooted frontend with
`force_ptt` latched must not transmit forever in any mode.

### 6.10 Infrastructure protections

| Mechanism | What it does |
|---|---|
| **Fault fail-safe** | `NMI`, `HardFault`, `MemManage`, `BusFault`, `UsageFault` and `Error_Handler` first drop `PTT_OUT`, `PTT_RELAY`, `PWR_CTL` with one `GPIOB->BSRR` write, then spin until the watchdog resets the MCU. Without this the outputs would hold their state for up to ~1 s. |
| **Watchdog (IWDG)** | LSI, ~1 s, refreshed every main-loop pass, started after the (blocking) sensor init. A hang resets into the safe state (`enabled = false`, PTT off, protection on). |
| **FLASH write interlock** | Erasing the config sector stalls the CPU for 1–4 s, including the protection ISR. Saving is refused while `enabled` or `ptt` (`{"error":"busy_tx"}`); during the save `flash_busy` holds PTT and the relay off, and the IWDG window is widened to ~16 s and restored afterwards. |
| **Band change under TX** | `{"state":{"band":…}}` refuses an actual band change while `ptt`. The LPF is never hot-switched under power. |
| **Input validation** | Unknown band names are rejected (`band`, `default_band`). Integer settings are parsed as `long` and clamped *before* narrowing (so `-1` cannot wrap to 255). Floats are clamped to their ranges. |
| **Config integrity** | CRC-protected FLASH image; corrupt image → safe defaults (section 12). |
| **Edge-sequenced band check** | `getfreq_flag` is cleared only if no new PTT edge arrived since the measurement started, so PTT bounce or a fast re-key can never let the relay close without a frequency check. |

### 6.11 Alarm reset

1. Wait ≥ 1 s after the alarm (earlier requests are ignored).
2. Send `{"state":{"alarm_reset":true}}`. For a `band` alarm, the band is reset to `default_band`.
   A plain `"alarm"` key is ignored, so an ordinary state packet (band, enable, PTT) can never
   clear an alarm by accident.
3. Send `{"state":{"enabled":true}}` in a **separate** packet (inside one packet `enabled` is
   evaluated before `alarm_reset`, so it is still refused there).

If the cause persists (band still unknown, ADC…), the alarm trips again immediately.
Temperature and temperature-sensor alarms are checked only while the amp is enabled, so their
reset sticks (settings can be changed) and they re-trip on the next **Enable** if the cause
persists.

### 6.12 What `protection_enabled = false` disables

Intended for calibration and bench work. Disabled: everything in 6.2 except `tx_timeout`
and the autoband band check; with a **manual** band also the key-up band check (the relay
closes 30 ms after PTT on whatever LPF is selected); the temperature-sensor alarm (pump/fan
still go to 100 % on a stale sensor). **With autoband on, the band detection, LPF selection
and the `band` / `band_off` alarms run regardless of protection** — previously protection
off also bypassed autoband, so the PA could transmit into whatever LPF was last selected.
Still active: TX time-out, fault fail-safe, watchdog, FLASH interlock, refusal of band change
under TX. `protection_enabled` is RAM-only and is on after every reset.

---

## 7. Band detection and LPF selection

### Measurement

TIM8 counts HF_IN edges continuously and is never stopped. The protection ISR latches
`TIM8->CNT` as its very first instruction (fixed entry latency → jitter-free windows) and,
after all protection decisions of that tick, stores the count difference every 5 ticks —
exactly **100 µs** — into a 1024-entry ring (≈102 ms of history). One count = 10 kHz.
Cost: a few instructions per tick; no interrupt is ever masked.

### Why 100 µs windows and pairs

On SSB the counter is exact only while the RF envelope is above the HF_IN input threshold.
In envelope dips periods are lost and the count reads **low**, anywhere between 0 and the true
value. Recordings on this board (40/20/10 m SSB, ~700 W peaks) showed only 1–3 % of 1 ms
windows exact, but 47–62 % of 100 µs windows (a carrier: 100 %).

Wrong windows are random and rarely repeat, so the unit of evidence is a **pair**: two
adjacent windows agreeing within 1 % (at least 2 counts). Windows below 1 MHz are treated as
"no RF".

### Decision

- Non-agreeing windows are skipped and reset nothing.
- A pair on a different frequency replaces the candidate.
- **8 pairs** agreeing with the candidate → the band is taken from the **mean** count of those
  pairs (~1 kHz resolution, a single window only resolves 10 kHz).
- Mean inside a ham band → `FREQ_LOCKED`.
- Mean outside every band → keep collecting; at **16 pairs** → `FREQ_OUT_OF_BAND`.
- The search lives for the whole key-up (until a new PTT edge), so pauses between syllables
  keep the evidence. Typical lock: ~1 ms on a carrier; on SSB on the first syllable that
  holds 8 good pairs, otherwise the next (~0.2–0.3 s).

### Result handling (main loop)

| Result | autoband on | autoband off |
|---|---|---|
| no signal / undecided | keep waiting, relay held open, no alarm (normal SSB pause) | same |
| locked, band disabled in `band_mask` | alarm `band_off`, relay never closes | same |
| locked | select the measured band, drive BCD lines; if the band changed, restart the 30 ms settle; then release the relay | if the measured band ≠ selected band → alarm `wrong_band`, otherwise release the relay |
| out of band | alarm `band` | alarm `unk_freq_on_tx` |

PTT release before a lock abandons the search cleanly. The LPF is chosen once per key-up and
held. With autoband the search runs whether protection is on or off; with a manual band it
runs only with protection on.

**Enabled bands (`band_mask`).** Bands can be switched off on the calibration page (no LPF
fitted, not wanted). A disabled band is refused as `{"state":{"band":…}}` and as
`default_band`, and a lock on it raises `band_off` instead of selecting it. Disabling the
current default or selected band moves it to the lowest enabled band (on save, so never
under TX). At least one band always stays enabled.

### Band edges

Each edge is widened by 3 kHz (counter resolution + SSB audio excursion):

| Band | Range, kHz |
|---|---|
| 160m | 1800–2000 |
| 80m | 3500–4000 |
| 60m | 5330–5405 |
| 40m | 7000–7300 |
| 30m | 10100–10150 |
| 20m | 14000–14350 |
| 17m | 18068–18168 |
| 15m | 21000–21450 |
| 12m | 24890–24990 |
| 10m | 28000–29700 |
| 6m | 50000–54000 |

### Debug statistics

In debug mode telemetry carries
`"fsrch":{"st":"none|wait|lock|oob","rf_ms":…,"pairs":…,"t_ms":…,"hz":…}` for the current /
last search: ms with RF, number of agreeing pairs, ms from search start to decision (0 =
undecided), frequency.

---

## 8. Cooling and temperature sensors

### DS18B20 sensors

- Two sensors on separate 1-Wire buses: **plate** (PB13) and **water** (PB12), 12-bit
  resolution.
- Non-blocking driver; bit timing from TIM9 / TIM12 interrupts. Each sensor delivers a reading
  about every 1.8 s (conversion request and read on alternate ~1.1 Hz ticks).
- A reading is accepted only with a good CRC and no bus error, and only if the config byte
  has bits 0..4 set (always so on a DS18B20). A DQ line shorted to GND passes reset as
  "presence" and reads all zeros with a valid CRC — that would decode as 0.00 °C, keep the
  15 s liveness check satisfied and blind the over-temperature alarm; now it is rejected and
  the `plate_sensor` / `water_sensor` alarm fires.
- Values of exactly **0.00 °C** and **85.00 °C** need 3 consecutive reads: 85.00 is the
  power-on value a sensor returns *with a valid CRC* after being reset mid-cycle. A real 85 °C
  trips the over-temperature alarm long before.
- Timing: presence sampled 70 µs after reset release, read slot = 3 µs low + sample at 11 µs.
  If an ISR runs late, the driver forces a timer update so a phase is never stretched to the
  full 16-bit period.

### Automatic PWM

Both pump and fan follow the **plate** temperature:

```
T ≤ min_*_speed_temp       → 10 %
min < T < max              → 10 % + 90 % × (T − min) / (max − min)
T ≥ max_*_speed_temp       → 100 %
T ≤ 0 °C or min ≥ max      → 100 %
sensor stale (15 s)        → 100 %
```

Pump uses `min/max_pump_speed_temp`, fan `min/max_fan_speed_temp`. Duty is updated on each
accepted plate reading. Auto mode is currently always on (the `auto_pwm_*` keys force it);
manual `pwm_pump` / `pwm_cooler` values are accepted only when auto mode is off.

---

## 9. UART protocol

USART3, 115200 8N1. Each packet is one JSON object terminated by `\n`. RX frames are
delimited by line idle; several packets in one burst are split on `\n` and handled one by one,
each with its own response. RX buffer: 2048 bytes. The parser is a simple key search; nested
objects are not interpreted, key names must be unique within a packet.

### 9.1 Telemetry (backend → frontend, ~2.2 Hz)

```json
{"status":{"fwd":812.345,"ref":10.120,"trxfwd":2.110,"swr":1.250,"current":32.100,
"voltage":50.200,"water_temp":31.250,"plate_temp":42.500,"coeff":50.400,"rsrv":0.000,
"alarm":false,"alert_reason":"","state":true,"ptt":true,"band":"20m","pwm_pump":45,
"pwm_cooler":38,"auto_pwm_pump":true,"auto_pwm_fan":true,"protection_enabled":true,
"debug":false,"bands":2047}}
```

| Field | Unit | Meaning |
|---|---|---|
| `fwd`, `ref` | W | **peak** (PEP) forward output power since the previous frame / reflected power at that same instant |
| `trxfwd` | W | peak exciter (input) power since the previous frame |
| `swr` | — | SWR of that `fwd`/`ref` pair |
| `current`, `voltage` | A, V | supply: **peak** current since the previous frame / voltage at that instant |
| `water_temp`, `plate_temp` | °C | temperatures |
| `coeff` | % | efficiency `P_fwd / P_dc` from the frame's peak values (protection uses live values) |
| `rsrv` | V | reserve ADC channel (debug mode only, else 0) |
| `alarm`, `alert_reason` | — | latched alarm and its reason (section 6.2) |
| `state` | — | `enabled` (armed) |
| `ptt` | — | PTT active and allowed |
| `band` | — | selected LPF band |
| `pwm_pump`, `pwm_cooler` | % | current duty |
| `auto_pwm_pump`, `auto_pwm_fan`, `protection_enabled`, `debug` | — | mode flags |
| `bands` | — | `band_mask`: enabled bands, bit *b* = band *b* (160m = bit 0 … 6m = bit 10) |

Telemetry is sent from its own buffer by interrupt and does not block the main loop; a frame is
skipped if the previous transmission is still in progress.

**Debug mode** (`{"state":{"debug":true}}`, RAM-only): same layout, but `fwd`, `ref`,
`trxfwd`, `voltage`, `current`, `rsrv` carry raw **pin voltages** of ADC channels 0, 1, 2, 3,
4, 5 (4 decimals), `swr` and `coeff` are 0, and `fsrch` is appended. Only reporting changes —
protection keeps running on the real values, so debug mode is safe under TX.

### 9.2 Commands (frontend → backend)

| Packet | Response |
|---|---|
| `{"state":{…}}` | `{"response":"state updated"}` |
| `{"settings":{…}}` | `{"response":"settings updated"}` / `{"error":"busy_tx"}` / `{"error":"flash"}` |
| `{"calibration":{…}}` | `{"response":"calibration updated"}` / `{"error":"busy_tx"}` / `{"error":"flash"}` |
| `{"command":{"value":"settings"}}` | `{"settings":{…}}` with all current settings |
| `{"command":{"value":"calibration"}}` | `{"calibration":{…}}` with all coefficients (~830 bytes) |
| anything else | `{"error":"unknown packet type"}` / `{"error":"unknown command"}` / `{"error":"command value not found"}` |

`busy_tx`: settings and calibration are only saved while not armed and not keyed.
`flash`: the FLASH write failed — new values are active in RAM but will not survive a reset.

### 9.3 `state` keys

All keys optional.

| Key | Effect |
|---|---|
| `ptt` | `force_ptt` (only when enabled and no alarm) |
| `band` | select LPF band; only known, **enabled** band names; an actual change is refused while `ptt` |
| `enabled` | arm / disarm; only when no alarm and after startup |
| `protection_enabled` | protections on / off (RAM only). On: any time, also while keyed. Off: refused while `enabled` or `ptt` |
| `alarm_reset` | `true` resets the alarm (≥ 1 s after it was raised); send only on an explicit operator reset. `alarm` is ignored |
| `debug` | debug telemetry on / off (RAM only) |
| `pwm_pump`, `pwm_cooler` | manual duty 1…100 %, only when auto mode is off |
| `auto_pwm_pump`, `auto_pwm_fan` | currently always forces auto mode on |

---

## 10. Settings and calibration reference

### Settings (`{"settings":…}`, persisted)

| Key | Default | Range | Unit | Meaning |
|---|---|---|---|---|
| `max_swr` | 2 | 1…10 | — | SWR trip level (integer) |
| `swr_min_power` | 100 | 10…500 | W | SWR check active from this forward power |
| `max_current` | 40 | 1…70 | A | over-current trip |
| `max_voltage` | 55 | 1…70 | V | over-voltage trip |
| `max_input_power` | 3 | 1…10 | W | exciter over-drive trip |
| `min_coeff` | 50 | 30…90 | % | minimum efficiency |
| `max_plate_temp` | 80 | 10…200 | °C | plate over-temperature |
| `max_water_temp` | 60 | 10…100 | °C | water over-temperature |
| `min_pump_speed_temp` / `max_pump_speed_temp` | 20 / 55 | 10…90 | °C | pump PWM ramp |
| `min_fan_speed_temp` / `max_fan_speed_temp` | 20 / 70 | 10…200 | °C | fan PWM ramp |
| `tx_timeout` | 180 | 10…1800 | s | TX time-out timer |
| `autoband` | false | bool | — | LPF follows exciter frequency |
| `default_band` | `20m` | enabled band name | — | band at boot and after a `band` alarm reset |

Out-of-range values are clamped; `max_*_speed_temp` is raised to `min_*` if lower.

### Calibration (`{"calibration":…}`, persisted)

| Key | Default | Range | Meaning |
|---|---|---|---|
| `<band>_fwd`, `<band>_rev`, `<band>_ifwd` | 173 / 173 / 14.285 | 1…1000 | W per V² for each band (`160m_fwd` … `6m_ifwd`, 33 keys) |
| `voltage_coeff` | 18.4 | 1…50 | supply V per pin V |
| `current_coeff` | 1.0 | 0.1…50 | scale of the current-sensor pin voltage |
| `acs_zero` | 1.0 | 0…10 | current-sensor output at 0 A, V |
| `acs_sens` | 0.04 | 0.001…1 | current-sensor sensitivity, V/A |
| `rsrv_coeff` | 1.0 | 1…1000 | reserve channel (stored, not used) |
| `band_mask` | 2047 | 1…2047 | enabled bands, bit *b* = band *b* (160m = bit 0 … 6m = bit 10) |

Absent keys keep their stored values.

---

## 11. Calibration procedure

Do this with the amplifier into a dummy load and a reference wattmeter / voltmeter / ammeter.
Turn on debug mode to see the raw pin voltages.

1. **Voltage.** `voltage_coeff = V_supply_measured / V_pin(voltage)`.
2. **Current zero.** With the PA idle and no current flowing, read the `current` pin voltage:
   `acs_zero = V_pin × current_coeff` (with `current_coeff` = 1, just the pin voltage).
3. **Current sensitivity.** At a known current `I`:
   `acs_sens = (acs_zero − V_pin × current_coeff) / I`.
4. **Power, per band.** At a known output power `P` (reference wattmeter) read the FWD pin
   voltage: `<band>_fwd = P / V_fwd²`. The same for `<band>_ifwd` with the exciter power and the
   IFWD voltage. For `<band>_rev` either use a known mismatch, or reverse the coupler / swap
   the detectors at a known power.
5. Send the coefficients in a `{"calibration":…}` packet (amplifier disarmed), turn debug off
   and check against the reference.

Because detectors are only approximately square-law, calibrate near the power you actually
use. Protection can be switched off during calibration — remember that `tx_timeout` still
applies.

---

## 12. Persistent storage (FLASH)

Configuration lives in FLASH sector 11 (`0x080E0000`), 280-byte image:

| Offset | Content |
|---|---|
| 0…47 | thresholds, PWM temperatures, `autoband`, `default_band` |
| 48 | signature `0x55AA1234` |
| 52…115 | `max_input_power`, legacy low/mid/high power coefficients, voltage/current/reserve coefficients, `min_coeff`, ACS zero/sensitivity |
| 116 | CRC1 over 0…115 |
| 120 | `tx_timeout` |
| 124 | CRC2 over 0…123 |
| 128 | `swr_min_power` |
| 132 | CRC3 over 0…131 |
| 136…267 | per-band FWD/REV/IFWD coefficients, 11 bands × 12 bytes |
| 268 | CRC4 over 0…267 |
| 272 | `band_mask` |
| 276 | CRC5 over 0…275 |

**Loading.** No signature → defaults are written. The newest present CRC is verified
(CRC5 → CRC4 → CRC3 → CRC2 → CRC1); a mismatch loads safe defaults instead of corrupt calibration.
Fields after the newest valid CRC take defaults, so images from older firmware load cleanly
(per-band coefficients are then seeded from the legacy low/mid/high groups). A CRC1 of
`0xFFFFFFFF` marks a pre-CRC image, which is trusted by its signature. New fields are always
appended with a new CRC; existing offsets never move, so newer images still load on older
firmware.

**Saving.** The whole image is built in RAM and all CRCs are computed from RAM (not from a
readback, which would "validate" a failed write). Then: erase, program values → signature →
CRC1…CRC5 (a power loss mid-save leaves the image invalid, never half-valid), and finally
compare FLASH with the RAM image. Any failure → `{"error":"flash"}`. The interlocks around
saving are described in 6.10.

---

## 13. Building and flashing

STM32CubeIDE project; toolchain *GNU Tools for STM32* (arm-none-eabi-gcc 14.3). The Debug
configuration is built at **-O2** (no `DEBUG` define); at -O0 the protection ISR was about an
order of magnitude heavier. `.cproject` and `Debug/` are not under git, so set -O2 in the
project properties when importing.

Command-line build of the generated makefile:

```sh
cd Debug && make -j8 all     # with the STM32 toolchain bin/ in PATH
```

Output: `Debug/pa_ctl.elf`. Flash with STM32CubeIDE, `st-flash` or OpenOCD.

There is no automated test suite; validation is done live via telemetry (debug mode) and the
frontend.

---

## 14. Known limitations

- **REV detector failing low is not detected** (6.7).
- **12 m and 10 m share one LPF** (BCD code 8).
- **Windowed efficiency threshold is fixed** (12 % over `P_dc > 600 W`), chosen from healthy
  measurements only: a real wrong-LPF fault cannot be staged with protection on (the band
  interlock blocks it).
- **Temperature protection is slow by nature**: a new reading every ~1.8 s, sensor-loss
  detection after 15 s.
- **HF_IN sensitivity**: on quiet SSB the band lock may take until a louder syllable; the
  first syllable may go out unamplified.
- **Any `{"state":…}` packet with `"alarm":false`** older than 1 s resets the alarm; the
  frontend must only send it on an explicit user action.
- Sensor-check thresholds (2 A, 30 V, 90 %, 5 W, 100 W) are compile-time constants tuned for
  one installation; adjust `process_data.c` for a different amplifier.
