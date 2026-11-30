#include "process_data.h"
#include "variables.h"
#include "frequency_measurement.h"
#include "main.h"
#include "set_functions.h"
#include <math.h>
#include <string.h>
#include "adc.h"
#include "default_values.h"   // ADC_SCALE_FACTOR
#include <stdio.h>

// Cached band power coefficients — set by process_data_on_band_change(), never in ISR
static float c_fwd = 0.0f, c_rev = 0.0f, c_inp = 0.0f;

// Precomputed reciprocal of acs_sens — replaces FP divide in hot path
static float c_inv_acs_sens = 1.0f;

// SWR > N  ⟺  rev/fwd > ((N-1)/(N+1))²  — avoids sqrtf in ISR
static float swr_thresh_ratio_sq = 0.0f;

// Minimum forward power (W) for the SWR check. Below it the REV detector offset / noise
// floor dominates and rev/fwd is meaningless (false "swr" at key-up / quiet SSB).
static float c_swr_min_power = (float)DEFAULT_SWR_MIN_POWER;

// TX time-out timer, in ms (tx_timeout seconds, cached so the ISR does no multiply).
// A single aligned 32-bit word, so the main-context store is atomic for the ISR.
// Starts at the default so the timer is armed even before the first config publish.
static volatile uint32_t c_tx_timeout_ms = (uint32_t)DEFAULT_TX_TIMEOUT * 1000u;
// Tick of the current PTT rising edge. Only touched inside the ISR; always written on the
// rising edge before it is read (last_ptt is false whenever PTT is not asserted).
static uint32_t tx_start = 0;

void process_data_on_band_change(void) {
    // Compute the new coefficient set into locals first, then publish it to the
    // ISR-visible cache atomically — otherwise the 50 kHz process_data() could read
    // a half-updated {fwd,rev,inp} triple and mis-scale power/SWR/coeff for one sample.
    // Per-band calibration. BAND_UNKNOWN -> zero coefficients (power reads 0; with
    // protection on the "band" alarm fires anyway).
    float f = 0.0f, r = 0.0f, i = 0.0f;
    Band_t b = current_band_id;
    if ((unsigned)b < BAND_CAL_COUNT) {
        f = band_fwd_coeff[b];  r = band_rev_coeff[b];  i = band_ifwd_coeff[b];
    }

    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    c_fwd = f; c_rev = r; c_inp = i;
    __set_PRIMASK(pm);
}

void process_data_on_config_change(void) {
    float inv = (acs_sens != 0.0f) ? (1.0f / acs_sens) : 1.0f;
    float r = ((float)max_swr - 1.0f) / ((float)max_swr + 1.0f);
    float thr = r * r;
    uint32_t tot = tx_timeout;
    if (tot < TX_TIMEOUT_MIN || tot > TX_TIMEOUT_MAX) tot = DEFAULT_TX_TIMEOUT;
    uint32_t smp = swr_min_power;
    if (smp < SWR_MIN_POWER_MIN || smp > SWR_MIN_POWER_MAX) smp = DEFAULT_SWR_MIN_POWER;

    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    c_inv_acs_sens = inv;
    swr_thresh_ratio_sq = thr;
    c_tx_timeout_ms = tot * 1000u;
    c_swr_min_power = (float)smp;
    __set_PRIMASK(pm);

    process_data_on_band_change();
}

float voltage_to_current(float voltage) {
    return (acs_zero - voltage) * c_inv_acs_sens;
}

static bool ptt_gpio_active = false;

static inline void disable_ptt(void) {
    last_ptt = false;
    ptt = false;
    force_ptt = false;
    if (ptt_gpio_active) {
        ptt_gpio_active = false;
        HAL_GPIO_WritePin(PTT_OUT_GPIO_Port, PTT_OUT_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(PTT_RELAY_GPIO_Port, PTT_RELAY_Pin, GPIO_PIN_RESET);
    }
}

void trigger_alarm(void) {
    disable_ptt();
    enabled = false;
    alarm = true;
    alarm_time = HAL_GetTick();
}

typedef struct {
    float y;
    uint8_t initialized;
} ema_filter_t;

__attribute__((always_inline))
static inline float ema_update(ema_filter_t *f, float x, float alpha) {
    if (!f->initialized) {
        f->y = x;
        f->initialized = 1;
        return x;
    }
    f->y += alpha * (x - f->y);
    return f->y;
}

// tau = 1/(alpha * 50000) = 200 us — fast enough for PA protection
#define FILT_ALPHA_SLOW  0.10f

#define PROT_TRIGGER_COUNT  3

#define CHECK_PROT(val, threshold, counter, reason)  \
    if ((val) > (float)(threshold)) {                \
        if (++(counter) >= PROT_TRIGGER_COUNT) {     \
            (counter) = 0;                           \
            trigger_alarm();                         \
            strcpy(alert_reason, (reason));          \
        }                                            \
    } else {                                         \
        (counter) = 0;                               \
    }

// Sensor / hard-fault plausibility checks. They confirm over more samples than the
// transient-overload checks above: a dead sensor or a conducting-but-not-producing PA is
// a *persistent* condition, so a longer confirmation buys strong false-trip immunity at
// negligible latency cost (10 * 20us = 200us). Independent counters — these never affect
// when the main SWR/current/voltage/ipower checks fire.
#define SENSOR_TRIGGER_COUNT  10

#define CHECK_SENSOR(cond, counter, reason)          \
    if (cond) {                                      \
        if (++(counter) >= SENSOR_TRIGGER_COUNT) {   \
            (counter) = 0;                           \
            trigger_alarm();                         \
            strcpy(alert_reason, (reason));          \
        }                                            \
    } else {                                         \
        (counter) = 0;                               \
    }

static ema_filter_t f_fwd_slow  = {0};
static ema_filter_t f_rev_slow  = {0};
static ema_filter_t f_inp_slow  = {0};
static ema_filter_t f_cur_slow  = {0};
static ema_filter_t f_volt_slow = {0};

static uint8_t cnt_swr   = 0;
static uint8_t cnt_cur   = 0;
static uint8_t cnt_inp   = 0;
static uint8_t cnt_volt  = 0;
static uint8_t cnt_coeff = 0;

// Blanking window for coeff after relay close: 2500 * 20us = 50ms
#define COEFF_BLANK_COUNT 2500
static uint32_t coeff_blank = 0;
static bool fwd_above = false;  // edge detection for forward_power > 100W

// Sensor-check state. keyup_blank is a settle window after relay close for the
// load-independent "current without output" check (bias/rail still ramping right after
// key-up). Same 50 ms as coeff. Thresholds are deliberately conservative — healthy
// operation never approaches them.
#define KEYUP_BLANK_COUNT 2500   // 2500 * 20us = 50ms
static uint32_t keyup_blank = 0;
// Checks that compare current against RF power use the long CUR_LAG_CONFIRM_COUNT -> 16-bit.
static uint16_t cnt_noout  = 0;
static uint16_t cnt_curlow = 0;
static uint8_t cnt_voltlow = 0;
static uint16_t cnt_effhigh = 0;

#define NOOUT_FWD_MAX    5.0f    // "no output": forward power below this (W) ...
#define NOOUT_CUR_MIN    2.0f    // ... while DC current exceeds this (A)          -> fault
#define LOAD_CUR_MIN     2.0f    // real output (>100W) but current below this (A) -> ACS dead
#define TX_VOLT_MIN     30.0f    // transmitting but supply reads below this (V)   -> V sensor / rail
#define COEFF_MAX_PCT   90.0f    // efficiency above this is physically impossible -> under-read

// Checks that compare the DC current against RF power (no_output, cur_sensor, eff_high) must
// hold for 300 ms (15000 * 20 us), not SENSOR_TRIGGER_COUNT. The ACS current sensor responds
// with different dynamics than the FWD/REV coupler detectors, so whenever RF stops while PTT is
// still held (the exciter drops its carrier a few ms before releasing PTT, SSB/CW pauses) the
// two disagree for a few ms: power ~0 while current is still decaying -> false no_output, and
// during the decay itself the current reading can fall faster than the forward-power reading
// -> apparent efficiency > 90 % -> false eff_high on efficient bands. Both were seen at every
// PTT release on real hardware (not at key-up). The faults these
// target (bias runaway, dead FWD detector, shorted device, dead/under-reading current sensor)
// are persistent; a dangerous current is still cut by max_current in 60 us.
#define CUR_LAG_CONFIRM_COUNT  15000u

#define CHECK_CUR_LAG(cond, counter, reason)         \
    if (cond) {                                      \
        if (++(counter) >= CUR_LAG_CONFIRM_COUNT) {  \
            (counter) = 0;                           \
            trigger_alarm();                         \
            strcpy(alert_reason, (reason));          \
        }                                            \
    } else {                                         \
        (counter) = 0;                               \
    }

static bool delay_active = false;
// volatile: also written from the main loop by process_data_restart_keyup_delay().
static volatile uint32_t delay_start = 0;
static bool pwr_ctl_active = false;

__attribute__((always_inline))
static inline void compute_powers(float v_fwd, float v_rev, float v_inp,
                                  float *out_fwd, float *out_rev, float *out_inp)
{
    if (c_fwd == 0.0f) {
        *out_fwd = 0.0f;
        *out_rev = 0.0f;
        *out_inp = 0.0f;
        return;
    }
    *out_fwd = v_fwd * v_fwd * c_fwd;
    *out_rev = v_rev * v_rev * c_rev;
    *out_inp = v_inp * v_inp * c_inp;
}

static inline float compute_swr(float fwd, float rev) {
    if (fwd > 0.1f && rev > 0.1f) {
        float rc = sqrtf(rev / fwd);
        if (rc >= 1.0f) return 99.99f;
        return (1.0f + rc) / (1.0f - rc);
    }
    return 1.0f;
}

static inline float clamp_swr(float s) {
    if (s < 1.0f)   return 1.0f;
    if (s > 99.99f)  return 99.99f;
    return s;
}

// Restart the 30 ms key-up delay from "now". Called by the main loop right after autoband
// switched the LPF to a different band, BEFORE it clears getfreq_flag: the relay gate in
// process_data() then waits a full delay for the LPF relays to settle instead of closing
// within one 20 us tick of the BCD lines changing (the original delay was counted from the
// PTT edge and had long expired by the time the band locked). A single aligned 32-bit
// store, so no IRQ gate is needed.
void process_data_restart_keyup_delay(void) {
    delay_start = HAL_GetTick();
}

float process_data_get_swr(void) {
    return clamp_swr(compute_swr(forward_power, reverse_power));
}

// Telemetry peak hold (PEP). Telemetry goes out at ~2.2 Hz, but forward_power follows the
// SSB envelope with a 200 us EMA (as protection needs) — sampling it once per frame gave a
// random point of the voice envelope (anything from the pause floor to the syllable peak).
// So the ISR keeps the peak forward power since the last frame, plus the reverse power seen
// at that same tick (a coherent pair for SWR — two independent peaks need not coincide), and
// the input-drive peak. Reporting only: the protection checks never read these.
static float tel_fwd_pk = 0.0f;
static float tel_rev_pk = 0.0f;
static float tel_inp_pk = 0.0f;
// Peak DC current over the same interval and the supply voltage at that tick (the rail sags
// hardest at peak current). The ACS lags the FWD coupler by ms, far less than a frame, so
// the current peak lands in the same frame as the power peak and fwd/current/coeff agree.
static float tel_cur_pk = 0.0f;
static float tel_volt_at_cur_pk = 0.0f;

void process_data_take_peaks(tel_peaks_t *pk) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    pk->fwd  = tel_fwd_pk;
    pk->rev  = tel_rev_pk;
    pk->inp  = tel_inp_pk;
    pk->cur  = tel_cur_pk;
    pk->volt = tel_volt_at_cur_pk;
    tel_fwd_pk = 0.0f;
    tel_rev_pk = 0.0f;
    tel_inp_pk = 0.0f;
    tel_cur_pk = -1.0f;     // < any reading: the next tick always sets cur and volt
    __set_PRIMASK(primask);
}

float process_data_swr_of(float fwd, float rev) {
    return clamp_swr(compute_swr(fwd, rev));
}

void process_data(void) {
    // HF_IN edge count latched first thing: fixed ISR-entry latency -> jitter-free 100 us
    // windows. A single load; the store into the ring happens after the protection below.
    uint16_t freq_cnt = (uint16_t)TIM8->CNT;

    // Read the DMA buffer directly (circular DMA keeps it fresh). This removes the
    // ~130 kHz ADC transfer-complete ISR that previously refreshed adc_data on every
    // scan; process_data() is the only consumer and runs at 50 kHz, so scaling here
    // is both cheaper and more deterministic for the protection loop.
    // ADC liveness: OVR is sticky until the main loop restarts the ADC (see adc_fault).
    if (ADC1->SR & ADC_SR_OVR) {
        adc_fault = true;
    }

    float raw_v0 = adc_dma_buffer[0] * ADC_SCALE_FACTOR;   // FWD detector
    float raw_v1 = adc_dma_buffer[1] * ADC_SCALE_FACTOR;   // REV detector
    float raw_v2 = adc_dma_buffer[2] * ADC_SCALE_FACTOR;   // Input FWD detector
    float raw_v3 = adc_dma_buffer[3] * ADC_SCALE_FACTOR;   // Voltage sense
    float raw_v4 = adc_dma_buffer[4] * ADC_SCALE_FACTOR;   // Current sense (ACS)

    float raw_fwd = 0.0f, raw_rev = 0.0f, raw_inp = 0.0f;
    compute_powers(raw_v0, raw_v1, raw_v2, &raw_fwd, &raw_rev, &raw_inp);

    float raw_cur     = voltage_to_current(raw_v4 * current_coeff);
    float raw_voltage = raw_v3 * voltage_coeff;

    forward_power = ema_update(&f_fwd_slow,  raw_fwd,     FILT_ALPHA_SLOW);
    reverse_power = ema_update(&f_rev_slow,  raw_rev,     FILT_ALPHA_SLOW);
    input_power   = ema_update(&f_inp_slow,  raw_inp,     FILT_ALPHA_SLOW);
    current       = ema_update(&f_cur_slow,  raw_cur,     FILT_ALPHA_SLOW);
    voltage       = ema_update(&f_volt_slow, raw_voltage, FILT_ALPHA_SLOW);

    if (forward_power < 0.1f) forward_power = 0.0f;
    if (reverse_power < 0.1f) reverse_power = 0.0f;
    if (input_power   < 0.1f) input_power   = 0.0f;
    if (input_power > 100.0f) input_power   = 100.0f;

    // Telemetry PEP hold (reporting only, see process_data_take_peaks()).
    if (forward_power > tel_fwd_pk) {
        tel_fwd_pk = forward_power;
        tel_rev_pk = reverse_power;
    }
    if (input_power > tel_inp_pk) tel_inp_pk = input_power;
    if (current > tel_cur_pk) {
        tel_cur_pk = current;
        tel_volt_at_cur_pk = voltage;
    }

    // Amplifier efficiency = RF forward out / DC in. reverse_power is deliberately NOT
    // subtracted: coeff measures the PA+LPF path (a broken or wrong-band LPF makes the PA
    // draw DC while little forward gets through -> low coeff -> alarm, the backstop to the
    // autoband interlock). Antenna mismatch is a separate concern caught by the SWR check
    // via reverse_power, so it must not also depress coeff.
    psu_power = voltage * current;
    if (psu_power > 1.0f) {
        coeff = (forward_power / psu_power) * 100.0f;
    } else {
        coeff = 0.0f;
    }

    if (protection_enabled && !alarm && startup_complete) {

        if (adc_fault) {
            // Conversions stopped: every power/current/voltage value is frozen, so none of
            // the checks below can be trusted.
            trigger_alarm();
            strcpy(alert_reason, "adc");
        }

        if (current_band_id == BAND_UNKNOWN) {
            trigger_alarm();
            strcpy(alert_reason, "band");
        }

        if (forward_power >= c_swr_min_power) {
            // Only above swr_min_power (setting, default 100 W): below it the REV detector
            // offset / noise floor makes the ratio meaningless and would false-trip.
            // rev/fwd > thresh  ⟺  rev > thresh*fwd  (fwd > 0 here). Multiply instead
            // of divide — one VDIV.F32 (~14 non-pipelined cycles) off the 50 kHz path.
            CHECK_PROT(reverse_power, swr_thresh_ratio_sq * forward_power, cnt_swr, "swr")
        } else {
            cnt_swr = 0;
        }
        CHECK_PROT(voltage,     max_voltage,      cnt_volt, "voltage")
        CHECK_PROT(current,     max_current,      cnt_cur,  "current")
        CHECK_PROT(input_power, max_input_power,  cnt_inp,  "ipower")

        if (water_temp > (float)max_water_temp) {
            trigger_alarm();
            strcpy(alert_reason, "water_temp");
        }
        if (plate_temp > (float)max_plate_temp) {
            trigger_alarm();
            strcpy(alert_reason, "plate_temp");
        }

        // Gate on REAL OUTPUT (forward > 100 W), NOT on psu_power. The dead-sensor checks
        // below target faults that collapse psu_power (= voltage*current) to ~0 — a dead
        // ACS reading ~0 A, a dead V sensor reading ~0 V. Gating them on psu_power > 1.0f
        // would skip this whole block in exactly those cases and the fault would go
        // undetected. psu_power validity is applied only to the generic КПД floor below.
        if (ptt && !delay_active && forward_power > 100.0f) {
            if (!fwd_above) {
                fwd_above = true;
                coeff_blank = COEFF_BLANK_COUNT;
            }
            if (coeff_blank > 0) {
                coeff_blank--;
                cnt_coeff = 0; cnt_curlow = 0; cnt_voltlow = 0; cnt_effhigh = 0;
            } else {
                // Efficiency floor — existing КПД protection. Only meaningful when the DC
                // measurement is valid (psu_power > 1); when it has collapsed, the specific
                // dead-sensor checks below raise cur_sensor/volt_sensor instead of a vague
                // "coeff", so keep this one gated.
                if (psu_power > 1.0f && coeff < (float)min_coeff) {
                    if (++cnt_coeff >= PROT_TRIGGER_COUNT) {
                        cnt_coeff = 0;
                        trigger_alarm();
                        strcpy(alert_reason, "coeff");
                    }
                } else {
                    cnt_coeff = 0;
                }
                // Sensor plausibility while producing real output:
                //   cur_sensor  — real forward power but ~no DC current  -> ACS dead
                //   volt_sensor — transmitting but supply reads dead      -> V sensor / rail
                //   eff_high    — impossibly high efficiency              -> current/voltage under-read
                // eff_high uses NET power (fwd - rev), not coeff: only the power that passes
                // the coupler is bounded by DC input (P_dc = heat + (fwd - rev)). fwd alone
                // also carries the wave bouncing between antenna and PA output, so under a
                // mismatch fwd/P_dc can exceed the limit with healthy sensors. Matched load:
                // rev ~ 0, identical to coeff. Multiply instead of divide (psu_power > 1).
                CHECK_CUR_LAG(current < LOAD_CUR_MIN, cnt_curlow,  "cur_sensor")
                CHECK_SENSOR(voltage < TX_VOLT_MIN,   cnt_voltlow, "volt_sensor")
                CHECK_CUR_LAG(psu_power > 1.0f &&
                              (forward_power - reverse_power) * 100.0f > COEFF_MAX_PCT * psu_power,
                              cnt_effhigh, "eff_high")
            }
        } else {
            fwd_above = false;
            cnt_coeff = 0; cnt_curlow = 0; cnt_voltlow = 0; cnt_effhigh = 0;
        }

        // "Current without RF output" — cause-agnostic hard fault: a dead FWD detector, a
        // transistor conducting DC with no RF (bias / thermal runaway), or a shorted output
        // device. It lives in the no-output region, so it sits OUTSIDE the forward>100W gate
        // above and uses its own key-up settle (keyup_blank). The 2 A floor is above the
        // keyed quiescent bias, so SSB pauses (bias current, no drive) never trip it; a real
        // runaway holds current high and does.
        if (ptt && !delay_active) {
            if (keyup_blank > 0) {
                keyup_blank--;
                cnt_noout = 0;
            } else {
                CHECK_CUR_LAG(forward_power < NOOUT_FWD_MAX && current > NOOUT_CUR_MIN,
                              cnt_noout, "no_output")
            }
        } else {
            cnt_noout = 0;
        }
    }

    if (alarm) {
        disable_ptt();
        enabled = false;
    }

    if ((PTT_IN_GPIO_Port->IDR & PTT_IN_Pin) || force_ptt) {
        if (enabled && !alarm && !flash_busy) {
            uint32_t now = HAL_GetTick();
            ptt = true;
            if (!last_ptt) {
                // Rising edge of PTT: request a frequency measurement BEFORE the relay
                // closes. The relay gate below waits for !getfreq_flag, so the main loop
                // measures the exciter frequency and selects the correct LPF band (or
                // raises a band alarm) while full RF is still held off. Prevents keying
                // a kW into the wrong low-pass filter — the primary transistor safeguard.
                // With protection disabled (calibration / bench work) the check is
                // bypassed and the relay closes after the usual 30 ms delay.
                ptt_edge_seq++;
                getfreq_flag = protection_enabled;
                delay_active = true;
                delay_start = now;
                tx_start = now;
                last_ptt = true;
            }
            // TX time-out timer: any PTT source (PTT_IN or force_ptt from the frontend),
            // regardless of protection_enabled — a stuck key (hung/rebooted frontend with
            // force_ptt latched, shorted footswitch) must not transmit forever. Counted
            // from the PTT edge. Raises an alarm, so re-keying needs alarm reset + enable;
            // the next PTT edge then starts a fresh timer.
            if (now - tx_start >= c_tx_timeout_ms) {
                trigger_alarm();
                strcpy(alert_reason, "tx_timeout");
            } else if (delay_active && !getfreq_flag) {
                if (now - delay_start >= 30) {
                    delay_active = false;
                    coeff_blank = COEFF_BLANK_COUNT;
                    keyup_blank = KEYUP_BLANK_COUNT;
                    ptt_gpio_active = true;
                    HAL_GPIO_WritePin(PTT_OUT_GPIO_Port, PTT_OUT_Pin, GPIO_PIN_SET);
                    HAL_GPIO_WritePin(PTT_RELAY_GPIO_Port, PTT_RELAY_Pin, GPIO_PIN_SET);
                }
            }
        } else {
            disable_ptt();
        }
    } else {
        disable_ptt();
    }

    bool want_pwr = (enabled && startup_complete);
    if (want_pwr != pwr_ctl_active) {
        pwr_ctl_active = want_pwr;
        HAL_GPIO_WritePin(PWR_CTL_GPIO_Port, PWR_CTL_Pin,
                          want_pwr ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }

    // 1 ms HF_IN counter snapshot for band detection. Deliberately LAST: every protection
    // decision of this tick is already taken, so it adds nothing to the reaction time.
    freq_sample_tick(freq_cnt);
}
