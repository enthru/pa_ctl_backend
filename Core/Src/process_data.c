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
// no_output uses the long CUR_LAG_CONFIRM_COUNT -> 16-bit.
static uint16_t cnt_noout  = 0;
static uint8_t cnt_voltlow = 0;

#define NOOUT_FWD_MAX    5.0f    // "no output": forward power below this (W) ...
#define NOOUT_CUR_MIN    2.0f    // ... while DC current exceeds this (A)          -> fault
#define LOAD_CUR_MIN     2.0f    // real output (>100W) but current below this (A) -> ACS dead
#define TX_VOLT_MIN     30.0f    // transmitting but supply reads below this (V)   -> V sensor / rail
#define COEFF_MAX_PCT   90.0f    // efficiency above this is physically impossible -> under-read

// no_output compares the DC current against RF power, so it must hold for 300 ms
// (15000 * 20 us), not SENSOR_TRIGGER_COUNT. The ACS current sensor responds with different
// dynamics than the FWD/REV coupler detectors, so whenever RF stops while PTT is still held
// (the exciter drops its carrier a few ms before releasing PTT, SSB/CW pauses) the two
// disagree for a few ms: power ~0 while current is still decaying -> false no_output (seen at
// every PTT release on real hardware). The faults it targets (bias runaway, dead FWD
// detector, shorted device) are persistent; a dangerous current is still cut by max_current
// in 60 us. cur_sensor / eff_high moved to the windowed checks below.
#define CUR_LAG_CONFIRM_COUNT  15000u

// ---- SWR at relay make ----
// The PA relay always closes under the exciter's RF (autoband needs it to find the band), so
// RF reaches the coupler 9.4-11.5 ms after PTT_RELAY is commanded. At that instant a short
// reflection burst appears — rev/fwd 0.15-0.27 (SWR 2.2-3.1), decaying below 0.1 within ~0.3 ms
// (measured over SWD 2026-11-30; rare, any band). With the normal 3-sample (60 us)
// confirmation it falsely trips "swr". For RELAY_SETTLE_TICKS after the relay command a
// moderate mismatch must therefore persist SWR_SETTLE_CONFIRM ticks (1 ms, ~3x the burst);
// a severe one (rev/fwd > SWR_HARD_RATIO, SWR > ~5.8 — open / shorted antenna gives 0.8-1.0)
// still trips on the normal 60 us count. MRFE6VP61K25H is rated 65:1 at full power, so 1 ms
// of moderate mismatch is harmless. Outside the window the check is unchanged.
#define RELAY_SETTLE_TICKS   1000u   // 20 ms after the relay command
#define SWR_SETTLE_CONFIRM   50u     // 1 ms
#define SWR_HARD_RATIO       0.5f    // rev/fwd power ratio
static uint16_t relay_settle = 0;
static uint16_t cnt_swr_settle = 0;

// ---- Windowed efficiency / sensor checks (SSB-capable) ----
// The per-sample checks gated on forward > 100 W never run on SSB voice: the envelope crosses
// 100 W every few ms and each crossing re-arms the 50 ms blank (measured: 0 checked ticks in
// hundreds of voice windows). These run on 100 ms windows of relay-closed time instead:
//  coeff      — sum(fwd)/sum(dc) over ticks with psu_power > COEFF_WIN_DC_MIN only, evaluated
//               when such ticks add up to >= COEFF_WIN_MIN_TICKS. Gated on DC input, not on
//               forward power, so a fault that kills the output does not switch the check off.
//               Healthy SSB minimum measured 22 % (80 m), carrier 57-59 %; a wrong/broken LPF
//               gives a few %. COEFF_WIN_BAD windows in a row (no-data windows are neutral).
//  cur_sensor — window with real output (peak fwd > 100 W) but peak current < LOAD_CUR_MIN.
//  eff_high   — sum(fwd - rev)/sum(dc) over the whole window > COEFF_MAX_PCT (average
//               efficiency can never exceed the peak one, so any envelope is safe; measured
//               max 75.5 %). Energy sums are immune to the ACS lag (~3 ms) except at the edges.
#define WIN_TICKS            5000u   // 100 ms
#define COEFF_WIN_DC_MIN     600.0f  // W of DC input: PA clearly driven
#define COEFF_WIN_MIN_TICKS  50u     // >= 1 ms of such ticks in the window
#define COEFF_WIN_FLOOR_PCT  12.0f
#define COEFF_WIN_BAD        2u
#define SENSOR_WIN_BAD       3u
static uint16_t win_n = 0, win_ng = 0;
static float win_fwd_g = 0.0f, win_dc_g = 0.0f, win_net = 0.0f, win_dc = 0.0f;
static float win_pk_fwd = 0.0f, win_pk_cur = 0.0f;
static uint8_t win_bad_coeff = 0, win_bad_cur = 0, win_bad_effhigh = 0;

static inline void win_reset(void) {
    win_n = 0; win_ng = 0;
    win_fwd_g = win_dc_g = win_net = win_dc = 0.0f;
    win_pk_fwd = win_pk_cur = 0.0f;
}

static void win_evaluate(void) {
    if (win_ng >= COEFF_WIN_MIN_TICKS) {
        if (win_fwd_g * 100.0f < COEFF_WIN_FLOOR_PCT * win_dc_g) {
            if (++win_bad_coeff >= COEFF_WIN_BAD) {
                win_bad_coeff = 0;
                trigger_alarm();
                strcpy(alert_reason, "coeff");
            }
        } else {
            win_bad_coeff = 0;
        }
    }
    if (win_pk_fwd > 100.0f) {
        if (win_pk_cur < LOAD_CUR_MIN) {
            win_bad_effhigh = 0;   // dead ACS: cur_sensor is the specific reason
            if (++win_bad_cur >= SENSOR_WIN_BAD) {
                win_bad_cur = 0;
                trigger_alarm();
                strcpy(alert_reason, "cur_sensor");
            }
        } else {
            win_bad_cur = 0;
            if (win_net * 100.0f > COEFF_MAX_PCT * win_dc) {
                if (++win_bad_effhigh >= SENSOR_WIN_BAD) {
                    win_bad_effhigh = 0;
                    trigger_alarm();
                    strcpy(alert_reason, "eff_high");
                }
            } else {
                win_bad_effhigh = 0;
            }
        }
    }
}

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

static bool prot_was_on = false;   // protection block ran on the previous tick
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

    bool prot_on = protection_enabled && !alarm && startup_complete;
    if (prot_on && !prot_was_on) {
        // Protection (re)armed — possibly mid-transmission (switching it ON is allowed at
        // any time). Counters, blanks and the windowed sums still hold whatever they had
        // when the block last ran (another over, before an alarm): start them clean and
        // give the per-sample sensor checks and the fast coeff a fresh 50 ms settle, so a
        // stale partial window cannot false-trip. The SWR / current / voltage / ipower /
        // temperature / band checks act from this very tick.
        cnt_swr = cnt_cur = cnt_inp = cnt_volt = cnt_coeff = 0;
        cnt_swr_settle = 0;
        cnt_noout = 0;
        cnt_voltlow = 0;
        fwd_above = false;
        coeff_blank = COEFF_BLANK_COUNT;
        keyup_blank = KEYUP_BLANK_COUNT;
        win_reset();
        win_bad_coeff = win_bad_cur = win_bad_effhigh = 0;
    }
    prot_was_on = prot_on;

    if (prot_on) {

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
            // Inside the relay-make settle window the fast 60 us path only fires on a severe
            // mismatch (rev/fwd > SWR_HARD_RATIO); a moderate one has to persist 1 ms.
            float swr_lim = swr_thresh_ratio_sq * forward_power;
            float fast_lim = swr_lim;
            if (relay_settle > 0) {
                float hard_lim = SWR_HARD_RATIO * forward_power;
                if (hard_lim > fast_lim) fast_lim = hard_lim;
                if (reverse_power > swr_lim) {
                    if (++cnt_swr_settle >= SWR_SETTLE_CONFIRM) {
                        cnt_swr_settle = 0;
                        trigger_alarm();
                        strcpy(alert_reason, "swr");
                    }
                } else {
                    cnt_swr_settle = 0;
                }
            } else {
                cnt_swr_settle = 0;
            }
            CHECK_PROT(reverse_power, fast_lim, cnt_swr, "swr")
        } else {
            cnt_swr = 0;
            cnt_swr_settle = 0;
        }
        if (relay_settle > 0) relay_settle--;
        CHECK_PROT(voltage,     max_voltage,      cnt_volt, "voltage")
        CHECK_PROT(current,     max_current,      cnt_cur,  "current")
        CHECK_PROT(input_power, max_input_power,  cnt_inp,  "ipower")

        // Over-temperature only while the amp is enabled. Disabled, it cannot transmit, and
        // an alarm then re-trips the instant it is reset (the temperature is still high),
        // so the operator could never leave the alarm screen to change a setting. Enabling
        // while still too hot trips here before PWR_CTL / PTT can come on (same tick).
        if (enabled && water_temp > (float)max_water_temp) {
            trigger_alarm();
            strcpy(alert_reason, "water_temp");
        }
        if (enabled && plate_temp > (float)max_plate_temp) {
            trigger_alarm();
            strcpy(alert_reason, "plate_temp");
        }

        // Fast per-sample efficiency floor (min_coeff) — effective on a steady carrier
        // (tune/CW/digital). On SSB voice the 100 W gate flaps and the blank keeps re-arming,
        // so this one practically never runs there; the windowed coeff (win_evaluate) covers
        // voice. Only meaningful when the DC measurement is valid (psu_power > 1).
        if (ptt && !delay_active && forward_power > 100.0f) {
            if (!fwd_above) {
                fwd_above = true;
                coeff_blank = COEFF_BLANK_COUNT;
            }
            if (coeff_blank > 0) {
                coeff_blank--;
                cnt_coeff = 0;
            } else if (psu_power > 1.0f && coeff < (float)min_coeff) {
                if (++cnt_coeff >= PROT_TRIGGER_COUNT) {
                    cnt_coeff = 0;
                    trigger_alarm();
                    strcpy(alert_reason, "coeff");
                }
            } else {
                cnt_coeff = 0;
            }
        } else {
            fwd_above = false;
            cnt_coeff = 0;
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
                cnt_voltlow = 0;
            } else {
                CHECK_CUR_LAG(forward_power < NOOUT_FWD_MAX && current > NOOUT_CUR_MIN,
                              cnt_noout, "no_output")
                // Real output but the supply reads dead -> V sensor / rail. Gated on the
                // output, NOT on psu_power (a dead sensor collapses psu_power); only the
                // key-up blank applies, so it is not starved on SSB.
                CHECK_SENSOR(forward_power > 100.0f && voltage < TX_VOLT_MIN,
                             cnt_voltlow, "volt_sensor")
            }

            // Windowed coeff / cur_sensor / eff_high (see win_evaluate). Accumulated over
            // all relay-closed time; a window cut by PTT release is discarded.
            win_n++;
            if (psu_power > COEFF_WIN_DC_MIN) {
                win_fwd_g += forward_power;
                win_dc_g  += psu_power;
                win_ng++;
            }
            win_net += forward_power - reverse_power;
            win_dc  += psu_power;
            if (forward_power > win_pk_fwd) win_pk_fwd = forward_power;
            if (current > win_pk_cur) win_pk_cur = current;
            if (win_n >= WIN_TICKS) {
                win_evaluate();
                win_reset();
            }
        } else {
            cnt_noout = 0;
            cnt_voltlow = 0;
            win_reset();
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
                // With autoband this runs whether or not protection is enabled: the
                // band lock is what selects the LPF, not a protection threshold. Only a
                // manual band with protection off (calibration / bench work) skips it —
                // then the relay closes after the usual 30 ms delay.
                ptt_edge_seq++;
                getfreq_flag = protection_enabled || autoband;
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
                    relay_settle = RELAY_SETTLE_TICKS;
                    cnt_swr_settle = 0;
                    win_reset();
                    win_bad_coeff = win_bad_cur = win_bad_effhigh = 0;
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

    // 100 us HF_IN counter snapshot for band detection. Deliberately LAST: every protection
    // decision of this tick is already taken, so it adds nothing to the reaction time.
    freq_sample_tick(freq_cnt);
}
