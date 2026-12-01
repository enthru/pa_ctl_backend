#include "set_functions.h"
#include "uart_handler.h"
#include "adc.h"
#include "variables.h"
#include "flash_storage.h"
#include "default_values.h"
#include "process_data.h"
#include "frequency_measurement.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

// Format a physically non-negative float as "I.FFF" (3 decimals). current, coeff
// (efficiency) and the temperatures cannot go below zero in operation — a sub-zero
// value is just near-zero noise, so clamp to 0 (defined behaviour) instead of the old
// "(uint32_t)negative" cast, whose result was undefined / target-dependent.
static const char *fmt_u3(char *buf, size_t n, float v)
{
    if (v < 0.0f) v = 0.0f;
    uint32_t ip = (uint32_t)v;
    uint32_t fp = (uint32_t)((v - (float)ip) * 1000.0f);
    snprintf(buf, n, "%lu.%03lu", (unsigned long)ip, (unsigned long)fp);
    return buf;
}

// Same as fmt_u3 but 4 decimals — for calibration coefficients (all clamped >= 1.0) and
// for the raw ADC voltages of debug mode, where one LSB is ~0.8 mV so 3 decimals would
// throw away real resolution.
// Replaces the repeated inline "(uint32_t)x . (uint32_t)((x-(uint32_t)x)*10000)" pattern.
static const char *fmt_u4(char *buf, size_t n, float v)
{
    if (v < 0.0f) v = 0.0f;
    uint32_t ip = (uint32_t)v;
    uint32_t fp = (uint32_t)((v - (float)ip) * 10000.0f);
    snprintf(buf, n, "%lu.%04lu", (unsigned long)ip, (unsigned long)fp);
    return buf;
}

char uart_buffer[1024];
// 2048: a calibration packet is ~830 bytes and may arrive in one IDLE frame together with
// another packet sent back-to-back.
char uart_rx_buffer[2048];
static char tele_buf[640];          // dedicated telemetry buffer (sent via IT, async)
volatile bool uart_data_ready = false;
volatile uint16_t uart_rx_length = 0;
volatile bool uart_receiving = false;

// Send a command response from uart_buffer. Telemetry goes out in the background via
// HAL_UART_Transmit_IT, so first wait for any in-flight TX to drain (bounded ~35 ms at
// 115200; the IWDG covers a stuck peripheral), then transmit synchronously. Telemetry
// and responses use separate buffers, so nothing is corrupted mid-flight.
static void uart_send_response(void)
{
    uint16_t len = (uint16_t)strlen(uart_buffer);
    while (huart3.gState != HAL_UART_STATE_READY) { }
    HAL_UART_Transmit(&huart3, (uint8_t*)uart_buffer, len, HAL_MAX_DELAY);
}

void send_telemetry(void)
{
    // Non-blocking: if a previous telemetry frame or a command response is still going
    // out, skip this 1 Hz frame rather than stalling the main loop (which also runs the
    // autoband band-detection and command handling).
    if (huart3.gState != HAL_UART_STATE_READY) {
        return;
    }

    // All numeric fields are pre-formatted into buffers so the frame layout is written
    // once and only the *source* of the numbers changes between normal and debug mode.
    // fmt_u3 reproduces the old inline "%lu.%03lu" pattern exactly (both are non-negative
    // here), so the normal-mode frame is unchanged byte-for-byte.
    char b_fwd[16], b_ref[16], b_inp[16], b_swr[16], b_current[16], b_voltage[16];
    char b_water[16], b_plate[16], b_coeff[16], b_rsrv[16];

    // PEP since the last sent frame (taken in both modes so the hold always spans exactly
    // one frame). fwd/ref/trxfwd/swr/current/voltage/coeff report these peaks; protection
    // runs on the live values.
    tel_peaks_t pk;
    process_data_take_peaks(&pk);

    if (debug_mode) {
        // Raw ADC input voltages (volts at the MCU pin), read straight from the circular
        // DMA buffer. Nothing is added to the 50 kHz protection ISR for this: the DMA
        // keeps adc_dma_buffer fresh in hardware and each entry is a single aligned
        // halfword, so this main-context snapshot needs no IRQ gate. Values are
        // unfiltered and uncalibrated on purpose — that is the point of the mode.
        // 4 decimals: one ADC LSB is ~0.8 mV, so 3 decimals would round away real bits.
        float v0 = adc_dma_buffer[0] * ADC_SCALE_FACTOR;   // FWD detector
        float v1 = adc_dma_buffer[1] * ADC_SCALE_FACTOR;   // REV detector
        float v2 = adc_dma_buffer[2] * ADC_SCALE_FACTOR;   // input (TRX) FWD detector
        float v3 = adc_dma_buffer[3] * ADC_SCALE_FACTOR;   // supply voltage sense
        float v4 = adc_dma_buffer[4] * ADC_SCALE_FACTOR;   // current sense (ACS)
        float v5 = adc_dma_buffer[5] * ADC_SCALE_FACTOR;   // reserve channel

        fmt_u4(b_fwd,     sizeof(b_fwd),     v0);
        fmt_u4(b_ref,     sizeof(b_ref),     v1);
        fmt_u4(b_inp,     sizeof(b_inp),     v2);
        fmt_u4(b_voltage, sizeof(b_voltage), v3);
        fmt_u4(b_current, sizeof(b_current), v4);
        fmt_u4(b_rsrv,    sizeof(b_rsrv),    v5);

        // swr and coeff are derived quantities with no ADC input of their own — there is
        // no raw voltage to report, so they read 0 while debug is on.
        strcpy(b_swr,   "0.0000");
        strcpy(b_coeff, "0.0000");
    } else {
        swr = process_data_swr_of(pk.fwd, pk.rev);

        // Efficiency of the same frame: PEP over DC power at peak current (same definition
        // as the protection's coeff — fwd / P_dc, reverse not subtracted).
        float pk_psu   = pk.volt * pk.cur;
        float pk_coeff = (pk_psu > 1.0f) ? (pk.fwd / pk_psu) * 100.0f : 0.0f;

        fmt_u3(b_fwd,     sizeof(b_fwd),     pk.fwd);
        fmt_u3(b_ref,     sizeof(b_ref),     pk.rev);
        fmt_u3(b_inp,     sizeof(b_inp),     pk.inp);
        fmt_u3(b_swr,     sizeof(b_swr),     swr);
        fmt_u3(b_current, sizeof(b_current), pk.cur);
        fmt_u3(b_voltage, sizeof(b_voltage), pk.volt);
        fmt_u3(b_coeff,   sizeof(b_coeff),   pk_coeff);
        strcpy(b_rsrv, "0.000");    // reserve ADC channel is only reported in debug mode
    }

    // Band-detection statistics of the current / last key-up search (debug mode only, so
    // the normal frame is unchanged): ms with RF, agreeing 100 us window pairs, ms to the decision
    // (0 = undecided), frequency, and the search status.
    char b_fsrch[112];
    b_fsrch[0] = '\0';
    if (debug_mode) {
        static const char *const st_name[] = { "none", "wait", "lock", "oob" };
        freq_debug_t fd;
        freq_debug_get(&fd);
        snprintf(b_fsrch, sizeof(b_fsrch),
                 ",\"fsrch\":{\"st\":\"%s\",\"rf_ms\":%lu,\"pairs\":%lu,\"t_ms\":%lu,\"hz\":%lu}",
                 ((unsigned)fd.status < 4u) ? st_name[fd.status] : "?",
                 (unsigned long)fd.rf_ms, (unsigned long)fd.pairs,
                 (unsigned long)fd.decide_ms, (unsigned long)fd.hz);
    }

    // Temperatures come from the DS18B20 one-wire sensors, not from the ADC, so they are
    // reported unchanged in both modes.
    fmt_u3(b_water, sizeof(b_water), water_temp);
    fmt_u3(b_plate, sizeof(b_plate), plate_temp);

    int len = snprintf(tele_buf, sizeof(tele_buf),
                       "{\"status\":{"
                       "\"fwd\":%s,"
                       "\"ref\":%s,"
                       "\"trxfwd\":%s,"
                       "\"swr\":%s,"
                       "\"current\":%s,"
                       "\"voltage\":%s,"
                       "\"water_temp\":%s,"
                       "\"plate_temp\":%s,"
    				   "\"coeff\":%s,"
                       "\"rsrv\":%s,"
                       "\"alarm\":%s,"
                       "\"alert_reason\":\"%s\","
                       "\"state\":%s,"
                       "\"ptt\":%s,"
                       "\"band\":\"%s\","
                       "\"pwm_pump\":%d,"
                       "\"pwm_cooler\":%d,"
                       "\"auto_pwm_pump\":%s,"
                       "\"auto_pwm_fan\":%s,"
					   "\"protection_enabled\":%s,"
					   "\"debug\":%s,"
                       "\"bands\":%u"
                       "%s"
                       "}}\r\n",
                       b_fwd,
                       b_ref,
                       b_inp,
                       b_swr,
                       b_current,
                       b_voltage,
                       b_water,
                       b_plate,
                       b_coeff,
                       b_rsrv,
                       alarm ? "true" : "false",
                       alert_reason,
                       enabled ? "true" : "false",
                       ptt ? "true" : "false",
                       current_band,
                       pwm_pump,
                       pwm_cooler,
                       auto_pwm_pump ? "true" : "false",
                       auto_pwm_fan ? "true" : "false",
                       protection_enabled ? "true" : "false",
                       debug_mode ? "true" : "false",
                       (unsigned)band_mask,
                       b_fsrch);

    if (len > 0 && len < (int)sizeof(tele_buf)) {
        HAL_UART_Transmit_IT(&huart3, (uint8_t*)tele_buf, len);
    }
}

static bool parse_bool(const char *str) {
    return (strstr(str, "true") != NULL);
}

// Integer settings are parsed into a wide signed type and range-clamped BEFORE narrowing
// to the stored type. The old (uint8_t)atoi() narrowed first: "-1" became 255 and clamped
// to the most permissive limit, "300" wrapped to 44. strtol saturates on overflow
// (atoi is UB there); non-numeric input reads 0 and clamps to the minimum as before.
static long parse_long(const char *str) {
    return strtol(str, NULL, 10);
}

static bool extract_json_value(const char *json, const char *key, char *value, int value_size) {
    char search_key[64];
    snprintf(search_key, sizeof(search_key), "\"%s\":", key);

    const char *key_pos = strstr(json, search_key);
    if (key_pos == NULL) return false;

    const char *value_start = key_pos + strlen(search_key);

    // skipping spaces
    while (*value_start == ' ') value_start++;

    if (*value_start == '"') {
        // string
        value_start++; // skipping opening {
        const char *value_end = strchr(value_start, '"');
        if (value_end == NULL) return false;

        int len = value_end - value_start;
        if (len >= value_size) len = value_size - 1;

        strncpy(value, value_start, len);
        value[len] = '\0';
    } else {
        // bool or int
        const char *value_end = value_start;
        while (*value_end && *value_end != ',' && *value_end != '}' && *value_end != ' ' && *value_end != '\r' && *value_end != '\n') {
            value_end++;
        }

        int len = value_end - value_start;
        if (len >= value_size) len = value_size - 1;

        strncpy(value, value_start, len);
        value[len] = '\0';
    }

    return true;
}

// limits
static long clamp_long(long value, long min_val, long max_val) {
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}

static float parse_float(const char *str) {
    if (str == NULL || str[0] == '\0') {
        return 1.0f;
    }

    char first = str[0];
    if (!((first >= '0' && first <= '9') || first == '-' || first == '+' || first == '.')) {
        return 1.0f;
    }

    return (float)atof(str);
}

static float clamp_float(float value, float min_val, float max_val) {
    return (value < min_val) ? min_val : ((value > max_val) ? max_val : value);
}

static void process_settings(const char *json) {
    char value[64];

    // Saving rewrites FLASH sector 11; erasing it stalls all code fetch from FLASH
    // (single-bank F4) for ~1-4 s, during which the 50 kHz protection ISR cannot run.
    // Never do that while armed or transmitting on a kW amplifier — defer to RX/idle.
    if (enabled || ptt) {
        snprintf(uart_buffer, sizeof(uart_buffer), "{\"error\":\"busy_tx\"}\r\n");
        uart_send_response();
        return;
    }

    if (extract_json_value(json, "max_swr", value, sizeof(value))) {
        max_swr = (uint8_t)clamp_long(parse_long(value), MAX_SWR_MIN, MAX_SWR_MAX);
    }

    if (extract_json_value(json, "max_current", value, sizeof(value))) {
        max_current = (uint8_t)clamp_long(parse_long(value), MAX_CURRENT_MIN, MAX_CURRENT_MAX);
    }

    if (extract_json_value(json, "max_voltage", value, sizeof(value))) {
        max_voltage = (uint8_t)clamp_long(parse_long(value), MAX_VOLTAGE_MIN, MAX_VOLTAGE_MAX);
    }

    if (extract_json_value(json, "max_water_temp", value, sizeof(value))) {
        max_water_temp = (uint8_t)clamp_long(parse_long(value), MAX_WATER_TEMP_MIN, MAX_WATER_TEMP_MAX);
    }

    if (extract_json_value(json, "max_plate_temp", value, sizeof(value))) {
        max_plate_temp = (uint8_t)clamp_long(parse_long(value), MAX_PLATE_TEMP_MIN, MAX_PLATE_TEMP_MAX);
    }

    if (extract_json_value(json, "max_pump_speed_temp", value, sizeof(value))) {
        max_pump_speed_temp = (uint8_t)clamp_long(parse_long(value), MAX_PUMP_SPEED_TEMP_MIN, MAX_PUMP_SPEED_TEMP_MAX);
    }

    if (extract_json_value(json, "min_pump_speed_temp", value, sizeof(value))) {
        min_pump_speed_temp = (uint8_t)clamp_long(parse_long(value), MIN_PUMP_SPEED_TEMP_MIN, MIN_PUMP_SPEED_TEMP_MAX);
    }

    if (extract_json_value(json, "max_fan_speed_temp", value, sizeof(value))) {
        max_fan_speed_temp = (uint8_t)clamp_long(parse_long(value), MAX_FAN_SPEED_TEMP_MIN, MAX_FAN_SPEED_TEMP_MAX);
    }

    if (extract_json_value(json, "min_fan_speed_temp", value, sizeof(value))) {
        min_fan_speed_temp = (uint8_t)clamp_long(parse_long(value), MIN_FAN_SPEED_TEMP_MIN, MIN_FAN_SPEED_TEMP_MAX);
    }

    if (extract_json_value(json, "max_input_power", value, sizeof(value))) {
    	max_input_power = (uint8_t)clamp_long(parse_long(value), MIN_MAX_INPUT_POWER, MAX_MAX_INPUT_POWER);
    }

    if (extract_json_value(json, "min_coeff", value, sizeof(value))) {
    	min_coeff = (uint8_t)clamp_long(parse_long(value), MIN_MIN_COEFF, MAX_MIN_COEFF);
    }

    if (extract_json_value(json, "tx_timeout", value, sizeof(value))) {
        tx_timeout = (uint16_t)clamp_long(parse_long(value), TX_TIMEOUT_MIN, TX_TIMEOUT_MAX);
    }

    if (extract_json_value(json, "swr_min_power", value, sizeof(value))) {
        swr_min_power = (uint16_t)clamp_long(parse_long(value), SWR_MIN_POWER_MIN, SWR_MIN_POWER_MAX);
    }

    if (extract_json_value(json, "autoband", value, sizeof(value))) {
        autoband = parse_bool(value);
    }

    // Only a known band name is accepted. An unknown string would be persisted, load as
    // BAND_UNKNOWN on boot (-> "band" alarm), and the "band" alarm reset restores
    // default_band — so it would re-trip forever. An invalid value keeps the stored one.
    if (extract_json_value(json, "default_band", value, sizeof(value)) &&
        band_enabled(band_from_string(value))) {   // known AND enabled in band_mask
        // Bounded copy with a constant limit (4 chars + guaranteed NUL at [4]). The old
        // strncpy(len) left default_band unterminated when len == BAND_MAX_LENGTH and only
        // happened to work because index 4 was already zero.
        strncpy(default_band, value, sizeof(default_band) - 1);
        default_band[sizeof(default_band) - 1] = '\0';
    }

    if (max_pump_speed_temp < min_pump_speed_temp) {max_pump_speed_temp = min_pump_speed_temp;}
    if (max_fan_speed_temp < min_fan_speed_temp) {max_fan_speed_temp = min_fan_speed_temp;}

    bool saved = Flash_SaveAll();
    process_data_on_config_change();

    // The new values are live in RAM either way; only report success if they also reached
    // FLASH, so the frontend does not believe a setting survives a reset when it will not.
    if (saved) {
        snprintf(uart_buffer, sizeof(uart_buffer), "{\"response\":\"settings updated\"}\r\n");
    } else {
        snprintf(uart_buffer, sizeof(uart_buffer), "{\"error\":\"flash\"}\r\n");
    }
    uart_send_response();
}

static void process_calibration(const char *json) {
    char value[64];

    // Same FLASH-erase hazard as process_settings — never persist while armed/keyed.
    if (enabled || ptt) {
        snprintf(uart_buffer, sizeof(uart_buffer), "{\"error\":\"busy_tx\"}\r\n");
        uart_send_response();
        return;
    }

    if (extract_json_value(json, "acs_zero", value, sizeof(value))) {
        acs_zero = clamp_float(parse_float(value), ACS_ZERO_MIN, ACS_ZERO_MAX);
    }

    if (extract_json_value(json, "acs_sens", value, sizeof(value))) {
    	acs_sens = clamp_float(parse_float(value), ACS_SENS_MIN, ACS_SENS_MAX);
    }

    // Per-band power calibration: "<band>_fwd" / "<band>_rev" / "<band>_ifwd" for every band
    // ("160m_fwd", ..., "6m_ifwd"). A key that is absent keeps the stored value. The search key
    // includes the opening quote, so "60m_fwd" never matches inside "160m_fwd".
    for (int b = 0; b < BAND_CAL_COUNT; b++) {
        char key[16];
        const char *name = band_name((Band_t)b);
        snprintf(key, sizeof(key), "%s_fwd", name);
        if (extract_json_value(json, key, value, sizeof(value))) {
            band_fwd_coeff[b] = clamp_float(parse_float(value), BAND_COEFF_MIN, BAND_COEFF_MAX);
        }
        snprintf(key, sizeof(key), "%s_rev", name);
        if (extract_json_value(json, key, value, sizeof(value))) {
            band_rev_coeff[b] = clamp_float(parse_float(value), BAND_COEFF_MIN, BAND_COEFF_MAX);
        }
        snprintf(key, sizeof(key), "%s_ifwd", name);
        if (extract_json_value(json, key, value, sizeof(value))) {
            band_ifwd_coeff[b] = clamp_float(parse_float(value), BAND_COEFF_MIN, BAND_COEFF_MAX);
        }
    }

    if (extract_json_value(json, "voltage_coeff", value, sizeof(value))) {
        voltage_coeff = clamp_float(parse_float(value), VOLTAGE_COEFF_MIN, VOLTAGE_COEFF_MAX);
    }

    if (extract_json_value(json, "current_coeff", value, sizeof(value))) {
        current_coeff = clamp_float(parse_float(value), CURRENT_COEFF_MIN, CURRENT_COEFF_MAX);
    }

    if (extract_json_value(json, "rsrv_coeff", value, sizeof(value))) {
        rsrv_coeff = clamp_float(parse_float(value), RSRV_COEFF_MIN, RSRV_COEFF_MAX);
    }

    // Enabled bands (bit b = Band_t b). Re-homes default_band / the selected band if they
    // were disabled — safe here, the busy_tx guard above means we are not keyed.
    if (extract_json_value(json, "band_mask", value, sizeof(value))) {
        long m = parse_long(value);
        if (m > 0 && m <= (long)BAND_MASK_ALL) {
            band_mask = (uint16_t)m;
        }
    }
    band_mask_apply(true);

    if (voltage_coeff == 0.0f) voltage_coeff = 1.0f;
    if (current_coeff == 0.0f) current_coeff = 1.0f;
    if (rsrv_coeff == 0.0f) rsrv_coeff = 1.0f;

    bool saved = Flash_SaveAll();
    process_data_on_config_change();

    // The new values are live in RAM either way; only report success if they also reached
    // FLASH, so the frontend does not believe a setting survives a reset when it will not.
    if (saved) {
        snprintf(uart_buffer, sizeof(uart_buffer), "{\"response\":\"calibration updated\"}\r\n");
    } else {
        snprintf(uart_buffer, sizeof(uart_buffer), "{\"error\":\"flash\"}\r\n");
    }
    uart_send_response();
}

static void process_state(const char *json) {
    char value[64];

    if (extract_json_value(json, "ptt", value, sizeof(value)) && !alarm && enabled) {
        force_ptt = parse_bool(value);
    }

    //receive pwm values only if autopwm disabled
    if (!auto_pwm_pump) {
        if (extract_json_value(json, "pwm_pump", value, sizeof(value))) {
            pwm_pump = (uint8_t)clamp_long(parse_long(value), PWM_PUMP_MIN, PWM_PUMP_MAX);
        }
    }
    if (!auto_pwm_fan) {
        if (extract_json_value(json, "pwm_cooler", value, sizeof(value))) {
            pwm_cooler = (uint8_t)clamp_long(parse_long(value), PWM_COOLER_MIN, PWM_COOLER_MAX);
        }
    }

    // Never hot-switch the LPF under power. The frontend re-sends "band" in every state
    // packet (e.g. when toggling ptt), so an unchanged band passes; only an actual change
    // is ignored while keyed (ptt covers the pre-relay autoband search too). Telemetry
    // keeps reporting the real band, so the UI resyncs.
    char new_band[sizeof(current_band)] = {0};
    bool band_req = extract_json_value(json, "band", value, sizeof(value));
    if (band_req) {
        memcpy(new_band, value, sizeof(new_band) - 1);   // [4] stays 0; strcmp stops at value's own NUL
        // Only a known band name is accepted (same rule as default_band). An empty or garbage
        // string would select BAND_UNKNOWN: BCD 0x0 (= the 160 m LPF) with zero power
        // coefficients — a spurious "band" alarm with protection on, and with protection off
        // TX into the 160 m filter with power reading 0. Keep the current band instead.
        if (strlen(value) >= sizeof(new_band) ||          // "160mm" must not truncate to "160m"
            !band_enabled(band_from_string(new_band)) ||  // unknown or disabled in band_mask
            (ptt && strcmp(new_band, current_band) != 0)) {
            band_req = false;
        }
    }

    if (band_req) {
        // The 50 kHz ISR only reads current_band_id (a single, atomically-written word)
        // and the coefficient cache published by process_data_on_band_change(); it never
        // reads the current_band string. current_band_id is assigned only after the
        // string is fully written, so the ISR sees the old valid band until the switch
        // is complete — no IRQ gate needed here.
        memcpy(current_band, new_band, sizeof(current_band));

        current_band_id = band_from_string(current_band);
        set_band_gpio(current_band);
        process_data_on_band_change();
    }

    if (extract_json_value(json, "auto_pwm_pump", value, sizeof(value))) {
        //auto_pwm_pump = parse_bool(value);
    	//not used now
    	auto_pwm_pump = true;
    }

    if (extract_json_value(json, "auto_pwm_fan", value, sizeof(value))) {
        //auto_pwm_fan = parse_bool(value);
    	//not used now
    	auto_pwm_fan = true;
    }

    if (extract_json_value(json, "enabled", value, sizeof(value)) && !alarm && startup_complete) {
        enabled = parse_bool(value);
    }

    // Switching protection ON is accepted at any time, also while keyed: it only adds
    // checks (process_data() starts them from clean counters). Switching it OFF is refused
    // while the amp is enabled or keyed (only in standby, as before) — and a stale flag in
    // an unrelated state packet must not strip the protection from an armed amplifier.
    if (extract_json_value(json, "protection_enabled", value, sizeof(value))) {
    	bool on = parse_bool(value);
    	if (on || (!enabled && !ptt)) {
    		protection_enabled = on;
    	}
    }

    // Diagnostic mode: telemetry switches to raw ADC input voltages (see send_telemetry).
    // Reporting only — the protection loop keeps running on the real computed values, so
    // this is safe to toggle at any time, including under TX, which is exactly when the
    // detector voltages need to be observed for calibration. Not persisted to FLASH, so
    // it needs no busy_tx guard and always clears on reset.
    if (extract_json_value(json, "debug", value, sizeof(value))) {
    	debug_mode = parse_bool(value);
    }

    // Alarm reset is an explicit one-shot "alarm_reset":true, sent only by the operator's
    // reset action. A plain "alarm" key is ignored: the frontend used to put "alarm":false
    // into EVERY state packet, so any band change / Enable / PTT silently cleared an alarm
    // the operator had not even read. The reset does not re-enable the amp (enabled was
    // cleared by trigger_alarm and an "enabled" key in the same packet is still refused,
    // it is parsed above while alarm is set) and is refused for 1 s after the trip.
    if (extract_json_value(json, "alarm_reset", value, sizeof(value)) && parse_bool(value)) {
    	if (alarm && HAL_GetTick() - alarm_time >= 1000) {
    		if (strcmp(alert_reason, "band") == 0) {
    			strcpy(current_band, default_band);
    			current_band_id = band_from_string(current_band);
    			set_band_gpio(current_band);
    			process_data_on_band_change();
    		}
    		alarm = false;
    	}
    }

    snprintf(uart_buffer, sizeof(uart_buffer), "{\"response\":\"state updated\"}\r\n");
    uart_send_response();
}

static void process_command(const char *json) {
    char value[64];

    if (extract_json_value(json, "value", value, sizeof(value))) {
        if (strcmp(value, "settings") == 0) {
              snprintf(uart_buffer, sizeof(uart_buffer),
                       "{\"settings\":{"
                       "\"max_swr\":%d,"
                       "\"max_current\":%d,"
                       "\"max_voltage\":%d,"
                       "\"max_water_temp\":%d,"
                       "\"max_plate_temp\":%d,"
                       "\"max_pump_speed_temp\":%d,"
                       "\"min_pump_speed_temp\":%d,"
                       "\"max_fan_speed_temp\":%d,"
                       "\"min_fan_speed_temp\":%d,"
            		   "\"max_input_power\":%d,"
            		   "\"min_coeff\":%d,"
                       "\"tx_timeout\":%u,"
                       "\"swr_min_power\":%u,"
                       "\"autoband\":%s,"
                       "\"default_band\":\"%s\""
                       "}}\r\n",
					   max_swr,
                       max_current,
                       max_voltage,
                       max_water_temp,
                       max_plate_temp,
                       max_pump_speed_temp,
                       min_pump_speed_temp,
                       max_fan_speed_temp,
                       min_fan_speed_temp,
					   max_input_power,
					   min_coeff,
                       (unsigned)tx_timeout,
                       (unsigned)swr_min_power,
                       autoband ? "true" : "false",
                       default_band);
              uart_send_response();
          }
        else if (strcmp(value, "calibration") == 0) {
            // ~830 bytes with all 11 bands — built piecewise into uart_buffer (1024).
            char b1[16], b2[16], b3[16], b4[16], b5[16];
            size_t n = (size_t)snprintf(uart_buffer, sizeof(uart_buffer),
                     "{\"calibration\":{"
                     "\"voltage_coeff\":%s,"
                     "\"current_coeff\":%s,"
                     "\"rsrv_coeff\":%s,"
                     "\"acs_zero\":%s,"
                     "\"acs_sens\":%s,"
                     "\"band_mask\":%u",
                     fmt_u4(b1, sizeof(b1), voltage_coeff),
                     fmt_u4(b2, sizeof(b2), current_coeff),
                     fmt_u4(b3, sizeof(b3), rsrv_coeff),
                     fmt_u4(b4, sizeof(b4), acs_zero),
                     fmt_u4(b5, sizeof(b5), acs_sens),
                     (unsigned)band_mask);
            for (int b = 0; b < BAND_CAL_COUNT && n < sizeof(uart_buffer); b++) {
                const char *name = band_name((Band_t)b);
                n += (size_t)snprintf(uart_buffer + n, sizeof(uart_buffer) - n,
                         ",\"%s_fwd\":%s,\"%s_rev\":%s,\"%s_ifwd\":%s",
                         name, fmt_u4(b1, sizeof(b1), band_fwd_coeff[b]),
                         name, fmt_u4(b2, sizeof(b2), band_rev_coeff[b]),
                         name, fmt_u4(b3, sizeof(b3), band_ifwd_coeff[b]));
            }
            if (n < sizeof(uart_buffer)) {
                snprintf(uart_buffer + n, sizeof(uart_buffer) - n, "}}\r\n");
            }
            uart_send_response();
        }
        else {
            snprintf(uart_buffer, sizeof(uart_buffer), "{\"error\":\"unknown command\"}\r\n");
            uart_send_response();
        }
    } else {
        snprintf(uart_buffer, sizeof(uart_buffer), "{\"error\":\"command value not found\"}\r\n");
        uart_send_response();
    }
}

// A frame ends at UART IDLE (one idle character, ~87 us), so a pause inside a packet on the
// sender side cuts it in two. The head would still match a packet prefix and its last value
// would parse truncated ("25.3" -> "2") — and settings/calibration would then be persisted
// to FLASH. Accept a packet only if it is a complete object: ends with '}' and its braces
// balance (no value in the protocol contains a brace).
static bool packet_complete(const char *pkt)
{
    int depth = 0;
    const char *last = NULL;
    for (const char *p = pkt; *p; p++) {
        if (*p == '{') depth++;
        else if (*p == '}' && --depth < 0) return false;
        if (*p != ' ' && *p != '\r' && *p != '\t') last = p;
    }
    return depth == 0 && last != NULL && *last == '}';
}

static void dispatch_packet(const char *pkt)
{
    if (!packet_complete(pkt)) {
        snprintf(uart_buffer, sizeof(uart_buffer), "{\"error\":\"incomplete packet\"}\r\n");
        uart_send_response();
    }
    else if (strncmp(pkt, "{\"command\"", 10) == 0) {
        process_command(pkt);
    }
    else if (strncmp(pkt, "{\"settings\"", 11) == 0) {
        process_settings(pkt);
    }
    else if (strncmp(pkt, "{\"state\"", 8) == 0) {
        process_state(pkt);
    }
    else if (strncmp(pkt, "{\"calibration\"", 14) == 0) {
        process_calibration(pkt);
    }
    else {
        snprintf(uart_buffer, sizeof(uart_buffer), "{\"error\":\"unknown packet type\"}\r\n");
        uart_send_response();
    }
}

void process_received_data(void)
{
    if (uart_rx_length < sizeof(uart_rx_buffer)) {
        uart_rx_buffer[uart_rx_length] = '\0';
    } else {
        uart_rx_buffer[sizeof(uart_rx_buffer) - 1] = '\0';
    }

    // A frame is delimited by UART IDLE, not by newline, so packets the frontend sends
    // back-to-back (e.g. state immediately followed by settings) arrive as ONE frame.
    // Split it into lines and dispatch each JSON packet on its own — otherwise only the
    // first packet was handled and the rest silently dropped. Each segment is
    // NUL-terminated in place (RX DMA is stopped until uart_receive_start() below), so the
    // per-packet strstr() key lookups cannot match keys of a following packet.
    char *pkt = uart_rx_buffer;
    while (*pkt) {
        char *nl = strchr(pkt, '\n');
        if (nl) *nl = '\0';

        while (*pkt == ' ' || *pkt == '\r' || *pkt == '\t') pkt++;

        if (*pkt) {
            dispatch_packet(pkt);
        }

        if (!nl) break;
        pkt = nl + 1;
    }

    // restart receive
    uart_receive_start();
}

void uart_receive_init(void)
{
    uart_data_ready = false;
    uart_receiving = false;
    uart_rx_length = 0;
    memset(uart_rx_buffer, 0, sizeof(uart_rx_buffer));
}

void uart_receive_start(void)
{
    if (!uart_receiving) {
        uart_data_ready = false;
        uart_rx_length = 0;

        // Start receive
        if (HAL_UART_Receive_DMA(&huart3, (uint8_t*)uart_rx_buffer, sizeof(uart_rx_buffer)) == HAL_OK) {
            uart_receiving = true;

            // enable IDLE detection
            __HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE);
        }
    }
}

void uart_receive_stop(void)
{
    if (uart_receiving) {
        // disable IDLE detection
        __HAL_UART_DISABLE_IT(&huart3, UART_IT_IDLE);
        HAL_UART_DMAStop(&huart3);
        uart_receiving = false;
    }
}

static uint16_t get_dma_received_count(void)
{
    if (huart3.hdmarx != NULL) {
        return sizeof(uart_rx_buffer) - __HAL_DMA_GET_COUNTER(huart3.hdmarx);
    }
    return 0;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        // buffer overflow
        uart_rx_length = sizeof(uart_rx_buffer);
        uart_data_ready = true;
        uart_receiving = false;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        uart_receive_stop();
        uart_receive_start();
    }
}

// IDLE HAndler
void uart_idle_handler(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3 && uart_receiving) {
        uart_rx_length = get_dma_received_count();

        if (uart_rx_length > 0) {
            uart_data_ready = true;
            uart_receiving = false;

            // Stop DMA
            HAL_UART_DMAStop(&huart3);
        }
    }
}
