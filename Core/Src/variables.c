// variables.c
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "default_values.h"
#include "variables.h"

uint32_t alarm_time = 0;

// "live" variables. Flags shared between the 50 kHz protection ISR and the main loop
// are volatile: the ISR sets them (alarm/ptt/getfreq_flag) or the main loop sets them
// for the ISR (force_ptt/enabled/protection_enabled), and the main loop polls getfreq_flag
// and ptt inside while(1). Without volatile an optimizing build (-O2) could cache these in
// a register and miss the cross-context update. last_ptt is written mostly by the ISR, but
// also from the main loop via trigger_alarm() -> disable_ptt() (wrong_band, temperature
// sensor alarms). It stays plain: the main loop never polls it, so no stale cached value can
// be acted on, and a write racing the ISR only produces a harmless extra PTT edge (enabled
// and alarm are updated right after, and the next ISR tick drops PTT).
volatile bool alarm = false;
volatile bool enabled = false;
volatile bool ptt = false;
bool last_ptt = false;
volatile bool getfreq_flag;
// Incremented by the protection ISR on every PTT rising edge (together with setting
// getfreq_flag). The main loop snapshots it before deciding to clear getfreq_flag and
// clears only if no new edge arrived meanwhile — otherwise a release+re-key (PTT contact
// bounce, or a re-key during the ~25 ms measurement) would have its fresh band-check
// request wiped and the relay would close without a frequency check.
volatile uint32_t ptt_edge_seq = 0;
volatile bool force_ptt = false;
uint8_t pwm_pump = 0;
uint8_t pwm_cooler = 0;
float water_temp = 0.0f;
float plate_temp = 0.0f;
bool auto_pwm_pump = true;
bool auto_pwm_fan = true;
char current_band[5] = {0};
// Read by the 50 kHz protection ISR (band check + cached-coeff selection); written by
// the main loop / command handler. volatile for the same ISR<->main reason as the flags
// above, keeping the -O2 volatile audit consistent.
volatile Band_t current_band_id = BAND_UNKNOWN;
float voltage = 0.0f;
float current = 0.0f;
volatile bool protection_enabled = true;
float psu_power = 0.0f;
float coeff = 0.0f;

float forward_power = 0.0f;
float reverse_power = 0.0f;
float input_power = 0.0f;
float swr = 1.0f;
char alert_reason[20] = "";

// Written asynchronously by the ADC DMA (hardware), read by process_data() — volatile so
// the compiler always fetches the live conversion result rather than a cached copy.
volatile uint16_t adc_dma_buffer[6] = {0};

uint8_t max_swr = DEFAULT_MAX_SWR;
uint8_t max_current = DEFAULT_MAX_CURRENT;
uint8_t max_voltage = DEFAULT_MAX_VOLTAGE;
uint8_t max_water_temp = DEFAULT_MAX_WATER_TEMP;
uint8_t max_plate_temp = DEFAULT_MAX_PLATE_TEMP;
uint8_t max_pump_speed_temp = DEFAULT_MAX_PUMP_SPEED_TEMP;
uint8_t min_pump_speed_temp = DEFAULT_MIN_PUMP_SPEED_TEMP;
uint8_t max_fan_speed_temp = DEFAULT_MAX_FAN_SPEED_TEMP;
uint8_t min_fan_speed_temp = DEFAULT_MIN_FAN_SPEED_TEMP;
uint8_t max_input_power = DEFAULT_MAX_INPUT_POWER;
uint8_t min_coeff = DEFAULT_MIN_COEFF;
uint16_t tx_timeout = DEFAULT_TX_TIMEOUT;   // seconds, TX_TIMEOUT_MIN..TX_TIMEOUT_MAX
uint16_t swr_min_power = DEFAULT_SWR_MIN_POWER;   // W, SWR_MIN_POWER_MIN..SWR_MIN_POWER_MAX
bool autoband = DEFAULT_AUTOBAND;
char default_band[5] = DEFAULT_BAND_VALUE;
uint16_t band_mask = DEFAULT_BAND_MASK;   // enabled bands, bit = Band_t (never 0)

//calibration
float low_fwd_coeff  = DEFAULT_LOW_FWD_COEFF;
float low_rev_coeff  = DEFAULT_LOW_REV_COEFF;
float low_ifwd_coeff = DEFAULT_LOW_IFWD_COEFF;
float mid_fwd_coeff  = DEFAULT_MID_FWD_COEFF;
float mid_rev_coeff  = DEFAULT_MID_REV_COEFF;
float mid_ifwd_coeff = DEFAULT_MID_IFWD_COEFF;
float high_fwd_coeff  = DEFAULT_HIGH_FWD_COEFF;
float high_rev_coeff  = DEFAULT_HIGH_REV_COEFF;
float high_ifwd_coeff = DEFAULT_HIGH_IFWD_COEFF;

// Per-band calibration; seeded from the group coefficients by Flash_LoadAll().
float band_fwd_coeff[BAND_CAL_COUNT];
float band_rev_coeff[BAND_CAL_COUNT];
float band_ifwd_coeff[BAND_CAL_COUNT];

float voltage_coeff = DEFAULT_VOLTAGE_COEFF;
float current_coeff = DEFAULT_CURRENT_COEFF;
float rsrv_coeff    = DEFAULT_RSRV_COEFF;
float acs_zero      = DEFAULT_ACS_ZERO;
float acs_sens      = DEFAULT_ACS_SENS;

volatile bool startup_complete = false;

// Set for the whole duration of any persistent-memory (FLASH) operation. While true,
// process_data() refuses to raise PTT — transmission is forbidden while we erase/program
// FLASH, because a sector erase stalls the protection ISR on single-bank F4.
volatile bool flash_busy = false;

// Diagnostic/calibration mode, toggled by the frontend via {"state":{"debug":true}}.
// While set, send_telemetry() reports the raw ADC input voltages instead of the derived
// power/current/voltage figures. It changes *reporting only* — process_data() keeps
// running the protection checks on the real computed values. Deliberately RAM-only (not
// persisted to FLASH): a reset must always come up in normal reporting mode. Written by
// the command handler, read by send_telemetry() (both main loop; volatile kept for the audit).
volatile bool debug_mode = false;

// Set by process_data() when ADC1 reports an overrun. An overrun (or a DMA transfer error,
// which stops the stream and makes the next conversion overrun) halts the conversions and
// freezes adc_dma_buffer at its last values — the protection loop would keep running on
// stale numbers with no sign of it. The ISR raises an "adc" alarm; the main loop restarts
// the ADC DMA and clears this flag once TX is safely off.
volatile bool adc_fault = false;
