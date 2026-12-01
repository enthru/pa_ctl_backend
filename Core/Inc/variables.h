#ifndef VARIABLES_H
#define VARIABLES_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    BAND_160M = 0,
    BAND_80M,
    BAND_60M,
    BAND_40M,
    BAND_30M,
    BAND_20M,
    BAND_17M,
    BAND_15M,
    BAND_12M,
    BAND_10M,
    BAND_6M,
    BAND_UNKNOWN,
    BAND_COUNT
} Band_t;

extern uint32_t alarm_time;

//"live" variables
extern volatile bool alarm;
extern volatile bool enabled;
extern volatile bool ptt;
extern bool last_ptt;
extern volatile bool force_ptt;
extern volatile bool getfreq_flag;
extern volatile uint32_t ptt_edge_seq;
extern uint8_t pwm_pump;
extern uint8_t pwm_cooler;
extern float water_temp;
extern float plate_temp;
extern bool auto_pwm_pump;
extern bool auto_pwm_fan;
extern char current_band[5];
extern volatile Band_t current_band_id;
extern float voltage;
extern float current;
extern volatile bool protection_enabled;
extern float psu_power;
extern float coeff;

extern float forward_power;
extern float reverse_power;
extern float input_power;
extern float swr;
extern char alert_reason[20];

extern volatile uint16_t adc_dma_buffer[6];

//saved variables
extern uint8_t max_swr;
extern uint8_t max_current;
extern uint8_t max_voltage;
extern uint8_t max_water_temp;
extern uint8_t max_plate_temp;
extern uint8_t max_pump_speed_temp;
extern uint8_t min_pump_speed_temp;
extern uint8_t max_fan_speed_temp;
extern uint8_t min_fan_speed_temp;
extern uint8_t max_input_power;
extern uint8_t min_coeff;
extern uint16_t tx_timeout;
extern uint16_t swr_min_power;
extern bool autoband;
extern char default_band[5];
extern uint16_t band_mask;   // enabled bands, bit b = Band_t b; see band_enabled()

//calibration
extern float low_fwd_coeff;
extern float low_rev_coeff;
extern float low_ifwd_coeff;
extern float mid_fwd_coeff;
extern float mid_rev_coeff;
extern float mid_ifwd_coeff;
extern float high_fwd_coeff;
extern float high_rev_coeff;
extern float high_ifwd_coeff;

// Per-band power-detector calibration (FWD / REV / input FWD), indexed by Band_t
// (BAND_160M..BAND_6M). These are what process_data() uses; the low/mid/high group
// coefficients above are legacy — kept in the FLASH image for older firmware and used
// only to seed these arrays when an image without per-band data is loaded.
#define BAND_CAL_COUNT  BAND_UNKNOWN
extern float band_fwd_coeff[BAND_CAL_COUNT];
extern float band_rev_coeff[BAND_CAL_COUNT];
extern float band_ifwd_coeff[BAND_CAL_COUNT];

extern float voltage_coeff;
extern float current_coeff;
extern float rsrv_coeff;
extern float acs_zero;
extern float acs_sens;

extern volatile bool startup_complete;
extern volatile bool flash_busy;
extern volatile bool debug_mode;
extern volatile bool adc_fault;

#endif
