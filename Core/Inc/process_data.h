#ifndef PROCESS_DATA_H
#define PROCESS_DATA_H

#include <stdbool.h>

void process_data(void);
float voltage_to_power(float voltage, float reference_power, float reference_voltage, float divider_ratio);
float voltage_to_current(float voltage);
void trigger_alarm(void);

// Call after current_band_id changes (band switch, autoband, alarm reset)
void process_data_on_band_change(void);

// Call after calibration changes (acs_sens, band coefficients); also calls on_band_change
void process_data_on_config_change(void);

// Restart the key-up (relay-close) delay — call after autoband switched the LPF, before
// clearing getfreq_flag, so the LPF relays settle before RF is applied
void process_data_restart_keyup_delay(void);

// Compute SWR from current power values — call at telemetry rate, not in ISR
float process_data_get_swr(void);

// Telemetry PEP since the last call; resets the hold. Main loop, once per telemetry frame.
typedef struct {
    float fwd;   // peak forward power
    float rev;   // reverse power at the fwd-peak tick
    float inp;   // peak input (drive) power
    float cur;   // peak DC current
    float volt;  // supply voltage at the current-peak tick
} tel_peaks_t;
void process_data_take_peaks(tel_peaks_t *pk);
float process_data_swr_of(float fwd, float rev);

#endif
