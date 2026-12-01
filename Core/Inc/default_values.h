#ifndef DEFAULT_VALUES_H
#define DEFAULT_VALUES_H

#include <stdint.h>
#include <stdbool.h>


#define DEFAULT_MAX_SWR                 2
#define DEFAULT_MAX_CURRENT             40
#define DEFAULT_MAX_VOLTAGE             55
#define DEFAULT_MAX_WATER_TEMP          60
#define DEFAULT_MAX_PLATE_TEMP          80
#define DEFAULT_MAX_PUMP_SPEED_TEMP     55
#define DEFAULT_MIN_PUMP_SPEED_TEMP     20
#define DEFAULT_MAX_FAN_SPEED_TEMP      70
#define DEFAULT_MIN_FAN_SPEED_TEMP      20
#define DEFAULT_AUTOBAND                false
#define DEFAULT_BAND_VALUE              "20m"
#define DEFAULT_MAX_INPUT_POWER			3
#define DEFAULT_MIN_COEFF				50
// TX timeout (time-out timer), seconds from PTT key-up. Always active, any PTT source.
#define DEFAULT_TX_TIMEOUT              180
// SWR protection is evaluated only while forward power is at least this (W). Below it the
// REV detector offset / noise floor makes the reflected/forward ratio meaningless.
#define DEFAULT_SWR_MIN_POWER           100
// Enabled bands: bit b = Band_t b (BAND_160M = bit 0 ... BAND_6M = bit 10). A disabled band
// is never selected (manually or by autoband); keying on it raises the "band_off" alarm.
#define BAND_MASK_ALL                   0x7FFu
#define DEFAULT_BAND_MASK               BAND_MASK_ALL
#define DEFAULT_LOW_FWD_COEFF    		173.0000f
#define DEFAULT_LOW_REV_COEFF    		173.0000f
#define DEFAULT_LOW_IFWD_COEFF  		14.2850f
#define DEFAULT_MID_FWD_COEFF 		   	173.0000f
#define DEFAULT_MID_REV_COEFF 		   	173.0000f
#define DEFAULT_MID_IFWD_COEFF 		  	14.2850f
#define DEFAULT_HIGH_FWD_COEFF		   	173.0000f
#define DEFAULT_HIGH_REV_COEFF  		173.0000f
#define DEFAULT_HIGH_IFWD_COEFF 		14.2850f
#define DEFAULT_VOLTAGE_COEFF  		  	18.4000f
#define DEFAULT_CURRENT_COEFF   		1.0000f
#define DEFAULT_RSRV_COEFF      		1.0000f
#define DEFAULT_ACS_ZERO       		  	1.0000f
#define DEFAULT_ACS_SENS       		  	0.0400f

#define ADC_REF_VOLTAGE      			3.3f
#define ADC_MAX_VALUE        			4095.0f
#define ADC_CALIBRATION_FACTOR 			1.03f
#define ADC_SCALE_FACTOR     			(ADC_REF_VOLTAGE * ADC_CALIBRATION_FACTOR / ADC_MAX_VALUE)

// for limit checks
#define MAX_SWR_MIN          			1
#define MAX_SWR_MAX          			10
#define MAX_CURRENT_MIN      			1
#define MAX_CURRENT_MAX      			70
#define MAX_VOLTAGE_MIN      			1
#define MAX_VOLTAGE_MAX      			70
#define MAX_WATER_TEMP_MIN   			10
#define MAX_WATER_TEMP_MAX   			100
#define MAX_PLATE_TEMP_MIN   			10
#define MAX_PLATE_TEMP_MAX   			200
#define MAX_PUMP_SPEED_TEMP_MIN 		10
#define MAX_PUMP_SPEED_TEMP_MAX 		90
#define MIN_PUMP_SPEED_TEMP_MIN 		10
#define MIN_PUMP_SPEED_TEMP_MAX 		90
#define MAX_FAN_SPEED_TEMP_MIN  		10
#define MAX_FAN_SPEED_TEMP_MAX  		200
#define MIN_FAN_SPEED_TEMP_MIN  		10
#define MIN_FAN_SPEED_TEMP_MAX  		200
#define PWM_PUMP_MIN         			1
#define PWM_PUMP_MAX         			100
#define PWM_COOLER_MIN       			1
#define PWM_COOLER_MAX       			100
#define BAND_MAX_LENGTH      			4
#define MIN_MAX_INPUT_POWER				1
#define MAX_MAX_INPUT_POWER             10
#define MIN_MIN_COEFF 					30
#define MAX_MIN_COEFF					90
#define TX_TIMEOUT_MIN                  10
#define TX_TIMEOUT_MAX                  1800
#define SWR_MIN_POWER_MIN               10
#define SWR_MIN_POWER_MAX               500

#define LOW_FWD_COEFF_MIN 1.0
#define LOW_FWD_COEFF_MAX 1000.0
#define LOW_REV_COEFF_MIN 1.0
#define LOW_REV_COEFF_MAX 1000.0
#define LOW_IFWD_COEFF_MIN 1.0
#define LOW_IFWD_COEFF_MAX 1000.0

#define MID_FWD_COEFF_MIN 1.0
#define MID_FWD_COEFF_MAX 1000.0
#define MID_REV_COEFF_MIN 1.0
#define MID_REV_COEFF_MAX 1000.0
#define MID_IFWD_COEFF_MIN 1.0
#define MID_IFWD_COEFF_MAX 1000.0

#define HIGH_FWD_COEFF_MIN 1.0
#define HIGH_FWD_COEFF_MAX 1000.0
#define HIGH_REV_COEFF_MIN 1.0
#define HIGH_REV_COEFF_MAX 1000.0
#define HIGH_IFWD_COEFF_MIN 1.0
#define HIGH_IFWD_COEFF_MAX 1000.0

// Per-band FWD / REV / input-FWD coefficients
#define BAND_COEFF_MIN 1.0
#define BAND_COEFF_MAX 1000.0

#define VOLTAGE_COEFF_MIN 1.0
#define VOLTAGE_COEFF_MAX 50.0
#define CURRENT_COEFF_MIN 0.1
#define CURRENT_COEFF_MAX 50.0
#define RSRV_COEFF_MIN 1.0
#define RSRV_COEFF_MAX 1000.0

#define ACS_ZERO_MIN 0.0
#define ACS_ZERO_MAX 10.0
#define ACS_SENS_MIN 0.001
#define ACS_SENS_MAX 1.0

#endif
