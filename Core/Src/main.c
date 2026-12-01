/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "adc.h"
#include "uart_handler.h"
#include "variables.h"
#include "flash_storage.h"
#include "pwm.h"
#include "process_data.h"
#include "set_functions.h"
#include "frequency_measurement.h"
#include "ds18b20.h"
#include "ow.h"
#include "default_values.h"
#include <string.h>


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

CAN_HandleTypeDef hcan1;

IWDG_HandleTypeDef hiwdg;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim8;
TIM_HandleTypeDef htim9;
TIM_HandleTypeDef htim12;

UART_HandleTypeDef huart4;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_rx;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_UART4_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM8_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM12_Init(void);
static void MX_TIM9_Init(void);
static void MX_CAN1_Init(void);
/* USER CODE BEGIN PFP */
static void MX_IWDG_Init(void);
static void adc_start(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

ds18b20_t ds18;
ds18b20_t ds18_w;


#define ZERO_CONFIRM_COUNT 3
static uint8_t plate_zero_count = 0;
static uint8_t water_zero_count = 0;

// DS18B20 liveness. plate_temp / water_temp only change on a good read, so a dead,
// disconnected or CRC-failing sensor would otherwise freeze the last value: the
// over-temperature checks in process_data() would compare against a stale number and
// auto-PWM would stay at its last duty. A sensor delivers a reading every ~1.8 s (TIM4
// ~1.1 Hz flag, request + read on alternate ticks), so 15 s = ~8 missed readings.
#define TEMP_STALE_MS 15000u
static uint32_t plate_ok_tick = 0;
static uint32_t water_ok_tick = 0;

volatile uint8_t tim4_flag = 0;
volatile uint8_t telemetry_flag = 0;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    // TIM5 (50 kHz protection tick) and TIM9/TIM12 (One-Wire bit timing) are handled by
    // bare IRQ handlers in stm32f4xx_it.c (process_data() / ow_callback() directly).
    if (htim->Instance == TIM4)
    {
    	telemetry_flag = 1;
        static uint8_t counter = 0;
        tim4_flag = (counter == 1);
        counter = (counter + 1) % 2;
    }
}

// Clear getfreq_flag only if no new PTT rising edge arrived since `seq` was sampled.
// Compare + clear under PRIMASK so the ISR cannot set the flag for a new key-up in
// between (that request must survive, or the relay closes without a band check).
// Start (or restart) the continuous ADC scan into adc_dma_buffer. Circular DMA keeps the
// buffer fresh on its own; the per-scan transfer-complete / half-transfer interrupts
// (~130 kHz) are silenced — process_data() reads the buffer directly at 50 kHz. TE stays
// enabled. HAL_ADC_Start_DMA also clears a pending OVR flag.
static void adc_start(void)
{
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_dma_buffer, 6);
    __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_TC | DMA_IT_HT);
}

static void getfreq_done(uint32_t seq)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    if (ptt_edge_seq == seq) {
        getfreq_flag = false;
    }
    __set_PRIMASK(pm);
}

// Suspicious DS18B20 values need ZERO_CONFIRM_COUNT consecutive reads before they are
// accepted: 0 (bus glitch) and 85.00 C — the power-on scratchpad value a sensor returns
// with a VALID CRC after it was reset mid-cycle (e.g. a One-Wire low phase stretched past
// 480 us while the frequency measurement runs with IRQs off). A real 85 C trips the
// over-temperature alarm at its (lower) threshold long before this matters.
static bool confirm_temp(float new_temp, uint8_t *zero_counter)
{
    if (new_temp == 0.0f || new_temp == 85.0f) {
        (*zero_counter)++;
        if (*zero_counter >= ZERO_CONFIRM_COUNT) {
            return true;
        }
        return false;
    }

    *zero_counter = 0;
    return true;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM4_Init();
  MX_USART3_UART_Init();
  MX_UART4_Init();
  MX_TIM5_Init();
  MX_TIM3_Init();
  MX_TIM8_Init();
  MX_TIM2_Init();
  MX_TIM12_Init();
  MX_TIM9_Init();
  MX_CAN1_Init();
  /* USER CODE BEGIN 2 */
  adc_start();

  // Interrupt priorities (group 4 = 4 preempt bits, 0 sub).
  //   0 = TIM9/TIM12 (One-Wire bit timing)  highest
  //   1 = TIM5 (50 kHz protection)
  //   2 = UART / RX-DMA / TIM4 (telemetry & command housekeeping)
  //   3 = ADC DMA (error only)
  // One-Wire sits ABOVE protection: its slot edges are driven from the TIM9/TIM12 ISRs and
  // must land within ~1 us. With TIM5 on top, process_data() (~5 us) preempted them and
  // shifted the edges by its whole duration — measured over SWD (DWT): read-slot sample up
  // to 16.9 us after the fall (spec < 15), read low 0.5-10 us, write-1 low up to 15.8 us;
  // the water sensor (long cable, slow rise) then read '1' bits as '0' -> CRC failures in
  // ~half of its reads and false water_sensor / plate_sensor alarms. With One-Wire on top
  // all slots stay within +-0.5 us and the CRC failures are gone. Cost to protection: the
  // One-Wire ISR body is <= 2 us and only runs during a transfer (a few ms every ~0.9 s),
  // so a protection tick is delayed by at most ~4 us (both buses back to back) — no tick
  // is lost (period 20 us) and it is negligible against the 60 us trip confirmation and
  // the 200 us EMA. Keep the One-Wire ISRs this short.
  HAL_NVIC_SetPriority(TIM1_BRK_TIM9_IRQn,   0, 0);
  HAL_NVIC_SetPriority(TIM8_BRK_TIM12_IRQn,  0, 0);
  HAL_NVIC_SetPriority(TIM5_IRQn,            1, 0);
  HAL_NVIC_SetPriority(USART3_IRQn,          2, 0);
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn,    2, 0);
  HAL_NVIC_SetPriority(TIM4_IRQn,            2, 0);
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn,    3, 0);

  Flash_LoadAll();
  // An image written by older firmware may hold an unvalidated default_band. Fall back to
  // the built-in default (RAM only) so boot / "band" alarm reset never loop on BAND_UNKNOWN.
  if (band_from_string(default_band) == BAND_UNKNOWN) {
      strcpy(default_band, DEFAULT_BAND_VALUE);
  }
  // The boot band must be an enabled one (band_mask may exclude the default).
  band_mask_apply(false);
  strncpy(current_band, default_band, sizeof(current_band));
  current_band[sizeof(current_band) - 1] = '\0';
  current_band_id = band_from_string(current_band);
  set_band_gpio(current_band);
  process_data_on_config_change();

  HAL_TIM_Base_Start_IT(&htim5);
  HAL_TIM_Base_Start_IT(&htim4);

  HAL_TIM_IC_Init(&htim8);
  FrequencyCounter_Init();   // TIM8 free-running HF_IN counter (sampled by TIM5 ISR)

  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

  //auto_pwm_pump = false;
  //auto_pwm_fan = false;
  //pwm_pump = 10;
  //pwm_cooler = 10;
  //PWM_SetPumpDuty(pwm_pump);
  //PWM_SetFanDuty(pwm_cooler);

  uart_receive_init();
  uart_receive_start();

  //plate temp sensor
  ow_init_t ow_init_struct;
  ow_init_struct.tim_handle = &htim9;
  //ow_init_struct.tim_handle = NULL;
  ow_init_struct.gpio = DS1_GPIO_Port;
  ow_init_struct.pin = DS1_Pin;
  ow_init_struct.tim_cb = NULL;
  ow_init_struct.done_cb = NULL;
  //ow_init_struct.rom_id_filter = DS18B20_ID;
  ds18b20_init(&ds18, &ow_init_struct);

  // Update ROM IDs for all devices
  //ds18b20_update_rom_id(&ds18);
  //while(ds18b20_is_busy(&ds18));

  // Configure alarm thresholds and resolution
  ds18b20_config_t ds18_conf = {
      .alarm_high = 50,
      .alarm_low = -50,
      .cnv_bit = DS18B20_CNV_BIT_12
  };
  ds18b20_conf(&ds18, &ds18_conf);
  while(ds18b20_is_busy(&ds18));

  //water temp sensor
  ow_init_t ow_init_struct_w;
  ow_init_struct_w.tim_handle = &htim12;
  ow_init_struct_w.gpio = DS2_GPIO_Port;
  ow_init_struct_w.pin = DS2_Pin;
  ow_init_struct_w.tim_cb = NULL;
  ow_init_struct_w.done_cb = NULL;
  ds18b20_init(&ds18_w, &ow_init_struct_w);

  ds18b20_config_t ds18_conf_w = {
      .alarm_high = 50,
      .alarm_low = -50,
      .cnv_bit = DS18B20_CNV_BIT_12
  };
  ds18b20_conf(&ds18_w, &ds18_conf_w);
  while(ds18b20_is_busy(&ds18_w));

  HAL_UART_Transmit(&huart4, (uint8_t*)"pa_ctl_light started\r\n", 22, HAL_MAX_DELAY);

  bool ds_cycle = false;
  bool ds_cycle_w = false;
  ds18b20_cnv(&ds18);
  ds18b20_cnv(&ds18_w);

  // Start the independent watchdog LAST, after all blocking init (DS18B20 conf/convert
  // busy-waits) has completed — otherwise those could trip it before the loop begins.
  // ~1 s window; the main loop refreshes it every iteration. If the loop ever hangs the
  // MCU resets into a safe state (enabled=false, PTT off). Flash_SaveAll() widens the
  // window for the duration of a sector erase (see flash_storage.c).
  MX_IWDG_Init();

  // Liveness grace starts here: both sensors have just been told to convert.
  plate_ok_tick = water_ok_tick = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  HAL_IWDG_Refresh(&hiwdg);

	  if (!startup_complete && HAL_GetTick() >= 2000) {
	      startup_complete = true;
	  }

	    if (telemetry_flag) {
	        telemetry_flag = 0;
	        send_telemetry();
	    }

	  if (getfreq_flag) {
	      // Snapshot the key-up sequence BEFORE reading ptt / measuring: any clear below
	      // goes through getfreq_done(seq), which keeps the flag if a new edge came since.
	      uint32_t seq = ptt_edge_seq;
	      if (!ptt || (!protection_enabled && !autoband)) {
	          // PTT released / disabled / alarmed before a band was locked — abandon the
	          // pending measurement so the next key-up starts a clean search.
	          // Manual band with protection switched off mid-search: drop the wrong-band
	          // check (the relay then closes) without touching the LPF. With autoband the
	          // search is NEVER dropped for protection being off: the LPF must follow the
	          // exciter regardless (keying a kW into the wrong filter kills the transistor).
	          getfreq_done(seq);
	      } else {
	          // Non-blocking, no IRQ masking: consumes the 100 us HF_IN counts the protection
	          // ISR has stored since the last call. Evidence is kept for the whole key-up
	          // (same seq), so SSB pauses between syllables do not restart the search.
	          uint32_t freq = 0;
	          freq_status_t st = getFrequencyBand(seq, &freq);

	          if (st == FREQ_LOCKED &&
	              !band_enabled(band_from_string(get_band_from_frequency(freq)))) {
	              // In a ham band, but one disabled in band_mask (no LPF fitted / not
	              // wanted): neither select it nor close the relay. Any mode, protection
	              // on or off — this is a hardware constraint, not a protection threshold.
	              trigger_alarm();
	              strcpy(alert_reason, "band_off");
	              getfreq_done(seq);
	          } else if (st == FREQ_LOCKED) {
	              if (autoband) {
	                  // Known-valid band: select it and drive the LPF BCD lines, then
	                  // release the relay gate.
	                  Band_t prev_band = current_band_id;
	                  set_band_from_frequency(freq);
	                  set_band_gpio(current_band);
	                  // LPF actually switched: restart the key-up delay so the relay
	                  // closes only after the filter relays have settled. Must precede
	                  // clearing getfreq_flag below (both volatile -> ordered).
	                  if (current_band_id != prev_band) {
	                      process_data_restart_keyup_delay();
	                  }
	              } else {
	                  const char *band = get_band_from_frequency(freq);
	                  if (strcmp(band, current_band) != 0) {
	                      trigger_alarm();
	                      strcpy(alert_reason, "wrong_band");
	                  }
	              }
	              getfreq_done(seq);   // relay may now close (unless re-keyed meanwhile)
	          } else if (st == FREQ_OUT_OF_BAND) {
	              // RF present but stably outside every ham band — never key the relay.
	              trigger_alarm();
	              strcpy(alert_reason, autoband ? "band" : "unk_freq_on_tx");
	              getfreq_done(seq);
	          }
	          // FREQ_NO_SIGNAL / FREQ_UNSTABLE: keep getfreq_flag set, hold the relay open
	          // and retry next iteration. This is the normal SSB "keyed up, not speaking
	          // yet" case — no alarm, no LPF change until real RF identifies the band.
	      }
	  }
	    if (tim4_flag) {
	        tim4_flag = 0;

	        // ===== Датчик платы =====
	        if (!ds18b20_is_cnv_done(&ds18)) {
	            // конверсия ещё идёт
	        }
	        else if (ds18b20_is_busy(&ds18)) {
	            // OW шина занята
	        }
	        else {
	            if (!ds_cycle) {
	                ow_err_t err = ds18b20_req_read(&ds18);
	                if (err == OW_ERR_NONE) {
	                    ds_cycle = true;
	                }
	            } else {
	                int16_t t = ds18b20_read_c(&ds18);
	                ow_err_t err2 = ds18b20_last_error(&ds18);

	                if (t != DS18B20_ERROR && err2 == OW_ERR_NONE) {
	                    float new_temp = (float)t / 100.0f;

	                    if (confirm_temp(new_temp, &plate_zero_count)) {
	                        plate_temp = new_temp;
	                        plate_ok_tick = HAL_GetTick();

	                        if (auto_pwm_pump) {
	                            pwm_pump = calculate_pwm_percentage(plate_temp,
	                                min_pump_speed_temp, max_pump_speed_temp);
	                            PWM_SetPumpDuty(pwm_pump);
	                        }
	                        if (auto_pwm_fan) {
	                            pwm_cooler = calculate_pwm_percentage(plate_temp,
	                                min_fan_speed_temp, max_fan_speed_temp);
	                            PWM_SetFanDuty(pwm_cooler);
	                        }
	                    }
	                }

	                ds_cycle = false;
	                ds18b20_cnv(&ds18);
	            }
	        }

	        // ===== Датчик воды =====
	        if (!ds18b20_is_cnv_done(&ds18_w)) {
	            // конверсия ещё идёт
	        }
	        else if (ds18b20_is_busy(&ds18_w)) {
	            // OW шина занята
	        }
	        else {
	            if (!ds_cycle_w) {
	                ow_err_t err = ds18b20_req_read(&ds18_w);
	                if (err == OW_ERR_NONE) {
	                    ds_cycle_w = true;
	                }
	            } else {
	                int16_t t = ds18b20_read_c(&ds18_w);
	                ow_err_t err2 = ds18b20_last_error(&ds18_w);

	                if (t != DS18B20_ERROR && err2 == OW_ERR_NONE) {
	                    float new_temp = (float)t / 100.0f;

	                    if (confirm_temp(new_temp, &water_zero_count)) {
	                        water_temp = new_temp;
	                        water_ok_tick = HAL_GetTick();
	                    }
	                }

	                ds_cycle_w = false;
	                ds18b20_cnv(&ds18_w);
	            }
	        }
	    }
	  // ===== Temperature sensor liveness =====
	  {
	      uint32_t now = HAL_GetTick();
	      bool plate_stale = (now - plate_ok_tick) > TEMP_STALE_MS;
	      bool water_stale = (now - water_ok_tick) > TEMP_STALE_MS;
	      if (plate_stale || water_stale) {
	          // Temperature unknown -> fail safe: full cooling. Auto-PWM recomputes from
	          // the next good plate reading once the sensor is back.
	          if (auto_pwm_pump && pwm_pump != 100) { pwm_pump = 100; PWM_SetPumpDuty(100); }
	          if (auto_pwm_fan && pwm_cooler != 100) { pwm_cooler = 100; PWM_SetFanDuty(100); }
	          // Same gating as the other protections (off during calibration). !alarm so
	          // another reason is not overwritten. Only while the amp is enabled (like the
	          // over-temperature checks): a disabled amp cannot transmit, and alarming then
	          // would re-trip right after every reset and lock the operator out of the
	          // settings. Enabling with the sensor still dead trips at once.
	          if (protection_enabled && startup_complete && enabled && !alarm) {
	              trigger_alarm();
	              strcpy(alert_reason, plate_stale ? "plate_sensor" : "water_sensor");
	          }
	      }
	  }

	  // ===== ADC liveness =====
	  // process_data() latched an ADC overrun (conversions stopped, adc_dma_buffer frozen).
	  // Restart the scan only once TX is guaranteed off: the ISR has raised the "adc" alarm,
	  // or protection is off / still in startup so no alarm will come. If the restart fails
	  // OVR stays set and the fault re-latches on the next tick.
	  if (adc_fault && (alarm || !protection_enabled || !startup_complete)) {
	      HAL_ADC_Stop_DMA(&hadc1);
	      adc_start();
	      adc_fault = false;
	  }

	  if (uart_data_ready) {
	      uart_data_ready = false;
	      process_received_data();
	  }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 6;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = 3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = 4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = 5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = 6;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 16;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_1TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_1TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 839;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 9;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 499;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 41999;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 899;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 419;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 3;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 65535;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_EXTERNAL1;
  sSlaveConfig.InputTrigger = TIM_TS_TI1FP1;
  sSlaveConfig.TriggerPolarity = TIM_TRIGGERPOLARITY_RISING;
  sSlaveConfig.TriggerFilter = 0;
  if (HAL_TIM_SlaveConfigSynchro(&htim8, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */
  __HAL_TIM_DISABLE_IT(&htim8, TIM_IT_UPDATE);
  /* USER CODE END TIM8_Init 2 */

}

/**
  * @brief TIM9 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM9_Init(void)
{

  /* USER CODE BEGIN TIM9_Init 0 */

  /* USER CODE END TIM9_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};

  /* USER CODE BEGIN TIM9_Init 1 */

  /* USER CODE END TIM9_Init 1 */
  htim9.Instance = TIM9;
  htim9.Init.Prescaler = 167;
  htim9.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim9.Init.Period = 65535;
  htim9.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim9.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim9) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim9, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM9_Init 2 */

  /* USER CODE END TIM9_Init 2 */

}

/**
  * @brief TIM12 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM12_Init(void)
{

  /* USER CODE BEGIN TIM12_Init 0 */

  /* USER CODE END TIM12_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};

  /* USER CODE BEGIN TIM12_Init 1 */

  /* USER CODE END TIM12_Init 1 */
  htim12.Instance = TIM12;
  htim12.Init.Prescaler = 83;
  htim12.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim12.Init.Period = 65535;
  htim12.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim12.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim12) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim12, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM12_Init 2 */

  /* USER CODE END TIM12_Init 2 */

}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 115200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_HalfDuplex_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, DS2_Pin|DS1_Pin|PTT_OUT_Pin|PWR_CTL_Pin
                          |PTT_RELAY_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, RSRV_O_D_2_Pin|RSRV_O_D_1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, BCD1_Pin|BCD2_Pin|BCD4_Pin|BCD8_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : BTN_Pin */
  GPIO_InitStruct.Pin = BTN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(BTN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : BCD8_IN_Pin BCD4_IN_Pin BCD2_IN_Pin BCD1_IN_Pin
                           PTT_IN_Pin RSRV_I_D_Pin */
  GPIO_InitStruct.Pin = BCD8_IN_Pin|BCD4_IN_Pin|BCD2_IN_Pin|BCD1_IN_Pin
                          |PTT_IN_Pin|RSRV_I_D_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : DS2_Pin DS1_Pin */
  GPIO_InitStruct.Pin = DS2_Pin|DS1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : RSRV_O_D_2_Pin RSRV_O_D_1_Pin */
  GPIO_InitStruct.Pin = RSRV_O_D_2_Pin|RSRV_O_D_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : BCD1_Pin BCD2_Pin BCD4_Pin BCD8_Pin */
  GPIO_InitStruct.Pin = BCD1_Pin|BCD2_Pin|BCD4_Pin|BCD8_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PTT_OUT_Pin PWR_CTL_Pin PTT_RELAY_Pin */
  GPIO_InitStruct.Pin = PTT_OUT_Pin|PWR_CTL_Pin|PTT_RELAY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/**
  * @brief Independent watchdog init. Clocked by LSI (~32 kHz).
  *        Prescaler 128 -> 4 ms tick; reload 250 -> ~1.0 s timeout.
  *        HAL_IWDG_Init() also starts it (cannot be stopped afterwards).
  * @note  flash_storage.c temporarily widens the reload to ~16 s around a sector
  *        erase, which stalls code fetch for ~2-4 s and would otherwise reset the MCU.
  */
static void MX_IWDG_Init(void)
{
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_128;
  hiwdg.Init.Reload = 250;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  // Fail-safe: drop PTT, the PA relay and PA power before spinning (see fault handlers).
  GPIOB->BSRR = (uint32_t)(PTT_OUT_Pin | PTT_RELAY_Pin | PWR_CTL_Pin) << 16;
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
