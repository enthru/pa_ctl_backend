
/*
 * @file        ow_config.h
 * @brief       OneWire communication driver
 * @author      Nima Askari
 * @version     1.0.0
 * @license     See the LICENSE file in the root folder.
 *
 * @note        All my libraries are dual-licensed.
 *              Please review the licensing terms before using them.
 *              For any inquiries, feel free to contact me.
 *
 * @github      https://www.github.com/nimaltd
 * @linkedin    https://www.linkedin.com/in/nimaltd
 * @youtube     https://www.youtube.com/@nimaltd
 * @instagram   https://instagram.com/github.nimaltd
 *
 * Copyright (C) 2025 Nima Askari - NimaLTD. All rights reserved.
 */

#ifndef _OW_CONFIG_H_
#define _OW_CONFIG_H_

/*************************************************************************************************/
/** Includes **/
/*************************************************************************************************/

/* USER CODE BEGIN OW_INCLUDES */

/* USER CODE END OW_INCLUDES */

/*************************************************************************************************/
/** Configurations **/
/*************************************************************************************************/

/* USER CODE BEGIN OW_CONFIGURATION */

#define OW_MAX_DATA_LEN     16
#define OW_MAX_DEVICE       1
#define OW_DUAL_PINS        0
#if (OW_DUAL_PINS == 1)
#define OW_INVERT_RX        0
#define OW_INVERT_TX        0
#endif

#define OW_TIM_RST          500
// Presence is sampled OW_TIM_RST_DET after the reset release. Spec: the slave waits 15-60 us
// and then pulls low for 60-240 us, so the presence may already be over at 75 us — sample at
// 70 us (Maxim AN126), not 100.
#define OW_TIM_RST_DET      70
#define OW_TIM_WRITE_HIGH   70
#define OW_TIM_WRITE_LOW    10
// Read slot: the slave's data is only guaranteed valid for 15 us from the master's falling
// edge, so READ_LOW + READ_SAMPLE (+ ISR jitter) must stay below 15 us. The old 10 + 10 = 20 us
// sampled outside that window (worked only on slow-releasing parts; '0' bits could read as '1'
// -> CRC failures). Short periods are safe: ow_set_arr() forces an update if the ISR was late.
#define OW_TIM_READ_LOW     3
#define OW_TIM_READ_SAMPLE  8
#define OW_TIM_READ_HIGH    60

/* USER CODE END OW_CONFIGURATION */

#if (OW_MAX_DATA_LEN < 8)
#error  OW_MAX_DATA_LEN should be bigger than 8!
#endif

#if ((OW_MAX_DEVICE <= 0) || (OW_MAX_DEVICE >= 255))
#error  OW_MAX_DEVICE should be btween 1 and 255!
#endif

/*************************************************************************************************/
/** End of File **/
/*************************************************************************************************/

#endif /* _OW_CONFIG_H_ */
