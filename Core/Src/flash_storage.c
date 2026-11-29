#include "flash_storage.h"
#include "variables.h"
#include "default_values.h"
#include "stm32f4xx.h"
#include "main.h"          // PTT_OUT / PTT_RELAY pin macros
#include <stdio.h>
#include <string.h>

// STM32F405RGTx
// Sector 11: 0x080E0000 - 0x080FFFFF (128 KB)
//#define FLASH_SECTOR_ADDR        ((uint32_t)0x080E0000)
#define FLASH_SECTOR_ADDR         0x080E0000
#define MAX_SWR_ADDR             (FLASH_SECTOR_ADDR + 0)
#define MAX_CURRENT_ADDR         (FLASH_SECTOR_ADDR + 4)
#define MAX_VOLTAGE_ADDR         (FLASH_SECTOR_ADDR + 8)
#define MAX_WATER_TEMP_ADDR      (FLASH_SECTOR_ADDR + 12)
#define MAX_PLATE_TEMP_ADDR      (FLASH_SECTOR_ADDR + 16)
#define MAX_PUMP_SPEED_TEMP_ADDR (FLASH_SECTOR_ADDR + 20)
#define MIN_PUMP_SPEED_TEMP_ADDR (FLASH_SECTOR_ADDR + 24)
#define MAX_FAN_SPEED_TEMP_ADDR  (FLASH_SECTOR_ADDR + 28)
#define MIN_FAN_SPEED_TEMP_ADDR  (FLASH_SECTOR_ADDR + 32)
#define AUTOBAND_ADDR            (FLASH_SECTOR_ADDR + 36)
#define DEFAULT_BAND_ADDR        (FLASH_SECTOR_ADDR + 40)
#define FLASH_SIGNATURE_ADDR     (FLASH_SECTOR_ADDR + 48)
#define MAX_INPUT_POWER_ADDR     (FLASH_SECTOR_ADDR + 52)
#define LOW_FWD_COEFF			 (FLASH_SECTOR_ADDR + 56)
#define LOW_REV_COEFF     		 (FLASH_SECTOR_ADDR + 60)
#define LOW_IFWD_COEFF     		 (FLASH_SECTOR_ADDR + 64)
#define MID_FWD_COEFF			 (FLASH_SECTOR_ADDR + 68)
#define MID_REV_COEFF     	     (FLASH_SECTOR_ADDR + 72)
#define MID_IFWD_COEFF     	     (FLASH_SECTOR_ADDR + 76)
#define HIGH_FWD_COEFF			 (FLASH_SECTOR_ADDR + 80)
#define HIGH_REV_COEFF     	     (FLASH_SECTOR_ADDR + 84)
#define HIGH_IFWD_COEFF     	 (FLASH_SECTOR_ADDR + 88)
#define VOLTAGE_COEFF     		 (FLASH_SECTOR_ADDR + 92)
#define CURRENT_COEFF     		 (FLASH_SECTOR_ADDR + 96)
#define RSRV_COEFF     			 (FLASH_SECTOR_ADDR + 100)
#define MIN_COEFF     			 (FLASH_SECTOR_ADDR + 104)
#define ACS_ZERO	   			 (FLASH_SECTOR_ADDR + 108)
#define ACS_SENS				 (FLASH_SECTOR_ADDR + 112)
#define FLASH_SIGNATURE          0x55AA1234

// CRC32 over the whole config image (offsets 0..CONFIG_CRC_LEN, which includes the
// signature). Stored just past the last value (ACS_SENS ends at offset 115).
#define CONFIG_CRC_LEN           116
#define CONFIG_CRC_ADDR          (FLASH_SECTOR_ADDR + CONFIG_CRC_LEN)

// Fields added after the CRC word. They get a second CRC (CRC2) over 0..CONFIG_CRC2_LEN,
// which covers the original image, CRC1 and the new fields. CRC1 keeps its old meaning
// (0..115), so an image written by this firmware still loads on older firmware, and an
// older image (offsets >= 120 still erased, CRC2 == 0xFFFFFFFF) loads here through the
// CRC1 path with the new fields at their defaults.
#define TX_TIMEOUT_ADDR          (FLASH_SECTOR_ADDR + 120)
#define CONFIG_CRC2_LEN          124
#define CONFIG_CRC2_ADDR         (FLASH_SECTOR_ADDR + CONFIG_CRC2_LEN)

// Same scheme once more: swr_min_power at 128, CRC3 at 132 over 0..131 (CRC1/CRC2 keep
// their meaning, so the image still loads on older firmware). CRC3 erased -> older image,
// verified through CRC2/CRC1 with swr_min_power at its default.
#define SWR_MIN_POWER_ADDR       (FLASH_SECTOR_ADDR + 128)
#define CONFIG_CRC3_LEN          132
#define CONFIG_CRC3_ADDR         (FLASH_SECTOR_ADDR + CONFIG_CRC3_LEN)

#define MIN(a,b) (((a) < (b)) ? (a) : (b))

// IWDG reload values (prescaler 128, ~4 ms/tick — must match MX_IWDG_Init in main.c):
//   250  -> ~1.0 s  (normal operation)
//   4095 -> ~16 s   (spans a 2-4 s sector erase that freezes the CPU)
#define IWDG_RELOAD_NORMAL   250
#define IWDG_RELOAD_FLASH    0x0FFF

// Bitwise CRC32 (poly 0xEDB88320) over a flash byte range — used to detect config
// corruption / bit-rot. Small and only run at boot / on save, so no table needed.
static uint32_t crc32_region(const uint8_t *data, uint32_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1u)));
        }
    }
    return ~crc;
}

// Reprogram the IWDG down-counter reload and apply it immediately. Harmless if the
// IWDG has not been started yet (e.g. the first-boot save from Flash_LoadAll).
static void iwdg_set_reload(uint16_t rlr) {
    IWDG->KR  = 0x5555;   // enable write access to RLR
    IWDG->RLR = rlr;
    // The new RLR must cross into the LSI clock domain before a reload latches it —
    // RVU is set until that completes (~5 LSI cycles). Reloading before RVU clears
    // (as the counter did previously) latches the OLD value, so the widened window
    // would not take effect and the ~2-4 s erase stall below could trip the IWDG.
    // Bounded spin: at the first-boot save LSI is not running yet (IWDG not started),
    // so RVU never clears — time out harmlessly rather than hang (IWDG is off then, so
    // which value latches does not matter). Once running, RVU clears in well under this.
    for (uint32_t guard = 1000000u; (IWDG->SR & IWDG_SR_RVU) && guard; guard--) { }
    IWDG->KR  = 0xAAAA;   // reload counter with the (now synchronized) value
}

#if FLASH_SECTOR_ADDR < 0x08000000 || FLASH_SECTOR_ADDR >= 0x08100000
#error "Invalid flash address for STM32F405RGTx"
#endif

// ==== Универсальные функции чтения ====
__attribute__((section(".RamFunc")))
uint8_t Flash_ReadU8(uint32_t address, uint8_t default_val) {
    uint32_t raw = *(__IO uint32_t*)address;
    if (raw == 0xFFFFFFFF || raw > 255) return default_val;
    return (uint8_t)raw;
}

__attribute__((section(".RamFunc")))
uint32_t Flash_ReadU32(uint32_t address, uint32_t default_val) {
    uint32_t raw = *(__IO uint32_t*)address;
    return (raw == 0xFFFFFFFF) ? default_val : raw;
}

__attribute__((section(".RamFunc")))
bool Flash_ReadBool(uint32_t address, bool default_val) {
    uint32_t raw = *(__IO uint32_t*)address;
    if (raw == 0xFFFFFFFF) return default_val;
    return (raw != 0);
}

__attribute__((section(".RamFunc")))
float Flash_ReadFloat(uint32_t address, float default_val) {
    uint32_t raw = *(__IO uint32_t*)address;
    if (raw == 0xFFFFFFFF) return default_val;

    union {
        float f;
        uint32_t u;
    } conv;

    conv.u = raw;
    return conv.f;
}

__attribute__((section(".RamFunc")))
void Flash_ReadString4(uint32_t address, char *dest) {
	uint32_t packed = *(__IO uint32_t*)address;
	if (packed == 0xFFFFFFFF) {
		dest[0] = 0;
	}
	else {
		memcpy(dest, &packed, 4); dest[4] = 0;
	} }


__attribute__((section(".RamFunc")))
static bool Flash_EraseSector(void) {
    FLASH_EraseInitTypeDef erase;
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Sector = FLASH_SECTOR_11;
    erase.NbSectors = 1;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    uint32_t sector_error;
    return HAL_FLASHEx_Erase(&erase, &sector_error) == HAL_OK &&
           sector_error == 0xFFFFFFFFu;
}

static void Flash_SetDefaultValues(void) {
    max_swr             = DEFAULT_MAX_SWR;
    max_current         = DEFAULT_MAX_CURRENT;
    max_voltage         = DEFAULT_MAX_VOLTAGE;
    max_water_temp      = DEFAULT_MAX_WATER_TEMP;
    max_plate_temp      = DEFAULT_MAX_PLATE_TEMP;
    max_pump_speed_temp = DEFAULT_MAX_PUMP_SPEED_TEMP;
    min_pump_speed_temp = DEFAULT_MIN_PUMP_SPEED_TEMP;
    max_fan_speed_temp  = DEFAULT_MAX_FAN_SPEED_TEMP;
    min_fan_speed_temp  = DEFAULT_MIN_FAN_SPEED_TEMP;
    max_input_power     = DEFAULT_MAX_INPUT_POWER;
    min_coeff           = DEFAULT_MIN_COEFF;
    autoband            = DEFAULT_AUTOBAND;
    tx_timeout          = DEFAULT_TX_TIMEOUT;
    swr_min_power       = DEFAULT_SWR_MIN_POWER;

    low_fwd_coeff   = DEFAULT_LOW_FWD_COEFF;
    low_rev_coeff   = DEFAULT_LOW_REV_COEFF;
    low_ifwd_coeff  = DEFAULT_LOW_IFWD_COEFF;
    mid_fwd_coeff   = DEFAULT_MID_FWD_COEFF;
    mid_rev_coeff   = DEFAULT_MID_REV_COEFF;
    mid_ifwd_coeff  = DEFAULT_MID_IFWD_COEFF;
    high_fwd_coeff  = DEFAULT_HIGH_FWD_COEFF;
    high_rev_coeff  = DEFAULT_HIGH_REV_COEFF;
    high_ifwd_coeff = DEFAULT_HIGH_IFWD_COEFF;

    voltage_coeff   = DEFAULT_VOLTAGE_COEFF;
    current_coeff   = DEFAULT_CURRENT_COEFF;
    rsrv_coeff      = DEFAULT_RSRV_COEFF;
    acs_zero        = DEFAULT_ACS_ZERO;
    acs_sens        = DEFAULT_ACS_SENS;

    snprintf(default_band, sizeof(default_band), "%s", DEFAULT_BAND_VALUE);
}


bool Flash_IsDataSaved(void) {
    uint32_t signature = *(__IO uint32_t*)FLASH_SIGNATURE_ADDR;
    return (signature == FLASH_SIGNATURE);
}

#define CONFIG_IMAGE_WORDS  34   // offsets 0..135: values, signature, CRC1, tx_timeout, CRC2,
                                 // swr_min_power, CRC3

static inline void img_put_u32(uint32_t *img, uint32_t addr, uint32_t v) {
    img[(addr - FLASH_SECTOR_ADDR) / 4u] = v;
}

static inline void img_put_float(uint32_t *img, uint32_t addr, float f) {
    uint32_t u;
    memcpy(&u, &f, sizeof(u));
    img_put_u32(img, addr, u);
}

// Build the exact config image in RAM. Unused words stay 0xFFFFFFFF (erased state), so the
// image is byte-identical to the old word-by-word layout and loads on older firmware.
static void build_config_image(uint32_t *img) {
    memset(img, 0xFF, CONFIG_IMAGE_WORDS * 4u);

    img_put_u32(img, MAX_SWR_ADDR,             max_swr);
    img_put_u32(img, MAX_CURRENT_ADDR,         max_current);
    img_put_u32(img, MAX_VOLTAGE_ADDR,         max_voltage);
    img_put_u32(img, MAX_WATER_TEMP_ADDR,      max_water_temp);
    img_put_u32(img, MAX_PLATE_TEMP_ADDR,      max_plate_temp);
    img_put_u32(img, MAX_PUMP_SPEED_TEMP_ADDR, max_pump_speed_temp);
    img_put_u32(img, MIN_PUMP_SPEED_TEMP_ADDR, min_pump_speed_temp);
    img_put_u32(img, MAX_FAN_SPEED_TEMP_ADDR,  max_fan_speed_temp);
    img_put_u32(img, MIN_FAN_SPEED_TEMP_ADDR,  min_fan_speed_temp);
    img_put_u32(img, AUTOBAND_ADDR,            autoband ? 1u : 0u);

    uint32_t band;
    memcpy(&band, default_band, 4);
    img_put_u32(img, DEFAULT_BAND_ADDR,        band);

    img_put_u32(img, FLASH_SIGNATURE_ADDR,     FLASH_SIGNATURE);
    img_put_u32(img, MAX_INPUT_POWER_ADDR,     max_input_power);

    img_put_float(img, LOW_FWD_COEFF,   low_fwd_coeff);
    img_put_float(img, LOW_REV_COEFF,   low_rev_coeff);
    img_put_float(img, LOW_IFWD_COEFF,  low_ifwd_coeff);
    img_put_float(img, MID_FWD_COEFF,   mid_fwd_coeff);
    img_put_float(img, MID_REV_COEFF,   mid_rev_coeff);
    img_put_float(img, MID_IFWD_COEFF,  mid_ifwd_coeff);
    img_put_float(img, HIGH_FWD_COEFF,  high_fwd_coeff);
    img_put_float(img, HIGH_REV_COEFF,  high_rev_coeff);
    img_put_float(img, HIGH_IFWD_COEFF, high_ifwd_coeff);
    img_put_float(img, VOLTAGE_COEFF,   voltage_coeff);
    img_put_float(img, CURRENT_COEFF,   current_coeff);
    img_put_float(img, RSRV_COEFF,      rsrv_coeff);
    img_put_u32  (img, MIN_COEFF,       min_coeff);
    img_put_float(img, ACS_ZERO,        acs_zero);
    img_put_float(img, ACS_SENS,        acs_sens);

    // CRC1 over 0..115, CRC2 over 0..123, CRC3 over 0..131 — computed from the RAM image, NOT read back
    // from FLASH. A CRC over the readback would match whatever actually got programmed, so
    // a failed word write would be "validated" and silently load as a default next boot.
    img_put_u32(img, CONFIG_CRC_ADDR,  crc32_region((const uint8_t *)img, CONFIG_CRC_LEN));
    img_put_u32(img, TX_TIMEOUT_ADDR,  tx_timeout);
    img_put_u32(img, CONFIG_CRC2_ADDR, crc32_region((const uint8_t *)img, CONFIG_CRC2_LEN));
    img_put_u32(img, SWR_MIN_POWER_ADDR, swr_min_power);
    img_put_u32(img, CONFIG_CRC3_ADDR, crc32_region((const uint8_t *)img, CONFIG_CRC3_LEN));
}

static bool program_word(const uint32_t *img, uint32_t addr) {
    uint32_t v = img[(addr - FLASH_SECTOR_ADDR) / 4u];
    if (v == 0xFFFFFFFFu) return true;   // erased already — nothing to program
    return HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, v) == HAL_OK;
}

bool Flash_SaveAll(void) {
    // Hard TX interlock: forbid transmission for the whole persistent-memory operation.
    // Erasing sector 11 stalls code fetch on single-bank F4 (~1-4 s) and freezes the
    // protection ISR, so drive PTT/relay off and hold flash_busy (process_data() refuses
    // to re-key while it is set) until the write completes.
    flash_busy = true;
    HAL_GPIO_WritePin(PTT_OUT_GPIO_Port,   PTT_OUT_Pin,   GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PTT_RELAY_GPIO_Port, PTT_RELAY_Pin, GPIO_PIN_RESET);

    uint32_t img[CONFIG_IMAGE_WORDS];
    build_config_image(img);

    // The main loop cannot refresh the watchdog while the erase stalls the CPU, so widen
    // the IWDG window to span the whole operation, then restore the ~1 s window at the end.
    iwdg_set_reload(IWDG_RELOAD_FLASH);

    HAL_FLASH_Unlock();
    bool ok = Flash_EraseSector();

    // Values first, then signature, then CRC1, CRC2, CRC3 — a power loss mid-save leaves the
    // signature or CRC erased, never a valid-looking partial image.
    for (uint32_t addr = FLASH_SECTOR_ADDR; ok && addr < FLASH_SECTOR_ADDR + CONFIG_IMAGE_WORDS * 4u; addr += 4) {
        if (addr == FLASH_SIGNATURE_ADDR || addr == CONFIG_CRC_ADDR ||
            addr == CONFIG_CRC2_ADDR || addr == CONFIG_CRC3_ADDR) continue;
        ok = program_word(img, addr);
    }
    if (ok) ok = program_word(img, FLASH_SIGNATURE_ADDR);
    if (ok) ok = program_word(img, CONFIG_CRC_ADDR);
    if (ok) ok = program_word(img, CONFIG_CRC2_ADDR);
    if (ok) ok = program_word(img, CONFIG_CRC3_ADDR);

    HAL_FLASH_Lock();

    // Read back and compare the whole image: catches a write that HAL reported OK but
    // that did not stick (e.g. a word that was not erased).
    if (ok) ok = memcmp((const void *)FLASH_SECTOR_ADDR, img, sizeof(img)) == 0;

    iwdg_set_reload(IWDG_RELOAD_NORMAL);
    flash_busy = false;
    return ok;
}

void Flash_LoadAll(void) {
    if (!Flash_IsDataSaved()) {
        Flash_SetDefaultValues();
        Flash_SaveAll();
        return;
    }

    // Integrity check. A stored CRC of 0xFFFFFFFF means an old (pre-CRC) image — trust the
    // signature and keep the values (they get a CRC on the next save). Otherwise a mismatch
    // means corruption/bit-rot: fall back to safe defaults rather than run on bad
    // calibration (which would mis-scale power/SWR).
    // The newest CRC present covers everything before it: CRC3 (this firmware) -> CRC2
    // (tx_timeout-era image) -> CRC1 (older image), each falling back when erased.
    uint32_t stored_crc3 = *(__IO uint32_t *)CONFIG_CRC3_ADDR;
    uint32_t stored_crc2 = *(__IO uint32_t *)CONFIG_CRC2_ADDR;
    uint32_t stored_crc  = *(__IO uint32_t *)CONFIG_CRC_ADDR;
    bool corrupt = false;
    if (stored_crc3 != 0xFFFFFFFFu) {
        corrupt = crc32_region((const uint8_t *)FLASH_SECTOR_ADDR, CONFIG_CRC3_LEN) != stored_crc3;
    } else if (stored_crc2 != 0xFFFFFFFFu) {
        corrupt = crc32_region((const uint8_t *)FLASH_SECTOR_ADDR, CONFIG_CRC2_LEN) != stored_crc2;
    } else if (stored_crc != 0xFFFFFFFFu) {
        corrupt = crc32_region((const uint8_t *)FLASH_SECTOR_ADDR, CONFIG_CRC_LEN) != stored_crc;
    }
    if (corrupt) {
        Flash_SetDefaultValues();
        Flash_SaveAll();
        return;
    }

    max_swr              = Flash_ReadU8(MAX_SWR_ADDR, DEFAULT_MAX_SWR);
    max_current          = Flash_ReadU8(MAX_CURRENT_ADDR, DEFAULT_MAX_CURRENT);
    max_voltage          = Flash_ReadU8(MAX_VOLTAGE_ADDR, DEFAULT_MAX_VOLTAGE);
    max_water_temp       = Flash_ReadU8(MAX_WATER_TEMP_ADDR, DEFAULT_MAX_WATER_TEMP);
    max_plate_temp       = Flash_ReadU8(MAX_PLATE_TEMP_ADDR, DEFAULT_MAX_PLATE_TEMP);
    max_pump_speed_temp  = Flash_ReadU8(MAX_PUMP_SPEED_TEMP_ADDR, DEFAULT_MAX_PUMP_SPEED_TEMP);
    min_pump_speed_temp  = Flash_ReadU8(MIN_PUMP_SPEED_TEMP_ADDR, DEFAULT_MIN_PUMP_SPEED_TEMP);
    max_fan_speed_temp   = Flash_ReadU8(MAX_FAN_SPEED_TEMP_ADDR, DEFAULT_MAX_FAN_SPEED_TEMP);
    min_fan_speed_temp   = Flash_ReadU8(MIN_FAN_SPEED_TEMP_ADDR, DEFAULT_MIN_FAN_SPEED_TEMP);
    max_input_power      = Flash_ReadU8(MAX_INPUT_POWER_ADDR, DEFAULT_MAX_INPUT_POWER);
    min_coeff            = Flash_ReadU8(MIN_COEFF, DEFAULT_MIN_COEFF);  // <-- было ReadFloat

    autoband             = Flash_ReadBool(AUTOBAND_ADDR, DEFAULT_AUTOBAND);

    // Erased (older image) or out of range -> default. Never leave the TX timer unarmed.
    uint32_t tot         = Flash_ReadU32(TX_TIMEOUT_ADDR, DEFAULT_TX_TIMEOUT);
    tx_timeout           = (tot >= TX_TIMEOUT_MIN && tot <= TX_TIMEOUT_MAX)
                           ? (uint16_t)tot : DEFAULT_TX_TIMEOUT;
    uint32_t smp         = Flash_ReadU32(SWR_MIN_POWER_ADDR, DEFAULT_SWR_MIN_POWER);
    swr_min_power        = (smp >= SWR_MIN_POWER_MIN && smp <= SWR_MIN_POWER_MAX)
                           ? (uint16_t)smp : DEFAULT_SWR_MIN_POWER;

    low_fwd_coeff        = Flash_ReadFloat(LOW_FWD_COEFF, DEFAULT_LOW_FWD_COEFF);
    low_rev_coeff        = Flash_ReadFloat(LOW_REV_COEFF, DEFAULT_LOW_REV_COEFF);
    low_ifwd_coeff       = Flash_ReadFloat(LOW_IFWD_COEFF, DEFAULT_LOW_IFWD_COEFF);

    mid_fwd_coeff        = Flash_ReadFloat(MID_FWD_COEFF, DEFAULT_MID_FWD_COEFF);
    mid_rev_coeff        = Flash_ReadFloat(MID_REV_COEFF, DEFAULT_MID_REV_COEFF);
    mid_ifwd_coeff       = Flash_ReadFloat(MID_IFWD_COEFF, DEFAULT_MID_IFWD_COEFF);

    high_fwd_coeff       = Flash_ReadFloat(HIGH_FWD_COEFF, DEFAULT_HIGH_FWD_COEFF);
    high_rev_coeff       = Flash_ReadFloat(HIGH_REV_COEFF, DEFAULT_HIGH_REV_COEFF);
    high_ifwd_coeff      = Flash_ReadFloat(HIGH_IFWD_COEFF, DEFAULT_HIGH_IFWD_COEFF);

    voltage_coeff        = Flash_ReadFloat(VOLTAGE_COEFF, DEFAULT_VOLTAGE_COEFF);
    current_coeff        = Flash_ReadFloat(CURRENT_COEFF, DEFAULT_CURRENT_COEFF);
    rsrv_coeff           = Flash_ReadFloat(RSRV_COEFF, DEFAULT_RSRV_COEFF);
    acs_zero             = Flash_ReadFloat(ACS_ZERO, DEFAULT_ACS_ZERO);
    acs_sens             = Flash_ReadFloat(ACS_SENS, DEFAULT_ACS_SENS);

    Flash_ReadString4(DEFAULT_BAND_ADDR, default_band);
}

