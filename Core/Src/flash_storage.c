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

// Per-band power calibration: for Band_t b (0..10) FWD at 136 + 12*b, REV at +4, IFWD at +8
// (offsets 136..267), CRC4 at 268 over 0..267. Same scheme again — CRC1..CRC3 keep their
// meaning, so the image still loads on older firmware (which uses the low/mid/high group
// coefficients, still written below). CRC4 erased -> older image: the per-band arrays are
// seeded from the group coefficients.
#define BAND_CAL_ADDR            (FLASH_SECTOR_ADDR + 136)
#define BAND_CAL_FWD_ADDR(b)     (BAND_CAL_ADDR + 12u * (uint32_t)(b))
#define BAND_CAL_REV_ADDR(b)     (BAND_CAL_FWD_ADDR(b) + 4u)
#define BAND_CAL_IFWD_ADDR(b)    (BAND_CAL_FWD_ADDR(b) + 8u)
#define CONFIG_CRC4_LEN          (136 + 12 * BAND_CAL_COUNT)   // 268
#define CONFIG_CRC4_ADDR         (FLASH_SECTOR_ADDR + CONFIG_CRC4_LEN)

// Enabled-band mask (bit b = Band_t b) at 272, CRC5 at 276 over 0..275. Same scheme: CRC1..CRC4
// keep their meaning; CRC5 erased -> older image, all bands enabled.
#define BAND_MASK_ADDR           (FLASH_SECTOR_ADDR + 272)
#define CONFIG_CRC5_LEN          276
#define CONFIG_CRC5_ADDR         (FLASH_SECTOR_ADDR + CONFIG_CRC5_LEN)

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

// Seed the per-band calibration from the legacy low/mid/high group coefficients (the old
// grouping: 160-40 m low, 30-15 m mid, 12-6 m high).
static void band_cal_from_groups(void) {
    for (int b = 0; b < BAND_CAL_COUNT; b++) {
        if (b <= BAND_40M) {
            band_fwd_coeff[b] = low_fwd_coeff;  band_rev_coeff[b] = low_rev_coeff;  band_ifwd_coeff[b] = low_ifwd_coeff;
        } else if (b <= BAND_15M) {
            band_fwd_coeff[b] = mid_fwd_coeff;  band_rev_coeff[b] = mid_rev_coeff;  band_ifwd_coeff[b] = mid_ifwd_coeff;
        } else {
            band_fwd_coeff[b] = high_fwd_coeff; band_rev_coeff[b] = high_rev_coeff; band_ifwd_coeff[b] = high_ifwd_coeff;
        }
    }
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
    band_mask           = DEFAULT_BAND_MASK;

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

    band_cal_from_groups();
}


bool Flash_IsDataSaved(void) {
    uint32_t signature = *(__IO uint32_t*)FLASH_SIGNATURE_ADDR;
    return (signature == FLASH_SIGNATURE);
}

#define CONFIG_IMAGE_WORDS  70   // offsets 0..279: values, signature, CRC1, tx_timeout, CRC2,
                                 // swr_min_power, CRC3, per-band calibration, CRC4, band_mask, CRC5
_Static_assert(CONFIG_CRC4_LEN == 268, "config image layout");
_Static_assert(CONFIG_CRC5_LEN + 4 == CONFIG_IMAGE_WORDS * 4, "config image layout");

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
    for (int b = 0; b < BAND_CAL_COUNT; b++) {
        img_put_float(img, BAND_CAL_FWD_ADDR(b),  band_fwd_coeff[b]);
        img_put_float(img, BAND_CAL_REV_ADDR(b),  band_rev_coeff[b]);
        img_put_float(img, BAND_CAL_IFWD_ADDR(b), band_ifwd_coeff[b]);
    }
    img_put_u32(img, CONFIG_CRC4_ADDR, crc32_region((const uint8_t *)img, CONFIG_CRC4_LEN));
    img_put_u32(img, BAND_MASK_ADDR,   band_mask);
    img_put_u32(img, CONFIG_CRC5_ADDR, crc32_region((const uint8_t *)img, CONFIG_CRC5_LEN));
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

    // Values first, then signature, then CRC1..CRC5 — a power loss mid-save leaves the
    // signature or CRC erased, never a valid-looking partial image.
    for (uint32_t addr = FLASH_SECTOR_ADDR; ok && addr < FLASH_SECTOR_ADDR + CONFIG_IMAGE_WORDS * 4u; addr += 4) {
        if (addr == FLASH_SIGNATURE_ADDR || addr == CONFIG_CRC_ADDR ||
            addr == CONFIG_CRC2_ADDR || addr == CONFIG_CRC3_ADDR ||
            addr == CONFIG_CRC4_ADDR || addr == CONFIG_CRC5_ADDR) continue;
        ok = program_word(img, addr);
    }
    if (ok) ok = program_word(img, FLASH_SIGNATURE_ADDR);
    if (ok) ok = program_word(img, CONFIG_CRC_ADDR);
    if (ok) ok = program_word(img, CONFIG_CRC2_ADDR);
    if (ok) ok = program_word(img, CONFIG_CRC3_ADDR);
    if (ok) ok = program_word(img, CONFIG_CRC4_ADDR);
    if (ok) ok = program_word(img, CONFIG_CRC5_ADDR);

    HAL_FLASH_Lock();

    // Read back and compare the whole image: catches a write that HAL reported OK but
    // that did not stick (e.g. a word that was not erased).
    if (ok) ok = memcmp((const void *)FLASH_SECTOR_ADDR, img, sizeof(img)) == 0;

    iwdg_set_reload(IWDG_RELOAD_NORMAL);
    flash_busy = false;
    return ok;
}

// Stored value if erased-check passes and it lies in [min, max], else the default.
static uint8_t load_u8(uint32_t addr, uint8_t def, long min, long max) {
    uint8_t v = Flash_ReadU8(addr, def);
    return (v >= min && v <= max) ? v : def;
}

// Same for floats; a NaN fails both comparisons and falls back to the default too.
static float load_float(uint32_t addr, float def, float min, float max) {
    float v = Flash_ReadFloat(addr, def);
    return (v >= min && v <= max) ? v : def;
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
    // The newest CRC present covers everything before it: CRC5 (this firmware, band mask)
    // -> CRC4 (per-band calibration) -> CRC3 (swr_min_power-era) -> CRC2 (tx_timeout-era) -> CRC1 (older
    // image), each falling back when erased.
    uint32_t stored_crc5 = *(__IO uint32_t *)CONFIG_CRC5_ADDR;
    uint32_t stored_crc4 = *(__IO uint32_t *)CONFIG_CRC4_ADDR;
    uint32_t stored_crc3 = *(__IO uint32_t *)CONFIG_CRC3_ADDR;
    uint32_t stored_crc2 = *(__IO uint32_t *)CONFIG_CRC2_ADDR;
    uint32_t stored_crc  = *(__IO uint32_t *)CONFIG_CRC_ADDR;
    bool corrupt = false;
    if (stored_crc5 != 0xFFFFFFFFu) {
        corrupt = crc32_region((const uint8_t *)FLASH_SECTOR_ADDR, CONFIG_CRC5_LEN) != stored_crc5;
    } else if (stored_crc4 != 0xFFFFFFFFu) {
        corrupt = crc32_region((const uint8_t *)FLASH_SECTOR_ADDR, CONFIG_CRC4_LEN) != stored_crc4;
    } else if (stored_crc3 != 0xFFFFFFFFu) {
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

    // Every value is range-checked like a UART-set one: the CRC proves the image is intact,
    // not that an older firmware with other limits wrote sane values (max_swr = 255 would
    // all but disable the SWR check). Out of range -> default.
    max_swr              = load_u8(MAX_SWR_ADDR, DEFAULT_MAX_SWR, MAX_SWR_MIN, MAX_SWR_MAX);
    max_current          = load_u8(MAX_CURRENT_ADDR, DEFAULT_MAX_CURRENT, MAX_CURRENT_MIN, MAX_CURRENT_MAX);
    max_voltage          = load_u8(MAX_VOLTAGE_ADDR, DEFAULT_MAX_VOLTAGE, MAX_VOLTAGE_MIN, MAX_VOLTAGE_MAX);
    max_water_temp       = load_u8(MAX_WATER_TEMP_ADDR, DEFAULT_MAX_WATER_TEMP, MAX_WATER_TEMP_MIN, MAX_WATER_TEMP_MAX);
    max_plate_temp       = load_u8(MAX_PLATE_TEMP_ADDR, DEFAULT_MAX_PLATE_TEMP, MAX_PLATE_TEMP_MIN, MAX_PLATE_TEMP_MAX);
    max_pump_speed_temp  = load_u8(MAX_PUMP_SPEED_TEMP_ADDR, DEFAULT_MAX_PUMP_SPEED_TEMP, MAX_PUMP_SPEED_TEMP_MIN, MAX_PUMP_SPEED_TEMP_MAX);
    min_pump_speed_temp  = load_u8(MIN_PUMP_SPEED_TEMP_ADDR, DEFAULT_MIN_PUMP_SPEED_TEMP, MIN_PUMP_SPEED_TEMP_MIN, MIN_PUMP_SPEED_TEMP_MAX);
    max_fan_speed_temp   = load_u8(MAX_FAN_SPEED_TEMP_ADDR, DEFAULT_MAX_FAN_SPEED_TEMP, MAX_FAN_SPEED_TEMP_MIN, MAX_FAN_SPEED_TEMP_MAX);
    min_fan_speed_temp   = load_u8(MIN_FAN_SPEED_TEMP_ADDR, DEFAULT_MIN_FAN_SPEED_TEMP, MIN_FAN_SPEED_TEMP_MIN, MIN_FAN_SPEED_TEMP_MAX);
    max_input_power      = load_u8(MAX_INPUT_POWER_ADDR, DEFAULT_MAX_INPUT_POWER, MIN_MAX_INPUT_POWER, MAX_MAX_INPUT_POWER);
    min_coeff            = load_u8(MIN_COEFF, DEFAULT_MIN_COEFF, MIN_MIN_COEFF, MAX_MIN_COEFF);
    if (max_pump_speed_temp < min_pump_speed_temp) max_pump_speed_temp = min_pump_speed_temp;
    if (max_fan_speed_temp < min_fan_speed_temp)   max_fan_speed_temp  = min_fan_speed_temp;

    autoband             = Flash_ReadBool(AUTOBAND_ADDR, DEFAULT_AUTOBAND);

    // Erased (older image) or out of range -> default. Never leave the TX timer unarmed.
    uint32_t tot         = Flash_ReadU32(TX_TIMEOUT_ADDR, DEFAULT_TX_TIMEOUT);
    tx_timeout           = (tot >= TX_TIMEOUT_MIN && tot <= TX_TIMEOUT_MAX)
                           ? (uint16_t)tot : DEFAULT_TX_TIMEOUT;
    // Erased (older image) -> all bands. An empty or out-of-range mask -> all bands too:
    // never boot with nothing selectable.
    uint32_t bm          = Flash_ReadU32(BAND_MASK_ADDR, DEFAULT_BAND_MASK);
    band_mask            = (bm != 0 && (bm & ~BAND_MASK_ALL) == 0) ? (uint16_t)bm : DEFAULT_BAND_MASK;
    uint32_t smp         = Flash_ReadU32(SWR_MIN_POWER_ADDR, DEFAULT_SWR_MIN_POWER);
    swr_min_power        = (smp >= SWR_MIN_POWER_MIN && smp <= SWR_MIN_POWER_MAX)
                           ? (uint16_t)smp : DEFAULT_SWR_MIN_POWER;

    low_fwd_coeff        = load_float(LOW_FWD_COEFF, DEFAULT_LOW_FWD_COEFF, LOW_FWD_COEFF_MIN, LOW_FWD_COEFF_MAX);
    low_rev_coeff        = load_float(LOW_REV_COEFF, DEFAULT_LOW_REV_COEFF, LOW_REV_COEFF_MIN, LOW_REV_COEFF_MAX);
    low_ifwd_coeff       = load_float(LOW_IFWD_COEFF, DEFAULT_LOW_IFWD_COEFF, LOW_IFWD_COEFF_MIN, LOW_IFWD_COEFF_MAX);

    mid_fwd_coeff        = load_float(MID_FWD_COEFF, DEFAULT_MID_FWD_COEFF, MID_FWD_COEFF_MIN, MID_FWD_COEFF_MAX);
    mid_rev_coeff        = load_float(MID_REV_COEFF, DEFAULT_MID_REV_COEFF, MID_REV_COEFF_MIN, MID_REV_COEFF_MAX);
    mid_ifwd_coeff       = load_float(MID_IFWD_COEFF, DEFAULT_MID_IFWD_COEFF, MID_IFWD_COEFF_MIN, MID_IFWD_COEFF_MAX);

    high_fwd_coeff       = load_float(HIGH_FWD_COEFF, DEFAULT_HIGH_FWD_COEFF, HIGH_FWD_COEFF_MIN, HIGH_FWD_COEFF_MAX);
    high_rev_coeff       = load_float(HIGH_REV_COEFF, DEFAULT_HIGH_REV_COEFF, HIGH_REV_COEFF_MIN, HIGH_REV_COEFF_MAX);
    high_ifwd_coeff      = load_float(HIGH_IFWD_COEFF, DEFAULT_HIGH_IFWD_COEFF, HIGH_IFWD_COEFF_MIN, HIGH_IFWD_COEFF_MAX);

    voltage_coeff        = load_float(VOLTAGE_COEFF, DEFAULT_VOLTAGE_COEFF, VOLTAGE_COEFF_MIN, VOLTAGE_COEFF_MAX);
    current_coeff        = load_float(CURRENT_COEFF, DEFAULT_CURRENT_COEFF, CURRENT_COEFF_MIN, CURRENT_COEFF_MAX);
    rsrv_coeff           = load_float(RSRV_COEFF, DEFAULT_RSRV_COEFF, RSRV_COEFF_MIN, RSRV_COEFF_MAX);
    acs_zero             = load_float(ACS_ZERO, DEFAULT_ACS_ZERO, ACS_ZERO_MIN, ACS_ZERO_MAX);
    acs_sens             = load_float(ACS_SENS, DEFAULT_ACS_SENS, ACS_SENS_MIN, ACS_SENS_MAX);

    Flash_ReadString4(DEFAULT_BAND_ADDR, default_band);

    // Per-band calibration. Older image (CRC4 erased) -> seed from the group coefficients
    // just loaded. Each value is range-checked like a UART-set one; an out-of-range or
    // erased word falls back to its group value.
    band_cal_from_groups();
    if (stored_crc4 != 0xFFFFFFFFu) {
        for (int b = 0; b < BAND_CAL_COUNT; b++) {
            float f = Flash_ReadFloat(BAND_CAL_FWD_ADDR(b),  band_fwd_coeff[b]);
            float r = Flash_ReadFloat(BAND_CAL_REV_ADDR(b),  band_rev_coeff[b]);
            float i = Flash_ReadFloat(BAND_CAL_IFWD_ADDR(b), band_ifwd_coeff[b]);
            if (f >= BAND_COEFF_MIN && f <= BAND_COEFF_MAX) band_fwd_coeff[b]  = f;
            if (r >= BAND_COEFF_MIN && r <= BAND_COEFF_MAX) band_rev_coeff[b]  = r;
            if (i >= BAND_COEFF_MIN && i <= BAND_COEFF_MAX) band_ifwd_coeff[b] = i;
        }
    }
}

