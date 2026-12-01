#ifndef SET_FUNCTIONS_H
#define SET_FUNCTIONS_H

#include "main.h"
#include "variables.h"
#include <stdbool.h>

void set_band_gpio(const char *band);
void set_band_from_frequency(uint32_t frequency);
const char *get_band_from_frequency(uint32_t frequency);
Band_t band_from_string(const char *band);
const char *band_name(Band_t id);   // "160m".."6m", "unk" for BAND_UNKNOWN
bool band_enabled(Band_t id);       // known band and its band_mask bit set
// Keep default_band (and, if `fix_current`, the selected band) on an enabled band after
// band_mask changed. Must not be called while keyed (it may switch the LPF).
void band_mask_apply(bool fix_current);

#endif
