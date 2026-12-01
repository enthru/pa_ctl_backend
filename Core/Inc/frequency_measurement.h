#ifndef FREQUENCY_MEASUREMENT_H
#define FREQUENCY_MEASUREMENT_H

#include "stm32f4xx.h"
#include "main.h"
#include <stdbool.h>

// Result of band detection. SSB has no carrier during pauses, so "no RF yet" must be
// distinguished from "RF present but not a valid band".
typedef enum {
    FREQ_NO_SIGNAL = 0,   // no RF on HF_IN (SSB pause / not keyed up yet) — keep waiting
    FREQ_UNSTABLE,        // RF seen but no decision yet — keep waiting
    FREQ_LOCKED,          // confirmed in-band frequency; *freq_out is valid
    FREQ_OUT_OF_BAND      // confirmed clean frequency outside every ham band — alarm
} freq_status_t;

// ---- 100 us counter ring, filled from the 50 kHz protection ISR ---------------------
// TIM8 counts HF_IN edges continuously (external clock mode 1, never stopped). Every
// FREQ_TICKS_PER_WIN TIM5 ticks process_data() stores the 16-bit count difference — the
// number of HF_IN periods in that 100 us window (count x 10 kHz = frequency) — into a
// ring. No counts are ever lost (a late sample just moves edges into the next window),
// no interrupt is ever disabled for the measurement.
// TIM8->CNT is read at the very START of process_data() (deterministic ISR-entry timing,
// so the 100 us windows have ~no jitter); it is stored at the end, after the protection.
#define FREQ_TICKS_PER_WIN  5u      // TIM5: 84 MHz / 420 / 4 = 50 kHz exactly -> 100 us
#define FREQ_WIN_PER_MS     10u
#define FREQ_RING_LEN       1024u   // power of two; 102 ms of history

extern volatile uint16_t freq_ring[FREQ_RING_LEN];
extern volatile uint32_t freq_ring_head;   // number of windows stored so far
extern uint16_t freq_prev_cnt;             // ISR only
extern uint8_t  freq_tick_div;             // ISR only

// Called at the very END of process_data(), after every protection check of the tick,
// with the TIM8 count latched at its start. ~3 cycles per tick, ~15 once per window.
__attribute__((always_inline))
static inline void freq_sample_tick(uint16_t c)
{
    if (++freq_tick_div >= FREQ_TICKS_PER_WIN) {
        freq_tick_div = 0;
        uint32_t h = freq_ring_head;
        freq_ring[h & (FREQ_RING_LEN - 1u)] = (uint16_t)(c - freq_prev_cnt);
        freq_prev_cnt = c;
        freq_ring_head = h + 1u;   // published after the entry (volatile, in order)
    }
}

// Start TIM8 free-running. Call once at init.
void FrequencyCounter_Init(void);

// Band detection, polled from the main loop while getfreq_flag is set. `seq` is the
// key-up sequence (ptt_edge_seq): a new value starts a fresh search; the same value
// continues it, so evidence gathered before an SSB pause is kept across main-loop
// iterations. Never blocks, never disables interrupts.
freq_status_t getFrequencyBand(uint32_t seq, uint32_t *freq_out);

// Statistics of the current / last search, for debug-mode telemetry.
typedef struct {
    uint32_t rf_ms;       // ms with RF on HF_IN (count >= 1 MHz)
    uint32_t pairs;       // agreeing adjacent 100 us window pairs
    uint32_t decide_ms;   // ms from search start to the decision, 0 = undecided
    uint32_t hz;          // frequency of the decision, or of the last agreeing pair
    freq_status_t status; // last returned status
} freq_debug_t;

void freq_debug_get(freq_debug_t *out);

#endif
