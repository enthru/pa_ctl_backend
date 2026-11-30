#include "frequency_measurement.h"
#include <stdbool.h>
#include "set_functions.h"

// Band decision from 100 us counts (pair scheme ported from the pa50 firmware, window
// size chosen from SWD recordings on this board).
//
// Why short windows: on SSB the counter is exact only while the RF envelope is above the
// HF_IN input threshold. When the envelope dips, periods are lost and the count reads LOW,
// spread anywhere from 0 to the right value. Recorded on this board (40/20/10 m SSB,
// full-drive peaks ~700 W): with 1 ms windows only 1-3 % of the non-zero milliseconds
// read right — the envelope is above the threshold for only a few hundred us at a time —
// and a lock took seconds. With 100 us windows 47-62 % of the non-zero windows are exact
// (a steady carrier: 100 %).
//
// What decides: two ADJACENT windows agreeing (within 1 %, min FREQ_AGREE_MIN_CNT counts)
// almost only happens when both are right — lost periods give random low values that do
// not repeat. So a pair is the unit of evidence. Bad windows are skipped (they reset
// nothing); a pair on a different frequency replaces the candidate. FREQ_LOCK_PAIRS pairs
// agreeing with the candidate decide. One window resolves 10 kHz, so the decision uses
// the MEAN count of all the candidate's pairs (~1 kHz) to pick the band — near a band
// edge a single window could fall outside it. Evidence is kept across SSB pauses for the
// whole key-up (until a new PTT edge). Replaying the recording from every 20 ms start
// point: no foreign band, no false out-of-band; median time to lock 60-200 ms on SSB
// (from the start point, including the operator's pauses), ~1 ms on a carrier.
//
// The counter needs no interrupt masking at all: TIM8 runs freely and the protection ISR
// only snapshots it (freq_sample_tick), so the protection loop is never blinded and the
// One-Wire bit timing is never stretched.

#define FREQ_HZ_PER_CNT       10000u     // one count in a 100 us window
#define FREQ_RF_MIN_CNT       100u       // < 1 MHz: no RF (or envelope dip)
#define FREQ_AGREE_PERMILLE   10u        // two readings agree within 1 % ...
#define FREQ_AGREE_MIN_CNT    2u         // ... but never tighter than 2 counts (quantisation)
#define FREQ_LOCK_PAIRS       8u         // agreeing pairs on one in-band frequency to lock
#define FREQ_OOB_PAIRS        16u        // ... on one out-of-band frequency to alarm

volatile uint16_t freq_ring[FREQ_RING_LEN];
volatile uint32_t freq_ring_head = 0;
uint16_t freq_prev_cnt = 0;
uint8_t  freq_tick_div = 0;

static bool     s_valid = false;   // a search is running for s_seq
static uint32_t s_seq;
static uint32_t s_tail;            // next ring index to process
static uint32_t s_start;           // ring index at search start
static uint32_t s_prev;            // count of the previous window (pair check), 0 = none
static uint32_t s_cand;            // candidate count (first pair that started it)
static uint32_t s_cand_sum;        // sum of the agreeing counts (for the mean)
static uint32_t s_agree;           // pairs agreeing with the candidate
static freq_debug_t s_dbg;

void FrequencyCounter_Init(void)
{
    TIM8->CR1 = 0;
    TIM8->CNT = 0;
    freq_prev_cnt = 0;
    TIM8->CR1 = TIM_CR1_CEN;       // ARR = 0xFFFF: free-running 16-bit edge counter
}

static bool cnt_agree(uint32_t a, uint32_t b)
{
    uint32_t hi   = (a > b) ? a : b;
    uint32_t diff = (a > b) ? (a - b) : (b - a);
    uint32_t tol  = hi * FREQ_AGREE_PERMILLE / 1000u;
    if (tol < FREQ_AGREE_MIN_CNT) tol = FREQ_AGREE_MIN_CNT;
    return hi != 0u && diff <= tol;
}

static void search_reset(uint32_t seq)
{
    s_valid = true;
    s_seq   = seq;
    s_tail  = freq_ring_head;
    s_start = s_tail;
    s_prev  = 0;
    s_agree = 0;
    s_dbg.rf_ms = 0;
    s_dbg.pairs = 0;
    s_dbg.decide_ms = 0;
    s_dbg.hz = 0;
    s_dbg.status = FREQ_NO_SIGNAL;
}

static freq_status_t search_step(uint32_t *freq_out)
{
    uint32_t head = freq_ring_head;

    // Fell behind (long main-loop pass): skip to what the ring still holds, with a
    // margin so the ISR cannot overwrite an entry while it is being read. The skipped
    // gap breaks pair continuity.
    if (head - s_tail > FREQ_RING_LEN - 32u) {
        s_tail = head - (FREQ_RING_LEN - 32u);
        s_prev = 0;
    }

    while (s_tail != head) {
        uint32_t cnt = freq_ring[s_tail & (FREQ_RING_LEN - 1u)];
        s_tail++;

        if (cnt < FREQ_RF_MIN_CNT) {
            s_prev = 0;
            continue;                      // no RF in this window
        }
        s_dbg.rf_ms++;                     // counts windows; reported in ms below

        bool pair = cnt_agree(cnt, s_prev);
        s_prev = cnt;
        if (!pair) {
            continue;                      // no usable evidence in this window
        }
        s_dbg.pairs++;
        s_dbg.hz = cnt * FREQ_HZ_PER_CNT;

        if (s_agree != 0u && cnt_agree(cnt, s_cand)) {
            s_agree++;
            s_cand_sum += cnt;
        } else {
            s_cand     = cnt;
            s_cand_sum = cnt;
            s_agree    = 1;
        }

        if (s_agree >= FREQ_LOCK_PAIRS) {
            // Mean of the agreeing counts, in Hz (rounded): ~1 kHz resolution.
            uint32_t hz = (uint32_t)(((uint64_t)s_cand_sum * FREQ_HZ_PER_CNT
                                      + s_agree / 2u) / s_agree);
            Band_t b = band_from_string(get_band_from_frequency(hz));
            if (b != BAND_UNKNOWN) {
                s_dbg.decide_ms = (s_tail - s_start) / FREQ_WIN_PER_MS;
                s_dbg.hz = hz;
                *freq_out = hz;
                return FREQ_LOCKED;
            }
            if (s_agree >= FREQ_OOB_PAIRS) {
                s_dbg.decide_ms = (s_tail - s_start) / FREQ_WIN_PER_MS;
                s_dbg.hz = hz;
                return FREQ_OUT_OF_BAND;
            }
        }
    }

    return (s_dbg.rf_ms != 0u) ? FREQ_UNSTABLE : FREQ_NO_SIGNAL;
}

freq_status_t getFrequencyBand(uint32_t seq, uint32_t *freq_out)
{
    if (!s_valid || seq != s_seq) {
        search_reset(seq);
    }
    freq_status_t st = search_step(freq_out);
    s_dbg.status = st;
    if (st == FREQ_LOCKED || st == FREQ_OUT_OF_BAND) {
        s_valid = false;                   // decided: the next call starts afresh
    }
    return st;
}

void freq_debug_get(freq_debug_t *out)
{
    *out = s_dbg;
    out->rf_ms = s_dbg.rf_ms / FREQ_WIN_PER_MS;   // windows -> ms
}
