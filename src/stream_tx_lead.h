/* SPDX-License-Identifier: LGPL-2.1-or-later */
#ifndef HAMLIB_STREAM_TX_LEAD_H
#define HAMLIB_STREAM_TX_LEAD_H

#include <stdint.h>

/* Sender estimates only: local send completion does not measure a radio FIFO.
 * Samples use native frames, so stereo never doubles the playback duration. */
struct stream_tx_lead
{
    int lead_ms;
    int started;
    int64_t epoch_ms;
    uint64_t frames;
};

/* Return -1 for expired audio, 0 when eligible, or milliseconds until eligible.
 * The initial lead must arrive within 40 ms; subsequent frames keep 20 ms of
 * estimated transport margin. A delayed wake-up never resets the timeline. */
static inline int64_t stream_tx_lead_wait(struct stream_tx_lead *p,
        int64_t now_ms, uint32_t rate, uint64_t frames)
{
    if (!p->lead_ms) { return 0; }
    if (!p->started)
    {
        p->started = 1;
        p->epoch_ms = now_ms;
    }
    int64_t begin = (int64_t)(p->frames / rate) * 1000
                    + (int64_t)(p->frames % rate) * 1000 / rate;
    uint64_t end_frames = p->frames + frames;
    int64_t end = (int64_t)(end_frames / rate) * 1000
                  + ((int64_t)(end_frames % rate) * 1000 + rate - 1) / rate;
    int64_t elapsed = now_ms - p->epoch_ms;
    int64_t deadline = begin < p->lead_ms ? 40 : begin - 20;
    if (elapsed >= deadline) { return -1; }
    int64_t wait = end - p->lead_ms - elapsed;
    return wait > 0 ? wait : 0;
}

#endif
