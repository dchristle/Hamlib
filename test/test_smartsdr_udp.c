/*
 *  Hamlib SmartSDR VITA-49 data path tests
 *  Copyright (c) 2026 by Mikael Nousiainen OH3BHX
 *
 *   This library is free software; you can redistribute it and/or
 *   modify it under the terms of the GNU Lesser General Public
 *   License as published by the Free Software Foundation; either
 *   version 2.1 of the License, or (at your option) any later version.
 *
 *   This library is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 *   Lesser General Public License for more details.
 *
 *   You should have received a copy of the GNU Lesser General Public
 *   License along with this library; if not, write to the Free Software
 *   Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301  USA
 *
 */
/* SPDX-License-Identifier: LGPL-2.1-or-later */

/* The sample path, driven by the mock radio rather than by hardware: what
 * arrives from the radio reaching a reader, what a missing packet looks like,
 * and what happens when two streams are open at once. */

#ifdef HAVE_CONFIG_H
#  include "hamlib/config.h"
#endif

#include "acutest.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>
#include <sys/time.h>
#include <math.h>

#include <hamlib/rig.h>
#include <hamlib/riglist.h>
#include <hamlib/rig_state.h>

#include "smartsdr_mock.h"
#include "smartsdr_priv.h"
#include "smartsdr_session.h"
#include "stream.h"

#define MOCK_TIMEOUT_MS   "300"
#define MOCK_LIVENESS_MS  "5000"

#define AUDIO_STREAM_ID   0x84000000u
#define IQ_STREAM_ID      0x84000001u
#define PCC_AUDIO_F32     0x03E3
#define PCC_IQ_48K        0x02E4

#define AUDIO_RATE        24000
#define AUDIO_BYTES_PER_S (AUDIO_RATE * 2 * 4)

/* 256 floats a packet, which is 128 stereo pairs as the radio sends. */
#define PKT_FLOATS        256
#define PKT_BYTES         (PKT_FLOATS * 4)


static RIG *init_on_mock_model(struct smartsdr_mock *m, rig_model_t model)
{
    RIG *rig = rig_init(model);
    char path[64];

    if (!rig)
    {
        TEST_ASSERT(0 && "rig_init failed");
    }

    smartsdr_mock_pathname(m, path, sizeof(path));
    rig_set_conf(rig, rig_token_lookup(rig, "rig_pathname"), path);
    rig_set_conf(rig, rig_token_lookup(rig, "timeout"), MOCK_TIMEOUT_MS);
    rig_set_conf(rig, rig_token_lookup(rig, "retry"), "0");
    rig_set_conf(rig, rig_token_lookup(rig, "timeout_retry"), "0");
    rig_set_conf(rig, rig_token_lookup(rig, "liveness_timeout"),
                 MOCK_LIVENESS_MS);

    /* Whichever port the mock got: 4991 unless the host already had it. The
     * client sends transmit data to this port and prefers it for its own
     * socket, so mock and client have to agree on it. */
    {
        char vita[8];

        TEST_ASSERT(smartsdr_mock_vita_port(m) != 0);
        SNPRINTF(vita, sizeof(vita), "%u",
                 (unsigned)smartsdr_mock_vita_port(m));
        rig_set_conf(rig, rig_token_lookup(rig, "vita_port"), vita);
    }

    return rig;
}


static RIG *open_on_mock_model(struct smartsdr_mock *m, rig_model_t model)
{
    RIG *rig = init_on_mock_model(m, model);

    if (rig_open(rig) != RIG_OK)
    {
        rig_cleanup(rig);
        smartsdr_mock_stop(m);
        TEST_ASSERT(0 && "rig_open against the mock failed");
    }

    return rig;
}


static RIG *open_on_mock(struct smartsdr_mock *m)
{
    return open_on_mock_model(m, RIG_MODEL_SMARTSDR);
}


static rig_stream_t *open_stream(RIG *rig, rig_stream_type_t type, int rate,
                                 int channels, rig_stream_format_t fmt)
{
    struct rig_stream_config *cfg = rig_stream_config_alloc();
    rig_stream_t *st = NULL;
    int rc;

    cfg->type = type;
    cfg->format = fmt;
    cfg->sample_rate = rate;
    cfg->channels = channels;

    rc = rig_stream_open(rig, cfg, &st);
    free(cfg);

    if (rc != RIG_OK)
    {
        TEST_MSG("rig_stream_open returned %s", rigerror(rc));
        return NULL;
    }

    return st;
}


/* Drain whatever has arrived, returning the byte count. */
static size_t drain(RIG *rig, rig_stream_t *st, int rounds);

/* Read until `want` bytes have arrived, or the deadline passes. Each round
 * blocks up to 20 ms, so this is a bounded wait rather than a fixed number of
 * chances: a datagram the dispatch thread has not got to yet still counts,
 * and a test that never sees it fails on the byte count rather than on how
 * many times it happened to look. */
static size_t drain_until(RIG *rig, rig_stream_t *st, size_t want,
                          int timeout_ms)
{
    size_t total = 0;
    int waited;

    for (waited = 0; waited < timeout_ms && total < want; waited += 20)
    {
        total += drain(rig, st, 1);
    }

    return total;
}


static size_t drain(RIG *rig, rig_stream_t *st, int rounds)
{
    static char buf[65536];
    size_t total = 0;
    int i;

    for (i = 0; i < rounds; i++)
    {
        size_t got = 0;

        if (rig_stream_read(rig, st, buf, sizeof(buf), &got, 20, NULL)
                == RIG_OK)
        {
            total += got;
        }
    }

    return total;
}


static uint64_t gaps_of(RIG *rig, rig_stream_t *st)
{
    struct rig_stream_stats s;

    memset(&s, 0, sizeof(s));
    rig_stream_get_stats(rig, st, &s);
    return s.gaps;
}


/* ================================================================== */
/* Delivery                                                            */
/* ================================================================== */

static void test_clients_register_distinct_udp_ports(void)
{
    struct smartsdr_mock m[2];
    RIG *rig[2];
    rig_stream_t *st[2];
    uint16_t port[2];
    int i;

    for (i = 0; i < 2; i++)
    {
        smartsdr_mock_start(&m[i]);
        TEST_ASSERT(m[i].started);
        smartsdr_mock_reply(&m[i], "stream create", "0x84000000");
        rig[i] = open_on_mock(&m[i]);

        /* Each mock serves one client. Force contention for the first
         * client's live port without depending on 4991 being free. */
        if (i == 1)
        {
            char vita[8];

            SNPRINTF(vita, sizeof(vita), "%u", (unsigned)port[0]);
            TEST_ASSERT(rig_set_conf(rig[i], rig_token_lookup(rig[i], "vita_port"),
                                     vita) == RIG_OK);
        }

        st[i] = open_stream(rig[i], RIG_STREAM_TYPE_AUDIO_RX, AUDIO_RATE, 2,
                            RIG_STREAM_FORMAT_PCM_F32);
        TEST_ASSERT(st[i] != NULL);
        TEST_ASSERT(smartsdr_mock_wait_udp(&m[i], 2000));
        pthread_mutex_lock(&m[i].lock);
        port[i] = m[i].udp_port;
        pthread_mutex_unlock(&m[i].lock);
        TEST_ASSERT(port[i] != 0);
    }

    TEST_CHECK(port[0] != port[1]);

    for (i = 0; i < 2; i++)
    {
        smartsdr_mock_send_samples(&m[i], AUDIO_STREAM_ID, PCC_AUDIO_F32,
                                   0, PKT_FLOATS);
        TEST_CHECK(drain_until(rig[i], st[i], PKT_BYTES, 2000) == PKT_BYTES);
    }

    for (i = 0; i < 2; i++)
    {
        rig_stream_close(rig[i], st[i]);
        rig_close(rig[i]);
        rig_cleanup(rig[i]);
        smartsdr_mock_stop(&m[i]);
    }
}


void test_audio_samples_reach_the_reader(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *st;
    size_t total;
    int i;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000000");

    rig = open_on_mock(&m);
    st = open_stream(rig, RIG_STREAM_TYPE_AUDIO_RX, AUDIO_RATE, 2,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(st != NULL);
    TEST_CHECK(smartsdr_mock_wait_udp(&m, 2000));

    for (i = 0; i < 20; i++)
    {
        smartsdr_mock_send_samples(&m, AUDIO_STREAM_ID, PCC_AUDIO_F32,
                                   (uint8_t)(i & 0x0F), PKT_FLOATS);
        usleep(2000);
    }

    total = drain_until(rig, st, 20 * PKT_BYTES, 2000);

    TEST_CHECK(total >= 20 * PKT_BYTES);
    TEST_MSG("read %lu bytes, expected at least %d",
             (unsigned long)total, 20 * PKT_BYTES);

    rig_stream_close(rig, st);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* The radio says nothing about a packet it failed to deliver, so a break in
 * the sequence counter is the only evidence there was one. */
void test_a_skipped_counter_is_a_sized_gap(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *st;
    uint64_t before;
    uint64_t after;
    int i;
    int waited;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000000");

    rig = open_on_mock(&m);
    st = open_stream(rig, RIG_STREAM_TYPE_AUDIO_RX, AUDIO_RATE, 2,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(st != NULL);
    TEST_CHECK(smartsdr_mock_wait_udp(&m, 2000));

    for (i = 0; i < 4; i++)
    {
        smartsdr_mock_send_samples(&m, AUDIO_STREAM_ID, PCC_AUDIO_F32,
                                   (uint8_t)i, PKT_FLOATS);
        usleep(3000);
    }

    drain(rig, st, 6);
    before = gaps_of(rig, st);

    /* Counter 4 is due next; 7 means three never arrived. */
    smartsdr_mock_send_samples(&m, AUDIO_STREAM_ID, PCC_AUDIO_F32, 7,
                               PKT_FLOATS);

    /* Wait for the gap the dispatch thread reports, rather than for a
     * stretch of time it is assumed to fit in. */
    for (waited = 0; waited < 2000 && gaps_of(rig, st) == before; waited += 20)
    {
        drain(rig, st, 1);
    }

    after = gaps_of(rig, st);

    TEST_CHECK(after > before);
    TEST_MSG("gaps %llu then %llu; a break in the counter should be reported",
             (unsigned long long)before, (unsigned long long)after);

    rig_stream_close(rig, st);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* The counter is four bits wide, so losing exactly sixteen packets leaves it
 * reading what it would have read anyway. Nothing can see that from the
 * sequence; only the byte rate gives it away. The limitation is asserted so
 * it stays a known one. */
void test_losing_exactly_sixteen_cannot_be_seen(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *st;
    uint64_t before;
    uint64_t after;
    int i;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000000");

    rig = open_on_mock(&m);
    st = open_stream(rig, RIG_STREAM_TYPE_AUDIO_RX, AUDIO_RATE, 2,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(st != NULL);
    TEST_CHECK(smartsdr_mock_wait_udp(&m, 2000));

    for (i = 0; i < 4; i++)
    {
        smartsdr_mock_send_samples(&m, AUDIO_STREAM_ID, PCC_AUDIO_F32,
                                   (uint8_t)i, PKT_FLOATS);
        usleep(3000);
    }

    drain(rig, st, 6);
    before = gaps_of(rig, st);

    /* Sixteen packets after counter 3 is counter 4 again. */
    smartsdr_mock_send_samples(&m, AUDIO_STREAM_ID, PCC_AUDIO_F32, 4,
                               PKT_FLOATS);

    /* No new gap only means something once that packet has been through the
     * dispatch thread, so wait for its payload rather than for a stretch of
     * time: otherwise a packet that never arrived at all reads the same as
     * one the counter could not see. */
    TEST_CHECK_(drain_until(rig, st, PKT_BYTES, 2000) >= PKT_BYTES,
                "the wrapped packet never arrived");
    after = gaps_of(rig, st);

    TEST_CHECK(after == before);
    TEST_MSG("gaps %llu then %llu; a multiple of sixteen is invisible to a "
             "four-bit counter", (unsigned long long)before,
             (unsigned long long)after);

    rig_stream_close(rig, st);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* ================================================================== */
/* Two streams at once                                                 */
/* ================================================================== */

/* Every VITA datagram arrives on the one endpoint the client registered, so
 * the streams are told apart by their stream id alone. Giving each its own
 * socket once meant the second to open took the endpoint and the first fell
 * silent -- audio dropped to nothing the moment an I/Q stream opened. */
void test_two_streams_both_receive(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *audio;
    rig_stream_t *iq;
    size_t audio_bytes;
    size_t iq_bytes;
    int i;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = open_on_mock(&m);

    smartsdr_mock_reply(&m, "stream create", "0x84000000");
    audio = open_stream(rig, RIG_STREAM_TYPE_AUDIO_RX, AUDIO_RATE, 2,
                        RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(audio != NULL);

    smartsdr_mock_reply(&m, "stream create", "0x84000001");
    iq = open_stream(rig, RIG_STREAM_TYPE_IQ_RX, 48000, 1,
                     RIG_STREAM_FORMAT_IQ_CF32);

    if (!iq)
    {
        rig_stream_close(rig, audio);
        rig_close(rig);
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "IQ_RX stream did not open");
    }

    TEST_CHECK(smartsdr_mock_wait_udp(&m, 2000));

    for (i = 0; i < 16; i++)
    {
        smartsdr_mock_send_samples(&m, AUDIO_STREAM_ID, PCC_AUDIO_F32,
                                   (uint8_t)(i & 0x0F), PKT_FLOATS);
        smartsdr_mock_send_samples(&m, IQ_STREAM_ID, PCC_IQ_48K,
                                   (uint8_t)(i & 0x0F), PKT_FLOATS);
        usleep(2000);
    }

    audio_bytes = drain(rig, audio, 15);
    iq_bytes = drain(rig, iq, 15);

    TEST_CHECK(audio_bytes > 0);
    TEST_MSG("audio received nothing while an I/Q stream was open");
    TEST_CHECK(iq_bytes > 0);
    TEST_MSG("I/Q received nothing while an audio stream was open");

    rig_stream_close(rig, iq);
    rig_stream_close(rig, audio);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* Every I/Q test above weighs the stream by the byte, which is how DAX I/Q went
 * so long delivering denormals: the packets were the right size, arrived at the
 * right rate and lost nothing, and only the sample values were wrong. This one
 * looks at the values. It fails if the payload is byte-swapped, because DAX I/Q
 * is little-endian where the rest is network order, and it fails if the scale
 * is left alone, because the radio sends counts against a full scale of 32768
 * and the API promises +/-1.0. */
void test_iq_samples_are_little_endian_and_normalised(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *iq;
    float buf[PKT_FLOATS * 4];
    size_t got = 0;
    int i, checked = 0, denormal = 0, out_of_range = 0;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000001");

    rig = open_on_mock(&m);
    iq = open_stream(rig, RIG_STREAM_TYPE_IQ_RX, 48000, 1,
                     RIG_STREAM_FORMAT_IQ_CF32);

    if (!iq)
    {
        rig_close(rig);
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "IQ_RX stream did not open");
    }

    TEST_CHECK(smartsdr_mock_wait_udp(&m, 2000));

    for (i = 0; i < 8; i++)
    {
        smartsdr_mock_send_samples(&m, IQ_STREAM_ID, PCC_IQ_48K,
                                   (uint8_t)(i & 0x0F), PKT_FLOATS);
        hl_usleep(2000);
    }

    for (i = 0; i < 40 && got == 0; i++)
    {
        if (rig_stream_read(rig, iq, buf, sizeof(buf), &got, 100, NULL)
                != RIG_OK)
        {
            got = 0;
        }

        if (got == 0) { hl_usleep(10000); }
    }

    TEST_CHECK(got > 0);
    TEST_MSG("no I/Q samples arrived");

    for (i = 0; i < (int)(got / sizeof(float)); i++)
    {
        float v = buf[i];

        checked++;

        if (v != 0.0f && fabsf(v) < 1.0e-37f) { denormal++; }

        if (fabsf(v) > 1.0f) { out_of_range++; }
    }

    TEST_CHECK(checked > 0);

    /* Byte-swapping the payload is what produces denormals. */
    TEST_CHECK(denormal == 0);
    TEST_MSG("%d of %d samples were denormal -- I/Q was byte-swapped",
             denormal, checked);

    /* Unnormalised counts run to +/-16384 here, far outside the promised range. */
    TEST_CHECK(out_of_range == 0);
    TEST_MSG("%d of %d samples exceeded +/-1.0 -- I/Q was not normalised",
             out_of_range, checked);

    /* The mock sends +/-16384 counts, so full scale 32768 puts them at +/-0.5. */
    TEST_CHECK(fabsf(fabsf(buf[0]) - 0.5f) < 1.0e-6f);
    TEST_MSG("first sample %.9f, expected magnitude 0.5", buf[0]);

    rig_stream_close(rig, iq);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* ================================================================== */
/* Transmit                                                            */
/* ================================================================== */

/* The backend keeps no clock of its own: it sends what the application gives
 * it, when it gives it. So what has to hold is that it keeps up -- an overrun
 * means the ring filled and audio was discarded before it could be sent. The
 * producer here writes on an absolute deadline so that it genuinely runs at
 * real time, leaving the backend's ability to keep pace the only variable. */
void test_transmit_loses_nothing_at_real_time(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *st;
    struct rig_stream_stats stats;
    static float samples[512];      /* 256 stereo pairs */
    struct timeval start;
    int64_t deadline_us;
    const int64_t step_us = (int64_t)(sizeof(samples) / 8) * 1000000
                            / AUDIO_RATE;
    int i;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000000");

    rig = open_on_mock(&m);
    st = open_stream(rig, RIG_STREAM_TYPE_AUDIO_TX, AUDIO_RATE, 2,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(st != NULL);
    TEST_CHECK(smartsdr_mock_wait_udp(&m, 2000));
    smartsdr_mock_capture_tx(&m);

    memset(samples, 0, sizeof(samples));
    gettimeofday(&start, NULL);
    deadline_us = (int64_t)start.tv_sec * 1000000 + start.tv_usec;

    /* Two seconds of audio, each block written when it is due rather than
     * after a sleep, so the schedule cannot drift. */
    for (i = 0; i < 2 * AUDIO_BYTES_PER_S / (int)sizeof(samples); i++)
    {
        struct timeval now;
        int64_t now_us;
        size_t wrote = 0;

        deadline_us += step_us;
        gettimeofday(&now, NULL);
        now_us = (int64_t)now.tv_sec * 1000000 + now.tv_usec;

        if (deadline_us > now_us)
        {
            usleep((useconds_t)(deadline_us - now_us));
        }

        rig_stream_write(rig, st, samples, sizeof(samples), &wrote, 500, NULL);
    }

    memset(&stats, 0, sizeof(stats));
    rig_stream_get_stats(rig, st, &stats);

    TEST_CHECK(stats.overruns == 0);
    TEST_MSG("%llu overruns: audio was written and then discarded unsent",
             (unsigned long long)stats.overruns);

    /* rig_stream_write only fills the ring; the datagrams leave on the
     * backend's TX thread and are counted on the mock's, so wait for them. */
    for (i = 0; i < 100 && smartsdr_mock_tx_count(&m) <= 100; i++)
    {
        usleep(20 * 1000);
    }

    TEST_CHECK(smartsdr_mock_tx_count(&m) > 100);
    TEST_MSG("only %d datagrams reached the radio in two seconds",
             smartsdr_mock_tx_count(&m));

    rig_stream_close(rig, st);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}



/* Opens an audio TX stream on the mock and forgets the commands that took,
 * so a test sees only what its burst caused. Returns once the transmit thread
 * is sending idle frames: a burst written before it starts finds its targets
 * already queued and hides any race with a thread waiting for audio. */
static rig_stream_t *open_tx_on_mock(struct smartsdr_mock *m, RIG **rig)
{
    rig_stream_t *st;
    int waited;

    smartsdr_mock_reply(m, "stream create", "0x84000000");
    smartsdr_mock_capture_tx(m);
    *rig = open_on_mock(m);
    st = open_stream(*rig, RIG_STREAM_TYPE_AUDIO_TX, AUDIO_RATE, 2,
                     RIG_STREAM_FORMAT_PCM_F32);

    if (st != NULL)
    {
        for (waited = 0; waited < 2000 && smartsdr_mock_tx_count(m) < 2;
                waited += 10)
        {
            usleep(10 * 1000);
        }

        smartsdr_mock_forget(m);
    }

    return st;
}


static void close_tx_on_mock(RIG *rig, rig_stream_t *st,
                             struct smartsdr_mock *m)
{
    if (st != NULL)
    {
        rig_stream_close(rig, st);
    }

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(m);
}


static void test_tx_open_rolls_back_refused_dax_source(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx = NULL;
    struct rig_stream_config *cfg = rig_stream_config_alloc();

    TEST_ASSERT(cfg != NULL);
    cfg->type = RIG_STREAM_TYPE_AUDIO_TX;
    cfg->format = RIG_STREAM_FORMAT_PCM_F32;
    cfg->sample_rate = AUDIO_RATE;
    cfg->channels = 2;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000002");
    rig = init_on_mock_model(&m, RIG_MODEL_SMARTSDR);
    TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "tx_audio_source"),
                             "DAX") == RIG_OK);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    smartsdr_mock_forget(&m);

    smartsdr_mock_fail(&m, "transmit set dax=1", "50000001");
    TEST_CHECK(rig_stream_open(rig, cfg, &tx) == -RIG_ERJCTED);
    TEST_CHECK(tx == NULL);
    TEST_CHECK(smartsdr_mock_saw_before(&m, "transmit set dax=1",
                                        "stream remove 0x84000002"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "transmit set dax=0"));

    smartsdr_mock_fail(&m, NULL, NULL);
    TEST_ASSERT(rig_stream_open(rig, cfg, &tx) == RIG_OK);
    rig_stream_config_free(cfg);
    TEST_CHECK(rig_stream_close(rig, tx) == RIG_OK);
    TEST_CHECK(smartsdr_mock_count(&m, "stream remove 0x84000002") == 2);
    TEST_CHECK(!smartsdr_mock_saw(&m, "transmit set dax=0"));
    close_tx_on_mock(rig, NULL, &m);
}


/* A burst written as one write carrying SOB and EOB keys before its first
 * sample and unkeys after its last. The end used to be bound to the first
 * sample of the write and acted on before the frame holding it was sent, so
 * the radio was unkeyed before any of the burst went out. */
void test_burst_unkeys_after_its_last_sample(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *st;
    struct rig_stream_write_info winfo;
    static float burst[1000 * 2];   /* 1000 stereo pairs, not a frame multiple */
    size_t wrote = 0;
    size_t i;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    st = open_tx_on_mock(&m, &rig);
    TEST_ASSERT(st != NULL);

    for (i = 0; i < sizeof(burst) / sizeof(burst[0]); i++)
    {
        burst[i] = SMARTSDR_MOCK_TX_MARK;
    }

    memset(&winfo, 0, sizeof(winfo));
    winfo.flags = RIG_STREAM_TIME_FLAG_SOB | RIG_STREAM_TIME_FLAG_EOB;
    TEST_CHECK(rig_stream_write(rig, st, burst, sizeof(burst), &wrote, 500,
                                &winfo) == RIG_OK);

    TEST_CHECK(smartsdr_mock_wait_for(&m, "xmit 0", 1, 3000) == 1);
    TEST_CHECK(smartsdr_mock_saw_before(&m, "xmit 1", "xmit 0"));

    TEST_CHECK(smartsdr_mock_tx_marked_at(&m, "xmit 1") == 0);
    TEST_MSG("%d burst samples went out before the radio was keyed",
             smartsdr_mock_tx_marked_at(&m, "xmit 1"));

    TEST_CHECK(smartsdr_mock_tx_marked_at(&m, "xmit 0")
               == (int)(sizeof(burst) / sizeof(burst[0])));
    TEST_MSG("unkeyed after %d of %d burst samples",
             smartsdr_mock_tx_marked_at(&m, "xmit 0"),
             (int)(sizeof(burst) / sizeof(burst[0])));

    /* The radio keys regardless, but modulates only audio whose header it
     * recognises: with the wrong class ID it transmitted nothing at all. */
    TEST_CHECK(smartsdr_mock_tx_bad_header(&m) == 0);
    TEST_MSG("%d TX datagrams did not carry the radio's DAX audio header",
             smartsdr_mock_tx_bad_header(&m));

    close_tx_on_mock(rig, st, &m);
}


/* Closing the stream while a timed burst waits for its start cancels it. The
 * wait used to end on the close and fall through to keying, so cancelling a
 * scheduled burst put the radio on the air. */
void test_cancelled_timed_burst_never_keys(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *st;
    struct rig_stream_write_info winfo;
    static float burst[128 * 2];
    struct timeval now;
    size_t wrote = 0;
    size_t i;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    st = open_tx_on_mock(&m, &rig);
    TEST_ASSERT(st != NULL);

    for (i = 0; i < sizeof(burst) / sizeof(burst[0]); i++)
    {
        burst[i] = SMARTSDR_MOCK_TX_MARK;
    }

    gettimeofday(&now, NULL);
    memset(&winfo, 0, sizeof(winfo));
    winfo.time_valid = 1;
    winfo.seconds = (int64_t)now.tv_sec + 2;
    winfo.picoseconds = (uint64_t)now.tv_usec * 1000000ULL;
    winfo.flags = RIG_STREAM_TIME_FLAG_SOB | RIG_STREAM_TIME_FLAG_EOB;
    TEST_CHECK(rig_stream_write(rig, st, burst, sizeof(burst), &wrote, 500,
                                &winfo) == RIG_OK);

    /* Long enough for the TX thread to be waiting on the start. */
    usleep(200 * 1000);
    rig_stream_close(rig, st);

    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit 1"));
    TEST_MSG("a burst cancelled before its start keyed the radio");

    TEST_CHECK(smartsdr_mock_tx_marked(&m) == 0);
    TEST_MSG("%d samples of a cancelled burst were sent",
             smartsdr_mock_tx_marked(&m));

    close_tx_on_mock(rig, NULL, &m);
}


static int64_t elapsed_ms(const struct timeval *from)
{
    struct timeval now;

    gettimeofday(&now, NULL);
    return (int64_t)(now.tv_sec - from->tv_sec) * 1000
           + (now.tv_usec - from->tv_usec) / 1000;
}


/* A timed burst stays off the air until its start: nothing keys and none of
 * its audio is sent before then, and it keys once the start comes. */
void test_timed_burst_keys_at_its_start(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *st;
    struct rig_stream_write_info winfo;
    static float burst[1000 * 2];
    struct timeval start;
    const int lead_ms = 400;
    int64_t keyed_ms;
    size_t wrote = 0;
    size_t i;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    st = open_tx_on_mock(&m, &rig);
    TEST_ASSERT(st != NULL);

    for (i = 0; i < sizeof(burst) / sizeof(burst[0]); i++)
    {
        burst[i] = SMARTSDR_MOCK_TX_MARK;
    }

    gettimeofday(&start, NULL);
    memset(&winfo, 0, sizeof(winfo));
    winfo.time_valid = 1;
    winfo.seconds = (int64_t)start.tv_sec + (start.tv_usec / 1000 + lead_ms)
                    / 1000;
    winfo.picoseconds = (uint64_t)((start.tv_usec / 1000 + lead_ms) % 1000)
                        * 1000000000ULL + (uint64_t)(start.tv_usec % 1000)
                        * 1000000ULL;
    winfo.flags = RIG_STREAM_TIME_FLAG_SOB | RIG_STREAM_TIME_FLAG_EOB;
    TEST_CHECK(rig_stream_write(rig, st, burst, sizeof(burst), &wrote, 500,
                                &winfo) == RIG_OK);

    while (elapsed_ms(&start) < lead_ms - 50)
    {
        if (smartsdr_mock_saw(&m, "xmit 1") || smartsdr_mock_tx_marked(&m))
        {
            break;
        }

        usleep(5 * 1000);
    }

    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit 1"));
    TEST_MSG("keyed %lld ms into a %d ms lead",
             (long long)elapsed_ms(&start), lead_ms);
    TEST_CHECK(smartsdr_mock_tx_marked(&m) == 0);
    TEST_MSG("%d burst samples were sent before its start",
             smartsdr_mock_tx_marked(&m));

    TEST_CHECK(smartsdr_mock_wait_for(&m, "xmit 1", 1, 2000) == 1);
    keyed_ms = elapsed_ms(&start);
    TEST_CHECK(keyed_ms >= lead_ms - 50 && keyed_ms <= lead_ms + 300);
    TEST_MSG("keyed %lld ms after a write scheduled %d ms ahead",
             (long long)keyed_ms, lead_ms);

    TEST_CHECK(smartsdr_mock_wait_for(&m, "xmit 0", 1, 3000) == 1);
    TEST_CHECK(smartsdr_mock_tx_marked_at(&m, "xmit 1") == 0);
    TEST_CHECK(smartsdr_mock_tx_marked_at(&m, "xmit 0")
               == (int)(sizeof(burst) / sizeof(burst[0])));
    TEST_MSG("unkeyed after %d of %d burst samples",
             smartsdr_mock_tx_marked_at(&m, "xmit 0"),
             (int)(sizeof(burst) / sizeof(burst[0])));

    close_tx_on_mock(rig, st, &m);
}


/* A scheduled burst gets the transmitter ready while it waits -- DAX routed
 * and the transmitter moved to this slice -- so that at its start keying is
 * only xmit 1. Done at the start, the two cost the radio some 100 ms of the
 * burst. */
void test_timed_burst_is_prepared_before_its_start(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *st;
    struct rig_stream_write_info winfo;
    static float burst[480 * 2];
    struct timeval start;
    const int lead_ms = 400;
    size_t wrote = 0;
    char *p;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    /* This slice starts without the transmitter. The leading space keeps
     * this off txant=. */
    p = strstr(m.slice_status, " tx=1");
    TEST_ASSERT(p != NULL);
    p[4] = '0';

    st = open_tx_on_mock(&m, &rig);
    TEST_ASSERT(st != NULL);

    gettimeofday(&start, NULL);
    memset(&winfo, 0, sizeof(winfo));
    winfo.time_valid = 1;
    winfo.seconds = (int64_t)start.tv_sec + (start.tv_usec / 1000 + lead_ms)
                    / 1000;
    winfo.picoseconds = (uint64_t)((start.tv_usec / 1000 + lead_ms) % 1000)
                        * 1000000000ULL + (uint64_t)(start.tv_usec % 1000)
                        * 1000000ULL;
    winfo.flags = RIG_STREAM_TIME_FLAG_SOB | RIG_STREAM_TIME_FLAG_EOB;
    TEST_CHECK(rig_stream_write(rig, st, burst, sizeof(burst), &wrote, 500,
                                &winfo) == RIG_OK);

    while (elapsed_ms(&start) < lead_ms - 100
            && !smartsdr_mock_saw(&m, "slice set 0 tx=1"))
    {
        usleep(5 * 1000);
    }

    TEST_CHECK(smartsdr_mock_saw(&m, "dax audio set 1 slice=0 tx=1"));
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 0 tx=1"));
    TEST_MSG("not ready %lld ms into a %d ms lead",
             (long long)elapsed_ms(&start), lead_ms);
    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit 1"));

    TEST_CHECK(smartsdr_mock_wait_for(&m, "xmit 1", 1, 2000) == 1);
    TEST_CHECK(smartsdr_mock_wait_for(&m, "xmit 0", 1, 2000) == 1);

    close_tx_on_mock(rig, st, &m);
}


/* Writes one burst in pieces of up to 100 pairs, smaller than a frame, paced
 * like real time with SOB on the first and EOB on the last. */
static void write_burst_in_pieces(RIG *rig, rig_stream_t *st, float value,
                                  int pairs)
{
    static float piece[100 * 2];
    struct rig_stream_write_info winfo;
    size_t i;
    int done;

    for (i = 0; i < sizeof(piece) / sizeof(piece[0]); i++)
    {
        piece[i] = value;
    }

    for (done = 0; done < pairs; done += 100)
    {
        int n = pairs - done < 100 ? pairs - done : 100;
        size_t wrote = 0;

        memset(&winfo, 0, sizeof(winfo));
        winfo.flags = (done == 0 ? RIG_STREAM_TIME_FLAG_SOB : 0)
                      | (done + n >= pairs ? RIG_STREAM_TIME_FLAG_EOB : 0);
        TEST_CHECK(rig_stream_write(rig, st, piece,
                                    (size_t)n * 2 * sizeof(float), &wrote,
                                    500, &winfo) == RIG_OK);
        usleep((useconds_t)(n * 1000000 / AUDIO_RATE));
    }
}


/* Two bursts back to back, each written in pieces: the second's SOB lands on
 * the first's EOB, partway through a frame. Each burst is keyed and released
 * around exactly its own samples. The first ends in a short piece after its
 * last frame has started, so the EOB is not yet queued when that frame begins
 * and the frame has to be cut when the audio after it arrives. Each burst
 * lasts long enough for the TX thread to catch up with the writer after
 * keying. Run twice, marking one burst at a time. */
static void check_back_to_back(int mark_second)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *st;
    const int pairs = 2420;         /* 18 frames and 116 pairs; 24 pieces
                                     * and one of 20 */

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    st = open_tx_on_mock(&m, &rig);
    TEST_ASSERT(st != NULL);

    write_burst_in_pieces(rig, st, mark_second ? 0.25f : SMARTSDR_MOCK_TX_MARK,
                          pairs);
    write_burst_in_pieces(rig, st, mark_second ? SMARTSDR_MOCK_TX_MARK : 0.25f,
                          pairs);

    TEST_CHECK(smartsdr_mock_wait_for(&m, "xmit 0", 2, 3000) == 2);
    TEST_CHECK(smartsdr_mock_count(&m, "xmit 1") == 2);

    if (mark_second)
    {
        TEST_CHECK(smartsdr_mock_tx_marked_at_nth(&m, "xmit 0", 1) == 0);
        TEST_MSG("%d samples of the second burst went out before the first "
                 "was released", smartsdr_mock_tx_marked_at_nth(&m, "xmit 0",
                         1));
        TEST_CHECK(smartsdr_mock_tx_marked_at_nth(&m, "xmit 1", 2) == 0);
        TEST_MSG("%d samples of the second burst went out before it keyed",
                 smartsdr_mock_tx_marked_at_nth(&m, "xmit 1", 2));
        TEST_CHECK(smartsdr_mock_tx_marked_at_nth(&m, "xmit 0", 2)
                   == pairs * 2);
        TEST_MSG("second burst released after %d of %d samples",
                 smartsdr_mock_tx_marked_at_nth(&m, "xmit 0", 2), pairs * 2);
    }
    else
    {
        TEST_CHECK(smartsdr_mock_tx_marked_at_nth(&m, "xmit 1", 1) == 0);
        TEST_CHECK(smartsdr_mock_tx_marked_at_nth(&m, "xmit 0", 1)
                   == pairs * 2);
        TEST_MSG("first burst released after %d of %d samples",
                 smartsdr_mock_tx_marked_at_nth(&m, "xmit 0", 1), pairs * 2);
    }

    close_tx_on_mock(rig, st, &m);
}


void test_back_to_back_bursts_split_over_writes(void)
{
    check_back_to_back(0);
    check_back_to_back(1);
}


/* A stream closed mid-burst, before any EOB, must not leave the radio keyed
 * with nothing feeding it. */
void test_closing_mid_burst_unkeys(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *st;
    struct rig_stream_write_info winfo;
    static float burst[4800 * 2];   /* 200 ms */
    size_t wrote = 0;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    st = open_tx_on_mock(&m, &rig);
    TEST_ASSERT(st != NULL);

    memset(&winfo, 0, sizeof(winfo));
    winfo.flags = RIG_STREAM_TIME_FLAG_SOB;
    TEST_CHECK(rig_stream_write(rig, st, burst, sizeof(burst), &wrote, 500,
                                &winfo) == RIG_OK);
    TEST_CHECK(smartsdr_mock_wait_for(&m, "xmit 1", 1, 3000) == 1);

    rig_stream_close(rig, st);

    TEST_CHECK(smartsdr_mock_saw_before(&m, "xmit 1", "xmit 0"));
    TEST_MSG("closing mid-burst left the radio keyed");

    close_tx_on_mock(rig, NULL, &m);
}



/* ================================================================== */
/* Meters and spectrum                                                 */
/* ================================================================== */

/* The radio names its meters in status lines that carry several at a time,
 * and assigns the indices itself. A reader that took only the first meter on
 * each line bound the wrong index to a name, which showed up as a meter that
 * would never report. */
void test_meters_resolve_and_scale(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    value_t v;
    uint16_t ids[3];
    int16_t raw[3];
    int i;
    int rc;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = open_on_mock(&m);

    /* Three meters on one line, as the radio sends them. */
    smartsdr_mock_push_status(&m,
                              "meter 10.src=TX-#10.num=3#10.nam=SWR#10.unit=SWR#10.fps=20#"
                              "11.src=TX-#11.num=4#11.nam=PATEMP#11.unit=degC#11.fps=0#"
                              "6.src=RAD#6.num=0#6.nam=+13.8B#6.unit=Volts#6.fps=0#");

    /* A first read subscribes and starts the meter stream. */
    rig_get_level(rig, RIG_VFO_CURR, RIG_LEVEL_SWR, &v);
    TEST_CHECK(smartsdr_mock_wait_udp(&m, 2000));

    /* Readings whose scaling is known: 128 is an SWR of exactly 1.00, 1767 is
     * 27.6 degC, 3591 is 14.03 V. */
    ids[0] = 10; raw[0] = 128;
    ids[1] = 11; raw[1] = 1767;
    ids[2] = 6;  raw[2] = 3591;

    for (i = 0; i < 10; i++)
    {
        smartsdr_mock_send_meters(&m, 0x08000000u, ids, raw, 3);
        usleep(10 * 1000);
    }

    rc = rig_get_level(rig, RIG_VFO_CURR, RIG_LEVEL_SWR, &v);
    TEST_CHECK(rc == RIG_OK && v.f > 0.99f && v.f < 1.01f);
    TEST_MSG("SWR read %f, expected 1.00", (double)v.f);

    /* Reported with fps=0, so the radio sends it only as it changes; it must
     * still arrive. */
    rc = rig_get_level(rig, RIG_VFO_CURR, RIG_LEVEL_TEMP_METER, &v);
    TEST_CHECK(rc == RIG_OK && v.f > 27.0f && v.f < 28.2f);
    TEST_MSG("PA temperature read %f, expected about 27.6", (double)v.f);

    rc = rig_get_level(rig, RIG_VFO_CURR, RIG_LEVEL_VD_METER, &v);
    TEST_CHECK(rc == RIG_OK && v.f > 13.9f && v.f < 14.2f);
    TEST_MSG("supply voltage read %f, expected about 14.03", (double)v.f);

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* The line count is what a test waits on, so it is published last and is
 * atomic: everything the test reads afterwards is written before it, and the
 * atomic store gives the waiting thread an edge to see those writes through.
 * Counting first -- as this did -- let a test see one line against zero bins,
 * which is the shape of a real failure and not of a real line. */
static HAMLIB_ATOMIC int spectrum_lines;
static int spectrum_bins;
static unsigned char spectrum_peak;

static int on_spectrum(RIG *rig, struct rig_spectrum_line *line, rig_ptr_t arg)
{
    size_t i;
    unsigned char peak = spectrum_peak;   /* the peak is across lines */

    for (i = 0; i < line->spectrum_data_length; i++)
    {
        if (line->spectrum_data[i] > peak)
        {
            peak = line->spectrum_data[i];
        }
    }

    spectrum_bins = (int)line->spectrum_data_length;
    spectrum_peak = peak;
    spectrum_lines++;

    return 0;
}


/* A frame wider than one datagram arrives in pieces sharing a frame index,
 * each carrying the bins from its own start. Nothing is delivered until the
 * whole frame is there. */
void test_a_split_fft_frame_reassembles(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    int waited;

    spectrum_lines = 0;
    spectrum_bins = 0;
    spectrum_peak = 0;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    /* The panadapter the slice already uses has to be known before the rig
     * opens, because that is when the backend goes looking for it. */
    smartsdr_mock_push_status(&m,
                              "display pan 0x40000000 center=14.100000 "
                              "bandwidth=0.200000 min_dbm=-135.00 max_dbm=-40.00 "
                              "x_pixels=64 y_pixels=255");

    rig = rig_init(RIG_MODEL_SMARTSDR);
    TEST_ASSERT(rig != NULL);
    {
        char path[64];

        smartsdr_mock_pathname(&m, path, sizeof(path));
        rig_set_conf(rig, rig_token_lookup(rig, "rig_pathname"), path);
        rig_set_conf(rig, rig_token_lookup(rig, "timeout"), MOCK_TIMEOUT_MS);
        rig_set_conf(rig, rig_token_lookup(rig, "retry"), "0");
        rig_set_conf(rig, rig_token_lookup(rig, "timeout_retry"), "0");
        rig_set_conf(rig, rig_token_lookup(rig, "liveness_timeout"),
                     MOCK_LIVENESS_MS);
        /* Spectrum is set up while opening, so it must be asked for first. */
        rig_set_conf(rig, rig_token_lookup(rig, "spectrum"), "1");
    }

    if (rig_open(rig) != RIG_OK)
    {
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "rig_open against the mock failed");
    }

    if (rig_set_spectrum_callback(rig, on_spectrum, NULL) != RIG_OK)
    {
        rig_close(rig);
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "the core would not take the spectrum callback");
    }

    TEST_CHECK(smartsdr_mock_wait_udp(&m, 2000));

    /* One frame of 64 bins delivered as two halves. */
    smartsdr_mock_send_fft(&m, 0x40000000u, 0, 0, 32, 64, 1, 0);
    usleep(5000);
    smartsdr_mock_send_fft(&m, 0x40000000u, 1, 32, 32, 64, 1, 0);

    for (waited = 0; waited < 2000 && spectrum_lines == 0; waited += 20)
    {
        usleep(20 * 1000);
    }

    TEST_CHECK(spectrum_lines > 0);
    TEST_MSG("no spectrum line was delivered from two half frames");
    TEST_CHECK(spectrum_bins == 64);
    TEST_MSG("line carried %d bins, expected the whole frame of 64",
             spectrum_bins);

    /* Bins are heights, zero being the top of the panadapter and so the
     * strongest, which Hamlib reports the other way up. */
    TEST_CHECK(spectrum_peak == 255);
    TEST_MSG("a bin of zero should be reported as full strength, got %u",
             (unsigned)spectrum_peak);

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* The backend's own entry, which is the hardware-native truth. Not
 * rig_stream_caps_at(): that serves the wider effective set the frontend
 * derives, which includes formats no SmartSDR radio puts on the wire. */
static const struct rig_stream_caps *native_entry(RIG *rig,
        rig_stream_type_t type)
{
    const struct rig_stream_caps *c = rig->caps->stream_caps;
    int i;

    for (i = 0; c != NULL && c[i].formats != 0; i++)
    {
        if (c[i].type == type)
        {
            return &c[i];
        }
    }

    return NULL;
}


/* VITA-49 carries float32 audio and complex float I/Q, and that is the whole
 * of what this radio produces. Declaring the integer formats too would label
 * a frontend conversion as native and break require_native for anyone asking
 * for it. */
void test_caps_declare_only_the_wire_formats(void)
{
    RIG *rig = rig_init(RIG_MODEL_SMARTSDR);
    const struct rig_stream_caps *audio, *iq;

    TEST_ASSERT(rig != NULL);

    audio = native_entry(rig, RIG_STREAM_TYPE_AUDIO_RX);
    TEST_ASSERT(audio != NULL);
    TEST_CHECK(audio->formats == RIG_STREAM_FORMAT_PCM_F32);
    TEST_MSG("audio RX native formats = 0x%x", (unsigned)audio->formats);

    iq = native_entry(rig, RIG_STREAM_TYPE_IQ_RX);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(iq->formats == RIG_STREAM_FORMAT_IQ_CF32);
    TEST_MSG("I/Q native formats = 0x%x", (unsigned)iq->formats);

    /* The channel list is exact and 0-terminated: DAX audio is a stereo pair
     * and nothing else, and I/Q is one complex stream. A mono reader is the
     * frontend's business, not a count this radio produces. */
    TEST_CHECK(audio->channels[0] == 2 && audio->channels[1] == 0);
    TEST_MSG("audio channels: %d then %d", audio->channels[0],
             audio->channels[1]);
    TEST_CHECK(iq->channels[0] == 1 && iq->channels[1] == 0);
    TEST_MSG("I/Q channels: %d then %d", iq->channels[0], iq->channels[1]);

    rig_cleanup(rig);
}


/* Asking for exactly what the radio produces must engage no stage at all. */
void test_a_native_request_reports_no_conversion(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *st;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000000");

    rig = open_on_mock(&m);
    st = open_stream(rig, RIG_STREAM_TYPE_AUDIO_RX, AUDIO_RATE, 2,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(st != NULL);

    TEST_CHECK(rig_stream_get_conversions(st) == RIG_STREAM_CONV_NONE);
    TEST_MSG("a native open must report no stages, got 0x%x",
             rig_stream_get_conversions(st));

    rig_stream_close(rig, st);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* The backend produces float32 only, so an integer request is the frontend's
 * to serve. Draining it proves the samples survive the whole path: the
 * backend delivers native bytes and the conversion runs on them before the
 * reader sees anything. */
void test_a_converted_request_still_delivers_samples(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *st;
    size_t total;
    int i;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000000");

    rig = open_on_mock(&m);
    st = open_stream(rig, RIG_STREAM_TYPE_AUDIO_RX, AUDIO_RATE, 2,
                     RIG_STREAM_FORMAT_PCM_S16);
    TEST_ASSERT(st != NULL);

    TEST_CHECK((rig_stream_get_conversions(st) & RIG_STREAM_CONV_FORMAT) != 0);
    TEST_MSG("S16 is not native here, so a format stage must be active");

    TEST_CHECK(smartsdr_mock_wait_udp(&m, 2000));

    for (i = 0; i < 20; i++)
    {
        smartsdr_mock_send_samples(&m, AUDIO_STREAM_ID, PCC_AUDIO_F32,
                                   (uint8_t)(i & 0x0F), PKT_FLOATS);
        usleep(2000);
    }

    total = drain_until(rig, st, 20 * PKT_BYTES / 2, 2000);

    /* S16 is half the width of the float32 on the wire, so the reader sees
     * half the bytes for the same samples. The upper bound is what makes this
     * a test: bytes handed over without the conversion would arrive at full
     * float32 width and still satisfy a lower bound on its own. */
    TEST_CHECK(total >= 20 * PKT_BYTES / 2);
    TEST_CHECK(total < 20 * PKT_BYTES);
    TEST_MSG("read %lu bytes, expected about %d and certainly under %d",
             (unsigned long)total, 20 * PKT_BYTES / 2, 20 * PKT_BYTES);

    rig_stream_close(rig, st);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* DAX audio is a stereo pair on the wire, so a mono reader needs the channel
 * stage. */
void test_a_mono_request_maps_channels(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *st;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000000");

    rig = open_on_mock(&m);
    st = open_stream(rig, RIG_STREAM_TYPE_AUDIO_RX, AUDIO_RATE, 1,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(st != NULL);

    TEST_CHECK((rig_stream_get_conversions(st) & RIG_STREAM_CONV_CHANNELS)
               != 0);
    TEST_MSG("mono against a stereo wire must map channels, got 0x%x",
             rig_stream_get_conversions(st));

    rig_stream_close(rig, st);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* Two stream types share one UDP socket, so cycling both against each other
 * drives the reference count and the teardown from two threads at once.
 *
 * What this covers: that opening and closing concurrently keeps working, and
 * in particular that waiting out a teardown neither deadlocks nor loses a
 * wakeup -- a lost wakeup hangs here rather than failing.
 *
 * What it does not cover: the race the wait exists for. That window is a few
 * instructions wide and this does not reproduce it -- removing the wait
 * leaves the case passing. The serialisation rests on reading the code, not
 * on this failing without it. */
struct cycler
{
    RIG *rig;
    rig_stream_type_t type;
    int rate;
    int channels;
    rig_stream_format_t format;
    int rounds;
    int failures;
};

static void *cycle_streams(void *arg)
{
    struct cycler *c = arg;
    int i;

    for (i = 0; i < c->rounds; i++)
    {
        rig_stream_t *st = open_stream(c->rig, c->type, c->rate, c->channels,
                                       c->format);

        if (st == NULL)
        {
            c->failures++;
            continue;
        }

        rig_stream_close(c->rig, st);
    }

    return NULL;
}


void test_streams_can_be_cycled_from_two_threads(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    pthread_t audio_thread, iq_thread;
    struct cycler audio, iq;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000000");

    rig = open_on_mock(&m);

    audio.rig = rig;
    audio.type = RIG_STREAM_TYPE_AUDIO_RX;
    audio.rate = AUDIO_RATE;
    audio.channels = 2;
    audio.format = RIG_STREAM_FORMAT_PCM_F32;
    audio.rounds = 12;
    audio.failures = 0;

    iq = audio;
    iq.type = RIG_STREAM_TYPE_IQ_RX;
    iq.rate = 48000;
    iq.channels = 1;
    iq.format = RIG_STREAM_FORMAT_IQ_CF32;

    TEST_ASSERT(pthread_create(&audio_thread, NULL, cycle_streams, &audio) == 0);
    TEST_ASSERT(pthread_create(&iq_thread, NULL, cycle_streams, &iq) == 0);
    pthread_join(audio_thread, NULL);
    pthread_join(iq_thread, NULL);

    TEST_CHECK(audio.failures == 0);
    TEST_MSG("%d of %d audio opens failed", audio.failures, audio.rounds);
    TEST_CHECK(iq.failures == 0);
    TEST_MSG("%d of %d I/Q opens failed", iq.failures, iq.rounds);

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* Declaring RIG_STREAM_CAP_HW_TIME is a promise that the radio can be asked
 * what time it is, so the hook has to exist to answer. What it answers depends
 * on the hardware, and the mock radio reports neither a GPSDO nor a TCXO: the
 * only honest answer is the host clock, named as the host clock rather than
 * dressed up as the radio's. */
void test_hardware_time_names_its_source(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *st;
    struct rig_stream_time_anchor now;
    int i;

    smartsdr_mock_start(&m);
    smartsdr_mock_reply(&m, "stream create", "0x84000000");
    rig = open_on_mock(&m);

    /* Every model that makes the promise must carry the hook, which is the
     * pairing dump_caps checks. */
    for (i = 0; rig->caps->stream_caps[i].formats != 0; i++)
    {
        if (rig->caps->stream_caps[i].caps_flags & RIG_STREAM_CAP_HW_TIME)
        {
            TEST_CHECK(rig->caps->stream_hardware_time != NULL);
            TEST_MSG("HW_TIME declared without stream_hardware_time");
        }
    }

    st = open_stream(rig, RIG_STREAM_TYPE_AUDIO_RX, 24000, 2,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(st != NULL);

    memset(&now, 0, sizeof(now));
    TEST_CHECK(rig_stream_get_hardware_time(rig, st, &now) == RIG_OK);
    TEST_CHECK(now.source == RIG_STREAM_TIME_SRC_HOST);
    TEST_MSG("time source %d, expected host (%d)", (int)now.source,
             (int)RIG_STREAM_TIME_SRC_HOST);
    TEST_CHECK(now.accuracy == RIG_STREAM_TIME_ACC_MS);
    TEST_CHECK(now.seconds > 0);
    TEST_MSG("seconds=%lld", (long long)now.seconds);

    rig_stream_close(rig, st);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


#ifdef HAVE_SAMPLERATE
/* Opening 24 kHz native audio at 12 kHz client rate must scale each RX time
 * anchor once inside rig_stream_push_time_anchor(), not twice. */
void test_resampled_rx_anchors_scale_once(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *st;
    uint64_t idx1 = 0, idx2 = 0;
    int anchor_count = 0;
    int i;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000000");

    rig = open_on_mock(&m);
    st = open_stream(rig, RIG_STREAM_TYPE_AUDIO_RX, 12000, 2,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(st != NULL);
    TEST_CHECK(rig_stream_get_conversions(st) == RIG_STREAM_CONV_RATE);
    TEST_CHECK(smartsdr_mock_wait_udp(&m, 2000));

    /* 65 packets * 128 native pairs -> packet 64 anchors at native 8192 (client 4096).
     * Then skip seq 1 to force a 1-packet gap -> packet 66 anchors at native 8448 (client 4224). */
    for (i = 0; i < 65; i++)
    {
        smartsdr_mock_send_samples(&m, AUDIO_STREAM_ID, PCC_AUDIO_F32,
                                   (uint8_t)(i & 0x0F), PKT_FLOATS);
        usleep(1000);
    }

    smartsdr_mock_send_samples(&m, AUDIO_STREAM_ID, PCC_AUDIO_F32,
                               (uint8_t)((66) & 0x0F), PKT_FLOATS);

    for (i = 0; i < 100; i++)
    {
        pthread_mutex_lock(&st->ringbuf.lock);
        anchor_count = st->anchor_count;
        pthread_mutex_unlock(&st->ringbuf.lock);

        if (anchor_count >= 3)
        {
            break;
        }

        usleep(10 * 1000);
    }

    pthread_mutex_lock(&st->ringbuf.lock);
    TEST_ASSERT(st->anchor_count >= 3);
    idx1 = st->anchors[1].sample_index;
    idx2 = st->anchors[2].sample_index;
    pthread_mutex_unlock(&st->ringbuf.lock);

    TEST_CHECK(idx1 == 4096);
    TEST_MSG("64-packet anchor at sample_index=%llu, expected 4096",
             (unsigned long long)idx1);
    TEST_CHECK(idx2 == 4224);
    TEST_MSG("post-gap anchor at sample_index=%llu, expected 4224",
             (unsigned long long)idx2);

    rig_stream_close(rig, st);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}
#endif


void test_iq_open_and_retune_recenter_existing_pan(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *iq;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    strcpy(m.slice_status, "slice 0 in_use=1 RF_frequency=14.077000 mode=DIGU "
           "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
           "pan=0x40000000 rxant=ANT1 txant=ANT1 "
           "tx_ant_list=ANT1,ANT2");
    smartsdr_mock_reply(&m, "stream create", "0x84000001");

    rig = open_on_mock(&m);
    smartsdr_mock_push_status(&m, "display pan 0x40000000 center=14.100000 "
                              "bandwidth=0.200000");
    smartsdr_mock_forget(&m);

    iq = open_stream(rig, RIG_STREAM_TYPE_IQ_RX, 48000, 1,
                     RIG_STREAM_FORMAT_IQ_CF32);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000000 center=14.077000"));
    TEST_CHECK(iq->center_freq == 14077000.0);

    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14085000.0) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000000 center="));

    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 7074000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000000 center=7.074000"));

    smartsdr_mock_reply(&m, "slice create", "1");
    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                 RIG_VFO_SUB) == RIG_OK);
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_split_freq(rig, RIG_VFO_CURR, 7200000.0) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000000 center="));

    rig_stream_close(rig, iq);
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 21074000.0) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000000 center="));

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


void test_iq_created_pan_recenters_on_retune_and_handles_refusal(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *iq;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    strcpy(m.slice_status, "slice 0 in_use=1 RF_frequency=14.074000 mode=DIGU "
           "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
           "pan=0x0 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2");
    smartsdr_mock_reply(&m, "display pan c", "0x40000002");
    smartsdr_mock_reply(&m, "stream create", "0x84000001");

    rig = open_on_mock(&m);
    smartsdr_mock_forget(&m);

    iq = open_stream(rig, RIG_STREAM_TYPE_IQ_RX, 48000, 1,
                     RIG_STREAM_FORMAT_IQ_CF32);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000002 center="));
    TEST_CHECK(iq->center_freq == 14074000.0);

    smartsdr_mock_fail(&m, "display pan set 0x40000002 center=", "5000000D");
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14095000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000002 center=14.095000"));

    /* A refused recenter must keep the old pan centre so a nearby follow-up
     * tune still knows the slice is outside reach and retries. */
    smartsdr_mock_fail(&m, NULL, NULL);
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14096000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000002 center=14.096000"));

    rig_stream_close(rig, iq);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static freq_t stream_center_freq(rig_stream_t *st)
{
    freq_t center;

    pthread_mutex_lock(&st->ringbuf.lock);
    center = st->center_freq;
    pthread_mutex_unlock(&st->ringbuf.lock);
    return center;
}


static void test_iq_open_recenters_even_when_dial_within_inherited_pan_reach(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *iq;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    strcpy(m.slice_status, "slice 0 in_use=1 RF_frequency=14.077000 mode=DIGU "
           "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
           "pan=0x40000000 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2");
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000000 center=14.085000 bandwidth=0.200000", 0, 0);
    smartsdr_mock_reply(&m, "stream create", "0x84000001");

    rig = open_on_mock(&m);
    smartsdr_mock_forget(&m);

    /* Dial is only 8 kHz from the inherited pan centre (inside 14.16 kHz reach
     * at 48 kHz), yet stream open must centre deterministically on the dial. */
    iq = open_stream(rig, RIG_STREAM_TYPE_IQ_RX, 48000, 1,
                     RIG_STREAM_FORMAT_IQ_CF32);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000000 center=14.077000"));
    TEST_CHECK(stream_center_freq(iq) == 14077000.0);

    /* Subsequent ordinary in-range retune stays put. */
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14082000.0) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000000 center="));

    rig_stream_close(rig, iq);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_iq_receive_iq_model_startup_probe_and_first_real_tune_centers_pan(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *iq;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.100000 mode=USB "
        "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
        "pan=0x40000001 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.100000 mode=USB "
        "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
        "pan=0x40000001 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000001 center=14.100000 bandwidth=0.200000", 0, 0);
    smartsdr_mock_reply(&m, "stream create", "0x84000001");

    rig = open_on_mock_model(&m, RIG_MODEL_SMARTSDR_IQ);

    /* Mimic WSJT-X do_start() +55 Hz frequency-resolution probe returning to
     * the radio's default 14.100000 MHz before opening the 96 kHz IQ stream. */
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14100055.0) == RIG_OK);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14100000.0) == RIG_OK);

    iq = open_stream(rig, RIG_STREAM_TYPE_IQ_RX, 96000, 1,
                     RIG_STREAM_FORMAT_IQ_CF32);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(stream_center_freq(iq) == 14100000.0);

    /* First real dial assignment (14.074 MHz is 26 kHz from 14.100 MHz, inside
     * the 34.32 kHz reach of a 96 kHz stream) must centre the pan on 14.074. */
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14074000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000001 center=14.074000"));
    TEST_CHECK(stream_center_freq(iq) == 14074000.0);

    /* Subsequent in-range tuning does not move the pan. */
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14080000.0) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000001 center="));

    /* A refusal leaves the current IQ stream on its accepted center. */
    smartsdr_mock_fail(&m, "slice tune 1 70.154000", "5000000C");
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 70154000.0) == -RIG_ERJCTED);
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000001 center="));
    TEST_CHECK(stream_center_freq(iq) == 14074000.0);

    /* Band change recenters normally. */
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 432174000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 1 432.174000 autopan=1"));
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000001 center=432.174000"));
    TEST_CHECK(stream_center_freq(iq) == 432174000.0);

    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 7074000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000001 center=7.074000"));
    TEST_CHECK(stream_center_freq(iq) == 7074000.0);

    /* Reopening at a new sample rate after the app already tuned does not
     * re-arm forced recentering on the next in-range retune. */
    rig_stream_close(rig, iq);
    smartsdr_mock_forget(&m);
    iq = open_stream(rig, RIG_STREAM_TYPE_IQ_RX, 48000, 1,
                     RIG_STREAM_FORMAT_IQ_CF32);
    TEST_ASSERT(iq != NULL);
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 7078000.0) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000001 center="));

    rig_stream_close(rig, iq);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_iq_receive_iq_pre_open_tune_keeps_subsequent_in_range_retune_stable(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *iq;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.100000 mode=USB "
        "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
        "pan=0x40000001 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.100000 mode=USB "
        "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
        "pan=0x40000001 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000001 center=14.100000 bandwidth=0.200000", 0, 0);
    smartsdr_mock_reply(&m, "stream create", "0x84000001");

    rig = open_on_mock_model(&m, RIG_MODEL_SMARTSDR_IQ);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14074000.0) == RIG_OK);

    smartsdr_mock_forget(&m);
    iq = open_stream(rig, RIG_STREAM_TYPE_IQ_RX, 96000, 1,
                     RIG_STREAM_FORMAT_IQ_CF32);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000001 center=14.074000"));
    TEST_CHECK(stream_center_freq(iq) == 14074000.0);

    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14080000.0) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000001 center="));

    rig_stream_close(rig, iq);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_iq_open_with_unknown_pan_center_and_initial_refusal_retries(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *iq;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    strcpy(m.slice_status, "slice 0 in_use=1 RF_frequency=14.077000 mode=DIGU "
           "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
           "pan=0x40000000 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2");
    smartsdr_mock_reply(&m, "stream create", "0x84000001");

    rig = open_on_mock(&m);
    /* No display pan status was sent, so pan_center_hz == 0.0. Also refuse the
     * open-time recenter so iq_center_pending remains armed for retry. */
    smartsdr_mock_fail(&m, "display pan set 0x40000000 center=", "5000000D");
    smartsdr_mock_forget(&m);

    iq = open_stream(rig, RIG_STREAM_TYPE_IQ_RX, 48000, 1,
                     RIG_STREAM_FORMAT_IQ_CF32);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000000 center=14.077000"));
    TEST_CHECK(stream_center_freq(iq) == 0.0);

    smartsdr_mock_fail(&m, NULL, NULL);
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14080000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000000 center=14.080000"));
    TEST_CHECK(stream_center_freq(iq) == 14080000.0);

    /* Once initial centering succeeded, an in-range retune stays put. */
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14084000.0) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000000 center="));

    rig_stream_close(rig, iq);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_iq_center_set_replace_hold_release_and_refusal(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *iq;
    hamlib_token_t tok;
    char got[64];

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    strcpy(m.slice_status, "slice 0 in_use=1 RF_frequency=14.074000 mode=DIGU "
           "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
           "pan=0x40000000 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2");
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000000 center=14.074000 bandwidth=0.200000", 0, 0);
    smartsdr_mock_reply(&m, "stream create", "0x84000001");

    rig = open_on_mock(&m);
    tok = rig_token_lookup(rig, "iq_center");
    TEST_ASSERT(tok != RIG_CONF_END);

    iq = open_stream(rig, RIG_STREAM_TYPE_IQ_RX, 96000, 1,
                     RIG_STREAM_FORMAT_IQ_CF32);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(stream_center_freq(iq) == 14074000.0);

    /* Setting iq_center on an open stream moves the pan immediately. */
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_conf(rig, tok, "14090000") == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000000 center=14.090000"));
    TEST_CHECK(stream_center_freq(iq) == 14090000.0);

    /* Tuning the slice while held uses autopan=0 and keeps the held centre. */
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14060000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 0 14.060000 autopan=0"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000000 center="));
    TEST_CHECK(stream_center_freq(iq) == 14090000.0);

    /* Replacing the held centre moves the pan to the new value. */
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_conf(rig, tok, "14060000") == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000000 center=14.060000"));
    TEST_CHECK(stream_center_freq(iq) == 14060000.0);

    /* Even when held_hz equals slice_hz, an external pan move within reach is
     * restored back to held_hz on the next slice follow. */
    smartsdr_mock_push_status(&m, "display pan 0x40000000 center=14.065000 "
                              "bandwidth=0.200000");
    {
        char resp[SMARTSDR_RESP_LEN];
        TEST_CHECK(smartsdr_transaction_resp(rig, "ping", resp, sizeof(resp)) == RIG_OK);
    }
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14060000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000000 center=14.060000"));

    /* Radio refusal returns an error, keeps the prior held setting, and does
     * not publish the refused centre. */
    smartsdr_mock_fail(&m, "display pan set 0x40000000 center=", "5000000D");
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_conf(rig, tok, "14110000") != RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000000 center=14.110000"));
    TEST_CHECK(stream_center_freq(iq) == 14060000.0);
    TEST_CHECK(rig_get_conf2(rig, tok, got, sizeof(got)) == RIG_OK);
    TEST_CHECK(strcmp(got, "14060000") == 0);
    smartsdr_mock_fail(&m, NULL, NULL);

    /* Tune away from held centre, then release with 0: pan returns to slice
     * immediately and subsequent tunes resume autopan=1 and slice following. */
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14080000.0) == RIG_OK);
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_conf(rig, tok, "0") == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000000 center=14.080000"));
    TEST_CHECK(stream_center_freq(iq) == 14080000.0);

    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 7074000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 0 7.074000 autopan=1"));
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000000 center=7.074000"));
    TEST_CHECK(stream_center_freq(iq) == 7074000.0);

    rig_stream_close(rig, iq);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_iq_center_pre_open_reopen_created_pan_and_reconnect(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *iq;
    struct smartsdr_priv_data *priv;
    hamlib_token_t tok;
    int waited;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.074000 mode=DIGU "
        "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
        "pan=0x0 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.074000 mode=DIGU "
        "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
        "pan=0x0 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_reply(&m, "display pan c", "0x40000005");
    smartsdr_mock_reply(&m, "stream create", "0x84000001");

    /* Set iq_center BEFORE rig_open(): created pan starts at held centre. */
    rig = init_on_mock_model(&m, RIG_MODEL_SMARTSDR_IQ);
    tok = rig_token_lookup(rig, "iq_center");
    TEST_ASSERT(tok != RIG_CONF_END);
    TEST_CHECK(rig_set_conf(rig, tok, "14090000") == RIG_OK);
    TEST_CHECK(rig_set_conf(rig, rig_token_lookup(rig, "auto_reconnect"), "1") == RIG_OK);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    priv = (struct smartsdr_priv_data *)rig_data_pointer(rig, RIG_PTRX_STATE);
    priv = (struct smartsdr_priv_data *)((struct rig_state *)priv)->priv;

    smartsdr_mock_forget(&m);
    iq = open_stream(rig, RIG_STREAM_TYPE_IQ_RX, 96000, 1,
                     RIG_STREAM_FORMAT_IQ_CF32);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan c freq=14.090000"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000005 center="));
    TEST_CHECK(stream_center_freq(iq) == 14090000.0);

    /* Close and reopen: iq_center persists and applies again. */
    rig_stream_close(rig, iq);
    smartsdr_mock_forget(&m);
    iq = open_stream(rig, RIG_STREAM_TYPE_IQ_RX, 48000, 1,
                     RIG_STREAM_FORMAT_IQ_CF32);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan c freq=14.090000"));
    TEST_CHECK(stream_center_freq(iq) == 14090000.0);

    /* Reconnect with a new handle and an existing pan at 14.100: held centre
     * persists across reconnect and moves the new session's pan on reopen. */
    smartsdr_mock_clear_cmd_status(&m);
    smartsdr_mock_set_handle(&m, "5678EF01");
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 2 in_use=1 RF_frequency=14.100000 mode=USB "
        "client_handle=0x5678EF01 tx=1 active=1 pan=0x40000009 "
        "rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 2",
        "slice 2 in_use=1 RF_frequency=14.100000 mode=USB "
        "client_handle=0x5678EF01 tx=1 active=1 pan=0x40000009 "
        "rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000009 center=14.100000 bandwidth=0.200000", 0, 0);

    smartsdr_mock_disconnect(&m);
    smartsdr_session_lost(rig, RIG_COMM_REASON_SOCKET_ERROR);
    for (waited = 0; waited < 15000; waited += 25)
    {
        int lost;

        pthread_mutex_lock(&priv->state_lock);
        lost = priv->session_lost;
        pthread_mutex_unlock(&priv->state_lock);
        if (smartsdr_mock_connections(&m) >= 2 && !lost)
        {
            break;
        }
        usleep(25 * 1000);
    }
    {
        int lost;

        pthread_mutex_lock(&priv->state_lock);
        lost = priv->session_lost;
        pthread_mutex_unlock(&priv->state_lock);
        TEST_CHECK(smartsdr_mock_connections(&m) >= 2 && !lost);
    }

    rig_stream_close(rig, iq);
    smartsdr_mock_forget(&m);
    iq = open_stream(rig, RIG_STREAM_TYPE_IQ_RX, 96000, 1,
                     RIG_STREAM_FORMAT_IQ_CF32);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000009 center=14.090000"));
    TEST_CHECK(stream_center_freq(iq) == 14090000.0);

    rig_stream_close(rig, iq);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_iq_center_applies_even_when_slice_freq_unknown(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *iq;
    hamlib_token_t tok;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    /* Slice exists with pan, but RF_frequency has not arrived yet (0 Hz). */
    strcpy(m.slice_status, "slice 0 in_use=1 mode=DIGU "
           "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
           "pan=0x40000000 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2");
    smartsdr_mock_reply(&m, "stream create", "0x84000001");

    rig = open_on_mock(&m);
    tok = rig_token_lookup(rig, "iq_center");
    TEST_ASSERT(tok != RIG_CONF_END);
    TEST_CHECK(rig_set_conf(rig, tok, "14080000") == RIG_OK);

    smartsdr_mock_forget(&m);
    iq = open_stream(rig, RIG_STREAM_TYPE_IQ_RX, 48000, 1,
                     RIG_STREAM_FORMAT_IQ_CF32);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000000 center=14.080000"));
    TEST_CHECK(stream_center_freq(iq) == 14080000.0);

    /* Releasing iq_center while slice_hz is still 0 succeeds and arms
     * iq_center_pending so the first slice tune centers on the dial. */
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_conf(rig, tok, "0") == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000000 center="));
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14074000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000000 center=14.074000"));
    TEST_CHECK(stream_center_freq(iq) == 14074000.0);

    rig_stream_close(rig, iq);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_iq_center_ignores_previous_owners_pan_after_slice_loss(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *iq;
    hamlib_token_t tok;
    char resp[SMARTSDR_RESP_LEN];

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.074000 mode=DIGU "
        "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
        "pan=0x40000001 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.074000 mode=DIGU "
        "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
        "pan=0x40000001 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000001 center=14.074000 bandwidth=0.200000", 0, 0);
    smartsdr_mock_reply(&m, "stream create", "0x84000001");

    rig = open_on_mock_model(&m, RIG_MODEL_SMARTSDR_IQ);
    tok = rig_token_lookup(rig, "iq_center");
    TEST_ASSERT(tok != RIG_CONF_END);

    iq = open_stream(rig, RIG_STREAM_TYPE_IQ_RX, 96000, 1,
                     RIG_STREAM_FORMAT_IQ_CF32);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(stream_center_freq(iq) == 14074000.0);

    /* Owned slice changes ownership to another client while IQ is active. */
    smartsdr_mock_push_status(
        &m,
        "slice 1 in_use=1 RF_frequency=21.074000 mode=USB "
        "client_handle=0xDEADBEEF tx=1 active=1 pan=0x40000001");
    TEST_CHECK(smartsdr_transaction_resp(rig, "ping", resp, sizeof(resp)) == RIG_OK);

    /* Subsequent iq_center and tune calls must never touch 0x40000001 or slice 1. */
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_conf(rig, tok, "14090000") == RIG_OK);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14080000.0) == -RIG_ENAVAIL);
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000001"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune 1"));

    rig_stream_close(rig, iq);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_tx_passive_drain_preserves_partial_frame(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx;
    float samples[PKT_FLOATS];
    const size_t pair = 2 * sizeof(float);
    struct rig_stream_write_info end = { .flags = RIG_STREAM_TIME_FLAG_EOB };
    size_t written;
    int flush;

    for (int i = 0; i < PKT_FLOATS; i++) { samples[i] = SMARTSDR_MOCK_TX_MARK; }

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    tx = open_tx_on_mock(&m, &rig);
    TEST_ASSERT(tx != NULL);

    /* Hold the worker so its normal underrun timeout cannot pad the frame
     * or consume a flush request before we inspect it. */
    TEST_ASSERT(rig_stream_pause(rig, tx) == RIG_OK);
    TEST_ASSERT(rig_stream_write(rig, tx, samples, pair, &written, 1000,
                                 NULL) == RIG_OK && written == pair);
    TEST_CHECK(stream_drain_passive(rig, tx, 0) == -RIG_ETIMEOUT);
    pthread_mutex_lock(&tx->ringbuf.lock);
    flush = tx->tx_flush_requested;
    pthread_mutex_unlock(&tx->ringbuf.lock);
    TEST_CHECK(!flush);

    /* The final UDP payload supplies the rest of the frame and its EOB. */
    TEST_ASSERT(rig_stream_write(rig, tx, samples + 2, sizeof(samples) - pair,
                                 &written, 1000, &end) == RIG_OK
                && written == sizeof(samples) - pair);
    TEST_ASSERT(rig_stream_resume(rig, tx) == RIG_OK);
    TEST_CHECK(stream_drain_passive(rig, tx, 2000) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "xmit 0"));
    for (int i = 0; i < 400 && smartsdr_mock_tx_marked(&m) < PKT_FLOATS; i++)
    {
        usleep(5 * 1000);
    }
    TEST_CHECK(smartsdr_mock_tx_marked(&m) == PKT_FLOATS);
    close_tx_on_mock(rig, tx, &m);
}


static void test_tx_drain_delivers_partial_final_frame_before_immediate_close(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx;
    /* 128 + 37 stereo pairs = 330 marked floats (one full frame + partial tail). */
    float samples[(128 + 37) * 2];
    size_t written = 0;
    struct rig_stream_stats stats;
    int i;
    int rc;

    for (i = 0; i < (int)(sizeof(samples) / sizeof(samples[0])); i++)
    {
        samples[i] = SMARTSDR_MOCK_TX_MARK;
    }

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000002");

    rig = init_on_mock_model(&m, RIG_MODEL_SMARTSDR);
    rig_set_conf(rig, rig_token_lookup(rig, "timeout"), "2000");
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    tx = open_stream(rig, RIG_STREAM_TYPE_AUDIO_TX, AUDIO_RATE, 2,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(tx != NULL);

    rc = rig_stream_write(rig, tx, samples, sizeof(samples), &written, 1000, NULL);
    TEST_ASSERT(rc == RIG_OK && written == sizeof(samples));

    rc = rig_stream_drain(rig, tx, 2000);
    TEST_CHECK(rc == RIG_OK);
    TEST_CHECK(rig_stream_get_stats(rig, tx, &stats) == RIG_OK);
    TEST_CHECK(stats.underruns == 0);
    TEST_MSG("unexpected TX underruns during normal drain: %u",
             (unsigned)stats.underruns);

    /* Close immediately after drain returns RIG_OK. */
    rig_stream_close(rig, tx);

    /* Wait for loopback UDP recv in mock thread after sendto already
     * returned before drain completed. */
    for (i = 0; i < 200 && smartsdr_mock_tx_marked(&m) < 330; i++)
    {
        usleep(5 * 1000);
    }

    TEST_CHECK(smartsdr_mock_tx_marked(&m) == 330);
    TEST_MSG("expected 330 marked floats delivered before close, got %d",
             smartsdr_mock_tx_marked(&m));
    TEST_CHECK(smartsdr_mock_tx_bad_header(&m) == 0);

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_tx_drain_exact_frame_and_polling_partial_before_close(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx;
    /* Phase 1: exact 256 stereo pairs (512 floats) drained via 20 ms polls.
     * Phase 2: partial 37-pair tail (74 floats) drained via 20 ms polls. */
    float exact[256 * 2];
    float partial[37 * 2];
    size_t written = 0;
    int i;
    int rc;

    for (i = 0; i < (int)(sizeof(exact) / sizeof(exact[0])); i++)
    {
        exact[i] = SMARTSDR_MOCK_TX_MARK;
    }
    for (i = 0; i < (int)(sizeof(partial) / sizeof(partial[0])); i++)
    {
        partial[i] = SMARTSDR_MOCK_TX_MARK;
    }

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000002");

    rig = init_on_mock_model(&m, RIG_MODEL_SMARTSDR);
    rig_set_conf(rig, rig_token_lookup(rig, "timeout"), "2000");
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    tx = open_stream(rig, RIG_STREAM_TYPE_AUDIO_TX, AUDIO_RATE, 2,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(tx != NULL);

    TEST_ASSERT(rig_stream_write(rig, tx, exact, sizeof(exact), &written, 1000, NULL) == RIG_OK);

    rc = -RIG_ETIMEOUT;
    for (i = 0; i < 100 && rc == -RIG_ETIMEOUT; i++)
    {
        rc = rig_stream_drain(rig, tx, 20);
    }
    TEST_CHECK(rc == RIG_OK);
    for (i = 0; i < 200 && smartsdr_mock_tx_marked(&m) < 512; i++)
    {
        usleep(5 * 1000);
    }
    TEST_CHECK(smartsdr_mock_tx_marked(&m) == 512);
    TEST_MSG("expected 512 marked floats after exact-frame drain, got %d",
             smartsdr_mock_tx_marked(&m));

    TEST_ASSERT(rig_stream_write(rig, tx, partial, sizeof(partial), &written, 1000, NULL) == RIG_OK);

    rc = -RIG_ETIMEOUT;
    for (i = 0; i < 100 && rc == -RIG_ETIMEOUT; i++)
    {
        rc = rig_stream_drain(rig, tx, 20);
    }
    TEST_CHECK(rc == RIG_OK);

    rig_stream_close(rig, tx);

    for (i = 0; i < 200 && smartsdr_mock_tx_marked(&m) < 586; i++)
    {
        usleep(5 * 1000);
    }
    TEST_CHECK(smartsdr_mock_tx_marked(&m) == 586);
    TEST_MSG("expected 586 marked floats, got %d", smartsdr_mock_tx_marked(&m));
    TEST_CHECK(smartsdr_mock_tx_bad_header(&m) == 0);

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


#ifdef HAVE_SAMPLERATE
static void test_tx_drain_delivers_resampled_mono_s16_before_close(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx;
    /* 48 kHz mono S16 20 ms block -> 24 kHz stereo F32 (~480 stereo pairs).
     * First 768 samples (+16384 -> ~+0.5f) fill the first 3 full 128-pair VITA
     * packets; final 192 samples (-16384 -> ~-0.5f) occupy the 4th partial
     * final packet, proving both stereo integrity and partial-tail delivery. */
    int16_t pcm[960];
    size_t written = 0;
    struct rig_stream_stats stats;
    int i;
    int rc;

    for (i = 0; i < 768; i++)
    {
        pcm[i] = 16384;
    }
    for (i = 768; i < 960; i++)
    {
        pcm[i] = -16384;
    }

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000002");

    rig = open_on_mock(&m);
    tx = open_stream(rig, RIG_STREAM_TYPE_AUDIO_TX, 48000, 1,
                     RIG_STREAM_FORMAT_PCM_S16);
    TEST_ASSERT(tx != NULL);

    smartsdr_mock_capture_tx(&m);
    rc = rig_stream_write(rig, tx, pcm, sizeof(pcm), &written, 1000, NULL);
    TEST_ASSERT(rc == RIG_OK && written == sizeof(pcm));

    rc = rig_stream_drain(rig, tx, 2000);
    TEST_CHECK(rc == RIG_OK);
    TEST_CHECK(rig_stream_get_stats(rig, tx, &stats) == RIG_OK);
    TEST_CHECK(stats.underruns == 0);

    rig_stream_close(rig, tx);

    /* Wait for loopback UDP recv of all 4 packets including the negative tail. */
    for (i = 0; i < 200 && smartsdr_mock_tx_near_neg_mark(&m) < 140; i++)
    {
        usleep(5 * 1000);
    }
    TEST_CHECK(smartsdr_mock_tx_count(&m) >= 4 && smartsdr_mock_tx_count(&m) <= 5);
    TEST_MSG("expected 4-5 TX VITA packets for 480 resampled pairs, got %d",
             smartsdr_mock_tx_count(&m));
    TEST_CHECK(smartsdr_mock_tx_near_mark(&m) >= 650
               && smartsdr_mock_tx_near_mark(&m) <= 780);
    TEST_MSG("expected 650..780 positive resampled ~+0.5f floats, got %d",
             smartsdr_mock_tx_near_mark(&m));
    TEST_CHECK(smartsdr_mock_tx_near_neg_mark(&m) >= 140
               && smartsdr_mock_tx_near_neg_mark(&m) <= 200);
    TEST_MSG("expected 140..200 negative partial-tail ~-0.5f floats, got %d",
             smartsdr_mock_tx_near_neg_mark(&m));
    TEST_CHECK(smartsdr_mock_tx_nonfinite(&m) == 0);
    TEST_MSG("expected 0 nonfinite TX samples, got %d",
             smartsdr_mock_tx_nonfinite(&m));
    TEST_CHECK(smartsdr_mock_tx_stereo_mismatch(&m) == 0);
    TEST_MSG("expected 0 stereo L/R mismatches, got %d",
             smartsdr_mock_tx_stereo_mismatch(&m));
    TEST_CHECK(smartsdr_mock_tx_bad_header(&m) == 0);

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}
#endif


static void test_tx_drain_waits_for_zero_length_eob_unkey(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx;
    float samples[128 * 2];
    size_t written = 0;
    struct rig_stream_write_info sob = {0};
    struct rig_stream_write_info eob = {0};
    int i;
    int rc;

    for (i = 0; i < (int)(sizeof(samples) / sizeof(samples[0])); i++)
    {
        samples[i] = SMARTSDR_MOCK_TX_MARK;
    }

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000002");

    rig = init_on_mock_model(&m, RIG_MODEL_SMARTSDR);
    rig_set_conf(rig, rig_token_lookup(rig, "timeout"), "2000");
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    tx = open_stream(rig, RIG_STREAM_TYPE_AUDIO_TX, AUDIO_RATE, 2,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(tx != NULL);

    sob.flags = RIG_STREAM_TIME_FLAG_SOB;
    rc = rig_stream_write(rig, tx, samples, sizeof(samples), &written, 1000, &sob);
    TEST_ASSERT(rc == RIG_OK && written == sizeof(samples));

    /* Drain the audio first, then hold the reply to xmit 0 and queue a
     * zero-length EOB on an empty ring so any pop-vs-pending gap lets drain
     * return prematurely while xmit 0 is still in flight. */
    TEST_CHECK(rig_stream_drain(rig, tx, 2000) == RIG_OK);
    TEST_CHECK(smartsdr_mock_wait_for(&m, "xmit 1", 1, 1000) == 1);

    smartsdr_mock_hold(&m, "xmit 0");
    eob.flags = RIG_STREAM_TIME_FLAG_EOB;
    rc = rig_stream_write(rig, tx, samples, 0, &written, 1000, &eob);
    TEST_ASSERT(rc == RIG_OK);

    /* Checkpoint 1: prove xmit 0 has actually arrived at the mock and its
     * reply is held. Drain must remain pending (-RIG_ETIMEOUT). */
    TEST_ASSERT(smartsdr_mock_wait_held(&m, 2000));
    TEST_CHECK(stream_drain_passive(rig, tx, 0) == -RIG_ETIMEOUT);
    TEST_CHECK(rig_stream_drain(rig, tx, 30) == -RIG_ETIMEOUT);
    TEST_MSG("drain returned early while xmit 0 reply was held");

    /* Checkpoint 2: release xmit 0 reply and verify drain completes cleanly. */
    smartsdr_mock_release(&m);
    TEST_CHECK(rig_stream_drain(rig, tx, 2000) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "xmit 0"));

    rig_stream_close(rig, tx);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_tx_burst_stops_on_key_refusal(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx;
    struct rig_stream_write_info info = {0};
    float samples[PKT_FLOATS];
    size_t written;

    for (int i = 0; i < PKT_FLOATS; i++)
    {
        samples[i] = SMARTSDR_MOCK_TX_MARK;
    }

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    tx = open_tx_on_mock(&m, &rig);
    TEST_ASSERT(tx != NULL);

    info.flags = RIG_STREAM_TIME_FLAG_SOB | RIG_STREAM_TIME_FLAG_EOB;
    smartsdr_mock_fail(&m, "xmit 1", "50000001");
    TEST_ASSERT(rig_stream_write(rig, tx, samples, sizeof(samples), &written,
                                 1000, &info) == RIG_OK);
    TEST_CHECK(written == sizeof(samples));
    TEST_CHECK(rig_stream_drain(rig, tx, 2000) == -RIG_EIO);
    TEST_CHECK(smartsdr_mock_saw(&m, "xmit 1"));

    smartsdr_mock_fail(&m, NULL, NULL);
    TEST_CHECK(rig_stream_drain(rig, tx, 0) == -RIG_EIO);
    TEST_CHECK(rig_stream_close(rig, tx) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit 0"));
    TEST_CHECK(smartsdr_mock_tx_marked(&m) == 0);

    tx = open_stream(rig, RIG_STREAM_TYPE_AUDIO_TX, AUDIO_RATE, 2,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(tx != NULL);
    TEST_ASSERT(rig_stream_write(rig, tx, samples, sizeof(samples), &written,
                                 1000, &info) == RIG_OK);
    TEST_CHECK(rig_stream_drain(rig, tx, 2000) == RIG_OK);
    TEST_CHECK(rig_stream_close(rig, tx) == RIG_OK);
    TEST_CHECK(smartsdr_mock_count(&m, "xmit 1") == 2);
    TEST_CHECK(smartsdr_mock_count(&m, "xmit 0") == 1);
    TEST_CHECK(smartsdr_mock_tx_marked(&m) == PKT_FLOATS);
    close_tx_on_mock(rig, NULL, &m);
}


static void test_tx_drain_fails_on_eob_unkey_refusal_and_close_retries(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx;
    float samples[128 * 2];
    size_t written = 0;
    struct rig_stream_write_info sob = {0};
    struct rig_stream_write_info eob = {0};
    int i;
    int rc;

    for (i = 0; i < (int)(sizeof(samples) / sizeof(samples[0])); i++)
    {
        samples[i] = SMARTSDR_MOCK_TX_MARK;
    }

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000002");

    rig = init_on_mock_model(&m, RIG_MODEL_SMARTSDR);
    rig_set_conf(rig, rig_token_lookup(rig, "timeout"), "2000");
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    tx = open_stream(rig, RIG_STREAM_TYPE_AUDIO_TX, AUDIO_RATE, 2,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(tx != NULL);

    sob.flags = RIG_STREAM_TIME_FLAG_SOB;
    rc = rig_stream_write(rig, tx, samples, sizeof(samples), &written, 1000, &sob);
    TEST_ASSERT(rc == RIG_OK && written == sizeof(samples));
    TEST_CHECK(rig_stream_drain(rig, tx, 2000) == RIG_OK);
    TEST_CHECK(smartsdr_mock_wait_for(&m, "xmit 1", 1, 1000) == 1);

    /* Radio refuses the EOB unkey command: drain must fail rather than report
     * success, and close must retain keyed state and retry xmit 0. */
    smartsdr_mock_fail(&m, "xmit 0", "50000001");
    eob.flags = RIG_STREAM_TIME_FLAG_EOB;
    rc = rig_stream_write(rig, tx, samples, 0, &written, 1000, &eob);
    TEST_ASSERT(rc == RIG_OK);

    rc = rig_stream_drain(rig, tx, 2000);
    TEST_CHECK(rc == -RIG_EIO);
    TEST_MSG("expected -RIG_EIO on refused EOB unkey, got %d (%s)",
             rc, rigerror(rc));
    TEST_CHECK(smartsdr_mock_count(&m, "xmit 0") == 1);

    smartsdr_mock_fail(&m, NULL, NULL);
    TEST_CHECK(rig_stream_close(rig, tx) == RIG_OK);
    TEST_CHECK(smartsdr_mock_count(&m, "xmit 0") == 2);
    TEST_MSG("expected close to retry xmit 0 after EOB refusal, saw %d",
             smartsdr_mock_count(&m, "xmit 0"));

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_tx_drain_reports_sendto_failure_and_marks_failed(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx;
    struct smartsdr_priv_data *priv;
    float samples[128 * 2];
    size_t written = 0;
    struct rig_stream_stats stats;
    int i;
    int rc;

    for (i = 0; i < (int)(sizeof(samples) / sizeof(samples[0])); i++)
    {
        samples[i] = SMARTSDR_MOCK_TX_MARK;
    }

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000002");

    rig = init_on_mock_model(&m, RIG_MODEL_SMARTSDR);
    rig_set_conf(rig, rig_token_lookup(rig, "timeout"), "2000");
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    tx = open_stream(rig, RIG_STREAM_TYPE_AUDIO_TX, AUDIO_RATE, 2,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(tx != NULL);

    priv = (struct smartsdr_priv_data *)
           ((struct rig_state *)rig_data_pointer(rig, RIG_PTRX_STATE))->priv;

    /* Fail sendto without closing the dispatcher's socket. Winsock accepts
     * port zero, while Darwin can ignore a mismatched address family. */
    pthread_mutex_lock(&priv->stream_session_mutex);
#ifdef _WIN32
    priv->radio_udp_addr.sin_family = AF_INET6;
#else
    priv->radio_udp_addr.sin_port = 0;
#endif
    pthread_mutex_unlock(&priv->stream_session_mutex);

    rc = rig_stream_write(rig, tx, samples, sizeof(samples), &written, 1000, NULL);
    TEST_CHECK(rc == RIG_OK || rc == -RIG_EIO);

    rc = rig_stream_drain(rig, tx, 2000);
    TEST_CHECK(rc == -RIG_EIO);
    TEST_MSG("expected -RIG_EIO on sendto failure, got %d (%s)", rc, rigerror(rc));

    TEST_CHECK(rig_stream_get_stats(rig, tx, &stats) == RIG_OK);
    TEST_CHECK(stats.fail_reason == RIG_COMM_REASON_SOCKET_ERROR);

    rig_stream_close(rig, tx);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_tx_cancel_stops_worker_without_silence_flood(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx;
    struct smartsdr_stream_state *ss;
    float prime[128 * 2];
    size_t written = 0;
    int exited = 0;
    int after;
    int i;

    for (i = 0; i < (int)(sizeof(prime) / sizeof(prime[0])); i++)
    {
        prime[i] = SMARTSDR_MOCK_TX_MARK;
    }

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000002");

    rig = init_on_mock_model(&m, RIG_MODEL_SMARTSDR);
    rig_set_conf(rig, rig_token_lookup(rig, "timeout"), "2000");
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    tx = open_stream(rig, RIG_STREAM_TYPE_AUDIO_TX, AUDIO_RATE, 2,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(tx != NULL);
    TEST_CHECK(tx->cancel != NULL);
    ss = (struct smartsdr_stream_state *)tx->backend_priv;
    TEST_ASSERT(ss != NULL);

    /* Prime the TX worker and wait for the mock to receive that frame so the
     * worker is settled in its wait loop before cancellation begins. */
    TEST_ASSERT(rig_stream_write(rig, tx, prime, sizeof(prime), &written, 1000, NULL) == RIG_OK);
    TEST_ASSERT(rig_stream_drain(rig, tx, 2000) == RIG_OK);
    for (i = 0; i < 200 && smartsdr_mock_tx_marked(&m) < 256; i++)
    {
        usleep(5 * 1000);
    }
    TEST_ASSERT(smartsdr_mock_tx_marked(&m) == 256);

    smartsdr_mock_capture_tx(&m);

    /* Simulate stream_teardown() marking the ring closing before calling
     * smartsdr_stream_close(). Without stream->cancel / rb->closing check,
     * smartsdr_tx_thread never exits and spins sending silence packets. */
    pthread_mutex_lock(&tx->ringbuf.lock);
    tx->ringbuf.closing = 1;
    if (tx->cancel)
    {
        tx->cancel(tx);
    }
    pthread_cond_broadcast(&tx->ringbuf.data_available);
    pthread_mutex_unlock(&tx->ringbuf.lock);

    /* Drain must immediately report -RIG_ENAVAIL once closing/cancelled. */
    TEST_CHECK(rig_stream_drain(rig, tx, 500) == -RIG_ENAVAIL);

    /* Wait for the observable worker exit checkpoint rather than an arbitrary
     * sleep: once tx_thread_exited is set, no more packets can be submitted. */
    for (i = 0; i < 400; i++)
    {
        pthread_mutex_lock(&tx->ringbuf.lock);
        exited = ss->tx_thread_exited;
        pthread_mutex_unlock(&tx->ringbuf.lock);
        if (exited)
        {
            break;
        }
        usleep(5 * 1000);
    }
    TEST_CHECK(exited);
    TEST_MSG("TX worker did not observe cancellation and exit");

    /* Closing joins the exited worker and sends stream remove over TCP; the
     * mock drains all queued loopback UDP datagrams before handling TCP, so
     * every packet submitted before exit is accounted for once close returns. */
    TEST_CHECK(rig_stream_close(rig, tx) == RIG_OK);
    after = smartsdr_mock_tx_count(&m);
    TEST_CHECK(after <= 1);
    TEST_MSG("closing ring flooded %d silence packets", after);

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_tx_cancel_while_waiting_on_session_mutex_drops_packet(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx;
    struct smartsdr_priv_data *priv;
    struct smartsdr_stream_state *ss;
    float samples[128 * 2];
    size_t written = 0;
    int in_flight = 0;
    int exited = 0;
    int i;

    for (i = 0; i < (int)(sizeof(samples) / sizeof(samples[0])); i++)
    {
        samples[i] = SMARTSDR_MOCK_TX_MARK;
    }

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000002");

    rig = init_on_mock_model(&m, RIG_MODEL_SMARTSDR);
    rig_set_conf(rig, rig_token_lookup(rig, "timeout"), "2000");
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    tx = open_stream(rig, RIG_STREAM_TYPE_AUDIO_TX, AUDIO_RATE, 2,
                     RIG_STREAM_FORMAT_PCM_F32);
    TEST_ASSERT(tx != NULL);
    priv = (struct smartsdr_priv_data *)
           ((struct rig_state *)rig_data_pointer(rig, RIG_PTRX_STATE))->priv;
    ss = (struct smartsdr_stream_state *)tx->backend_priv;
    TEST_ASSERT(ss != NULL);

    /* Prime and drain one frame first, then pause TX so the 100 ms silence
     * timer cannot fire while stream_session_mutex is held. */
    TEST_ASSERT(rig_stream_write(rig, tx, samples, sizeof(samples), &written, 1000, NULL) == RIG_OK);
    TEST_ASSERT(rig_stream_drain(rig, tx, 2000) == RIG_OK);
    TEST_ASSERT(rig_stream_pause(rig, tx) == RIG_OK);
    for (i = 0; i < 200 && smartsdr_mock_tx_marked(&m) < 256; i++)
    {
        usleep(5 * 1000);
    }
    TEST_ASSERT(smartsdr_mock_tx_marked(&m) == 256);

    smartsdr_mock_capture_tx(&m);

    /* Hold stream_session_mutex (simulating an in-flight control operation),
     * enqueue one frame while paused, then resume so the worker immediately
     * claims the frame and blocks on stream_session_mutex. Always release the
     * mutex before any TEST_ASSERT/TEST_CHECK. */
    {
        int write_rc;
        int resume_rc;

        pthread_mutex_lock(&priv->stream_session_mutex);
        write_rc = rig_stream_write(rig, tx, samples, sizeof(samples), &written,
                                    1000, NULL);
        resume_rc = rig_stream_resume(rig, tx);
        if (write_rc == RIG_OK && resume_rc == RIG_OK)
        {
            for (i = 0; i < 400; i++)
            {
                pthread_mutex_lock(&tx->ringbuf.lock);
                in_flight = (tx->ringbuf.count == 0
                             && ss->tx_dispatch_status == -RIG_ETIMEOUT);
                pthread_mutex_unlock(&tx->ringbuf.lock);
                if (in_flight)
                {
                    break;
                }
                usleep(5 * 1000);
            }
            if (in_flight)
            {
                /* Give the worker a brief moment to pass its pre-lock check and
                 * block on stream_session_mutex before we cancel. */
                usleep(20 * 1000);
                pthread_mutex_lock(&tx->ringbuf.lock);
                tx->ringbuf.closing = 1;
                if (tx->cancel)
                {
                    tx->cancel(tx);
                }
                pthread_cond_broadcast(&tx->ringbuf.data_available);
                pthread_mutex_unlock(&tx->ringbuf.lock);
            }
        }
        pthread_mutex_unlock(&priv->stream_session_mutex);

        TEST_ASSERT(write_rc == RIG_OK);
        TEST_ASSERT(resume_rc == RIG_OK);
        TEST_ASSERT(in_flight);
    }

    for (i = 0; i < 400; i++)
    {
        pthread_mutex_lock(&tx->ringbuf.lock);
        exited = ss->tx_thread_exited;
        pthread_mutex_unlock(&tx->ringbuf.lock);
        if (exited)
        {
            break;
        }
        usleep(5 * 1000);
    }
    TEST_CHECK(exited);
    TEST_CHECK(rig_stream_close(rig, tx) == RIG_OK);
    TEST_CHECK(smartsdr_mock_tx_count(&m) == 0);
    TEST_CHECK(smartsdr_mock_tx_marked(&m) == 256);
    TEST_MSG("cancelled packet was sent after stream_session_mutex released (count=%d marked=%d)",
             smartsdr_mock_tx_count(&m), smartsdr_mock_tx_marked(&m));

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


TEST_LIST =
{
    { "iq_samples_are_little_endian_and_normalised", test_iq_samples_are_little_endian_and_normalised },
    { "clients_register_distinct_udp_ports", test_clients_register_distinct_udp_ports },
    { "audio_samples_reach_the_reader",     test_audio_samples_reach_the_reader },
    { "a_skipped_counter_is_a_sized_gap",   test_a_skipped_counter_is_a_sized_gap },
    { "losing_exactly_sixteen_cannot_be_seen", test_losing_exactly_sixteen_cannot_be_seen },
    { "two_streams_both_receive",           test_two_streams_both_receive },
    { "transmit_loses_nothing_at_real_time", test_transmit_loses_nothing_at_real_time },
    { "tx_open_rolls_back_refused_dax_source", test_tx_open_rolls_back_refused_dax_source },
    { "burst_unkeys_after_its_last_sample",  test_burst_unkeys_after_its_last_sample },
    { "cancelled_timed_burst_never_keys",    test_cancelled_timed_burst_never_keys },
    { "timed_burst_keys_at_its_start",       test_timed_burst_keys_at_its_start },
    { "timed_burst_is_prepared_before_its_start", test_timed_burst_is_prepared_before_its_start },
    { "back_to_back_bursts_split_over_writes", test_back_to_back_bursts_split_over_writes },
    { "closing_mid_burst_unkeys",            test_closing_mid_burst_unkeys },
    { "meters_resolve_and_scale",           test_meters_resolve_and_scale },
    { "a_split_fft_frame_reassembles",      test_a_split_fft_frame_reassembles },
    { "caps_declare_only_the_wire_formats", test_caps_declare_only_the_wire_formats },
    { "a_native_request_reports_no_conversion", test_a_native_request_reports_no_conversion },
    { "a_converted_request_still_delivers_samples", test_a_converted_request_still_delivers_samples },
    { "a_mono_request_maps_channels",       test_a_mono_request_maps_channels },
    { "streams_can_be_cycled_from_two_threads", test_streams_can_be_cycled_from_two_threads },
    { "hardware_time_names_its_source",     test_hardware_time_names_its_source },
    { "iq_open_and_retune_recenter_existing_pan", test_iq_open_and_retune_recenter_existing_pan },
    { "iq_created_pan_recenters_on_retune_and_handles_refusal", test_iq_created_pan_recenters_on_retune_and_handles_refusal },
    { "iq_open_recenters_even_when_dial_within_inherited_pan_reach", test_iq_open_recenters_even_when_dial_within_inherited_pan_reach },
    { "iq_receive_iq_model_startup_probe_and_first_real_tune_centers_pan", test_iq_receive_iq_model_startup_probe_and_first_real_tune_centers_pan },
    { "iq_receive_iq_pre_open_tune_keeps_subsequent_in_range_retune_stable", test_iq_receive_iq_pre_open_tune_keeps_subsequent_in_range_retune_stable },
    { "iq_open_with_unknown_pan_center_and_initial_refusal_retries", test_iq_open_with_unknown_pan_center_and_initial_refusal_retries },
    { "iq_center_set_replace_hold_release_and_refusal", test_iq_center_set_replace_hold_release_and_refusal },
    { "iq_center_pre_open_reopen_created_pan_and_reconnect", test_iq_center_pre_open_reopen_created_pan_and_reconnect },
    { "iq_center_applies_even_when_slice_freq_unknown", test_iq_center_applies_even_when_slice_freq_unknown },
    { "iq_center_ignores_previous_owners_pan_after_slice_loss", test_iq_center_ignores_previous_owners_pan_after_slice_loss },
    { "tx_passive_drain_preserves_partial_frame", test_tx_passive_drain_preserves_partial_frame },
    { "tx_drain_delivers_partial_final_frame_before_immediate_close", test_tx_drain_delivers_partial_final_frame_before_immediate_close },
    { "tx_drain_exact_frame_and_polling_partial_before_close", test_tx_drain_exact_frame_and_polling_partial_before_close },
    { "tx_drain_waits_for_zero_length_eob_unkey", test_tx_drain_waits_for_zero_length_eob_unkey },
    { "tx_burst_stops_on_key_refusal", test_tx_burst_stops_on_key_refusal },
    { "tx_drain_fails_on_eob_unkey_refusal_and_close_retries", test_tx_drain_fails_on_eob_unkey_refusal_and_close_retries },
    { "tx_drain_reports_sendto_failure_and_marks_failed", test_tx_drain_reports_sendto_failure_and_marks_failed },
    { "tx_cancel_stops_worker_without_silence_flood", test_tx_cancel_stops_worker_without_silence_flood },
    { "tx_cancel_while_waiting_on_session_mutex_drops_packet", test_tx_cancel_while_waiting_on_session_mutex_drops_packet },
#ifdef HAVE_SAMPLERATE
    { "tx_drain_delivers_resampled_mono_s16_before_close", test_tx_drain_delivers_resampled_mono_s16_before_close },
    { "resampled_rx_anchors_scale_once",    test_resampled_rx_anchors_scale_once },
#endif
    { NULL, NULL }
};
