/*
 *  Hamlib Icom network session tests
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

/* Integration test for the Icom network session against an in-process mock */
/* server over UDP loopback: full handshake + a CI-V command round-trip. */

#ifdef HAVE_CONFIG_H
#include "hamlib/config.h"
#endif

#include "acutest.h"
#include "network_session.h"
#include "network_seqbuf.h"
#include "network_proto.h"
#include "network_utils.h"

#include <errno.h>
#include <signal.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
#include <pthread.h>
#include <time.h>

#include "hamlib/rig.h"

#include "icom_network_mock.h"



void test_session_handshake_and_civ_roundtrip(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    uint8_t rx[256];
    int n;

    mock_start(&mock);

    memset(&config, 0, sizeof(config));
    strcpy(config.host, "127.0.0.1");
    config.control_port = mock.ctrl_port;
    strcpy(config.username, "user");
    strcpy(config.password, "pass");
    strcpy(config.client_name, "hamlib");
    strcpy(config.radio_name, "IC-7610");
    config.rx_codec = ICOM_NETWORK_CODEC_LPCM16;
    config.sample_rate = 48000;

    s = icom_network_session_alloc(&config);
    TEST_CHECK(s != NULL);

    TEST_CHECK(icom_network_session_connect(s) == RIG_OK);

    /* CI-V command -> response round-trip through the session seam */
    TEST_CHECK(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd));

    n = icom_network_civ_recv(s, rx, sizeof(rx), 1000);
    TEST_CHECK(n == (int)sizeof(mock_freq_resp));

    if (n == (int)sizeof(mock_freq_resp))
    {
        TEST_CHECK(memcmp(rx, mock_freq_resp, n) == 0);
    }

    icom_network_session_free(s);
    mock_stop(&mock);
    TEST_CHECK(mock.saw_civ_cmd == 1);
}


void test_session_stale_frame_drain(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    uint8_t rx[256];
    int n;

    mock_start(&mock);
    mock.stale_nak = 1;   /* flush a stale NAK at CI-V stream-open */

    memset(&config, 0, sizeof(config));
    strcpy(config.host, "127.0.0.1");
    config.control_port = mock.ctrl_port;
    strcpy(config.username, "user");
    strcpy(config.password, "pass");
    strcpy(config.client_name, "hamlib");
    strcpy(config.radio_name, "IC-7610");
    config.rx_codec = ICOM_NETWORK_CODEC_LPCM16;
    config.sample_rate = 48000;

    s = icom_network_session_alloc(&config);
    TEST_CHECK(s != NULL);
    TEST_CHECK(icom_network_session_connect(s) == RIG_OK);

    /* the stale NAK must never surface as a command response: the first
     * round-trip after connect returns the real answer */
    TEST_CHECK(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd));

    n = icom_network_civ_recv(s, rx, sizeof(rx), 1000);
    TEST_CHECK(n == (int)sizeof(mock_freq_resp));
    TEST_MSG("first frame length=%d first bytes=%02x %02x %02x %02x %02x", n,
             n > 0 ? rx[0] : 0, n > 1 ? rx[1] : 0, n > 2 ? rx[2] : 0,
             n > 3 ? rx[3] : 0, n > 4 ? rx[4] : 0);

    if (n == (int)sizeof(mock_freq_resp))
    {
        TEST_CHECK(memcmp(rx, mock_freq_resp, n) == 0);
    }

    icom_network_session_free(s);
    mock_stop(&mock);
}


/* test router: classify spectrum (cmd 0x27) frames as async and count them */
static volatile int test_async_count;

static int test_async_router(void *ctx, const unsigned char *frame,
                             size_t length)
{
    (void)ctx;

    if (length >= 6 && frame[4] == 0x27)
    {
        test_async_count++;
        return 1; /* consumed */
    }

    return 0; /* let the session queue it as a response */
}

void test_session_async_routing(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    uint8_t rx[256];
    int n;

    test_async_count = 0;
    mock_start(&mock);
    mock.send_spectrum = 1; /* emit a spectrum frame before each response */

    memset(&config, 0, sizeof(config));
    strcpy(config.host, "127.0.0.1");
    config.control_port = mock.ctrl_port;
    strcpy(config.username, "user");
    strcpy(config.password, "pass");
    strcpy(config.radio_name, "IC-7610");
    config.rx_codec = ICOM_NETWORK_CODEC_LPCM16;
    config.sample_rate = 48000;

    s = icom_network_session_alloc(&config);
    TEST_CHECK(s != NULL);
    icom_network_session_set_async_cb(s, test_async_router, NULL);

    TEST_CHECK(icom_network_session_connect(s) == RIG_OK);
    TEST_CHECK(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd));

    /* civ_recv must return the command response, NOT the spectrum frame */
    n = icom_network_civ_recv(s, rx, sizeof(rx), 1000);
    TEST_CHECK(n == (int)sizeof(mock_freq_resp));

    if (n == (int)sizeof(mock_freq_resp))
    {
        TEST_CHECK(memcmp(rx, mock_freq_resp, n) == 0);
    }

    /* the spectrum frame was routed to the async callback, not queued */
    TEST_CHECK(test_async_count >= 1);

    icom_network_session_free(s);
    mock_stop(&mock);
}


void test_session_audio_rx(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t rx[2048];
    int n;

    mock_start(&mock);

    memset(&config, 0, sizeof(config));
    strcpy(config.host, "127.0.0.1");
    config.control_port = mock.ctrl_port;
    strcpy(config.username, "user");
    strcpy(config.password, "pass");
    strcpy(config.radio_name, "IC-7610");
    config.rx_codec = ICOM_NETWORK_CODEC_LPCM16;
    config.sample_rate = 48000;

    s = icom_network_session_alloc(&config);
    TEST_CHECK(s != NULL);
    TEST_CHECK(icom_network_session_connect(s) == RIG_OK);

    /* start audio: the mock emits one audio payload on stream-open */
    TEST_CHECK(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_RX, NULL)
               == RIG_OK);

    n = icom_network_audio_recv(s, icom_network_session_generation(s), rx,
                                sizeof(rx), 1000, NULL);
    TEST_CHECK(n == (int)sizeof(mock_audio));

    if (n == (int)sizeof(mock_audio))
    {
        TEST_CHECK(memcmp(rx, mock_audio, n) == 0);
    }

    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_RX,
                            icom_network_session_generation(s));
    icom_network_session_free(s);
    mock_stop(&mock);
}


/* Shared config for the capability tests: name-based selection (the default),
 * 48 kHz, TX path requested. */
static void capability_config(struct icom_network_session_config *config,
                              const struct mock_server *mock,
                              const char *radio_name)
{
    memset(config, 0, sizeof(*config));
    strcpy(config->host, "127.0.0.1");
    config->control_port = mock->ctrl_port;
    strcpy(config->username, "user");
    strcpy(config->password, "pass");
    strcpy(config->client_name, "hamlib");
    strcpy(config->radio_name, radio_name);
    config->radio_index = -1;
    config->rx_codec = ICOM_NETWORK_CODEC_LPCM16;
    config->tx_codec = ICOM_NETWORK_CODEC_LPCM16;
    config->sample_rate = 48000;
    config->tx_enable = 1;
}

static void mock_add_radio(struct mock_server *m, const char *name, uint8_t civ,
                           uint16_t rx_rate, uint16_t tx_rate)
{
    int i = m->radio_count++;

    TEST_ASSERT(i < (int)(sizeof(m->radios) / sizeof(m->radios[0])));
    m->radios[i].name = name;
    m->radios[i].civ = civ;
    m->radios[i].rx_rate = rx_rate;
    m->radios[i].tx_rate = tx_rate;
}

/* The name sent on connect is the one the server reported, not the model name
 * the backend was configured with. */
void test_session_capability_name_is_echoed(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;

    mock_start(&mock);
    mock.radios[0].name = "IC-7610  ";   /* server pads the fixed-width field */

    capability_config(&config, &mock, "IC-7610");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);

    TEST_CHECK(icom_network_session_connect(s) == RIG_OK);
    TEST_ASSERT(mock.saw_connection_info);
    TEST_CHECK(strcmp((const char *)mock.connection_info + 0x40, "IC-7610") == 0);
    TEST_MSG("name sent = '%s'", (const char *)mock.connection_info + 0x40);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* With several radios advertised, the name picks one and its identity block is
 * echoed verbatim. */
void test_session_capability_select_by_name(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;

    mock_start(&mock);
    mock_add_radio(&mock, "IC-9700", 0xa2, MOCK_ALL_RATES, MOCK_ALL_RATES);
    mock_add_radio(&mock, "IC-705", 0xa4, MOCK_ALL_RATES, MOCK_ALL_RATES);

    capability_config(&config, &mock, "IC-705");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);

    TEST_CHECK(icom_network_session_connect(s) == RIG_OK);
    TEST_ASSERT(mock.saw_connection_info);
    TEST_CHECK(strcmp((const char *)mock.connection_info + 0x40, "IC-705") == 0);
    /* the mock stamps the entry index into the last identity byte */
    TEST_CHECK(mock.connection_info[0x20 + 0x0f] == 2);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* An explicit index overrides name matching. */
void test_session_capability_select_by_index(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;

    mock_start(&mock);
    mock_add_radio(&mock, "IC-9700", 0xa2, MOCK_ALL_RATES, MOCK_ALL_RATES);

    capability_config(&config, &mock, "IC-7610");
    config.radio_index = 1;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);

    TEST_CHECK(icom_network_session_connect(s) == RIG_OK);
    TEST_ASSERT(mock.saw_connection_info);
    TEST_CHECK(strcmp((const char *)mock.connection_info + 0x40, "IC-9700") == 0);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* No advertised radio matches: the open fails rather than connecting to some
 * other radio. */
void test_session_capability_no_match(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;

    mock_start(&mock);

    capability_config(&config, &mock, "IC-9700");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);

    TEST_CHECK(icom_network_session_connect(s) == -RIG_ECONF);
    TEST_CHECK(mock.saw_connection_info == 0);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

void test_session_capability_index_out_of_range(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;

    mock_start(&mock);

    capability_config(&config, &mock, "IC-7610");
    config.radio_index = 3;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);

    TEST_CHECK(icom_network_session_connect(s) == -RIG_ECONF);
    TEST_CHECK(mock.saw_connection_info == 0);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* A rate the radio does not advertise fails at open, where the message can name
 * the rates it does support, rather than later in the audio path. */
void test_session_capability_rate_rejected(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;

    mock_start(&mock);
    mock.radios[0].rx_rate = ICOM_NETWORK_RATE_8000;
    mock.radios[0].tx_rate = ICOM_NETWORK_RATE_8000;

    capability_config(&config, &mock, "IC-7610");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);

    TEST_CHECK(icom_network_session_connect(s) == -RIG_ECONF);
    TEST_CHECK(mock.saw_connection_info == 0);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);

    /* the same radio at a rate it does advertise connects */
    mock_start(&mock);
    mock.radios[0].rx_rate = ICOM_NETWORK_RATE_8000;
    mock.radios[0].tx_rate = ICOM_NETWORK_RATE_8000;

    capability_config(&config, &mock, "IC-7610");
    config.sample_rate = 8000;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);

    TEST_CHECK(icom_network_session_connect(s) == RIG_OK);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* A radio advertising no TX rate (an RX-only model) still connects, but no TX
 * audio path is requested and none can be opened. */
void test_session_capability_tx_suppressed(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;

    mock_start(&mock);
    mock.radios[0].tx_rate = 0;

    capability_config(&config, &mock, "IC-7610");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);

    TEST_CHECK(icom_network_session_connect(s) == RIG_OK);
    TEST_CHECK(icom_network_session_tx_audio_available(s) == 0);
    TEST_ASSERT(mock.saw_connection_info);
    TEST_CHECK(mock.connection_info[0x70] == 1);   /* rx_enable */
    TEST_CHECK(mock.connection_info[0x71] == 0);   /* tx_enable suppressed */

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);

    /* and a TX-capable radio does reserve the path */
    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);

    TEST_CHECK(icom_network_session_connect(s) == RIG_OK);
    TEST_CHECK(icom_network_session_tx_audio_available(s) == 1);
    TEST_ASSERT(mock.saw_connection_info);
    TEST_CHECK(mock.connection_info[0x71] == 1);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* A loss burst wider than the replay window cannot be recovered packet by
 * packet. The tracker signals that, and the session must resynchronise instead
 * of asking for retransmits forever -- for a long time it signalled and nobody
 * listened. */
void test_session_sequence_resync(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    uint8_t rx[256];
    unsigned civ_resyncs = 0, audio_resyncs = 0;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    /* Establish the baseline: the tracker ignores the very first sequence it
     * sees, so a gap is only detectable from the second packet onwards. */
    TEST_ASSERT(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd));
    TEST_ASSERT(icom_network_civ_recv(s, rx, sizeof(rx), 1000) > 0);

    icom_network_session_resync_counts(s, &civ_resyncs, NULL);
    TEST_CHECK(civ_resyncs == 0);
    TEST_MSG("a clean link must not resync, got %u", civ_resyncs);

    /* jump further than ICOM_NETWORK_MISSING_FLUSH in one step */
    mock.civ_sequence_jump = ICOM_NETWORK_MISSING_FLUSH + 10;

    TEST_CHECK(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd));
    TEST_CHECK(icom_network_civ_recv(s, rx, sizeof(rx), 1000) > 0);

    icom_network_session_resync_counts(s, &civ_resyncs, &audio_resyncs);
    TEST_CHECK(civ_resyncs == 1);
    TEST_MSG("expected one CI-V resync, got %u", civ_resyncs);
    TEST_CHECK(audio_resyncs == 0);

    /* and the session keeps working afterwards -- the point of resyncing */
    TEST_CHECK(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd));
    TEST_CHECK(icom_network_civ_recv(s, rx, sizeof(rx), 1000) > 0);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* Minimal connected session against the mock, for the CI-V tests below. */
static struct icom_network_session *civ_session(struct mock_server *mock)
{
    struct icom_network_session_config config;
    struct icom_network_session *s;

    capability_config(&config, mock, "IC-7610");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    return s;
}

void test_session_civ_startup_replies_match_requests(void)
{
    static const struct
    {
        const char *name;
        uint8_t request[2];
        size_t request_length;
        uint8_t response[7];
        size_t response_length;
    } cases[] =
    {
        { "frequency", { 0x03 }, 1,
            { 0x03, 0x00, 0x60, 0x06, 0x14, 0x00 }, 6 },
        { "selected_frequency", { 0x25, 0x00 }, 2,
            { 0x25, 0x00, 0x00, 0x60, 0x06, 0x14, 0x00 }, 7 },
        { "unselected_frequency", { 0x25, 0x01 }, 2,
            { 0x25, 0x01, 0x00, 0x60, 0x06, 0x14, 0x00 }, 7 },
        { "dualwatch_off", { 0x07, 0xc2 }, 2,
            { 0x07, 0xc2, 0x00 }, 3 },
        { "main_selected", { 0x07, 0xd2 }, 2,
            { 0x07, 0xd2, 0x00 }, 3 },
        { "key_speed", { 0x14, 0x0c }, 2,
            { 0x14, 0x0c, 0x01, 0x28 }, 4 },
        { "unsupported_command", { 0x7f }, 1,
            { 0xfa }, 1 }
    };
    struct mock_server mock;
    mock_start(&mock);
    struct icom_network_session *s = civ_session(&mock);

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        TEST_CASE(cases[i].name);
        uint8_t request[8] = { 0xfe, 0xfe, 0x94, 0xe1 };
        uint8_t expected[12] = { 0xfe, 0xfe, 0xe1, 0x94 };
        uint8_t received[32];
        size_t request_length = cases[i].request_length + 5;
        size_t response_length = cases[i].response_length + 5;
        memcpy(request + 4, cases[i].request, cases[i].request_length);
        request[request_length - 1] = 0xfd;
        memcpy(expected + 4, cases[i].response, cases[i].response_length);
        expected[response_length - 1] = 0xfd;

        TEST_ASSERT(icom_network_civ_send(s, request, request_length)
                    == (int)request_length);
        int n = icom_network_civ_recv(s, received, sizeof(received), 1000);
        TEST_CHECK_(n == (int)response_length, "received %d bytes, expected %zu",
                    n, response_length);
        if (n == (int)response_length)
        {
            TEST_CHECK(memcmp(received, expected, response_length) == 0);
        }
    }

    icom_network_session_free(s);
    mock_stop(&mock);
}

/* A CI-V reply whose packet happens to be as long as a management packet is
 * still delivered: the CI-V socket classifies by structure, not length. */
void test_session_civ_reply_with_management_length(void)
{
    static const int totals[] = { 0x40, 0x50, 0x60, 0x80, 0x90, 0xa8 };
    struct mock_server mock;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x1a, 0x00, 0xfd };
    uint8_t rx[512];
    size_t i;

    mock_start(&mock);
    s = civ_session(&mock);

    for (i = 0; i < sizeof(totals) / sizeof(totals[0]); i++)
    {
        int want = totals[i] - ICOM_NETWORK_CIV_LEN;
        int n;

        mock.civ_reply_length = want;
        TEST_ASSERT(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd));
        n = icom_network_civ_recv(s, rx, sizeof(rx), 1000);
        TEST_CHECK_(n == want, "packet of 0x%x bytes: got %d-byte frame, expected %d",
                    (unsigned)totals[i], n, want);
    }

    icom_network_session_free(s);
    mock_stop(&mock);
}

/* The radio numbers its CI-V-socket idles in the same sequence as its frames.
 * Tracking only the frames saw a gap for every idle and kept asking the radio
 * to resend idles (and resynced whenever idles outnumbered the window). */
void test_session_civ_idles_not_requested(void)
{
    struct mock_server mock;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    uint8_t rx[256];
    unsigned civ_resyncs = 99;
    int i;

    mock_start(&mock);
    s = civ_session(&mock);

    /* several commands spread over idles, with more idles in between than the
     * resync threshold would allow */
    for (i = 0; i < 4; i++)
    {
        TEST_ASSERT(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd));
        TEST_CHECK(icom_network_civ_recv(s, rx, sizeof(rx), 1000) > 0);
        hl_usleep(i == 2 ? (ICOM_NETWORK_MISSING_FLUSH + 20) * 50 * 1000 : 300 * 1000);
    }

    icom_network_session_resync_counts(s, &civ_resyncs, NULL);
    TEST_CHECK_(mock.civ_retransmit_requests == 0,
                "%d retransmit requests on a clean link",
                mock.civ_retransmit_requests);
    TEST_CHECK_(civ_resyncs == 0, "%u resyncs on a clean link", civ_resyncs);

    icom_network_session_free(s);
    mock_stop(&mock);
}

/* A reply that arrives twice is delivered once; a repeated ACK or reply would
 * otherwise be taken as the answer to the next command. */
void test_session_civ_duplicate_dropped(void)
{
    struct mock_server mock;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    uint8_t rx[256];
    int n;

    mock_start(&mock);
    s = civ_session(&mock);

    mock.civ_duplicate_reply = 1;
    TEST_ASSERT(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd));
    TEST_CHECK(icom_network_civ_recv(s, rx, sizeof(rx), 1000)
               == (int)sizeof(mock_freq_resp));
    n = icom_network_civ_recv(s, rx, sizeof(rx), 300);
    TEST_CHECK_(n == -RIG_ETIMEOUT, "second copy delivered (%d)", n);

    icom_network_session_free(s);
    mock_stop(&mock);
}

/* A socket error the system would pass on as momentary, and one it would not.
 * The session must tell them apart, and the codes differ per platform. */
#ifdef __MINGW32__
#define TEST_TRANSIENT_SOCKET_ERROR WSAEWOULDBLOCK
#define TEST_HARD_SOCKET_ERROR      WSAECONNRESET
#else
#define TEST_TRANSIENT_SOCKET_ERROR EAGAIN
#define TEST_HARD_SOCKET_ERROR      ECONNREFUSED
#endif

struct pending_script
{
    struct icom_network_session *session;
    struct icom_network_audio_tx_token token;
    int64_t now;
    int errors[4], advances[4];
    int wait_writable[4];
    int64_t wait_until[4];
    int attempts, accepted, waits, cancel_wait, cancelled;
    unsigned char packet[1500];
    size_t length;
};

static int64_t pending_now(void *context)
{
    return ((struct pending_script *)context)->now;
}

static int pending_send(void *context, const unsigned char *packet,
        size_t length, int *error)
{
    struct pending_script *p = context;
    if (p->attempts == 0)
    {
        TEST_ASSERT(length <= sizeof(p->packet));
        memcpy(p->packet, packet, length);
        p->length = length;
    }
    else
    {
        TEST_CHECK(length == p->length);
        TEST_CHECK(memcmp(p->packet, packet, length) == 0);
    }
    *error = p->attempts < 4 ? p->errors[p->attempts] : 0;
    ++p->attempts;
    if (*error) { return -1; }
    ++p->accepted;
    return (int)length;
}

static void pending_wait(void *context, int writable, int64_t until_ms)
{
    struct pending_script *p = context;
    TEST_ASSERT(p->waits < 4);
    p->wait_writable[p->waits] = writable;
    p->wait_until[p->waits] = until_ms;
    p->now += p->advances[p->waits++];
    if (p->cancel_wait)
    {
        icom_network_audio_tx_cancel(p->session, p->token);
        p->cancelled = 1;
    }
}

static void test_session_pending_decisions(void)
{
#ifdef __MINGW32__
    const int exhausted = WSAENOBUFS;
    const int interrupted = WSAEINTR;
    const int interrupted_result = -RIG_EIO, interrupted_attempts = 1;
#else
    const int exhausted = ENOBUFS;
    const int interrupted = EINTR;
    const int interrupted_result = 16, interrupted_attempts = 2;
#endif
    struct pending_case
    {
        const char *name;
        int errors[4], advances[4];
        int deadline, extended, cancel, result, attempts, first_frame;
        int waits, writable[4], until[4];
    } cases[] = {
        {"before_expiry", {TEST_TRANSIENT_SOCKET_ERROR}, {4}, 5,0,0,16,2,480,1,{1},{5}},
        {"at_expiry", {TEST_TRANSIENT_SOCKET_ERROR}, {5}, 5,0,0,-RIG_ETIMEOUT,1,480,1,{1},{5}},
        {"after_expiry", {TEST_TRANSIENT_SOCKET_ERROR}, {6}, 5,0,0,-RIG_ETIMEOUT,1,480,1,{1},{5}},
        {"readiness_is_a_hint", {TEST_TRANSIENT_SOCKET_ERROR,TEST_TRANSIENT_SOCKET_ERROR}, {1,1}, 20,0,0,16,3,480,2,{1,0},{10,2}},
        {"readiness_keeps_original_deadline", {TEST_TRANSIENT_SOCKET_ERROR,TEST_TRANSIENT_SOCKET_ERROR,TEST_TRANSIENT_SOCKET_ERROR}, {3,1,6}, 20,0,0,-RIG_ETIMEOUT,3,480,3,{1,0,1},{10,4,10}},
        {"hard_error", {TEST_HARD_SOCKET_ERROR}, {0}, 20,0,0,-RIG_EIO,1,480,0,{0},{0}},
        {"cancel_before_admission", {0}, {0}, 20,0,1,-RIG_ENAVAIL,0,480,0,{0},{0}},
        {"cancel_after_readiness", {TEST_TRANSIENT_SOCKET_ERROR}, {1}, 20,0,2,-RIG_ENAVAIL,1,480,1,{1},{10}},
        {"local_cap_wins", {TEST_TRANSIENT_SOCKET_ERROR}, {10}, 100,0,0,-RIG_ETIMEOUT,1,480,1,{1},{10}},
        {"audio_deadline_progress", {TEST_TRANSIENT_SOCKET_ERROR}, {40}, 100,1,0,16,2,480,1,{1},{100}},
        {"audio_deadline_exhausted", {TEST_TRANSIENT_SOCKET_ERROR}, {40}, 40,1,0,-RIG_ETIMEOUT,1,480,1,{1},{40}},
        {"resource_exhaustion", {exhausted}, {1}, 20,0,0,16,2,480,1,{0},{1}},
        {"interruption", {interrupted}, {0}, 20,0,0,interrupted_result,interrupted_attempts,480,0,{0},{0}},
        {"first_admission_replay_expires", {0}, {0}, 40,0,0,16,1,0,0,{0},{0}}
    };
    struct mock_server mock;
    struct icom_network_session_config config;
    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.tx_enable = 1;
    struct icom_network_session *s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);
    unsigned generation;
    TEST_ASSERT(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_TX, &generation) == RIG_OK);
    unsigned char pcm[16];
    for (size_t i = 0; i < sizeof(pcm); ++i) { pcm[i] = (unsigned char)i; }
    uint16_t previous = 0;
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        struct pending_case *c = &cases[i];
        TEST_CASE(c->name);
        struct pending_script script = {.session = s, .now = 1000};
        memcpy(script.errors, c->errors, sizeof(script.errors));
        memcpy(script.advances, c->advances, sizeof(script.advances));
        TEST_ASSERT(icom_network_audio_tx_begin(s, generation, &script.token) == RIG_OK);
        struct icom_network_audio_tx_test_io io = {
            .context = &script, .now = pending_now, .send = pending_send, .wait = pending_wait
        };
        icom_network_session_test_tx_io(s, &io);
        struct icom_network_audio_pending packet, second;
        TEST_ASSERT(icom_network_audio_tx_prepare(s, script.token, pcm, sizeof(pcm),
            c->first_frame, 8, script.now + c->deadline, 0, &packet) == RIG_OK);
        TEST_CHECK(icom_network_audio_tx_prepare(s, script.token, pcm, sizeof(pcm),
            488, 8, script.now + c->deadline, 0, &second) == -RIG_ENAVAIL);
        uint16_t sequence = icom_network_get_le16(packet.packet + ICOM_NETWORK_OFF_SEQUENCE);
        if (i) { TEST_CHECK(sequence == (uint16_t)(previous + 1)); }
        previous = sequence;
        TEST_CHECK(icom_network_get_be16(packet.packet + ICOM_NETWORK_AUDIO_OFF_SEND_SEQ) == i);
        TEST_CHECK(memcmp(packet.packet + 0x18, pcm, sizeof(pcm)) == 0);
        TEST_CHECK(packet.first_frame == (uint64_t)c->first_frame && packet.frame_count == 8);
        icom_network_session_test_tx_replay(s, sequence);
        TEST_CHECK(script.attempts == 0);
        if (c->cancel == 1) { icom_network_audio_tx_cancel(s, script.token); }
        if (c->cancel == 2) { script.cancel_wait = 1; }
        int result = icom_network_audio_tx_send_until(s, &packet, c->extended);
        TEST_CHECK_(result == c->result, "result=%d expected=%d", result, c->result);
        TEST_CHECK_(script.attempts == c->attempts, "attempts=%d expected=%d", script.attempts, c->attempts);
        TEST_CHECK(script.waits == c->waits);
        for (int w = 0; w < script.waits; ++w)
        {
            TEST_CHECK(script.wait_writable[w] == c->writable[w]);
            TEST_CHECK(script.wait_until[w] == 1000 + c->until[w]);
        }
        if (result == 16)
        {
            TEST_CHECK(packet.accepted && packet.admission_attempt_ms == script.now);
            TEST_CHECK(icom_network_audio_tx_send(s, &packet) == 16);
            TEST_CHECK(script.attempts == c->attempts);
            icom_network_session_test_tx_replay(s, sequence);
            TEST_CHECK(script.attempts == c->attempts + (c->first_frame ? 1 : 0));
            script.now = packet.deadline_ms;
            int attempts = script.attempts;
            icom_network_session_test_tx_replay(s, sequence);
            TEST_CHECK(script.attempts == attempts);
        }
        else
        {
            int attempts = script.attempts;
            icom_network_session_test_tx_replay(s, sequence);
            TEST_CHECK(script.attempts == attempts);
        }
        icom_network_audio_tx_cancel(s, script.token);
        int attempts = script.attempts;
        icom_network_session_test_tx_replay(s, sequence);
        TEST_CHECK(script.attempts == attempts);
        icom_network_session_test_tx_io(s, NULL);
    }
    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_TX, generation);
    icom_network_session_free(s);
    mock_stop(&mock);
}

static void test_session_pending_legacy_drop_and_replacement(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.tx_enable = 1;
    struct icom_network_session *s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);
    unsigned generation;
    TEST_ASSERT(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_TX, &generation) == RIG_OK);
    struct pending_script script = {.session = s, .now = 1000,
        .errors = {TEST_TRANSIENT_SOCKET_ERROR}, .advances = {10}};
    TEST_ASSERT(icom_network_audio_tx_begin(s, generation, &script.token) == RIG_OK);
    struct icom_network_audio_tx_test_io io = {
        .context = &script, .now = pending_now, .send = pending_send, .wait = pending_wait
    };
    icom_network_session_test_tx_io(s, &io);
    unsigned char pcm[16] = {0};
    struct icom_network_audio_pending packet;
    TEST_CHECK(icom_network_audio_tx_prepare(s, script.token, pcm, sizeof(pcm),
               0,8,1100,1,&packet) == -RIG_EINVAL);
    TEST_ASSERT(icom_network_audio_tx_prepare(s, script.token, pcm, sizeof(pcm),
               0,8,0,1,&packet) == RIG_OK);
    TEST_CHECK(icom_network_audio_tx_send(s, &packet) == -RIG_ETIMEOUT);
    uint16_t sequence = icom_network_get_le16(packet.packet + ICOM_NETWORK_OFF_SEQUENCE);
    icom_network_session_test_tx_replay(s, sequence);
    TEST_CHECK(script.accepted == 1);
    struct icom_network_audio_tx_token old = script.token;
    icom_network_audio_tx_cancel(s, old);
    TEST_ASSERT(icom_network_audio_tx_begin(s, generation, &script.token) == RIG_OK);
    TEST_CHECK(script.token.serial != old.serial);
    icom_network_audio_tx_cancel(s, old);
    icom_network_session_test_tx_replay(s, sequence);
    TEST_CHECK(script.accepted == 1);
    TEST_CHECK(icom_network_audio_tx_prepare(s, old, pcm, sizeof(pcm),0,8,0,0,&packet) == -RIG_ENAVAIL);
    TEST_ASSERT(icom_network_audio_tx_prepare(s, script.token, pcm, sizeof(pcm),0,8,0,0,&packet) == RIG_OK);
    script.attempts = 0;
    memset(script.errors, 0, sizeof(script.errors));
    TEST_CHECK(icom_network_audio_tx_send(s, &packet) == 16);
    icom_network_audio_tx_cancel(s, script.token);
    icom_network_session_test_tx_io(s, NULL);
    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_TX, generation);
    icom_network_session_free(s);
    mock_stop(&mock);
}

struct pending_native_wait
{
    struct icom_network_session *session;
    struct icom_network_audio_pending packet;
    pthread_mutex_t lock;
    pthread_cond_t condition;
    int waiting, release, result;
};

static void pending_native_hook(void *context)
{
    struct pending_native_wait *p = context;
    pthread_mutex_lock(&p->lock);
    p->waiting = 1;
    pthread_cond_broadcast(&p->condition);
    while (!p->release) { pthread_cond_wait(&p->condition, &p->lock); }
    pthread_mutex_unlock(&p->lock);
}

static void *pending_native_send(void *context)
{
    struct pending_native_wait *p = context;
    p->result = icom_network_audio_tx_send_until(p->session, &p->packet, 1);
    return NULL;
}

static void *pending_native_disconnect(void *context)
{
    struct pending_native_wait *p = context;
    icom_network_session_disconnect(p->session);
    return NULL;
}

static void test_session_pending_cancel_and_disconnect(void)
{
    for (int disconnect = 0; disconnect < 2; ++disconnect)
    {
        TEST_CASE_("disconnect_%d", disconnect);
        struct mock_server mock;
        struct icom_network_session_config config;
        mock_start(&mock);
        capability_config(&config, &mock, "IC-7610");
        config.tx_enable = 1;
        struct icom_network_session *s = icom_network_session_alloc(&config);
        TEST_ASSERT(s != NULL);
        TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);
        unsigned generation;
        TEST_ASSERT(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_TX, &generation) == RIG_OK);
        struct icom_network_audio_tx_token token, newer;
        TEST_ASSERT(icom_network_audio_tx_begin(s, generation, &token) == RIG_OK);
        unsigned char pcm[16] = {0};
        struct pending_native_wait wait = {.session = s};
        pthread_mutex_init(&wait.lock, NULL);
        pthread_cond_init(&wait.condition, NULL);
        TEST_ASSERT(icom_network_audio_tx_prepare(s, token, pcm, sizeof(pcm),
            480,8,icom_network_now_ms()+2000,0,&wait.packet) == RIG_OK);
        icom_network_session_test_fail_audio_sends(s, TEST_TRANSIENT_SOCKET_ERROR, 10000);
        icom_network_session_test_tx_wait_hook(s, pending_native_hook, &wait);
        pthread_t thread;
        TEST_ASSERT(pthread_create(&thread, NULL, pending_native_send, &wait) == 0);
        pthread_mutex_lock(&wait.lock);
        while (!wait.waiting) { pthread_cond_wait(&wait.condition, &wait.lock); }
        pthread_mutex_unlock(&wait.lock);
        pthread_t disconnect_thread;
        if (disconnect)
        {
            TEST_ASSERT(pthread_create(&disconnect_thread, NULL,
                        pending_native_disconnect, &wait) == 0);
        }
        else
        {
            /* Cancel does not require the transport lease held by the waiter. */
            icom_network_audio_tx_cancel(s, token);
            TEST_CHECK(icom_network_audio_tx_begin(s, generation, &newer) == -RIG_ENAVAIL);
        }
        pthread_mutex_lock(&wait.lock);
        wait.release = 1;
        pthread_cond_broadcast(&wait.condition);
        pthread_mutex_unlock(&wait.lock);
        pthread_join(thread, NULL);
        if (disconnect) { pthread_join(disconnect_thread, NULL); }
        TEST_CHECK(wait.result == -RIG_ENAVAIL);
        TEST_CHECK(mock.audio_tx_bytes == 0);
        icom_network_session_test_tx_wait_hook(s, NULL, NULL);
        icom_network_session_test_fail_audio_sends(s, 0, 0);
        if (!disconnect)
        {
            TEST_ASSERT(icom_network_audio_tx_begin(s, generation, &newer) == RIG_OK);
            TEST_ASSERT(icom_network_audio_tx_prepare(s, newer, pcm,sizeof(pcm),0,8,0,0,&wait.packet) == RIG_OK);
            TEST_CHECK(icom_network_audio_tx_send(s, &wait.packet) == 16);
            TEST_CHECK(icom_network_session_is_valid(s));
            icom_network_audio_tx_cancel(s, newer);
            icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_TX, generation);
        }
        else { TEST_CHECK(icom_network_audio_tx_begin(s, generation, &newer) == -RIG_ENAVAIL); }
        pthread_cond_destroy(&wait.condition);
        pthread_mutex_destroy(&wait.lock);
        icom_network_session_free(s);
        mock_stop(&mock);
    }
}

static void *pending_native_eligibility_wait(void *context)
{
    struct pending_native_wait *p = context;
    pthread_mutex_lock(&p->lock);
    p->waiting = 1;
    pthread_cond_signal(&p->condition);
    pthread_mutex_unlock(&p->lock);
    p->result = icom_network_audio_tx_wait(p->session, p->packet.token,
                                          icom_network_now_ms() + 2000);
    return NULL;
}

static void test_session_pending_cancel_without_wake(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.tx_enable = 1;
    struct icom_network_session *s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);
    unsigned generation;
    TEST_ASSERT(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_TX, &generation) == RIG_OK);
    struct pending_native_wait wait = {.session = s};
    TEST_ASSERT(icom_network_audio_tx_begin(s, generation, &wait.packet.token) == RIG_OK);
    pthread_mutex_init(&wait.lock, NULL);
    pthread_cond_init(&wait.condition, NULL);
    icom_network_session_test_tx_suppress_wake(s, 1);
    pthread_t thread;
    TEST_ASSERT(pthread_create(&thread, NULL, pending_native_eligibility_wait, &wait) == 0);
    pthread_mutex_lock(&wait.lock);
    while (!wait.waiting) { pthread_cond_wait(&wait.condition, &wait.lock); }
    pthread_mutex_unlock(&wait.lock);
    hl_usleep(50000);
    int64_t before = icom_network_now_ms();
    icom_network_audio_tx_cancel(s, wait.packet.token);
    pthread_join(thread, NULL);
    int64_t elapsed = icom_network_now_ms() - before;
    TEST_CHECK(wait.result == -RIG_ENAVAIL);
    TEST_CHECK_(elapsed < 500, "cancel without wake took %lld ms", (long long)elapsed);
    pthread_cond_destroy(&wait.condition);
    pthread_mutex_destroy(&wait.lock);
    icom_network_session_test_tx_suppress_wake(s, 0);
    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_TX, generation);
    icom_network_session_free(s);
    mock_stop(&mock);
}

static void *pending_legacy_send(void *context)
{
    struct pending_native_wait *p = context;
    unsigned char pcm[16] = {0};
    p->result = icom_network_audio_send(p->session, p->packet.token.connection,
                                       pcm, sizeof(pcm));
    return NULL;
}

static void test_session_legacy_pending_stop_with_rx(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.tx_enable = 1;
    struct icom_network_session *s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);
    unsigned generation;
    TEST_ASSERT(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_RX, &generation) == RIG_OK);
    TEST_ASSERT(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_TX, NULL) == RIG_OK);
    struct pending_native_wait wait = {.session = s};
    wait.packet.token.connection = generation;
    pthread_mutex_init(&wait.lock, NULL);
    pthread_cond_init(&wait.condition, NULL);
    icom_network_session_test_fail_audio_sends(s, TEST_TRANSIENT_SOCKET_ERROR, 1000);
    icom_network_session_test_tx_wait_hook(s, pending_native_hook, &wait);
    pthread_t thread;
    int64_t before = icom_network_now_ms();
    TEST_ASSERT(pthread_create(&thread, NULL, pending_legacy_send, &wait) == 0);
    pthread_mutex_lock(&wait.lock);
    while (!wait.waiting) { pthread_cond_wait(&wait.condition, &wait.lock); }
    pthread_mutex_unlock(&wait.lock);
    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_TX, generation);
    TEST_ASSERT(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_TX, NULL) == RIG_OK);
    struct icom_network_audio_tx_token token;
    TEST_CHECK(icom_network_audio_tx_begin(s, generation, &token) == -RIG_ENAVAIL);
    icom_network_session_test_fail_audio_sends(s, 0, 0);
    pthread_mutex_lock(&wait.lock);
    wait.release = 1;
    pthread_cond_signal(&wait.condition);
    pthread_mutex_unlock(&wait.lock);
    pthread_join(thread, NULL);
    printf("legacy_pending_stop,result=%d,elapsed_ms=%lld\n", wait.result,
           (long long)(icom_network_now_ms() - before));
    TEST_CHECK(wait.result == -RIG_ENAVAIL || wait.result == -RIG_ETIMEOUT);
    TEST_CHECK(mock.audio_tx_bytes == 0);
    TEST_CHECK(icom_network_session_is_valid(s));
    icom_network_session_test_tx_wait_hook(s, NULL, NULL);
    icom_network_session_test_fail_audio_sends(s, 0, 0);
    TEST_ASSERT(icom_network_audio_tx_begin(s, generation, &token) == RIG_OK);
    icom_network_audio_tx_cancel(s, token);
    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_TX, generation);
    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_RX, generation);
    pthread_cond_destroy(&wait.condition);
    pthread_mutex_destroy(&wait.lock);
    icom_network_session_free(s);
    mock_stop(&mock);
}

struct pending_native_probe
{
    int hold_ms, attempts;
    int64_t release_ms;
    unsigned char packet[1500];
    size_t length;
};

static int pending_native_inject(void *context, const unsigned char *packet,
        size_t length)
{
    struct pending_native_probe *p = context;
    if (!p->attempts)
    {
        TEST_ASSERT(length <= sizeof(p->packet));
        memcpy(p->packet, packet, length);
        p->length = length;
        p->release_ms = icom_network_now_ms() + p->hold_ms;
    }
    else
    {
        TEST_CHECK(length == p->length);
        TEST_CHECK(memcmp(p->packet, packet, length) == 0);
    }
    ++p->attempts;
    return p->attempts == 1 || icom_network_now_ms() < p->release_ms
           ? TEST_TRANSIENT_SOCKET_ERROR : 0;
}

static double pending_process_cpu_ms(void)
{
#ifdef __MINGW32__
    FILETIME created, exited, kernel, user;
    TEST_ASSERT(GetProcessTimes(GetCurrentProcess(), &created, &exited, &kernel, &user));
    uint64_t k = ((uint64_t)kernel.dwHighDateTime << 32) | kernel.dwLowDateTime;
    uint64_t u = ((uint64_t)user.dwHighDateTime << 32) | user.dwLowDateTime;
    return (double)(k + u) / 10000;
#else
    return (double)clock() * 1000 / CLOCKS_PER_SEC;
#endif
}

static void test_session_pending_native_short_recovery(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.tx_enable = 1;
    struct icom_network_session *s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);
    unsigned generation;
    TEST_ASSERT(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_TX, &generation) == RIG_OK);
    struct icom_network_audio_tx_token token;
    TEST_ASSERT(icom_network_audio_tx_begin(s, generation, &token) == RIG_OK);
    unsigned char pcm[16]; memset(pcm, 0x63, sizeof(pcm));
    int accepted = 0;
    for (int run = 0; run < 10; ++run)
    {
        struct pending_native_probe probe = {.hold_ms = 2};
        struct icom_network_audio_tx_test_io io = {.context = &probe,
            .inject_error = pending_native_inject};
        struct icom_network_audio_pending packet;
        TEST_ASSERT(icom_network_audio_tx_prepare(s, token, pcm, sizeof(pcm),
            480 + 8 * run, 8, icom_network_now_ms() + 40, 0, &packet) == RIG_OK);
        icom_network_session_test_tx_io(s, &io);
        int64_t before = icom_network_now_ms();
        int result = icom_network_audio_tx_send(s, &packet);
        int64_t elapsed = icom_network_now_ms() - before;
        icom_network_session_test_tx_io(s, NULL);
        TEST_CHECK(result == 16 || result == -RIG_ETIMEOUT);
        if (result == 16) { accepted += result; }
        printf("pending_native_short,run=%d,result=%d,elapsed_ms=%lld,attempts=%d\n",
               run, result, (long long)elapsed, probe.attempts);
    }
    double cpu = pending_process_cpu_ms();
    int64_t before = icom_network_now_ms();
    int attempts = 0;
    for (int run = 0; run < 32; ++run)
    {
        struct pending_native_probe probe = {.hold_ms = 100};
        struct icom_network_audio_tx_test_io io = {.context = &probe,
            .inject_error = pending_native_inject};
        struct icom_network_audio_pending packet;
        TEST_ASSERT(icom_network_audio_tx_prepare(s, token, pcm, sizeof(pcm),
            1000 + 8 * run, 8, icom_network_now_ms() + 40, 0, &packet) == RIG_OK);
        icom_network_session_test_tx_io(s, &io);
        icom_network_session_test_tx_wake(s);
        TEST_CHECK(icom_network_audio_tx_send(s, &packet) == -RIG_ETIMEOUT);
        icom_network_session_test_tx_io(s, NULL);
        TEST_CHECK_(probe.attempts < 64, "stale wake caused %d attempts", probe.attempts);
        attempts += probe.attempts;
    }
    printf("pending_native_cpu,calls=32,elapsed_ms=%lld,cpu_ms=%.3f,attempts=%d\n",
        (long long)(icom_network_now_ms() - before), pending_process_cpu_ms() - cpu, attempts);
    for (int i = 0; i < 100 && mock.audio_tx_bytes < accepted; ++i) { hl_usleep(1000); }
    TEST_CHECK(mock.audio_tx_bytes == accepted);
    icom_network_audio_tx_cancel(s, token);
    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_TX, generation);
    icom_network_session_free(s);
    mock_stop(&mock);
}

struct pending_admission_race
{
    struct icom_network_session *session;
    struct icom_network_audio_pending packet;
    pthread_mutex_t lock;
    pthread_cond_t condition;
    int send_entered, cancel_entered, cancel_returned, release_send;
    int attempts, accepted, send_result;
};

static int64_t pending_admission_now(void *context)
{
    (void)context;
    return 1000;
}

static int pending_admission_send(void *context, const unsigned char *packet,
        size_t length, int *error)
{
    struct pending_admission_race *race = context;
    pthread_mutex_lock(&race->lock);
    ++race->attempts;
    TEST_CHECK(length == race->packet.length);
    TEST_CHECK(memcmp(packet, race->packet.packet, length) == 0);
    race->send_entered = 1;
    pthread_cond_broadcast(&race->condition);
    while (!race->release_send)
        { pthread_cond_wait(&race->condition, &race->lock); }
    TEST_CHECK(!race->cancel_returned);
    ++race->accepted;
    pthread_mutex_unlock(&race->lock);
    *error = 0;
    return (int)length;
}

static void *pending_admission_sender(void *context)
{
    struct pending_admission_race *race = context;
    race->send_result = icom_network_audio_tx_send(race->session, &race->packet);
    return NULL;
}

static void *pending_admission_cancel(void *context)
{
    struct pending_admission_race *race = context;
    pthread_mutex_lock(&race->lock);
    race->cancel_entered = 1;
    pthread_cond_broadcast(&race->condition);
    pthread_mutex_unlock(&race->lock);
    icom_network_audio_tx_cancel(race->session, race->packet.token);
    pthread_mutex_lock(&race->lock);
    race->cancel_returned = 1;
    pthread_cond_broadcast(&race->condition);
    pthread_mutex_unlock(&race->lock);
    return NULL;
}

static void test_session_pending_admission_wins_cancel_race(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.tx_enable = 1;
    struct icom_network_session *s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);
    unsigned generation;
    TEST_ASSERT(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_TX, &generation) == RIG_OK);
    struct icom_network_audio_tx_token token;
    TEST_ASSERT(icom_network_audio_tx_begin(s, generation, &token) == RIG_OK);
    struct pending_admission_race race = {.session = s};
    pthread_mutex_init(&race.lock, NULL);
    pthread_cond_init(&race.condition, NULL);
    struct icom_network_audio_tx_test_io io = {
        .context = &race, .now = pending_admission_now, .send = pending_admission_send
    };
    icom_network_session_test_tx_io(s, &io);
    unsigned char pcm[16];
    for (size_t i = 0; i < sizeof(pcm); ++i) { pcm[i] = (unsigned char)(0x50 + i); }
    TEST_ASSERT(icom_network_audio_tx_prepare(s, token, pcm, sizeof(pcm),
                480,8,1100,0,&race.packet) == RIG_OK);
    uint16_t sequence = icom_network_get_le16(race.packet.packet + ICOM_NETWORK_OFF_SEQUENCE);
    TEST_CHECK(memcmp(race.packet.packet + 0x18, pcm, sizeof(pcm)) == 0);
    pthread_t sender, cancel;
    TEST_ASSERT(pthread_create(&sender, NULL, pending_admission_sender, &race) == 0);
    pthread_mutex_lock(&race.lock);
    while (!race.send_entered) { pthread_cond_wait(&race.condition, &race.lock); }
    pthread_mutex_unlock(&race.lock);
    TEST_ASSERT(pthread_create(&cancel, NULL, pending_admission_cancel, &race) == 0);
    pthread_mutex_lock(&race.lock);
    while (!race.cancel_entered) { pthread_cond_wait(&race.condition, &race.lock); }
    struct timespec until;
    clock_gettime(CLOCK_REALTIME, &until);
    until.tv_nsec += 50000000L;
    if (until.tv_nsec >= 1000000000L) { ++until.tv_sec; until.tv_nsec -= 1000000000L; }
    int wait_result = 0;
    while (!race.cancel_returned && wait_result == 0)
        { wait_result = pthread_cond_timedwait(&race.condition, &race.lock, &until); }
    TEST_CHECK(wait_result == ETIMEDOUT);
    TEST_CHECK(!race.cancel_returned);
    TEST_CHECK(race.attempts == 1 && race.accepted == 0);
    race.release_send = 1;
    pthread_cond_broadcast(&race.condition);
    pthread_mutex_unlock(&race.lock);
    pthread_join(sender, NULL);
    pthread_join(cancel, NULL);
    TEST_CHECK(race.send_result == 16);
    TEST_CHECK(race.cancel_returned);
    TEST_CHECK(race.packet.accepted && race.packet.admission_attempt_ms == 1000);
    TEST_CHECK(race.attempts == 1 && race.accepted == 1);
    /* Clock and later-sample deadline still allow replay; cancellation bars it. */
    icom_network_session_test_tx_replay(s, sequence);
    TEST_CHECK(race.attempts == 1 && race.accepted == 1);
    TEST_CHECK(icom_network_audio_tx_send(s, &race.packet) == 16);
    TEST_CHECK(race.attempts == 1 && race.accepted == 1);
    struct icom_network_audio_pending next;
    TEST_CHECK(icom_network_audio_tx_prepare(s, token, pcm, sizeof(pcm),
                488,8,1100,0,&next) == -RIG_ENAVAIL);
    icom_network_session_test_tx_io(s, NULL);
    pthread_cond_destroy(&race.condition);
    pthread_mutex_destroy(&race.lock);
    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_TX, generation);
    icom_network_session_free(s);
    mock_stop(&mock);
}

static void audio_send_retry_case(int scenario)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.tx_enable = 1;
    struct icom_network_session *s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);
    unsigned generation;
    TEST_ASSERT(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_TX,
                                         &generation) == RIG_OK);
    uint8_t pcm[32];
    for (unsigned i = 0; i < sizeof(pcm); ++i) { pcm[i] = (uint8_t)i; }

    if (scenario == 0)
    {
#ifdef __MINGW32__
        int errors[] = { WSAEWOULDBLOCK, WSAEINTR, WSAENOBUFS };
#else
        int errors[] = { EAGAIN, EINTR, ENOBUFS };
#endif
        for (unsigned e = 0; e < sizeof(errors) / sizeof(errors[0]); ++e)
        {
            icom_network_session_test_fail_audio_sends(s, errors[e], 3);
            TEST_ASSERT(icom_network_audio_send(s, generation, pcm, 16) == 16);
            TEST_CHECK(icom_network_session_test_fail_audio_sends(s, 0, 0) == 0);
            int expected = (int)(e * 32 + 16);
            for (int i = 0; i < 100 && mock.audio_tx_bytes < expected; ++i)
                { hl_usleep(1000); }
            TEST_ASSERT(mock.audio_tx_bytes == expected);
            uint16_t sequence = (uint16_t)mock.audio_tx_sequence;
            TEST_CHECK(sequence == (uint16_t)(e * 2 + 1));
            TEST_ASSERT(icom_network_audio_send(s, generation, pcm + 16, 16) == 16);
            expected += 16;
            for (int i = 0; i < 100 && mock.audio_tx_bytes < expected; ++i)
                { hl_usleep(1000); }
            TEST_ASSERT(mock.audio_tx_bytes == expected);
            TEST_CHECK((uint16_t)mock.audio_tx_sequence == (uint16_t)(sequence + 1));
        }
        TEST_CHECK(memcmp(mock.audio_tx_prefix, pcm, sizeof(pcm)) == 0);
    }
    else if (scenario == 3)
    {
        for (int packet = 0; packet < 2; ++packet)
        {
            icom_network_session_test_fail_socket(s, ICOM_NETWORK_ROLE_AUDIO,
                                                  TEST_HARD_SOCKET_ERROR);
            TEST_CHECK(icom_network_audio_send(s, generation, pcm + packet * 16,
                                               16) == 16);
        }
        for (int i = 0; i < 100 && mock.audio_tx_bytes < (int)sizeof(pcm); ++i)
            { hl_usleep(1000); }
        TEST_CHECK(mock.audio_tx_bytes == sizeof(pcm));
        TEST_CHECK(mock.audio_tx_sequence == 2);
        TEST_CHECK(memcmp(mock.audio_tx_prefix, pcm, sizeof(pcm)) == 0);
        TEST_CHECK(icom_network_session_is_valid(s));
    }
    else
    {
        int err = scenario == 1 ? TEST_TRANSIENT_SOCKET_ERROR : TEST_HARD_SOCKET_ERROR;
        icom_network_session_test_fail_audio_sends(s, err, 1000);
        int64_t started = icom_network_now_ms();
        int expected = scenario == 1 ? -RIG_ETIMEOUT : -RIG_EIO;
        TEST_CHECK(icom_network_audio_send(s, generation, pcm, 16) == expected);
        int64_t elapsed = icom_network_now_ms() - started;
        int remaining = icom_network_session_test_fail_audio_sends(s, 0, 0);
        /* Scheduling can delay return, but no new attempt follows the deadline. */
        TEST_CHECK_(elapsed < 100, "send took %lld ms", (long long)elapsed);
        if (scenario == 1)
        {
            TEST_CHECK(elapsed >= 9);
            TEST_CHECK(remaining > 0 && remaining < 999);
        }
        else { TEST_CHECK(remaining == 999); }
        hl_usleep(20000);
        TEST_CHECK(mock.audio_tx_bytes == 0);
    }
    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_TX, generation);
    icom_network_session_free(s);
    mock_stop(&mock);
}

void test_session_audio_send_retries_preserve_datagrams(void)
{ audio_send_retry_case(0); }
void test_session_audio_send_retry_deadline(void)
{ audio_send_retry_case(1); }
void test_session_audio_send_hard_error_is_immediate(void)
{ audio_send_retry_case(2); }
void test_session_audio_send_ignores_historical_socket_error(void)
{ audio_send_retry_case(3); }

/* Wait up to ms for the session to be declared lost; returns the time taken,
 * or -1 if it stayed valid. */
static int wait_lost(struct icom_network_session *s, int ms)
{
    int waited;

    for (waited = 0; waited < ms; waited += 10)
    {
        if (!icom_network_session_is_valid(s)) { return waited; }

        hl_usleep(10 * 1000);
    }

    return -1;
}

/* The radio stops serving the CI-V stream while the control socket carries
 * on exchanging keepalives. Before, any packet on any socket kept the one
 * liveness clock fresh, so the session looked healthy with CI-V dead. */
void test_session_civ_silence_is_link_timeout(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    int waited;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.liveness_timeout_ms = 1000;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    /* healthy for longer than the timeout first */
    TEST_CHECK(wait_lost(s, 1500) < 0);

    mock.civ_silent = 1;
    waited = wait_lost(s, 3000);
    TEST_CHECK_(waited >= 0, "still valid 3 s after CI-V went silent");
    TEST_CHECK_(icom_network_session_loss_reason(s) == RIG_COMM_REASON_LINK_TIMEOUT,
                "reason %u", icom_network_session_loss_reason(s));

    icom_network_session_free(s);
    mock_stop(&mock);
}

/* A radio that has given up the CI-V stream still answers pings on its
 * socket and sends nothing else. The IC-7760 and IC-9700 do that about 110 s
 * after their link drops, to a session that reconnected meanwhile too. */
void test_session_civ_pings_alone_are_link_timeout(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    int waited;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.liveness_timeout_ms = 1000;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    TEST_CHECK(wait_lost(s, 1500) < 0);

    mock.civ_pings_only = 1;
    waited = wait_lost(s, 3000);
    TEST_CHECK_(waited >= 0, "still valid 3 s after the CI-V stream stopped");
    TEST_CHECK_(icom_network_session_loss_reason(s) == RIG_COMM_REASON_LINK_TIMEOUT,
                "reason %u", icom_network_session_loss_reason(s));

    icom_network_session_free(s);
    mock_stop(&mock);
}

#ifndef __MINGW32__
static void test_session_civ_send_after_shutdown(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    const uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    struct sigaction action = { 0 }, previous, observed;
    int fd;

    action.sa_handler = SIG_DFL;
    sigemptyset(&action.sa_mask);
    TEST_ASSERT(sigaction(SIGPIPE, &action, &previous) == 0);
    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    s = icom_network_session_alloc(&config);

    if (!TEST_CHECK(s != NULL)
            || !TEST_CHECK(icom_network_session_connect(s) == RIG_OK))
    {
        goto cleanup;
    }

    /* The session owns its descriptors. Identify the client socket by the
     * mock's unique loopback endpoint to induce EPIPE on the real send. */
    for (fd = 0; fd < FD_SETSIZE; ++fd)
    {
        struct sockaddr_in peer;
        socklen_t length = sizeof(peer);

        if (getpeername(fd, (struct sockaddr *)&peer, &length) == 0
                && peer.sin_family == AF_INET
                && peer.sin_addr.s_addr == htonl(INADDR_LOOPBACK)
                && peer.sin_port == htons(mock.civ_port))
        {
            break;
        }
    }

    if (TEST_CHECK(fd < FD_SETSIZE) && TEST_CHECK(shutdown(fd, SHUT_WR) == 0))
    {
        TEST_CHECK(icom_network_civ_send(s, cmd, sizeof(cmd)) == -RIG_EIO);
    }

cleanup:
    icom_network_session_free(s);
    mock_stop(&mock);

    if (TEST_CHECK(sigaction(SIGPIPE, &previous, &observed) == 0))
    {
        TEST_CHECK(observed.sa_handler == SIG_DFL);
    }
}
#endif

/* The radio's CI-V port refuses packets. Where the system reports that (an
 * ICMP port-unreachable reaching a connected UDP socket), it shows up as a
 * socket error on the send or the receive, a CI-V command fails at once
 * instead of timing out, and the session is lost as SOCKET_ERROR rather than
 * LINK_TIMEOUT once the liveness timeout runs out. Windows does not report it
 * on a loopback socket, so there the refusal is indistinguishable from
 * silence and only the loss itself is checked. */
void test_session_civ_port_refusing_is_socket_error(void)
{
#ifdef __MINGW32__
    /* Windows does not report a refused local port to a connected UDP socket,
     * so there is nothing to observe here; the injected-error test below
     * covers the same paths on every system. */
    TEST_MSG("skipped: Windows does not report a refused loopback port");
    TEST_CHECK(1);
    return;
#else
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    int i, eio = 0, waited = -1;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.liveness_timeout_ms = 1000;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    mock.close_civ = 1;

    for (i = 0; i < 40; i++)
    {
        if (icom_network_civ_send(s, cmd, sizeof(cmd)) == -RIG_EIO) { eio++; }

        if (!icom_network_session_is_valid(s))
        {
            waited = i * 100;
            break;
        }

        hl_usleep(100 * 1000);
    }

    /* No lower bound on the time: the timeout is measured from the socket's
     * last packet, which is already a little way in the past when the port
     * closes. */
    TEST_CHECK_(waited >= 0 && waited < 3000, "lost after %d ms", waited);
    TEST_CHECK_(eio > 0, "no CI-V send reported the refused port");
    TEST_CHECK_(icom_network_session_loss_reason(s) == RIG_COMM_REASON_SOCKET_ERROR,
                "reason %u", icom_network_session_loss_reason(s));

    icom_network_session_free(s);
    mock_stop(&mock);
#endif
}

/* The same paths driven through the test seam, so they are covered where the
 * system will not produce a real socket error (Windows, for a local peer):
 * a socket that reported an error fails its sends at once, and silence after
 * it is reported as SOCKET_ERROR rather than LINK_TIMEOUT. */
void test_session_injected_socket_error_is_socket_error(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    int waited;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.liveness_timeout_ms = 1000;
    /* Nothing may arrive on the CI-V stream once the error is injected: any
     * packet clears it (see icom_network_session_rx_common), and silencing
     * the mock cannot recall one already on its way. Idles off, and no answer
     * to the ping the client sends the moment its CI-V thread starts --
     * connect() drains what the handshake produced, so the stream is then
     * provably quiet. */
    mock.civ_idle_ms = 0;
    mock.civ_no_ping_reply = 1;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    /* The socket has to stay silent, or the next packet clears the error. */
    mock.civ_silent = 1;
    icom_network_session_test_fail_socket(s, ICOM_NETWORK_ROLE_CIV,
                                          TEST_HARD_SOCKET_ERROR);

    TEST_CHECK_(icom_network_civ_send(s, cmd, sizeof(cmd)) == -RIG_EIO,
                "a send on a failing socket must not report success");

    waited = wait_lost(s, 3000);
    TEST_CHECK_(waited >= 0, "still valid 3 s after the error");
    TEST_CHECK_(icom_network_session_loss_reason(s) == RIG_COMM_REASON_SOCKET_ERROR,
                "reason %u, expected SOCKET_ERROR",
                icom_network_session_loss_reason(s));

    icom_network_session_free(s);
    mock_stop(&mock);
}

/* Sockets usually go quiet together, and then the reason should be the more
 * telling one: only the CI-V socket here reports an error, and the control
 * socket -- silent, healthy, and the first one checked -- must not turn that
 * into plain silence. Both are put well past the timeout, CI-V the fresher of
 * the two so it is reached last, which is the case that used to be masked. */
void test_session_socket_error_wins_over_a_silent_link(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    int waited;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.liveness_timeout_ms = 1000;
    /* The CI-V stream must be provably quiet before the error goes in: an
     * idle, or an answer to the ping the client sends when its CI-V thread
     * starts, would clear it again and refresh that socket past the control
     * one. */
    mock.civ_idle_ms = 0;
    mock.civ_no_ping_reply = 1;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    /* Nothing answers from here on, so the ages set below stand. */
    mock.go_silent = 1;
    icom_network_session_test_fail_socket(s, ICOM_NETWORK_ROLE_CIV,
                                          TEST_HARD_SOCKET_ERROR);
    icom_network_session_test_age_socket(s, ICOM_NETWORK_ROLE_CONTROL, 5000);
    icom_network_session_test_age_socket(s, ICOM_NETWORK_ROLE_CIV, 4900);

    waited = wait_lost(s, 3000);
    TEST_CHECK_(waited >= 0, "still valid 3 s after the link went quiet");
    TEST_CHECK_(icom_network_session_loss_reason(s) == RIG_COMM_REASON_SOCKET_ERROR,
                "reason %u, expected SOCKET_ERROR",
                icom_network_session_loss_reason(s));

    icom_network_session_free(s);
    mock_stop(&mock);
}


/* A momentary error is not a failing socket: the send still goes out, and if
 * the radio then goes quiet the session is lost as plain silence. This is what
 * keeps a busy send buffer or an interrupted call from being read as a dead
 * link -- and the codes that mean "momentary" are platform-specific, so this
 * covers the Windows list where it runs. */
void test_session_transient_socket_error_is_not_a_failure(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    int waited;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.liveness_timeout_ms = 1000;
    /* Nothing may arrive on the CI-V stream once the error is injected: any
     * packet clears it (see icom_network_session_rx_common), and silencing
     * the mock cannot recall one already on its way. Idles off, and no answer
     * to the ping the client sends the moment its CI-V thread starts --
     * connect() drains what the handshake produced, so the stream is then
     * provably quiet. */
    mock.civ_idle_ms = 0;
    mock.civ_no_ping_reply = 1;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    mock.civ_silent = 1;
    icom_network_session_test_fail_socket(s, ICOM_NETWORK_ROLE_CIV,
                                          TEST_TRANSIENT_SOCKET_ERROR);

    TEST_CHECK_(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd),
                "a momentary error must not fail the send");

    waited = wait_lost(s, 3000);
    TEST_CHECK_(waited >= 0, "still valid 3 s after the radio went quiet");
    TEST_CHECK_(icom_network_session_loss_reason(s) == RIG_COMM_REASON_LINK_TIMEOUT,
                "reason %u, expected LINK_TIMEOUT",
                icom_network_session_loss_reason(s));

    icom_network_session_free(s);
    mock_stop(&mock);
}

/* With the liveness timeout at 0 (never give up), socket errors do not end the
 * session either; where the system reports a refused port, commands also fail
 * at once while it lasts (see above for Windows). */
void test_session_socket_errors_respect_liveness_disabled(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    int i, eio = 0;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.liveness_timeout_ms = 0;
    /* Nothing may arrive on the CI-V stream once the error is injected: any
     * packet clears it (see icom_network_session_rx_common), and silencing
     * the mock cannot recall one already on its way. Idles off, and no answer
     * to the ping the client sends the moment its CI-V thread starts --
     * connect() drains what the handshake produced, so the stream is then
     * provably quiet. */
    mock.civ_idle_ms = 0;
    mock.civ_no_ping_reply = 1;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    /* through the seam, so this holds on systems that never report a refused
     * port of their own */
    mock.civ_silent = 1;
    icom_network_session_test_fail_socket(s, ICOM_NETWORK_ROLE_CIV,
                                          TEST_HARD_SOCKET_ERROR);

    for (i = 0; i < 25; i++)
    {
        if (icom_network_civ_send(s, cmd, sizeof(cmd)) == -RIG_EIO) { eio++; }

        hl_usleep(100 * 1000);
    }

    TEST_CHECK_(eio > 0, "a send on a failing socket must not report success");
    TEST_CHECK_(icom_network_session_is_valid(s),
                "session lost (reason %u) with the liveness timeout disabled",
                icom_network_session_loss_reason(s));

    icom_network_session_free(s);
    mock_stop(&mock);
}

/* Freeing a session whose reconnect thread is running, without a disconnect
 * first: the thread has cleared connected, so free() used to skip the join and
 * free the session under it. Both the handshake phase (the radio still
 * silent) and the backoff phase (every attempt refused at once) are covered;
 * free() must return promptly and nothing may be sent afterwards. */
static void free_during_reconnect(int refuse)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    struct timespec t0, t1;
    long elapsed_ms;
    int before;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.liveness_timeout_ms = 500;
    config.auto_reconnect = 1;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    mock.go_silent = 1;
    TEST_ASSERT(wait_lost(s, 3000) >= 0);

    if (refuse)
    {
        /* answer again, but refuse the connection: attempts fail quickly and
         * the thread spends its time in backoff */
        mock.status_error = 1;
        mock.go_silent = 0;
        hl_usleep(2500 * 1000);
    }
    else
    {
        /* first attempt after 1 s of backoff, then a long handshake */
        hl_usleep(1600 * 1000);
    }

    clock_gettime(CLOCK_MONOTONIC, &t0);
    icom_network_session_free(s);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    elapsed_ms = (t1.tv_sec - t0.tv_sec) * 1000
                 + (t1.tv_nsec - t0.tv_nsec) / 1000000;

    TEST_CHECK_(elapsed_ms < 1500, "free() took %ld ms", elapsed_ms);

    /* Let anything already on its way arrive before counting: what this looks
     * for is a thread that outlived free() and keeps sending, which shows up
     * as traffic for as long as it runs. */
    hl_usleep(300 * 1000);
    before = mock.rx_packets;
    hl_usleep(2500 * 1000);
    TEST_CHECK_(mock.rx_packets == before,
                "%d packets sent after free()", mock.rx_packets - before);

    mock_stop(&mock);
}

void test_session_free_during_reconnect_handshake(void)
{
    free_during_reconnect(0);
}

void test_session_free_during_reconnect_backoff(void)
{
    free_during_reconnect(1);
}

#ifdef __MINGW32__
/* An application that links libhamlib and opens an Icom LAN rig has not
 * started Winsock, and the session opens its sockets itself rather than
 * through network_open(), so it has to hold a reference of its own.
 *
 * Winsock counts references, so the check is: with only the session holding
 * one, sockets still work; once it is freed, they do not. The process is put
 * into a known state first -- every reference released -- because this test
 * cannot otherwise tell its own reference from someone else's, and a test
 * that cannot fail is worse than no test. Nothing else in this process is
 * using sockets at that point: each test starts and stops its own mock. */
void test_session_starts_winsock(void)
{
    struct icom_network_session_config config;
    struct icom_network_session *s;
    WSADATA wsadata;
    SOCKET probe;

    while (WSACleanup() == 0) { }   /* drain every reference */

    probe = socket(AF_INET, SOCK_DGRAM, 0);
    TEST_ASSERT_(probe == INVALID_SOCKET,
                 "Winsock is still started after releasing every reference");

    /* one of our own, so the rest of the process keeps working */
    TEST_ASSERT(WSAStartup(MAKEWORD(2, 2), &wsadata) == 0);

    memset(&config, 0, sizeof(config));
    strcpy(config.host, "127.0.0.1");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);

    /* drop ours: the session's reference alone must keep Winsock up */
    WSACleanup();
    probe = socket(AF_INET, SOCK_DGRAM, 0);
    TEST_CHECK_(probe != INVALID_SOCKET,
                "the session holds no Winsock reference (error %d)",
                WSAGetLastError());

    if (probe != INVALID_SOCKET) { closesocket(probe); }

    /* and it gives that reference back */
    icom_network_session_free(s);
    probe = socket(AF_INET, SOCK_DGRAM, 0);
    TEST_CHECK_(probe == INVALID_SOCKET,
                "the session did not release its Winsock reference");

    if (probe != INVALID_SOCKET) { closesocket(probe); }

    /* leave the process as the tests after this one expect to find it */
    WSAStartup(MAKEWORD(2, 2), &wsadata);
}
#endif

/* Application calls racing a reconnect that replaces the sockets: they must
 * fail cleanly (not send on a closed or reused descriptor), and work again
 * once the session is back. Meant to be run under ThreadSanitizer too. */
struct hammer
{
    struct icom_network_session *s;
    HAMLIB_ATOMIC int stop;
    HAMLIB_ATOMIC int sent, failed;
};

static void *hammer_civ(void *arg)
{
    struct hammer *h = arg;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };

    while (!h->stop)
    {
        if (icom_network_civ_send(h->s, cmd, sizeof(cmd)) > 0) { h->sent++; }
        else { h->failed++; }

        hl_usleep(2 * 1000);
    }

    return NULL;
}

void test_session_civ_send_during_reconnect(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct hammer h;
    pthread_t thread;
    int cycle;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.liveness_timeout_ms = 300;
    config.auto_reconnect = 1;
    memset(&h, 0, sizeof(h));
    h.s = icom_network_session_alloc(&config);
    TEST_ASSERT(h.s != NULL);
    TEST_ASSERT(icom_network_session_connect(h.s) == RIG_OK);
    TEST_ASSERT(pthread_create(&thread, NULL, hammer_civ, &h) == 0);

    for (cycle = 0; cycle < 2; cycle++)
    {
        int waited;

        mock.go_silent = 1;
        TEST_CHECK(wait_lost(h.s, 3000) >= 0);
        mock.go_silent = 0;

        for (waited = 0; waited < 8000 && !icom_network_session_is_valid(h.s);
                waited += 10)
        {
            hl_usleep(10 * 1000);
        }

        TEST_CHECK_(icom_network_session_is_valid(h.s),
                    "cycle %d: not re-established", cycle);
    }

    h.sent = 0;
    hl_usleep(300 * 1000);
    TEST_CHECK_(h.sent > 0, "no CI-V send succeeded after the reconnects");

    h.stop = 1;
    pthread_join(thread, NULL);
    icom_network_session_free(h.s);
    mock_stop(&mock);
}

/* A lost handshake reply is recovered the way the protocol intends: the gap
 * the radio's next tracked packet leaves is noticed and the reply requested
 * again. Resending the request does not help, because the radio has already
 * received that sequence and does not answer it twice. */
void test_session_handshake_recovers_lost_reply(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    struct timespec t0, t1;
    long elapsed_ms;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    mock.ctrl_tracked = 1;
    mock.ctrl_ignore_resends = 1;
    mock.drop_capabilities_replies = 1;

    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);

    clock_gettime(CLOCK_MONOTONIC, &t0);
    TEST_CHECK(icom_network_session_connect(s) == RIG_OK);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    elapsed_ms = (t1.tv_sec - t0.tv_sec) * 1000
                 + (t1.tv_nsec - t0.tv_nsec) / 1000000;

    TEST_CHECK_(mock.ctrl_retransmit_requests >= 1,
                "the lost capabilities reply must be requested again");
    TEST_CHECK_(elapsed_ms < 3000, "connect took %ld ms", elapsed_ms);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* The radio numbers its tracked replies from 0, so the login response is the
 * very first one. Lost, it leaves no gap to notice unless tracking expects 0;
 * found on an IC-7610 with 5% loss, where a lost capabilities reply (1) right
 * after the login response (0) failed the connect. */
void test_session_handshake_recovers_lost_first_reply(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    mock.ctrl_tracked = 1;
    mock.ctrl_ignore_resends = 1;
    mock.drop_login_replies = 1;

    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_CHECK(icom_network_session_connect(s) == RIG_OK);
    TEST_CHECK_(mock.ctrl_retransmit_requests >= 1,
                "the lost login reply must be requested again");

    icom_network_session_free(s);
    mock_stop(&mock);
}

/* A connect that fails after login gives the token back and disconnects, so
 * the radio does not hold the slot and refuse the next attempt. */
void test_session_failed_connect_releases_slot(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    int waited;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    mock.status_error = 0xffffffffu;

    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_CHECK(icom_network_session_connect(s) == -RIG_EPROTO);

    for (waited = 0; waited < 100 && (mock.saw_token_remove == 0
                                      || mock.saw_ctrl_disconnect == 0); waited++)
    {
        usleep(10 * 1000);
    }

    TEST_CHECK_(mock.saw_token_remove >= 1,
                "the token must be removed after a failed connect");
    TEST_CHECK_(mock.saw_ctrl_disconnect >= 1,
                "the control socket must disconnect after a failed connect");
    icom_network_session_free(s);

    /* And a new attempt then succeeds. */
    mock.status_error = 0;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_CHECK(icom_network_session_connect(s) == RIG_OK);
    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}


static void check_login_rejection(uint32_t error, int expected)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    int waited;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    mock.login_error = error;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_CHECK(icom_network_session_connect(s) == expected);

    for (waited = 0; waited < 100 && !mock.saw_ctrl_disconnect; waited++)
    {
        usleep(10 * 1000);
    }

    TEST_CHECK(mock.saw_ctrl_disconnect >= 1);
    TEST_CHECK(mock.saw_connection_info == 0);
    TEST_CHECK(mock.saw_token_remove == 0);
    icom_network_session_free(s);

    mock.login_error = 0;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_CHECK(icom_network_session_connect(s) == RIG_OK);
    TEST_CHECK(mock.saw_connection_info >= 1);
    icom_network_session_free(s);
    mock_stop(&mock);
}

void test_session_login_credentials_rejected(void)
{
    check_login_rejection(0xfeffffffu, -RIG_ESECURITY);
}

void test_session_login_unknown_rejection(void)
{
    check_login_rejection(0xffffffffu, -RIG_ERJCTED);
    check_login_rejection(0xfffffffeu, -RIG_ERJCTED); /* wire fe ff ff ff */
}

/* ---- audio ordering and loss (reorder window) ---- */

struct audio_rx_item
{
    int seq;                          /* the payload's first sample value */
    int bytes;
    struct icom_network_audio_loss loss;
};

/* Start audio with the given reorder window and swallow the one packet the mock
 * emits on stream-open (sequence 0), so scripts start from a clean baseline. */
static struct icom_network_session *audio_session(struct mock_server *mock,
        uint32_t reorder_ms)
{
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t rx[2048];

    capability_config(&config, mock, "IC-7610");
    config.rx_reorder_ms = reorder_ms;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);
    TEST_ASSERT(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_RX, NULL)
                == RIG_OK);
    TEST_ASSERT(icom_network_audio_recv(s, icom_network_session_generation(s),
                                        rx, sizeof(rx), 1000, NULL) > 0);

    return s;
}

static void audio_script(struct mock_server *mock, const uint16_t *seqs,
                         int count)
{
    int i;

    for (i = 0; i < count; i++)
    {
        mock->audio_script[i] = seqs[i];
        mock->audio_script_bytes[i] = 16;
    }

    mock->audio_script_count = count;
    mock->audio_script_go = 1;
}

/* Collect up to max payloads, stopping after idle_ms with nothing new. */
static int audio_collect(struct icom_network_session *s,
                         struct audio_rx_item *items, int max, int idle_ms)
{
    uint8_t rx[2048];
    int count = 0;

    while (count < max)
    {
        struct icom_network_audio_loss loss;
        int n = icom_network_audio_recv(s, icom_network_session_generation(s),
                                        rx, sizeof(rx), idle_ms, &loss);

        if (n <= 0) { break; }

        items[count].seq = rx[0] | (rx[1] << 8);
        items[count].bytes = n;
        items[count].loss = loss;
        count++;
    }

    return count;
}

/* Window 0: a gap is attached to the payload after it, sized from the packet
 * sizes already seen, and no retransmit is ever asked for. */
void test_session_audio_window0_gap(void)
{
    static const uint16_t script[] = { 1, 2, 5, 6 };
    struct mock_server mock;
    struct icom_network_session *s;
    struct audio_rx_item got[8];
    int n;

    mock_start(&mock);
    s = audio_session(&mock, 0);

    audio_script(&mock, script, 4);
    n = audio_collect(s, got, 8, 500);

    TEST_CHECK_(n == 4, "got %d payloads, expected 4", n);

    if (n == 4)
    {
        TEST_CHECK(got[0].seq == 1 && got[1].seq == 2);
        TEST_CHECK(got[2].seq == 5 && got[3].seq == 6);
        TEST_CHECK(got[0].loss.lost_packets == 0 && got[1].loss.lost_packets == 0);
        TEST_CHECK_(got[2].loss.lost_packets == 2, "lost_packets=%u",
                    got[2].loss.lost_packets);
        TEST_CHECK_(got[2].loss.lost_bytes == 32, "lost_bytes=%u (2 x 16)",
                    got[2].loss.lost_bytes);
        TEST_CHECK(got[3].loss.lost_packets == 0);
    }

    usleep(300 * 1000);
    TEST_CHECK_(mock.audio_retransmit_requests == 0,
                "window 0 must not request retransmits, saw %d",
                mock.audio_retransmit_requests);

    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_RX,
                            icom_network_session_generation(s));
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* Window 0: a packet that arrives after the one following it is dropped, never
 * played out of order. */
void test_session_audio_window0_late_dropped(void)
{
    static const uint16_t script[] = { 1, 3, 2, 4 };
    struct mock_server mock;
    struct icom_network_session *s;
    struct audio_rx_item got[8];
    struct stream_reorder_stats st;
    int n;

    mock_start(&mock);
    s = audio_session(&mock, 0);

    audio_script(&mock, script, 4);
    n = audio_collect(s, got, 8, 500);

    TEST_CHECK_(n == 3, "got %d payloads, expected 3", n);

    if (n == 3)
    {
        TEST_CHECK(got[0].seq == 1 && got[1].seq == 3 && got[2].seq == 4);
        TEST_CHECK(got[1].loss.lost_packets == 1);
    }

    icom_network_session_audio_stats(s, &st);
    TEST_CHECK_(st.late == 1, "late=%llu", (unsigned long long)st.late);

    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_RX,
                            icom_network_session_generation(s));
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* A window puts a reordered packet back in place, with no loss reported. */
void test_session_audio_window_reorders(void)
{
    static const uint16_t script[] = { 1, 3, 2, 4 };
    struct mock_server mock;
    struct icom_network_session *s;
    struct audio_rx_item got[8];
    int n, i;

    mock_start(&mock);
    s = audio_session(&mock, 200);

    audio_script(&mock, script, 4);
    n = audio_collect(s, got, 8, 600);

    TEST_CHECK_(n == 4, "got %d payloads, expected 4", n);

    for (i = 0; i < n; i++)
    {
        TEST_CHECK_(got[i].seq == i + 1, "payload %d is seq %d", i, got[i].seq);
        TEST_CHECK(got[i].loss.lost_packets == 0 && !got[i].loss.lost_unsized);
    }

    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_RX,
                            icom_network_session_generation(s));
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* A window asks the radio for a missing packet and slots the resend into place:
 * nothing is lost. */
void test_session_audio_window_retransmit_recovers(void)
{
    static const uint16_t script[] = { 1, 2, 4, 5 };
    struct mock_server mock;
    struct icom_network_session *s;
    struct audio_rx_item got[8];
    int n, i;

    mock_start(&mock);
    s = audio_session(&mock, 300);

    mock.audio_withheld = 3;
    mock.audio_withheld_bytes = 16;
    audio_script(&mock, script, 4);
    n = audio_collect(s, got, 8, 800);

    TEST_CHECK_(n == 5, "got %d payloads, expected 5", n);

    for (i = 0; i < n; i++)
    {
        TEST_CHECK_(got[i].seq == i + 1, "payload %d is seq %d", i, got[i].seq);
        TEST_CHECK(got[i].loss.lost_packets == 0);
    }

    TEST_CHECK(mock.audio_retransmit_requests >= 1);
    TEST_CHECK(mock.audio_withheld == -1);

    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_RX,
                            icom_network_session_generation(s));
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* The hold window used by the retransmission tests. The session repeats a
 * request every window/2, capped at 100 ms, so the second request falls due
 * 100 ms after the hole and the window does not close for another 300 ms.
 * Nothing here turns on the machine being able to hold a deadline: the test
 * waits for the session to repeat the request, not for time to pass. The
 * window/2 spacing itself is checked, against a fake clock, by
 * test_stream_reorder's next_request test. */
#define AUDIO_RETRY_WINDOW_MS 400

/* Wait until the mock has seen `want` retransmit requests on the audio
 * socket. Returns the count it reached, so a caller that timed out can say
 * how far it got. */
static int audio_wait_requests(struct mock_server *mock, int want,
                               int timeout_ms)
{
    int waited;

    for (waited = 0; waited < timeout_ms; waited += 5)
    {
        int seen = mock->audio_retransmit_requests;

        if (seen >= want) { return seen; }

        hl_usleep(5 * 1000);
    }

    return mock->audio_retransmit_requests;
}

/* Packet 3 is withheld and the first resend is dropped, so the packet only
 * arrives if the session asks a second time. `trailing` says whether traffic
 * keeps flowing after the hole: without it the receiver has nothing to wake
 * it but the retry deadline itself. */
static void audio_retry_check(int trailing)
{
    static const uint16_t with_trailing[] = { 1, 2, 4, 5 };
    static const uint16_t without_trailing[] = { 1, 2, 4 };
    const uint16_t *script = trailing ? with_trailing : without_trailing;
    int count = trailing ? 4 : 3;
    int expected = count + 1;          /* the withheld packet, recovered */
    struct mock_server mock;
    struct icom_network_session *s;
    struct audio_rx_item got[8];
    int n, i, requests;

    mock_start(&mock);
    s = audio_session(&mock, AUDIO_RETRY_WINDOW_MS);

    mock.audio_withheld = 3;
    mock.audio_withheld_bytes = 16;
    mock.audio_withheld_ignore = 1;   /* the first resend is lost */
    audio_script(&mock, script, count);

    requests = audio_wait_requests(&mock, 2, 3000);
    TEST_CHECK_(requests >= 2, "the lost resend was requested %d time(s)",
                requests);

    n = audio_collect(s, got, 8, 600);
    TEST_CHECK_(n == expected, "got %d packets, expected %d", n, expected);

    for (i = 0; i < n; i++)
    {
        TEST_CHECK_(got[i].seq == i + 1, "packet %d has sequence %u", i,
                    got[i].seq);
        TEST_CHECK_(got[i].loss.lost_packets == 0,
                    "packet %d reported %u lost", i, got[i].loss.lost_packets);
    }

    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_RX,
                            icom_network_session_generation(s));
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* How long the receive loop is allowed to sleep, against a clock the test
 * supplies -- the one part of the retransmit path whose timing can be pinned
 * down exactly, since it is a pure function of the reorder state.
 *
 * The 400 ms window the tests above use leaves the retry inside the loop's
 * 50 ms idle poll, so the poll alone would carry it. A short window does not:
 * there the wait has to shorten to the retry, or the loop sleeps past it and
 * the packet is given up when the window closes. That is the case hardware
 * loss run 3 found, and the case checked here. */
void test_session_audio_wait_follows_the_retry(void)
{
    struct stream_reorder *r = stream_reorder_new(60, 16, 64, 50, 16);
    const uint8_t payload[1] = { 0 };
    struct stream_reorder_item item;
    uint32_t missing[4];
    static const int64_t period = 30;   /* half of the 60 ms window */

    TEST_ASSERT(r != NULL);

    /* Nothing held: the loop sleeps its full poll interval. */
    TEST_CHECK_(icom_network_session_audio_wait_ms(r, 0, period) == 50,
                "idle wait was %d ms",
                icom_network_session_audio_wait_ms(r, 0, period));

    stream_reorder_push(r, 1, payload, sizeof(payload), 0);
    stream_reorder_push(r, 3, payload, sizeof(payload), 0);

    /* Release what is ready, the way the receive loop does, leaving only the
     * hole at 2 and the packet held behind it. */
    while (stream_reorder_pop(r, 0, &item) == STREAM_REORDER_PACKET) { }

    /* Sequence 2 is missing and has never been asked for: no sleeping. */
    TEST_CHECK_(icom_network_session_audio_wait_ms(r, 0, period) == 0,
                "wait before the first request was %d ms",
                icom_network_session_audio_wait_ms(r, 0, period));

    TEST_CHECK(stream_reorder_missing(r, 0, period, missing, 4) == 1);

    /* Asked for at 0, so the repeat falls due at 30 -- inside the poll
     * interval, and only sent on time if the wait follows it. */
    TEST_CHECK_(icom_network_session_audio_wait_ms(r, 0, period) == 30,
                "wait to the repeat was %d ms",
                icom_network_session_audio_wait_ms(r, 0, period));
    TEST_CHECK_(icom_network_session_audio_wait_ms(r, 20, period) == 10,
                "wait to the repeat at t=20 was %d ms",
                icom_network_session_audio_wait_ms(r, 20, period));

    /* Past the window nothing can be asked for again, and the packet is
     * released now, so the loop must not sleep on it. */
    TEST_CHECK_(icom_network_session_audio_wait_ms(r, 60, period) == 0,
                "wait at the deadline was %d ms",
                icom_network_session_audio_wait_ms(r, 60, period));

    stream_reorder_free(r);
}


/* A resend that is itself lost is asked for again, and the packet comes back
 * in order. Traffic keeps flowing after the hole here. */
void test_session_audio_retry_after_lost_resend(void)
{
    audio_retry_check(1);
}

/* The same with nothing arriving after the hole, so the repeat has to be
 * issued by the receive loop on its own rather than off an incoming packet. */
void test_session_audio_retry_without_traffic(void)
{
    audio_retry_check(0);
}


/* A window gives up on a packet that never comes, after the window, and
 * reports it once. */
void test_session_audio_window_gives_up(void)
{
    static const uint16_t script[] = { 1, 2, 4, 5 };
    struct mock_server mock;
    struct icom_network_session *s;
    struct audio_rx_item got[8];
    int n;

    mock_start(&mock);
    s = audio_session(&mock, 100);

    audio_script(&mock, script, 4);
    n = audio_collect(s, got, 8, 600);

    TEST_CHECK_(n == 4, "got %d payloads, expected 4", n);

    if (n == 4)
    {
        TEST_CHECK(got[2].seq == 4);
        TEST_CHECK_(got[2].loss.lost_packets == 1, "lost_packets=%u",
                    got[2].loss.lost_packets);
        TEST_CHECK(got[3].loss.lost_packets == 0);
    }

    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_RX,
                            icom_network_session_generation(s));
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* A reader that falls behind loses the oldest payloads, and the loss is carried
 * to the first payload it does get, exactly in bytes. */
void test_session_audio_queue_overflow_reported(void)
{
    struct mock_server mock;
    struct icom_network_session *s;
    struct audio_rx_item got[128];
    uint16_t script[100];
    uint32_t overrun = 0;
    int n, i;

    mock_start(&mock);
    s = audio_session(&mock, 0);

    for (i = 0; i < 100; i++) { script[i] = (uint16_t)(i + 1); }

    audio_script(&mock, script, 100);
    usleep(500 * 1000);                 /* do not read while they arrive */
    n = audio_collect(s, got, 128, 300);

    for (i = 0; i < n; i++) { overrun += got[i].loss.overrun_bytes; }

    TEST_CHECK_(n < 100, "the queue cannot hold all 100 (got %d)", n);
    TEST_CHECK_(overrun == (uint32_t)(100 - n) * 16,
                "overrun_bytes=%u, expected %d x 16", overrun, 100 - n);

    if (n > 0)
    {
        TEST_CHECK(got[0].loss.overrun_bytes == overrun);
        TEST_CHECK_(got[0].seq == 100 - n + 1, "first kept is seq %d", got[0].seq);
    }

    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_RX,
                            icom_network_session_generation(s));
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* The radio asks for a packet it missed; the session replays it from the
 * transmit buffer. */
void test_session_retransmit_request(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    int waited;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    /* send a tracked CI-V frame, then ask for its sequence back */
    TEST_CHECK(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd));

    mock.retransmit_sequence = 1;   /* first tracked packet on the CI-V socket */
    mock.saw_retransmit_reply = 0;
    mock.ask_retransmit = 1;

    for (waited = 0; waited < 200 && !mock.saw_retransmit_reply; waited++)
    {
        hl_usleep(10000);
    }

    TEST_CHECK(mock.saw_retransmit_reply > 0);
    TEST_MSG("no replay of sequence %d after %d ms", mock.retransmit_sequence,
             waited * 10);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* The radio asks for a run of lost packets as one [first, last] entry; every
 * packet in the run is replayed, not only the first. */
void test_session_retransmit_range(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    int i, waited, sequence;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    /* the stream open is sequence 1, so these go out as 2, 3 and 4 */
    for (i = 0; i < 3; i++)
    {
        TEST_CHECK(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd));
    }

    mock.retransmit_sequence = 2;
    mock.retransmit_last = 4;
    mock.ask_retransmit = 1;

    /* each frame arrives once as sent and once more as a replay */
    for (waited = 0; waited < 200; waited++)
    {
        if (mock.civ_frames_seen[2] >= 2 && mock.civ_frames_seen[3] >= 2
                && mock.civ_frames_seen[4] >= 2)
        {
            break;
        }

        hl_usleep(10000);
    }

    for (sequence = 2; sequence <= 4; sequence++)
    {
        TEST_CHECK_(mock.civ_frames_seen[sequence] >= 2,
                    "sequence %d arrived %d times, want a replay too", sequence,
                    mock.civ_frames_seen[sequence]);
    }

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* The radio asks for packets the session no longer holds, here pushed out of
 * the transmit buffer by newer ones. Each is answered with an idle of its
 * sequence: the radio holds back what came after it until it has every
 * sequence, so without an answer it would wait for as long as the stream
 * lasts. */
void test_session_retransmit_dropped(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    int i, answered = 0, waited, sequence;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    /* The stream open is sequence 1 and the frames follow from 2; a full
     * buffer later, 1 to 4 are no longer held. Each reply is read before the
     * next frame goes out, as a client does: a burst of replies overflows a
     * small socket buffer (Linux), and the request can be lost with them. */
    for (i = 0; i < ICOM_NETWORK_SEQBUF_MAX + 3; i++)
    {
        uint8_t rx[64];

        answered += icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd)
                    && icom_network_civ_recv(s, rx, sizeof(rx), 1000) > 0;
    }

    TEST_CHECK(answered == ICOM_NETWORK_SEQBUF_MAX + 3);

    mock.retransmit_sequence = 2;
    mock.retransmit_last = 4;
    mock.ask_retransmit = 1;

    for (waited = 0; waited < 200; waited++)
    {
        if (mock.civ_idles_seen[2] && mock.civ_idles_seen[3]
                && mock.civ_idles_seen[4])
        {
            break;
        }

        hl_usleep(10000);
    }

    for (sequence = 2; sequence <= 4; sequence++)
    {
        TEST_CHECK_(mock.civ_idles_seen[sequence] == 1,
                    "sequence %d answered by %d idles, want 1", sequence,
                    mock.civ_idles_seen[sequence]);
    }

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* A request for packets not sent yet gets no idle: the radio would take it
 * for that sequence and drop the real packet when it comes. */
void test_session_retransmit_not_sent(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    int waited;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    /* the stream open is sequence 1, so this goes out as 2 */
    TEST_CHECK(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd));

    /* ask for 3 and 4 first, then for 2: once 2 is replayed, the answer to
     * the first request has come too */
    mock.retransmit_sequence = 3;
    mock.retransmit_last = 4;
    mock.ask_retransmit = 1;

    for (waited = 0; waited < 200 && mock.ask_retransmit; waited++)
    {
        hl_usleep(10000);
    }

    mock.retransmit_sequence = 2;
    mock.retransmit_last = 0;
    mock.ask_retransmit = 1;

    for (waited = 0; waited < 200 && mock.civ_frames_seen[2] < 2; waited++)
    {
        hl_usleep(10000);
    }

    TEST_CHECK_(mock.civ_frames_seen[2] >= 2, "sequence 2 not replayed");
    TEST_CHECK_(mock.civ_idles_seen[3] == 0 && mock.civ_idles_seen[4] == 0,
                "idles for unsent 3 and 4: %d and %d", mock.civ_idles_seen[3],
                mock.civ_idles_seen[4]);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* The radio pings the client; the client must answer, or the radio concludes
 * the session is gone. Only the reply direction was exercised before. */
void test_session_ping_request(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    int waited;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    mock.saw_ping_reply = 0;
    mock.ask_ping = 1;

    for (waited = 0; waited < 200 && !mock.saw_ping_reply; waited++)
    {
        hl_usleep(10000);
    }

    TEST_CHECK(mock.saw_ping_reply);
    TEST_MSG("client did not answer the ping request within %d ms", waited * 10);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* Repeated connect/disconnect against one radio. The radio holds the CI-V and
 * audio streams open for its own timeout if the client disconnects untidily,
 * and then refuses a quick reconnect -- which is why disconnect() closes the
 * streams before stopping the threads that answer retransmit requests. */
void test_session_reconnect_cycles(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    uint8_t rx[256];
    int cycle;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");

    for (cycle = 0; cycle < 5; cycle++)
    {
        struct icom_network_session *s = icom_network_session_alloc(&config);

        TEST_ASSERT(s != NULL);
        TEST_CHECK(icom_network_session_connect(s) == RIG_OK);
        TEST_MSG("cycle %d failed to connect", cycle);

        TEST_CHECK(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd));
        TEST_CHECK(icom_network_civ_recv(s, rx, sizeof(rx), 1000) > 0);
        TEST_MSG("cycle %d got no CI-V response", cycle);

        icom_network_session_disconnect(s);
        icom_network_session_free(s);
    }

    mock_stop(&mock);
}

/* Disconnecting with a command still in flight -- the response never read --
 * must not wedge the next session. */
void test_session_reconnect_after_dirty_close(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t cmd[] = { 0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd };
    uint8_t rx[256];

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");

    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);
    /* send, then walk away without reading the reply */
    TEST_CHECK(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd));
    icom_network_session_disconnect(s);
    icom_network_session_free(s);

    /* the next session must be clean: the stale reply from the previous one is
     * drained at connect rather than mistaken for this session's answer */
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_CHECK(icom_network_session_connect(s) == RIG_OK);
    TEST_CHECK(icom_network_civ_send(s, cmd, sizeof(cmd)) == (int)sizeof(cmd));
    TEST_CHECK(icom_network_civ_recv(s, rx, sizeof(rx), 1000) > 0);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* Freeing a session that never connected must not touch uninitialised state.
 * The per-socket mutexes are created in session_alloc and destroyed in
 * session_free precisely so this path cannot destroy a mutex that was never
 * initialised -- creating them in socket_open would reintroduce that. */
void test_session_free_without_connect(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");

    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    icom_network_session_free(s);          /* never connected */

    /* and a session whose connect failed: nothing is listening on this port */
    config.control_port = 1;
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_CHECK(icom_network_session_connect(s) != RIG_OK);
    icom_network_session_free(s);

    mock_stop(&mock);
}

/* A radio that stops answering must be noticed, not pinged at forever. */
void test_session_liveness_timeout(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    int waited;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.liveness_timeout_ms = 1000;  /* the configurable floor */

    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);
    TEST_CHECK(icom_network_session_is_valid(s));

    mock.go_silent = 1;

    for (waited = 0; waited < 300 && icom_network_session_is_valid(s); waited++)
    {
        hl_usleep(10000);
    }

    TEST_CHECK(!icom_network_session_is_valid(s));
    TEST_MSG("still valid after %d ms of silence", waited * 10);
    TEST_CHECK(icom_network_session_loss_reason(s) == RIG_COMM_REASON_LINK_TIMEOUT);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* A healthy session must never trip the liveness check. */
void test_session_liveness_no_false_positive(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    int i;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    /* Comfortably above the 500 ms keepalive interval: a threshold at the ping
     * cadence would trip on ordinary jitter, which is why set_conf enforces a
     * floor. */
    config.liveness_timeout_ms = 2000;

    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    /* several times the threshold, with the mock answering normally */
    for (i = 0; i < 60; i++)
    {
        hl_usleep(100000);
        TEST_ASSERT(icom_network_session_is_valid(s));
    }

    TEST_CHECK(icom_network_session_loss_reason(s) == RIG_COMM_REASON_NONE);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* The radio announcing a disconnect is reported as such, not as a timeout --
 * the distinction tells an operator whether someone else took the radio. */
void test_session_peer_disconnect(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    int waited;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    mock.announce_disconnect = 1;

    for (waited = 0; waited < 200 && icom_network_session_is_valid(s); waited++)
    {
        hl_usleep(10000);
    }

    TEST_CHECK(!icom_network_session_is_valid(s));
    TEST_CHECK(icom_network_session_loss_reason(s)
               == RIG_COMM_REASON_PEER_DISCONNECT);
    TEST_MSG("reason was %u", icom_network_session_loss_reason(s));

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* With the liveness check disabled the session is never lost on its own, which is
 * the pre-existing behaviour and must remain available. */
void test_session_liveness_disabled(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    int i;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.liveness_timeout_ms = 0;    /* disabled */

    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    mock.go_silent = 1;

    for (i = 0; i < 15; i++) { hl_usleep(100000); }

    TEST_CHECK(icom_network_session_is_valid(s));
    TEST_MSG("session lost despite the check being disabled");

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* Opt-in reconnect: the radio goes away and comes back, and the session
 * re-establishes itself without the caller doing anything. */
void test_session_auto_reconnect(void)
{
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    int waited;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.liveness_timeout_ms = 1000;
    config.auto_reconnect = 1;

    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    mock.go_silent = 1;

    for (waited = 0; waited < 300 && icom_network_session_is_valid(s); waited++)
    {
        hl_usleep(10000);
    }

    TEST_ASSERT(!icom_network_session_is_valid(s));

    /* radio comes back */
    mock.go_silent = 0;

    for (waited = 0; waited < 800 && !icom_network_session_is_valid(s); waited++)
    {
        hl_usleep(10000);
    }

    TEST_CHECK(icom_network_session_is_valid(s));
    TEST_MSG("not re-established after %d ms", waited * 10);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* The lost callback reports recovery (RIG_COMM_REASON_NONE) once the reconnect
 * has finished and released the transport, which is when an application may
 * use the session again. */
static void note_recovered(void *ctx, unsigned reason)
{
    if (reason == RIG_COMM_REASON_NONE) { *(HAMLIB_ATOMIC int *)ctx = 1; }
}

/* A re-established session is a new connection, and the audio users of the old
 * one are not carried over: their calls are refused with the reason the old
 * connection ended, their leaving does not stop the new flow, and they do not
 * count against the one receiver the new flow allows. */
void test_session_reconnect_refuses_old_audio_users(void)
{
    static const uint16_t script[] = { 7 };
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    uint8_t rx[2048];
    unsigned old_gen = 0, new_gen = 0, reason = RIG_COMM_REASON_NONE;
    HAMLIB_ATOMIC int recovered = 0;
    int waited, n;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    config.liveness_timeout_ms = 1000;
    config.auto_reconnect = 1;

    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    icom_network_session_set_lost_cb(s, note_recovered, (void *)&recovered);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);
    TEST_ASSERT(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_RX, &old_gen)
                == RIG_OK);
    TEST_ASSERT(icom_network_audio_recv(s, old_gen, rx, sizeof(rx), 1000, NULL)
                > 0);

    mock.go_silent = 1;

    for (waited = 0; waited < 300 && icom_network_session_is_valid(s); waited++)
    {
        hl_usleep(10000);
    }

    TEST_ASSERT(!icom_network_session_is_valid(s));
    mock.go_silent = 0;

    for (waited = 0; waited < 800 && !recovered; waited++)
    {
        hl_usleep(10000);
    }

    TEST_ASSERT_(recovered, "not re-established after %d ms", waited * 10);
    TEST_CHECK(icom_network_session_generation(s) != old_gen);

    /* The old connection's user is refused, with the reason it ended. */
    TEST_CHECK(!icom_network_session_is_current(s, old_gen, &reason));
    TEST_CHECK_(reason == RIG_COMM_REASON_LINK_TIMEOUT, "reason %u", reason);
    n = icom_network_audio_recv(s, old_gen, rx, sizeof(rx), 100, NULL);
    TEST_CHECK_(n == -RIG_EIO, "old recv returned %d", n);
    n = icom_network_audio_send(s, old_gen, rx, 16);
    TEST_CHECK_(n == -RIG_EIO, "old send returned %d", n);

    /* The old receiver does not block a new one... */
    n = icom_network_audio_start(s, ICOM_NETWORK_AUDIO_RX, &new_gen);
    TEST_ASSERT_(n == RIG_OK, "start on the new connection returned %d", n);
    TEST_CHECK(new_gen == icom_network_session_generation(s));
    TEST_CHECK(icom_network_audio_recv(s, new_gen, rx, sizeof(rx), 1000, NULL)
               > 0);

    /* ...and its leaving does not stop the new flow. */
    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_RX, old_gen);
    audio_script(&mock, script, 1);
    n = icom_network_audio_recv(s, new_gen, rx, sizeof(rx), 1000, NULL);
    TEST_CHECK_(n == 16, "new flow after the old user left: %d", n);

    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_RX, new_gen);
    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

/* Audio users are counted: the flow runs while any is joined and stops with
 * the last, there is one receiver at most, and a receiver joining a running
 * flow starts from the audio arriving after it joined. */
void test_session_audio_users(void)
{
    static const uint16_t backlog[] = { 1, 2, 3 };
    static const uint16_t fresh[] = { 4 };
    struct mock_server mock;
    struct icom_network_session_config config;
    struct icom_network_session *s;
    struct icom_network_audio_loss loss;
    uint8_t rx[2048];
    unsigned gen = 0;
    int n;

    mock_start(&mock);
    capability_config(&config, &mock, "IC-7610");
    s = icom_network_session_alloc(&config);
    TEST_ASSERT(s != NULL);
    TEST_ASSERT(icom_network_session_connect(s) == RIG_OK);

    /* A transmitter starts the flow; what it receives queues unread. */
    TEST_ASSERT(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_TX, &gen)
                == RIG_OK);
    audio_script(&mock, backlog, 3);
    hl_usleep(300000);

    /* The receiver starts after that backlog, at the next payload. */
    TEST_ASSERT(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_RX, NULL)
                == RIG_OK);
    TEST_CHECK(icom_network_audio_start(s, ICOM_NETWORK_AUDIO_RX, NULL)
               == -RIG_EINVAL);
    audio_script(&mock, fresh, 1);
    n = icom_network_audio_recv(s, gen, rx, sizeof(rx), 1000, &loss);
    TEST_CHECK_(n == 16 && rx[0] == 4, "got %d bytes, first sample %d", n,
                n > 0 ? rx[0] : -1);
    TEST_CHECK(loss.lost_packets == 0 && loss.overrun_bytes == 0);

    /* The flow outlives the receiver while the transmitter remains. */
    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_RX, gen);
    TEST_CHECK(icom_network_audio_send(s, gen, rx, 16) == 16);

    /* The last user stops it. */
    icom_network_audio_stop(s, ICOM_NETWORK_AUDIO_TX, gen);
    TEST_CHECK(icom_network_audio_send(s, gen, rx, 16) == -RIG_EINVAL);

    icom_network_session_disconnect(s);
    icom_network_session_free(s);
    mock_stop(&mock);
}

TEST_LIST =
{
    { "pending_decisions", test_session_pending_decisions },
    { "pending_admission_wins_cancel_race", test_session_pending_admission_wins_cancel_race },
    { "pending_native_short_recovery", test_session_pending_native_short_recovery },
    { "legacy_pending_stop_with_rx", test_session_legacy_pending_stop_with_rx },
    { "pending_cancel_without_wake", test_session_pending_cancel_without_wake },
    { "pending_legacy_drop_and_replacement", test_session_pending_legacy_drop_and_replacement },
    { "pending_cancel_and_disconnect", test_session_pending_cancel_and_disconnect },
    { "audio_send_retries_preserve_datagrams", test_session_audio_send_retries_preserve_datagrams },
    { "audio_send_retry_deadline", test_session_audio_send_retry_deadline },
    { "audio_send_hard_error_is_immediate", test_session_audio_send_hard_error_is_immediate },
    { "audio_send_ignores_historical_socket_error", test_session_audio_send_ignores_historical_socket_error },
    { "handshake_and_civ_roundtrip", test_session_handshake_and_civ_roundtrip },
    { "civ_startup_replies_match_requests", test_session_civ_startup_replies_match_requests },
    { "stale_frame_drain",           test_session_stale_frame_drain },
    { "async_routing",               test_session_async_routing },
    { "audio_rx",                    test_session_audio_rx },
    { "failed_connect_releases_slot", test_session_failed_connect_releases_slot },
    { "login_credentials_rejected", test_session_login_credentials_rejected },
    { "login_unknown_rejection", test_session_login_unknown_rejection },
    { "handshake_recovers_lost_reply", test_session_handshake_recovers_lost_reply },
    { "handshake_recovers_lost_first_reply", test_session_handshake_recovers_lost_first_reply },
    { "audio_window0_gap",           test_session_audio_window0_gap },
    { "audio_window0_late_dropped",  test_session_audio_window0_late_dropped },
    { "audio_window_reorders",       test_session_audio_window_reorders },
    { "audio_window_retransmit_recovers", test_session_audio_window_retransmit_recovers },
    { "audio_window_gives_up",       test_session_audio_window_gives_up },
    { "audio_wait_follows_the_retry", test_session_audio_wait_follows_the_retry },
    { "audio_retry_after_lost_resend", test_session_audio_retry_after_lost_resend },
    { "audio_retry_without_traffic", test_session_audio_retry_without_traffic },
    { "audio_queue_overflow_reported", test_session_audio_queue_overflow_reported },
    { "capability_name_is_echoed",   test_session_capability_name_is_echoed },
    { "capability_select_by_name",   test_session_capability_select_by_name },
    { "capability_select_by_index",  test_session_capability_select_by_index },
    { "capability_no_match",         test_session_capability_no_match },
    { "capability_index_out_of_range", test_session_capability_index_out_of_range },
    { "capability_rate_rejected",    test_session_capability_rate_rejected },
    { "capability_tx_suppressed",    test_session_capability_tx_suppressed },
    { "sequence_resync",             test_session_sequence_resync },
    { "civ_reply_with_management_length", test_session_civ_reply_with_management_length },
    { "civ_idles_not_requested",     test_session_civ_idles_not_requested },
    { "civ_duplicate_dropped",       test_session_civ_duplicate_dropped },
    { "civ_silence_is_link_timeout", test_session_civ_silence_is_link_timeout },
    { "civ_pings_alone_are_link_timeout", test_session_civ_pings_alone_are_link_timeout },
#ifndef __MINGW32__
    { "civ_send_after_shutdown", test_session_civ_send_after_shutdown },
#endif
    { "civ_port_refusing_is_socket_error", test_session_civ_port_refusing_is_socket_error },
    { "injected_socket_error_is_socket_error", test_session_injected_socket_error_is_socket_error },
    { "socket_error_wins_over_a_silent_link", test_session_socket_error_wins_over_a_silent_link },
    { "transient_socket_error_is_not_a_failure", test_session_transient_socket_error_is_not_a_failure },
    { "socket_errors_respect_liveness_disabled", test_session_socket_errors_respect_liveness_disabled },
    { "free_during_reconnect_handshake", test_session_free_during_reconnect_handshake },
    { "free_during_reconnect_backoff", test_session_free_during_reconnect_backoff },
    { "civ_send_during_reconnect",   test_session_civ_send_during_reconnect },
#ifdef __MINGW32__
    { "starts_winsock",              test_session_starts_winsock },
#endif
    { "retransmit_request",          test_session_retransmit_request },
    { "retransmit_range",            test_session_retransmit_range },
    { "retransmit_dropped",          test_session_retransmit_dropped },
    { "retransmit_not_sent",         test_session_retransmit_not_sent },
    { "ping_request",                test_session_ping_request },
    { "reconnect_cycles",            test_session_reconnect_cycles },
    { "reconnect_after_dirty_close", test_session_reconnect_after_dirty_close },
    { "free_without_connect",        test_session_free_without_connect },
    { "liveness_timeout",            test_session_liveness_timeout },
    { "liveness_no_false_positive",  test_session_liveness_no_false_positive },
    { "liveness_disabled",           test_session_liveness_disabled },
    { "peer_disconnect",             test_session_peer_disconnect },
    { "auto_reconnect",              test_session_auto_reconnect },
    { "reconnect_refuses_old_audio_users", test_session_reconnect_refuses_old_audio_users },
    { "audio_users",                 test_session_audio_users },
    { NULL, NULL }
};
