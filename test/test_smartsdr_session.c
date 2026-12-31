/*
 *  Hamlib SmartSDR control session tests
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

/* Tests for the SmartSDR control session, driven by the in-process mock radio */
/* so that the situations a working radio never produces -- a radio that goes  */
/* quiet, one that refuses the next connection, one that answers a command     */
/* with an empty body -- are things a test can arrange.                        */

#include "acutest.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include <hamlib/rig.h>
#include <hamlib/riglist.h>
#include <hamlib/rig_state.h>

#include "smartsdr_mock.h"
#include "smartsdr_priv.h"
#include "smartsdr_props.h"
#include "smartsdr_session.h"
#include "smartsdr_slice.h"


/* A radio on the far side of loopback answers at once, so the wait for a
 * reply can be short. The default would make every deliberate silence in
 * this file take seconds to notice. */
#define MOCK_TIMEOUT_MS "200"

/* How long a mock radio may say nothing before the session is declared lost.
 * The shipped default is twenty seconds, which every test that arranges a
 * silence would otherwise have to sit through. */
#define MOCK_LIVENESS_MS "2000"


static struct rig_state *state_of(RIG *rig)
{
    return (struct rig_state *)rig_data_pointer(rig, RIG_PTRX_STATE);
}


static struct smartsdr_priv_data *priv_of(RIG *rig)
{
    return (struct smartsdr_priv_data *)state_of(rig)->priv;
}


/* A rig pointed at the mock, configured but not yet opened. */
static RIG *rig_on_mock(struct smartsdr_mock *m, rig_model_t model)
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

    return rig;
}


static void test_transverter_receive_ranges(void)
{
    static const rig_model_t models[] =
    {
        RIG_MODEL_SMARTSDR_A, RIG_MODEL_SMARTSDR, RIG_MODEL_SMARTSDR_IQ
    };
    size_t i;

    for (i = 0; i < sizeof(models) / sizeof(models[0]); ++i)
    {
        struct smartsdr_mock m;
        RIG *rig;

        smartsdr_mock_start(&m);
        TEST_ASSERT(m.started);
        if (models[i] == RIG_MODEL_SMARTSDR_A)
        {
            smartsdr_mock_station(&m, "0x1C78FD60", "HERE", "127.0.0.1");
            strcpy(m.slice_status, "slice 0 in_use=1 RF_frequency=14.074000 "
                   "client_handle=0x1C78FD60 index_letter=A mode=USB tx=1");
        }
        rig = rig_on_mock(&m, models[i]);
        TEST_ASSERT(rig_open(rig) == RIG_OK);
        TEST_CASE(rig->caps->model_name);
        TEST_CHECK(rig_get_range(rig->caps->rx_range_list1, GHz(241), RIG_MODE_ALL));
        TEST_CHECK(rig_get_range(rig->caps->rx_range_list2, GHz(241), RIG_MODE_ALL));
        TEST_CHECK(rig_get_range(state_of(rig)->rx_range_list, 10368100000.0, RIG_MODE_ALL));
        TEST_CHECK(!rig_get_range(state_of(rig)->tx_range_list, 10368100000.0, RIG_MODE_ALL));
        rig_close(rig);
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
    }
}


static void test_transverter_tuning(void)
{
    static const struct
    {
        freq_t hz;
        const char *command;
    } tunes[] =
    {
        { 30000.0,         "slice tune 0 0.030000 " },
        { 100000000.0,     "slice tune 0 100.000000 " },
        { 100000001.0,     "slice tune 0 100.000001 " },
        { 144174000.0,     "slice tune 0 144.174000 " },
        { 200000000.0,     "slice tune 0 200.000000 " },
        { 432174000.0,     "slice tune 0 432.174000 " },
        { 10368100000.0,   "slice tune 0 10368.100000 " },
        { 241000000000.0,  "slice tune 0 241000.000000 " },
        { 301000000000.0,  "slice tune 0 301000.000000 " },
    };
    struct smartsdr_mock m;
    RIG *rig;
    size_t i;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    for (i = 0; i < sizeof(tunes) / sizeof(tunes[0]); ++i)
    {
        freq_t freq = 0;
        TEST_CASE(tunes[i].command);
        TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, tunes[i].hz) == RIG_OK);
        TEST_CHECK(smartsdr_mock_saw(&m, tunes[i].command));
        TEST_CHECK(rig_get_freq(rig, RIG_VFO_CURR, &freq) == RIG_OK);
        TEST_CHECK(freq == tunes[i].hz);
    }
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_refused_tune_preserves_frequency(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    freq_t freq = 0;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    TEST_ASSERT(rig_set_freq(rig, RIG_VFO_CURR, 7074000.0) == RIG_OK);

    smartsdr_mock_fail(&m, "slice tune 0 70.154000", "5000000C");
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 70154000.0) == -RIG_ERJCTED);
    TEST_CHECK(rig_get_freq(rig, RIG_VFO_CURR, &freq) == RIG_OK);
    TEST_CHECK(freq == 7074000.0);

    smartsdr_mock_fail(&m, "slice tune 0 70.154000", "50000033");
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 70154000.0) == -RIG_EINVAL);
    TEST_CHECK(smartsdr_mock_count(&m, "slice tune 0 70.154000") == 2);
    TEST_CHECK(rig_get_freq(rig, RIG_VFO_CURR, &freq) == RIG_OK);
    TEST_CHECK(freq == 7074000.0);

    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 144174000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 0 144.174000"));
    TEST_CHECK(rig_get_freq(rig, RIG_VFO_CURR, &freq) == RIG_OK);
    TEST_CHECK(freq == 144174000.0);
    TEST_CHECK(smartsdr_mock_count(&m, "client gui") == 1);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_open_reports_client_limit(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);
    smartsdr_mock_fail(&m, "client gui", "F3000001");

    TEST_CHECK(rig_open(rig) == -RIG_ELIMIT);
    TEST_CHECK(smartsdr_mock_count(&m, "client gui") == 1);
    TEST_CHECK(!smartsdr_mock_saw(&m, "client program"));

    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* A refused command in the open sequence has to abort the open. Handing back
 * a rig whose subscriptions never took would leave it accepting commands and
 * reporting stale state, which is worse than failing to open. */
void test_open_fails_when_a_step_is_refused(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    int rc;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);
    smartsdr_mock_fail(&m, "sub slice", "50000001");

    rc = rig_open(rig);
    TEST_CHECK(rc != RIG_OK);
    TEST_CHECK(rc != -RIG_ELIMIT);

    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* Present the radio as having slice B and no slice A. The backend learns which
 * slices exist from status, not from a listing, so this is what "the slice is
 * not there" looks like on the wire. */
static void only_slice_b(struct smartsdr_mock *m)
{
    char *p;

    strncpy(m->slice_status, smartsdr_mock_default_slice,
            sizeof(m->slice_status) - 1);
    m->slice_status[sizeof(m->slice_status) - 1] = '\0';

    p = strstr(m->slice_status, "slice 0 ");

    if (p)
    {
        p[6] = '1';
    }

    p = strstr(m->slice_status, "index_letter=A");

    if (p)
    {
        p[13] = 'B';
    }
}


/* The configured slice is absent and the radio hands out a different index
 * than the one asked for. Which index it picks is the radio's decision and
 * cannot be influenced, so this is driven from the mock: the FLEX-8400M
 * always reuses the lowest free index, which means the hardware can never
 * produce the mismatch these two cases turn on. */
void test_slice_adopted_when_none_was_named(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);
    /* Declare slice B instead of A, so the slice this rig defaults to is not
     * on the radio and has to be created. */
    only_slice_b(&m);
    smartsdr_mock_reply(&m, "slice create", "3");

    TEST_CHECK(rig_open(rig) == RIG_OK);
    TEST_CHECK(priv_of(rig)->slicenum == 3);
    TEST_MSG("no slice was named, so the one the radio gave must be adopted");

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* Naming a slice and silently getting a different one would control the wrong
 * receiver, so the slice is handed back and the open fails instead. */
void test_named_slice_is_not_swapped_for_another(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);
    TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "slice"), "C")
                == RIG_OK);
    only_slice_b(&m);
    smartsdr_mock_reply(&m, "slice create", "3");

    TEST_CHECK(rig_open(rig) != RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 3"));
    TEST_MSG("the unwanted slice must be given back, not left behind");

    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* Read whatever the radio has pushed. Status arrives unsolicited, so a
 * command is sent to give the reader something to wait on. */
static void pump(RIG *rig)
{
    char ping[] = "ping";

    usleep(50 * 1000);
    smartsdr_transaction_resp(rig, ping, NULL, 0);
}


/* ================================================================== */
/* Status routing                                                      */
/* ================================================================== */

/* Slices belong to the radio, not to a client, so status for every one of
 * them arrives on this rig's connection. Only the rig's own slice may change
 * what it reports. Confirmed against hardware: with slice A on 14.100 USB and
 * slice B on 7.100 LSB, the rig bound to A reported B's values. */
void test_status_for_another_slice_does_not_leak(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    freq_t freq_before;
    rmode_t mode_before;
    int ptt_before;
    int audio_before;
    int waited;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);

    if (rig_open(rig) != RIG_OK)
    {
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "rig_open against the mock failed");
    }

    priv = priv_of(rig);
    freq_before = smartsdr_slice_freq(priv);
    mode_before = smartsdr_slice_mode(priv);
    ptt_before = smartsdr_slice_ptt(priv);
    audio_before = priv->props[SMARTSDR_P_AUDIO_LEVEL].ival;

    TEST_CHECK(freq_before == (freq_t)14100000);
    TEST_MSG("the rig did not pick up its own slice: freq=%.0f",
             (double)freq_before);

    /* Another slice reports a different frequency, mode, transmit state and
     * audio level. */
    smartsdr_mock_push_status(&m,
                              "slice 1 in_use=1 RF_frequency=7.100000 "
                              "index_letter=B mode=LSB filter_lo=100 "
                              "filter_hi=3000 tx=1 active=1 audio_level=99 "
                              "state=TRANSMITTING");

    for (waited = 0; waited < 2000 && !priv->slices[1].in_use; waited += 50)
    {
        pump(rig);
    }

    /* The radio-wide slice table does record it, which is how split is
     * answered; what must not move is this rig's own state. */
    TEST_CHECK(priv->slices[1].in_use);
    TEST_MSG("the other slice never arrived over the connection");

    /* in_use is set while the line is being absorbed, and the properties a
     * leak would touch are applied after it -- so seeing the flag does not
     * mean the line is finished with. A second line for this rig's own slice,
     * waited for, does: the status is processed in order, so once its value
     * has landed the slice 1 line above is complete. */
    smartsdr_mock_push_status(&m, "slice 0 audio_level=42");

    for (waited = 0;
            waited < 2000
            && priv->props[SMARTSDR_P_AUDIO_LEVEL].ival != 42;
            waited += 50)
    {
        pump(rig);
    }

    TEST_CHECK(priv->props[SMARTSDR_P_AUDIO_LEVEL].ival == 42);
    TEST_MSG("the anchoring status never arrived: audio_level=%d",
             priv->props[SMARTSDR_P_AUDIO_LEVEL].ival);
    audio_before = 42;

    TEST_CHECK(smartsdr_slice_freq(priv) == freq_before);
    TEST_MSG("frequency leaked: %.0f, expected %.0f",
             (double)smartsdr_slice_freq(priv), (double)freq_before);

    TEST_CHECK(smartsdr_slice_mode(priv) == mode_before);
    TEST_MSG("mode leaked: %s, expected %s",
             rig_strrmode(smartsdr_slice_mode(priv)),
             rig_strrmode(mode_before));

    TEST_CHECK(smartsdr_slice_ptt(priv) == ptt_before);
    TEST_MSG("ptt leaked: %d, expected %d", smartsdr_slice_ptt(priv),
             ptt_before);

    TEST_CHECK(priv->props[SMARTSDR_P_AUDIO_LEVEL].ival == audio_before);
    TEST_MSG("audio_level leaked: %d, expected %d",
             priv->props[SMARTSDR_P_AUDIO_LEVEL].ival, audio_before);

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* ================================================================== */
/* Meter definitions                                                   */
/* ================================================================== */

/* The radio names its meters in status lines and gives each an index, and it
 * describes several meters in one line. A reader that stopped at the first
 * one left every later meter unnamed, and an unnamed meter can never be
 * matched to the values streaming in, so those levels simply never worked. */
void test_meter_definitions_several_on_one_line(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    int waited;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);

    if (rig_open(rig) != RIG_OK)
    {
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "rig_open against the mock failed");
    }

    priv = priv_of(rig);

    smartsdr_mock_push_status(&m,
                              "meter "
                              "16.src=SLC#16.num=0#16.nam=LEVEL#16.low=-150.0"
                              "#16.hi=20.0#16.desc=Signal level#16.unit=dBm"
                              "#16.fps=10"
                              "#17.src=COD#17.num=0#17.nam=SWR#17.low=1.0"
                              "#17.hi=10.0#17.unit=SWR#17.fps=10"
                              "#18.src=COD#18.num=1#18.nam=PATEMP"
                              "#18.unit=degC#18.fps=2"
                              "#19.src=COD#19.num=2#19.nam=+13.8B"
                              "#19.unit=Volts#19.fps=2"
                              "#20.src=COD#20.num=3#20.nam=PACURRENT"
                              "#20.unit=Amps#20.fps=2"
                              "#21.src=TX-#21.num=0#21.nam=ALC"
                              "#21.unit=dBFS#21.fps=10"
                              "#22.src=TX-#22.num=1#22.nam=FWDPWR"
                              "#22.unit=dBm#22.fps=10");

    for (waited = 0;
            waited < 2000 && priv->meter_wire_id[SMARTSDR_MTR_FWDPWR] < 0;
            waited += 50)
    {
        pump(rig);
    }

    /* The first meter on the line. */
    TEST_CHECK(priv->meter_wire_id[SMARTSDR_MTR_LEVEL] == 16);
    TEST_MSG("LEVEL is meter %d, expected 16",
             priv->meter_wire_id[SMARTSDR_MTR_LEVEL]);

    /* Every later one, which is what a reader that stopped early lost. */
    TEST_CHECK(priv->meter_wire_id[SMARTSDR_MTR_SWR] == 17);
    TEST_MSG("SWR is meter %d, expected 17",
             priv->meter_wire_id[SMARTSDR_MTR_SWR]);

    TEST_CHECK(priv->meter_wire_id[SMARTSDR_MTR_PATEMP] == 18);
    TEST_MSG("PATEMP is meter %d, expected 18",
             priv->meter_wire_id[SMARTSDR_MTR_PATEMP]);

    TEST_CHECK(priv->meter_wire_id[SMARTSDR_MTR_VOLTS] == 19);
    TEST_MSG("+13.8B is meter %d, expected 19",
             priv->meter_wire_id[SMARTSDR_MTR_VOLTS]);

    TEST_CHECK(priv->meter_wire_id[SMARTSDR_MTR_AMPS] == 20);
    TEST_MSG("PACURRENT is meter %d, expected 20",
             priv->meter_wire_id[SMARTSDR_MTR_AMPS]);

    TEST_CHECK(priv->meter_wire_id[SMARTSDR_MTR_ALC] == 21);
    TEST_MSG("ALC is meter %d, expected 21",
             priv->meter_wire_id[SMARTSDR_MTR_ALC]);

    TEST_CHECK(priv->meter_wire_id[SMARTSDR_MTR_FWDPWR] == 22);
    TEST_MSG("FWDPWR is meter %d, expected 22",
             priv->meter_wire_id[SMARTSDR_MTR_FWDPWR]);

    /* Each meter's rate belongs to that meter, not to the first one on the
     * line. */
    TEST_CHECK(priv->meter_fps[SMARTSDR_MTR_LEVEL] == 10);
    TEST_MSG("LEVEL rate is %d, expected 10",
             priv->meter_fps[SMARTSDR_MTR_LEVEL]);
    TEST_CHECK(priv->meter_fps[SMARTSDR_MTR_PATEMP] == 2);
    TEST_MSG("PATEMP rate is %d, expected 2",
             priv->meter_fps[SMARTSDR_MTR_PATEMP]);
    TEST_CHECK(priv->meter_fps[SMARTSDR_MTR_AMPS] == 2);
    TEST_MSG("PACURRENT rate is %d, expected 2",
             priv->meter_fps[SMARTSDR_MTR_AMPS]);

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* A meter with no rate is sent when it changes rather than on a timer. That
 * is a working meter, so it must still be named and still be readable; only
 * the rate is zero. */
void test_meter_definition_with_zero_fps(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    int waited;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);

    if (rig_open(rig) != RIG_OK)
    {
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "rig_open against the mock failed");
    }

    priv = priv_of(rig);

    smartsdr_mock_push_status(&m,
                              "meter "
                              "30.src=COD#30.num=0#30.nam=SWR#30.unit=SWR"
                              "#30.fps=0"
                              "#31.src=TX-#31.num=0#31.nam=ALC#31.unit=dBFS");

    for (waited = 0;
            waited < 2000 && priv->meter_wire_id[SMARTSDR_MTR_ALC] < 0;
            waited += 50)
    {
        pump(rig);
    }

    TEST_CHECK(priv->meter_wire_id[SMARTSDR_MTR_SWR] == 30);
    TEST_MSG("SWR is meter %d, expected 30",
             priv->meter_wire_id[SMARTSDR_MTR_SWR]);
    TEST_CHECK(priv->meter_fps[SMARTSDR_MTR_SWR] == 0);
    TEST_MSG("SWR rate is %d, expected 0", priv->meter_fps[SMARTSDR_MTR_SWR]);

    /* A meter that names no rate at all is the same case. */
    TEST_CHECK(priv->meter_wire_id[SMARTSDR_MTR_ALC] == 31);
    TEST_MSG("ALC is meter %d, expected 31",
             priv->meter_wire_id[SMARTSDR_MTR_ALC]);
    TEST_CHECK(priv->meter_fps[SMARTSDR_MTR_ALC] == 0);
    TEST_MSG("ALC rate is %d, expected 0", priv->meter_fps[SMARTSDR_MTR_ALC]);

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* ================================================================== */
/* Losing the radio                                                    */
/* ================================================================== */

/* The radio answers every command, so a keepalive that goes unanswered is the
 * link being gone. Nothing more will arrive after that, so an application
 * reading a stream has to be told rather than left waiting for samples that
 * are never coming. */
void test_keepalive_timeout_disconnects_and_fails_open_streams(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct rig_state *rs;
    struct rig_stream_config cfg;
    rig_stream_t *stream = NULL;
    float buf[2048];
    size_t nread = 0;
    int ret;
    int waited;
    int attempt;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x04000001");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);

    if (rig_open(rig) != RIG_OK)
    {
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "rig_open against the mock failed");
    }

    memset(&cfg, 0, sizeof(cfg));
    cfg.struct_size = sizeof(cfg);
    cfg.type = RIG_STREAM_TYPE_AUDIO_RX;
    cfg.format = RIG_STREAM_FORMAT_PCM_F32;
    cfg.sample_rate = 24000;
    cfg.channels = 2;

    if (rig_stream_open(rig, &cfg, &stream) != RIG_OK)
    {
        rig_close(rig);
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "rig_stream_open AUDIO_RX against the mock failed");
    }

    rs = state_of(rig);
    TEST_CHECK(rs->comm_status == RIG_COMM_STATUS_OK);
    TEST_MSG("the session was not healthy before the radio went quiet");

    /* The radio holds the connection open and stops answering, which is what
     * it looks like when it loses power or falls off the network. */
    m.go_silent = 1;

    /* Silence for longer than the configured budget is the loss, so allow
     * well over one budget for it to be noticed. */
    for (waited = 0;
            waited < 15000 && rs->comm_status != RIG_COMM_STATUS_DISCONNECTED;
            waited += 250)
    {
        usleep(250 * 1000);
    }

    TEST_CHECK(rs->comm_status == RIG_COMM_STATUS_DISCONNECTED);
    TEST_MSG("comm_status is %d after %d ms of silence, expected DISCONNECTED",
             (int)rs->comm_status, waited);

    TEST_CHECK(rs->comm_reason == RIG_COMM_REASON_LINK_TIMEOUT);
    TEST_MSG("comm_reason is %s, expected LINK_TIMEOUT",
             rig_strcommreason(rs->comm_reason));

    /* Samples buffered before the loss are still good and are delivered
     * first, and the dispatcher needs a moment to notice, so poll. */
    ret = RIG_OK;

    for (attempt = 0; attempt < 20 && ret != -RIG_EIO; attempt++)
    {
        nread = 0;
        ret = rig_stream_read(rig, stream, buf, sizeof(buf), &nread, 500,
                              NULL);
    }

    TEST_CHECK(ret == -RIG_EIO);
    TEST_MSG("stream read returned %d (%s), expected -RIG_EIO", ret,
             rigerror(ret));

    /* Let the radio answer again so closing does not wait out a timeout for
     * every command it sends. */
    m.go_silent = 0;

    rig_stream_close(rig, stream);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* A rebuilt session needs its own keepalive. The old one exits when it finds
 * the radio gone, and the radio drops a client that stops pinging, so a
 * session that came back without one dies again about fifteen seconds later
 * and keeps doing so. */
void test_reconnect_reestablishes_and_restarts_keepalive(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct rig_state *rs;
    struct smartsdr_priv_data *priv;
    int connections_before;
    int waited;
    int pings;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);
    rig_set_conf(rig, rig_token_lookup(rig, "auto_reconnect"), "1");

    if (rig_open(rig) != RIG_OK)
    {
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "rig_open against the mock failed");
    }

    rs = state_of(rig);
    priv = priv_of(rig);

    TEST_CHECK(priv->reconnect_running);
    TEST_MSG("auto_reconnect=1 did not start the reconnect thread");

    connections_before = m.connections;

    /* The radio is up but will not take a session, so the first attempt to
     * rebuild it fails and the backoff applies. */
    m.refuse = 1;

    /* How the loss is discovered is the keepalive's job and is tested on its
     * own; what is under test here is what happens once it is known. */
    smartsdr_session_lost(rig, RIG_COMM_REASON_LINK_TIMEOUT);

    for (waited = 0; waited < 5000 && m.connections == connections_before;
            waited += 100)
    {
        usleep(100 * 1000);
    }

    TEST_CHECK(m.connections > connections_before);
    TEST_MSG("no reconnect was attempted in %d ms", waited);

    TEST_CHECK(rs->comm_status == RIG_COMM_STATUS_DISCONNECTED);
    TEST_MSG("a refused reconnect was reported as a healthy session");

    /* A failed attempt must not rewrite why the radio was lost. */
    TEST_CHECK(rs->comm_reason == RIG_COMM_REASON_LINK_TIMEOUT);
    TEST_MSG("the reason became %s", rig_strcommreason(rs->comm_reason));

    /* The radio comes back. */
    m.refuse = 0;

    for (waited = 0; waited < 30000 && rs->comm_status != RIG_COMM_STATUS_OK;
            waited += 250)
    {
        usleep(250 * 1000);
    }

    TEST_CHECK(rs->comm_status == RIG_COMM_STATUS_OK);
    TEST_MSG("the session was not re-established in %d ms", waited);
    TEST_CHECK(rs->comm_reason == RIG_COMM_REASON_NONE);
    TEST_MSG("a re-established session still reports %s",
             rig_strcommreason(rs->comm_reason));
    TEST_CHECK(!priv->session_lost);

    /* The rebuilt session identified itself again, or the radio grants it
     * nothing. */
    TEST_CHECK(smartsdr_mock_count(&m, "client gui") >= 2);
    TEST_MSG("the rebuilt session did not register as a client");

    if (rs->comm_status != RIG_COMM_STATUS_OK)
    {
        rig_close(rig);
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        return;
    }

    /* Nothing but the keepalive pings once the rig is open, so a ping
     * arriving now is the replacement keepalive doing its job. */
    smartsdr_mock_forget(&m);
    pings = smartsdr_mock_wait_for(&m, "ping", 1, 10000);

    TEST_CHECK(pings >= 1);
    TEST_MSG("the re-established session sent no keepalive in 10 s");

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* ================================================================== */
/* Creating a slice                                                    */
/* ================================================================== */

/* "slice create" reports success with an empty body when it is given no
 * frequency, and the radio picks the index itself. An empty body read as
 * slice 0 names the operator's own slice, which the backend would then remove
 * as if it had created it. */
void test_slice_create_empty_body_is_not_slice_zero(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    int rc;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    /* Success, and nothing where the new slice number belongs. */
    smartsdr_mock_reply(&m, "slice create", "");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);

    /* Slice B, which the mock's radio does not have, so opening the rig has
     * to create one. */
    rig_set_conf(rig, rig_token_lookup(rig, "slice"), "B");
    rig_set_conf(rig, rig_token_lookup(rig, "slice_missing"), "CREATE");

    rc = rig_open(rig);

    TEST_CHECK(rc != RIG_OK);
    TEST_MSG("opening the rig succeeded on a slice that was never created");

    TEST_CHECK(smartsdr_mock_saw(&m, "slice create"));
    TEST_MSG("the backend never asked for a slice");

    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove"));
    TEST_MSG("an empty slice number was read as slice 0 and slice 0 removed");

    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* When the radio does name the slice it created, that is the slice the rig
 * takes, and the rig gives it back when it closes. */
void test_slice_create_body_names_the_created_slice(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    int rc;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    /* Slice D is asked for and slice D is what the radio made. */
    smartsdr_mock_reply(&m, "slice create", "3");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);
    rig_set_conf(rig, rig_token_lookup(rig, "slice"), "D");
    rig_set_conf(rig, rig_token_lookup(rig, "slice_missing"), "CREATE");

    rc = rig_open(rig);
    TEST_CHECK(rc == RIG_OK);
    TEST_MSG("rig_open returned %d (%s)", rc, rigerror(rc));

    if (rc != RIG_OK)
    {
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        return;
    }

    priv = priv_of(rig);

    TEST_CHECK(priv->opened_slice == 3);
    TEST_MSG("the rig took slice %d, expected 3", priv->opened_slice);
    TEST_CHECK(priv->slices[3].in_use);
    TEST_MSG("the created slice was not marked in use");

    /* A slice created because the configured one was absent goes with us. */
    rig_close(rig);

    TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 3"));
    TEST_MSG("closing the rig left the slice it created behind");

    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* A rig that names a slice the radio does not have, and is told to fail
 * rather than create one, must not create one. */
void test_slice_missing_fail_does_not_create(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    int rc;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "slice create", "1");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);
    rig_set_conf(rig, rig_token_lookup(rig, "slice"), "B");
    rig_set_conf(rig, rig_token_lookup(rig, "slice_missing"), "FAIL");

    rc = rig_open(rig);

    TEST_CHECK(rc != RIG_OK);
    TEST_MSG("opening the rig succeeded with slice_missing=FAIL");

    TEST_CHECK(!smartsdr_mock_saw(&m, "slice create"));
    TEST_MSG("a slice was created despite slice_missing=fail");

    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* ================================================================== */
/* Test list                                                           */
/* ================================================================== */


/* ================================================================== */
/* The control reader                                                  */
/* ================================================================== */

/* The reason the reader exists. Status arrives whenever the radio feels like
 * sending it, and a rig that is only streaming sends no commands at all, so
 * nothing would read it. Confirmed against hardware: before the reader, a
 * slice retuned by another client stayed stale until the next keepalive ping,
 * up to ten seconds later. */
void test_status_is_absorbed_with_no_command_in_flight(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    freq_t before = 0;
    freq_t after = 0;
    int waited;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);

    if (rig_open(rig) != RIG_OK)
    {
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "rig_open against the mock failed");
    }

    rig_get_freq(rig, RIG_VFO_A, &before);

    smartsdr_mock_push_status(&m,
                              "slice 0 in_use=1 RF_frequency=14.123000 "
                              "client_handle=0x" SMARTSDR_MOCK_HANDLE
                              " index_letter=A mode=USB");

    /* Deliberately no command is sent: only the reader can pick this up. */
    for (waited = 0; waited < 2000; waited += 50)
    {
        usleep(50 * 1000);
        rig_get_freq(rig, RIG_VFO_A, &after);

        if (after != before)
        {
            break;
        }
    }

    TEST_CHECK(after == 14123000);
    TEST_MSG("frequency was %.0f, expected 14123000 (was %.0f before)",
             (double)after, (double)before);

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


struct concurrent_caller
{
    RIG *rig;
    const char *cmd;
    char resp[256];
    int rc;
};


static void *concurrent_send(void *arg)
{
    struct concurrent_caller *c = arg;
    char cmd[64];

    strncpy(cmd, c->cmd, sizeof(cmd) - 1);
    cmd[sizeof(cmd) - 1] = '\0';
    c->rc = smartsdr_transaction_resp(c->rig, cmd, c->resp, sizeof(c->resp));
    return NULL;
}


/* Replies are matched by the sequence number the caller used, so two commands
 * in flight at once must each get their own answer. Matching on anything less
 * specific would let one caller take the other's reply. */
void test_concurrent_callers_get_their_own_replies(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct concurrent_caller a;
    struct concurrent_caller b;
    pthread_t ta;
    pthread_t tb;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    smartsdr_mock_reply(&m, "meter list", "METERALPHA");
    smartsdr_mock_reply(&m, "sub tx", "TXBRAVO");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);

    if (rig_open(rig) != RIG_OK)
    {
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "rig_open against the mock failed");
    }

    memset(&a, 0, sizeof(a));
    memset(&b, 0, sizeof(b));
    a.rig = rig;
    a.cmd = "meter list";
    b.rig = rig;
    b.cmd = "sub tx all";

    pthread_create(&ta, NULL, concurrent_send, &a);
    pthread_create(&tb, NULL, concurrent_send, &b);
    pthread_join(ta, NULL);
    pthread_join(tb, NULL);

    TEST_CHECK(a.rc == RIG_OK);
    TEST_CHECK(b.rc == RIG_OK);
    TEST_CHECK(strstr(a.resp, "METERALPHA") != NULL);
    TEST_MSG("first caller got \"%s\"", a.resp);
    TEST_CHECK(strstr(b.resp, "TXBRAVO") != NULL);
    TEST_MSG("second caller got \"%s\"", b.resp);

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}



/* A command the radio never answers must still give the caller back its
 * thread. Before the reader existed this was the same code path as a healthy
 * command; now the waiter has to time out on its own. */
void test_a_command_with_no_reply_times_out(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    char cmd[] = "meter list";
    char resp[128];
    int rc;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);

    if (rig_open(rig) != RIG_OK)
    {
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "rig_open against the mock failed");
    }

    smartsdr_mock_swallow(&m, "meter list");

    resp[0] = '\0';
    rc = smartsdr_transaction_resp(rig, cmd, resp, sizeof(resp));

    TEST_CHECK(rc != RIG_OK);
    TEST_MSG("an unanswered command reported %s", rigerror(rc));

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* A reply that arrives while the caller is still being set up must not be
 * lost. The waiter is enrolled before the command goes out for this reason,
 * so the reader always has somewhere to put the answer. */
void test_a_reply_is_not_lost_when_it_arrives_at_once(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    int i;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "meter list", "IMMEDIATE");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);

    if (rig_open(rig) != RIG_OK)
    {
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "rig_open against the mock failed");
    }

    /* Repeated, because losing this is a race and one attempt proves little. */
    for (i = 0; i < 20; i++)
    {
        char cmd[] = "meter list";
        char resp[128];
        int rc;

        resp[0] = '\0';
        rc = smartsdr_transaction_resp(rig, cmd, resp, sizeof(resp));

        TEST_CHECK(rc == RIG_OK && strstr(resp, "IMMEDIATE") != NULL);

        if (rc != RIG_OK || strstr(resp, "IMMEDIATE") == NULL)
        {
            TEST_MSG("attempt %d got \"%s\" (%s)", i, resp, rigerror(rc));
            break;
        }
    }

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* A reply that comes after the caller gave up has nowhere to go. The waiter
 * unlinks itself before returning, so the reader must find none and discard
 * the answer rather than write into a stack frame that is gone. */
void test_a_late_reply_is_discarded(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    char cmd[] = "meter list";
    char resp[128];
    int rc;
    freq_t freq = 0;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "meter list", "TOOLATE");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);

    if (rig_open(rig) != RIG_OK)
    {
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "rig_open against the mock failed");
    }

    /* Later than the caller is willing to wait. */
    smartsdr_mock_delay(&m, "meter list", 600);

    resp[0] = '\0';
    rc = smartsdr_transaction_resp(rig, cmd, resp, sizeof(resp));
    TEST_CHECK(rc != RIG_OK);
    TEST_MSG("the caller should have given up, got %s", rigerror(rc));

    /* The answer lands about now, with no waiter to receive it. */
    smartsdr_mock_delay(&m, "", 0);
    usleep(700 * 1000);

    /* The session must still be usable, which it would not be if the late
     * reply had corrupted anything. */
    TEST_CHECK(rig_get_freq(rig, RIG_VFO_A, &freq) == RIG_OK);
    TEST_CHECK(freq > 0);
    TEST_MSG("the session did not survive a late reply");

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* Status lines come off a network from a radio running firmware this code has
 * never seen, so the parser has to survive lines it cannot make sense of. What
 * must not happen is a half-read line recording a wrong value: a frequency read
 * as 0 is indistinguishable from a radio tuned to 0 Hz, and the operator has no
 * way to tell the two apart. Reads go through priv rather than rig_get_freq so
 * the frontend cache cannot mask what the parser did. */
void test_malformed_status_lines_leave_state_alone(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    freq_t freq_before;
    rmode_t mode_before;
    int i;

    static const char *const junk[] =
    {
        "slice 0 RF_freq",                       /* truncated mid-field */
        "slice 0 in_use=1 RF_frequency=",        /* field present, no value */
        "slice 0 in_use=1 RF_frequency=banana",  /* value is not a number */
        "slice 0 in_use=1 mode=",                /* mode present, no value */
        "slice 0",                               /* no fields at all */
        "slice",                                 /* not even a slice number */
        "",                                      /* empty line */
    };

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);

    if (rig_open(rig) != RIG_OK)
    {
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
        TEST_ASSERT(0 && "rig_open against the mock failed");
    }

    priv = priv_of(rig);
    freq_before = smartsdr_slice_freq(priv);
    mode_before = smartsdr_slice_mode(priv);

    TEST_CHECK(freq_before == (freq_t)14100000);
    TEST_MSG("the rig did not pick up its own slice: freq=%.0f",
             (double)freq_before);

    for (i = 0; i < (int)(sizeof(junk) / sizeof(junk[0])); i++)
    {
        smartsdr_mock_push_status(&m, junk[i]);
        pump(rig);
    }

    pump(rig);

    TEST_CHECK(smartsdr_slice_freq(priv) == freq_before);
    TEST_MSG("a malformed line moved the frequency from %.0f to %.0f",
             (double)freq_before, (double)smartsdr_slice_freq(priv));

    TEST_CHECK(smartsdr_slice_mode(priv) == mode_before);
    TEST_MSG("a malformed line moved the mode from %s to %s",
             rig_strrmode(mode_before), rig_strrmode(smartsdr_slice_mode(priv)));

    /* A value that is present but not one this backend knows is not corruption:
     * it is the radio's actual state, and reporting the mode as unavailable is
     * more honest than reporting the last one that happened to parse. */
    smartsdr_mock_push_status(&m, "slice 0 in_use=1 mode=WOMBAT");

    for (i = 0; i < 40 && smartsdr_slice_mode(priv) == mode_before; i++)
    {
        pump(rig);
    }

    TEST_CHECK(smartsdr_slice_mode(priv) == RIG_MODE_NONE);
    TEST_MSG("an unknown mode should read as unavailable, got %s",
             rig_strrmode(smartsdr_slice_mode(priv)));

    /* And the session is still usable afterwards -- a parser that survives the
     * line but wedges the reader is no better. */
    smartsdr_mock_push_status(&m,
                              "slice 0 in_use=1 RF_frequency=21.200000 mode=CW");

    for (i = 0; i < 40 && smartsdr_slice_freq(priv) != (freq_t)21200000; i++)
    {
        pump(rig);
    }

    TEST_CHECK(smartsdr_slice_freq(priv) == (freq_t)21200000);
    TEST_MSG("the reader stopped absorbing after malformed input: freq=%.0f",
             (double)smartsdr_slice_freq(priv));

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}

struct blocking_rx_ctx
{
    RIG *rig;
    rig_stream_t *stream;
    int ret;
    long elapsed_ms;
};

static void *blocking_rx_reader(void *arg)
{
    struct blocking_rx_ctx *ctx = arg;
    float buf[256];
    size_t nread = 0;
    struct timespec t0, t1;

    clock_gettime(CLOCK_MONOTONIC, &t0);
    ctx->ret = rig_stream_read(ctx->rig, ctx->stream, buf, sizeof(buf),
                               &nread, -1, NULL);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    ctx->elapsed_ms = (t1.tv_sec - t0.tv_sec) * 1000
                      + (t1.tv_nsec - t0.tv_nsec) / 1000000;
    return NULL;
}

/* A reader already asleep in rig_stream_read(..., -1) must wake with -RIG_EIO
 * and the disconnect reason when the session is lost. */
void test_session_loss_wakes_indefinite_reader(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct rig_stream_config *cfg = rig_stream_config_alloc();
    rig_stream_t *stream = NULL;
    struct blocking_rx_ctx ctx;
    struct rig_stream_stats stats;
    pthread_t th;

    TEST_ASSERT(cfg != NULL);
    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000000");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);
    TEST_ASSERT(rig_open(rig) == RIG_OK);

    cfg->type = RIG_STREAM_TYPE_AUDIO_RX;
    cfg->format = RIG_STREAM_FORMAT_PCM_F32;
    cfg->sample_rate = 24000;
    cfg->channels = 2;
    TEST_ASSERT(rig_stream_open(rig, cfg, &stream) == RIG_OK);
    rig_stream_config_free(cfg);

    ctx.rig = rig;
    ctx.stream = stream;
    ctx.ret = RIG_OK;
    ctx.elapsed_ms = -1;
    TEST_ASSERT(pthread_create(&th, NULL, blocking_rx_reader, &ctx) == 0);

    usleep(50 * 1000);
    smartsdr_session_lost(rig, RIG_COMM_REASON_LINK_TIMEOUT);
    pthread_join(th, NULL);

    TEST_CHECK(ctx.ret == -RIG_EIO);
    TEST_MSG("blocked reader returned %d (%s), expected -RIG_EIO",
             ctx.ret, rigerror(ctx.ret));
    TEST_CHECK_(ctx.elapsed_ms < 2500,
                "blocked reader woke after %ld ms", ctx.elapsed_ms);

    TEST_CHECK(rig_stream_get_stats(rig, stream, &stats) == RIG_OK);
    TEST_CHECK(stats.fail_reason == RIG_COMM_REASON_LINK_TIMEOUT);
    TEST_MSG("fail_reason=%u, expected LINK_TIMEOUT (%u)",
             stats.fail_reason, (unsigned)RIG_COMM_REASON_LINK_TIMEOUT);

    rig_stream_close(rig, stream);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* When metering keeps the shared UDP dispatcher alive across a reconnect, a
 * second session loss must still fail a newly opened stream instead of leaving
 * the dispatcher's one-shot failed_all latch stuck. */
void test_second_disconnect_fails_new_stream_while_meters_active(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct rig_state *rs;
    struct smartsdr_priv_data *priv;
    struct rig_stream_config *cfg = rig_stream_config_alloc();
    rig_stream_t *s1 = NULL, *s2 = NULL;
    value_t level;
    float buf[256];
    size_t nread = 0;
    int waited, attempt, ret = RIG_OK;

    TEST_ASSERT(cfg != NULL);
    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000001");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);
    rig_set_conf(rig, rig_token_lookup(rig, "auto_reconnect"), "1");
    TEST_ASSERT(rig_open(rig) == RIG_OK);

    rs = state_of(rig);
    priv = priv_of(rig);

    /* Start metering so udp_users stays > 0 across stream close/reconnect. */
    (void)rig_get_level(rig, RIG_VFO_CURR, RIG_LEVEL_STRENGTH, &level);

    cfg->type = RIG_STREAM_TYPE_AUDIO_RX;
    cfg->format = RIG_STREAM_FORMAT_PCM_F32;
    cfg->sample_rate = 24000;
    cfg->channels = 2;
    TEST_ASSERT(rig_stream_open(rig, cfg, &s1) == RIG_OK);

    smartsdr_session_lost(rig, RIG_COMM_REASON_LINK_TIMEOUT);

    for (attempt = 0; attempt < 20 && ret != -RIG_EIO; attempt++)
    {
        nread = 0;
        ret = rig_stream_read(rig, s1, buf, sizeof(buf), &nread, 250, NULL);
    }

    TEST_CHECK(ret == -RIG_EIO);
    rig_stream_close(rig, s1);

    for (waited = 0; waited < 15000 && rs->comm_status != RIG_COMM_STATUS_OK;
            waited += 100)
    {
        usleep(100 * 1000);
    }

    TEST_ASSERT(rs->comm_status == RIG_COMM_STATUS_OK);
    TEST_ASSERT(!priv->session_lost);

    /* Immediately reopen and disconnect without waiting for the UDP
     * dispatcher's recvfrom() timeout to observe the healthy window. */
    smartsdr_mock_reply(&m, "stream create", "0x84000002");
    TEST_ASSERT(rig_stream_open(rig, cfg, &s2) == RIG_OK);
    rig_stream_config_free(cfg);

    smartsdr_session_lost(rig, RIG_COMM_REASON_SOCKET_ERROR);
    ret = RIG_OK;

    for (attempt = 0; attempt < 20 && ret != -RIG_EIO; attempt++)
    {
        nread = 0;
        ret = rig_stream_read(rig, s2, buf, sizeof(buf), &nread, 250, NULL);
    }

    TEST_CHECK(ret == -RIG_EIO);
    TEST_MSG("second stream returned %d (%s) after second disconnect",
             ret, rigerror(ret));

    rig_stream_close(rig, s2);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* Closing a failed stream from an earlier session after reconnect must not
 * remove a replacement stream whose ID the radio reused. */
void test_closing_stale_stream_after_reconnect_keeps_replacement(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct rig_state *rs;
    struct smartsdr_priv_data *priv;
    struct rig_stream_config *cfg = rig_stream_config_alloc();
    rig_stream_t *s1 = NULL, *s2 = NULL;
    int waited;

    TEST_ASSERT(cfg != NULL);
    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000099");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);
    rig_set_conf(rig, rig_token_lookup(rig, "auto_reconnect"), "1");
    TEST_ASSERT(rig_open(rig) == RIG_OK);

    rs = state_of(rig);
    priv = priv_of(rig);

    cfg->type = RIG_STREAM_TYPE_AUDIO_RX;
    cfg->format = RIG_STREAM_FORMAT_PCM_F32;
    cfg->sample_rate = 24000;
    cfg->channels = 2;
    TEST_ASSERT(rig_stream_open(rig, cfg, &s1) == RIG_OK);

    smartsdr_session_lost(rig, RIG_COMM_REASON_LINK_TIMEOUT);

    for (waited = 0; waited < 15000 && rs->comm_status != RIG_COMM_STATUS_OK;
            waited += 100)
    {
        usleep(100 * 1000);
    }

    TEST_ASSERT(rs->comm_status == RIG_COMM_STATUS_OK);
    TEST_ASSERT(!priv->session_lost);

    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_stream_close(rig, s1) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "stream remove 0x84000099"));
    TEST_MSG("closing stale handle removed the replacement stream");

    TEST_ASSERT(rig_stream_open(rig, cfg, &s2) == RIG_OK);
    rig_stream_config_free(cfg);
    smartsdr_mock_forget(&m);

    TEST_CHECK(rig_stream_close(rig, s2) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "stream remove 0x84000099"));
    TEST_MSG("closing active handle did not remove its stream");

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* Closing a stale TX stream after reconnect (including when a replacement
 * session's TX state is active) must not unkey, remove the stream ID, or
 * disable DAX on the replacement session. */
void test_closing_stale_tx_stream_after_reconnect_skips_radio_cleanup(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct rig_state *rs;
    struct smartsdr_priv_data *priv;
    struct rig_stream_config *cfg = rig_stream_config_alloc();
    rig_stream_t *tx = NULL;
    uint64_t gen_before;
    int waited;
    struct timespec now;
    struct rig_stream_write_info target = {0};
    struct rig_stream_stats stats;
    float samples[2] = {0};
    size_t written;

    TEST_ASSERT(cfg != NULL);
    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x840000AA");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);
    rig_set_conf(rig, rig_token_lookup(rig, "auto_reconnect"), "1");
    TEST_ASSERT(rig_open(rig) == RIG_OK);

    rs = state_of(rig);
    priv = priv_of(rig);
    gen_before = priv->session_gen;

    cfg->type = RIG_STREAM_TYPE_AUDIO_TX;
    cfg->format = RIG_STREAM_FORMAT_PCM_F32;
    cfg->sample_rate = 24000;
    cfg->channels = 2;
    TEST_ASSERT(rig_stream_open(rig, cfg, &tx) == RIG_OK);
    rig_stream_config_free(cfg);

    clock_gettime(CLOCK_REALTIME, &now);
    target.time_valid = 1;
    target.seconds = now.tv_sec + 5;
    target.picoseconds = (uint64_t)now.tv_nsec * 1000;
    target.flags = RIG_STREAM_TIME_FLAG_SOB;
    TEST_ASSERT(rig_stream_write(rig, tx, samples, sizeof(samples), &written,
                                 500, &target) == RIG_OK);
    TEST_ASSERT(written == sizeof(samples));
    TEST_ASSERT(smartsdr_mock_wait_for(&m, "dax audio set", 1, 3000) == 1);
    TEST_ASSERT(!smartsdr_mock_saw(&m, "xmit 1"));

    smartsdr_session_lost(rig, RIG_COMM_REASON_LINK_TIMEOUT);
    TEST_ASSERT(rig_stream_get_stats(rig, tx, &stats) == RIG_OK);
    TEST_CHECK(stats.fail_reason == RIG_COMM_REASON_LINK_TIMEOUT);

    for (waited = 0; waited < 15000 && rs->comm_status != RIG_COMM_STATUS_OK;
            waited += 100)
    {
        usleep(100 * 1000);
    }

    TEST_ASSERT(rs->comm_status == RIG_COMM_STATUS_OK);
    TEST_ASSERT(!priv->session_lost);
    TEST_CHECK(priv->session_gen > gen_before);

    /* Leave the stale handle open through the scheduled start. Closing it
     * earlier would cancel the burst even if session loss never did. */
    clock_gettime(CLOCK_REALTIME, &now);
    int remaining_ms = (int)((target.seconds - now.tv_sec) * 1000
                           + (int64_t)(target.picoseconds / 1000000000)
                           - now.tv_nsec / 1000000);
    if (remaining_ms > 0)
    {
        smartsdr_mock_wait_for(&m, "xmit 1", 1, remaining_ms + 100);
    }
    TEST_CHECK(rig_stream_close(rig, tx) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit 1"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit 0"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "stream remove 0x840000aa"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "transmit set dax=0"));

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* Slice status carrying another multiFLEX client's client_handle= must not
 * overwrite this connection's own handle learned from the H<hex> banner. */
void test_own_client_handle_survives_other_client_slice_status(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    struct rig_stream_config *cfg = rig_stream_config_alloc();
    rig_stream_t *iq = NULL;
    uint32_t expected_handle = (uint32_t)strtoul(SMARTSDR_MOCK_HANDLE, NULL, 16);
    char expected_iq_cmd[64];

    TEST_ASSERT(cfg != NULL);
    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "stream create", "0x84000010");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    priv = priv_of(rig);

    TEST_CHECK(priv->client_handle == expected_handle);
    TEST_MSG("initial client_handle=0x%x, expected 0x%x",
             (unsigned)priv->client_handle, (unsigned)expected_handle);

    smartsdr_mock_push_status(&m,
                              "slice 0 in_use=1 RF_frequency=14.100000 "
                              "client_handle=0xDEADBEEF index_letter=A mode=USB");
    pump(rig);

    TEST_CHECK(priv->client_handle == expected_handle);
    TEST_MSG("client_handle overwritten to 0x%x by slice status",
             (unsigned)priv->client_handle);

    smartsdr_mock_forget(&m);
    cfg->type = RIG_STREAM_TYPE_IQ_RX;
    cfg->format = RIG_STREAM_FORMAT_IQ_CF32;
    cfg->sample_rate = 48000;
    cfg->channels = 1;
    TEST_ASSERT(rig_stream_open(rig, cfg, &iq) == RIG_OK);
    rig_stream_config_free(cfg);

    snprintf(expected_iq_cmd, sizeof(expected_iq_cmd),
             "client_handle=0x%x", (unsigned)expected_handle);
    TEST_CHECK(smartsdr_mock_saw(&m, expected_iq_cmd));
    TEST_CHECK(!smartsdr_mock_saw(&m, "client_handle=0xdeadbeef"));

    rig_stream_close(rig, iq);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_receive_iq_adopts_own_client_slice_without_creating(void)
{
    char station[64] = "?";
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    freq_t freq = 0.0;
    split_t split = RIG_SPLIT_ON;
    vfo_t tx_vfo = RIG_VFO_NONE;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 0 in_use=1 RF_frequency=14.200000 client_handle=0xDEADBEEF "
        "index_letter=A mode=USB pan=0x40000000 tx=1 active=1 "
        "rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1 rxant=RX_A txant=ANT2 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1 rxant=RX_A txant=ANT2 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000000 center=14.200000 bandwidth=0.200000", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000001 center=14.100000 bandwidth=0.200000", 0, 0);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR_IQ);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    priv = priv_of(rig);

    /* A station of its own, named as it registered. */
    TEST_CHECK(smartsdr_mock_saw(&m, "client station Hamlib"));
    TEST_CHECK(rig_get_conf2(rig, rig_token_lookup(rig, "station_in_use"),
                             station, sizeof(station)) == RIG_OK);
    TEST_CHECK(strcmp(station, "Hamlib") == 0);

    TEST_CHECK(!smartsdr_mock_saw(&m, "slice create"));
    smartsdr_state_lock(priv);
    TEST_CHECK(priv->slicenum == 1);
    TEST_CHECK(priv->opened_slice == -1);
    TEST_CHECK(priv->slice_pan_id == 0x40000001U);
    TEST_CHECK(priv->pan_center_hz == 14100000.0);
    smartsdr_state_unlock(priv);
    TEST_CHECK(rig_get_freq(rig, RIG_VFO_CURR, &freq) == RIG_OK);
    TEST_CHECK(freq == 14100000.0);
    TEST_CHECK(rig_get_split_vfo(rig, RIG_VFO_CURR, &split, &tx_vfo) == RIG_OK);
    TEST_CHECK(split == RIG_SPLIT_OFF);

    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14074000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 1 14.074000"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune 0 "));

    smartsdr_mock_forget(&m);
    rig_close(rig);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove 0"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove 1"));

    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_receive_iq_waits_for_late_own_slice_after_foreign_slice(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    freq_t freq = 0.0;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 0 in_use=1 RF_frequency=14.200000 client_handle=0xDEADBEEF "
        "index_letter=A mode=USB pan=0x40000000 tx=1 active=1", 0, 0);
    /* Own slice arrives only on the second sub slice all flush. */
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1", 0, 2);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000000 center=14.200000 bandwidth=0.200000", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000001 center=14.100000 bandwidth=0.200000", 0, 0);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR_IQ);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    priv = priv_of(rig);

    TEST_CHECK(!smartsdr_mock_saw(&m, "slice create"));
    smartsdr_state_lock(priv);
    TEST_CHECK(priv->slicenum == 1);
    TEST_CHECK(priv->opened_slice == -1);
    TEST_CHECK(priv->slice_pan_id == 0x40000001U);
    TEST_CHECK(priv->pan_center_hz == 14100000.0);
    smartsdr_state_unlock(priv);
    TEST_CHECK(rig_get_freq(rig, RIG_VFO_CURR, &freq) == RIG_OK);
    TEST_CHECK(freq == 14100000.0);

    smartsdr_mock_forget(&m);
    rig_close(rig);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove 1"));
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_receive_iq_creates_own_slice_and_ignores_foreign_pan(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 0 in_use=1 RF_frequency=14.200000 client_handle=0xDEADBEEF "
        "index_letter=A mode=USB pan=0x40000000 tx=1 active=1", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000000 center=14.200000 bandwidth=0.200000", 0, 0);
    smartsdr_mock_reply(&m, "slice create", "1");
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x0 tx=1 active=1",
        0, 0);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR_IQ);
    /* Replaying the default slice=A token must not make Receive IQ reject B. */
    TEST_CHECK(rig_set_conf(rig, rig_token_lookup(rig, "slice"), "A") == RIG_OK);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    priv = priv_of(rig);

    TEST_CHECK(smartsdr_mock_saw(&m, "slice create"));
    smartsdr_state_lock(priv);
    TEST_CHECK(priv->slicenum == 1);
    TEST_CHECK(priv->opened_slice == 1);
    TEST_CHECK(priv->slice_pan_id == 0U);
    TEST_CHECK(priv->pan_center_hz == 0.0);
    smartsdr_state_unlock(priv);

    smartsdr_mock_forget(&m);
    rig_close(rig);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 1"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove 0"));

    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_receive_iq_created_slice_zero_ignores_foreign_pan(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=21.074000 client_handle=0xDEADBEEF "
        "index_letter=B mode=USB pan=0x40000001 tx=1 active=1", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000001 center=21.074000 bandwidth=0.200000", 0, 0);
    smartsdr_mock_reply(&m, "slice create", "0");
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 0",
        "slice 0 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=A mode=USB pan=0x40000002 "
        "tx=1 active=1", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000002 center=14.100000 bandwidth=0.200000", 0, 0);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR_IQ);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    priv = priv_of(rig);

    TEST_CHECK(smartsdr_mock_saw(&m, "slice create"));
    TEST_CHECK(smartsdr_mock_saw(&m, "sub slice 0"));
    smartsdr_state_lock(priv);
    TEST_CHECK(priv->slicenum == 0);
    TEST_CHECK(priv->opened_slice == 0);
    TEST_CHECK(priv->slice_pan_id == 0x40000002U);
    TEST_CHECK(priv->pan_center_hz == 14100000.0);
    smartsdr_state_unlock(priv);

    smartsdr_mock_forget(&m);
    rig_close(rig);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 0"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove 1"));

    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_receive_iq_reconnect_reacquires_owned_slice_and_retires_stale_pan(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    int waited;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 0 in_use=1 RF_frequency=14.200000 client_handle=0xDEADBEEF "
        "index_letter=A mode=USB pan=0x40000000 tx=1 active=1", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000001 center=14.100000 bandwidth=0.200000", 0, 0);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR_IQ);
    rig_set_conf(rig, rig_token_lookup(rig, "auto_reconnect"), "1");
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    priv = priv_of(rig);

    smartsdr_state_lock(priv);
    TEST_CHECK(priv->slicenum == 1);
    TEST_CHECK(priv->slice_pan_id == 0x40000001U);
    smartsdr_state_unlock(priv);

    /* Next session gets a new handle and Slice C; Slice B now belongs to a
     * foreign client on the old pan ID. */
    smartsdr_mock_clear_cmd_status(&m);
    smartsdr_mock_set_handle(&m, "5678EF01");
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.250000 client_handle=0xDEADBEEF "
        "index_letter=B mode=USB pan=0x40000001 tx=1 active=1", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 2 in_use=1 RF_frequency=7.074000 client_handle=0x5678EF01 "
        "index_letter=C mode=DIGU pan=0x40000003 tx=1 active=1", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 2",
        "slice 2 in_use=1 RF_frequency=7.074000 client_handle=0x5678EF01 "
        "index_letter=C mode=DIGU pan=0x40000003 tx=1 active=1", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000001 center=14.250000 bandwidth=0.200000", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000003 center=7.074000 bandwidth=0.200000", 0, 0);

    smartsdr_mock_disconnect(&m);
    smartsdr_session_lost(rig, RIG_COMM_REASON_SOCKET_ERROR);

    for (waited = 0; waited < 15000; waited += 25)
    {
        int lost;

        smartsdr_state_lock(priv);
        lost = priv->session_lost;
        smartsdr_state_unlock(priv);
        if (smartsdr_mock_connections(&m) >= 2 && !lost)
        {
            break;
        }
        usleep(25 * 1000);
    }

    smartsdr_state_lock(priv);
    TEST_CHECK(smartsdr_mock_connections(&m) >= 2 && !priv->session_lost);
    TEST_CHECK(priv->client_handle == 0x5678EF01U);
    TEST_CHECK(priv->slicenum == 2);
    TEST_CHECK(priv->slice_pan_id == 0x40000003U);
    TEST_CHECK(priv->pan_center_hz == 7074000.0);
    smartsdr_state_unlock(priv);

    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 7076000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 2 7.076000"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune 1 "));

    smartsdr_mock_forget(&m);
    rig_close(rig);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove 1"));

    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_receive_iq_failed_open_preserves_foreign_slice(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 0 in_use=1 RF_frequency=14.200000 client_handle=0xDEADBEEF "
        "index_letter=A mode=USB pan=0x40000000 tx=1 active=1", 0, 0);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR_IQ);
    rig_set_conf(rig, rig_token_lookup(rig, "slice_missing"), "FAIL");

    TEST_CHECK(rig_open(rig) == -RIG_ENAVAIL);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice create"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove 0"));

    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_receive_iq_unbound_after_slice_removal_fails_safely(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    value_t val;
    int func_status = 0;
    ant_t ant_curr = RIG_ANT_NONE, ant_tx = RIG_ANT_NONE, ant_rx = RIG_ANT_NONE;
    value_t ant_opt = {0};

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1 audio_level=50 audio_mute=0 "
        "rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1 audio_level=50 audio_mute=0 "
        "rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR_IQ);
    TEST_ASSERT(rig_open(rig) == RIG_OK);

    /* Remove our slice and let another client reuse the same index. */
    smartsdr_mock_push_status(&m, "slice 1 in_use=0");
    smartsdr_mock_push_status(
        &m,
        "slice 1 in_use=1 RF_frequency=21.074000 client_handle=0xDEADBEEF "
        "index_letter=B mode=USB pan=0x40000009 tx=1 active=1 "
        "audio_level=80 audio_mute=1 rxant=ANT2 txant=ANT2 "
        "tx_ant_list=ANT1,ANT2");
    pump(rig);

    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_get_level(rig, RIG_VFO_CURR, RIG_LEVEL_AF, &val)
               == -RIG_ENAVAIL);
    TEST_CHECK(rig_get_func(rig, RIG_VFO_CURR, RIG_FUNC_MUTE, &func_status)
               == -RIG_ENAVAIL);
    val.f = 0.5f;
    TEST_CHECK(rig_set_level(rig, RIG_VFO_CURR, RIG_LEVEL_AF, val)
               == -RIG_ENAVAIL);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14074000.0) == -RIG_ENAVAIL);
    TEST_CHECK(rig_set_mode(rig, RIG_VFO_CURR, RIG_MODE_USB,
                            RIG_PASSBAND_NORMAL) == -RIG_ENAVAIL);
    TEST_CHECK(rig_set_ant(rig, RIG_VFO_CURR, RIG_ANT_2, ant_opt)
               == -RIG_ENAVAIL);
    TEST_CHECK(rig_get_ant(rig, RIG_VFO_CURR, RIG_ANT_CURR, &ant_opt,
                           &ant_curr, &ant_tx, &ant_rx) == -RIG_ENAVAIL);
    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_OFF,
                                 RIG_VFO_MAIN) == -RIG_ENAVAIL);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune 1"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set 1"));

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void assert_no_published_rx_stream(struct smartsdr_priv_data *priv);

static void test_receive_iq_slice_loss_during_open_iq_skips_dax_and_fails(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct rig_stream_config *cfg = rig_stream_config_alloc();
    rig_stream_t *iq = NULL;

    TEST_ASSERT(cfg != NULL);
    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000001 center=14.100000 bandwidth=0.200000", 0, 0);
    smartsdr_mock_reply(&m, "stream create", "0x84000010");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR_IQ);
    TEST_ASSERT(rig_open(rig) == RIG_OK);

    /* Slice B disappears and is reassigned to another client while client
     * udpport runs during rig_stream_open(). Stream opening must revalidate
     * ownership before issuing slice set dax= or pan commands. */
    smartsdr_mock_on_cmd_status(
        &m, "client udpport",
        "slice 1 in_use=0", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "client udpport",
        "slice 1 in_use=1 RF_frequency=21.074000 client_handle=0xDEADBEEF "
        "index_letter=B mode=USB pan=0x40000001 tx=1 active=1", 0, 0);

    smartsdr_mock_forget(&m);
    cfg->type = RIG_STREAM_TYPE_IQ_RX;
    cfg->format = RIG_STREAM_FORMAT_IQ_CF32;
    cfg->sample_rate = 48000;
    cfg->channels = 1;
    TEST_CHECK(rig_stream_open(rig, cfg, &iq) == -RIG_ENAVAIL);
    TEST_CHECK(iq == NULL);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set 1 dax="));
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000001"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "stream create"));
    assert_no_published_rx_stream(priv_of(rig));
    rig_stream_config_free(cfg);

    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void assert_no_published_rx_stream(struct smartsdr_priv_data *priv)
{
    int i;

    pthread_mutex_lock(&priv->stream_lock);
    for (i = 0; i < SMARTSDR_MAX_RX_STREAMS; i++)
    {
        TEST_CHECK(priv->rx_streams[i] == NULL);
    }
    TEST_CHECK(priv->udp_users == 0);
    pthread_mutex_unlock(&priv->stream_lock);

    smartsdr_state_lock(priv);
    TEST_CHECK(priv->iq_pan_id == 0U);
    TEST_CHECK(priv->iq_sample_rate == 0);
    TEST_CHECK(priv->iq_session_gen == 0);
    TEST_CHECK(priv->iq_stream == NULL);
    TEST_CHECK(priv->iq_center_pending == 0);
    TEST_CHECK(priv->pan_waterfall_bind_pan_id == 0U);
    smartsdr_state_unlock(priv);
}


static void test_receive_iq_slice_loss_during_pan_bind_unwinds_and_fails(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    struct rig_stream_config *cfg = rig_stream_config_alloc();
    rig_stream_t *iq = NULL;

    TEST_ASSERT(cfg != NULL);
    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000001 center=14.100000 bandwidth=0.200000", 0, 0);
    smartsdr_mock_reply(&m, "stream create", "0x84000010");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR_IQ);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    priv = priv_of(rig);

    /* Slice B disappears and is reassigned during the final dax iq s binding
     * transaction, after stream create and display pan set succeeded. */
    smartsdr_mock_on_cmd_status(&m, "dax iq s", "slice 1 in_use=0", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "dax iq s",
        "slice 1 in_use=1 RF_frequency=21.074000 client_handle=0xDEADBEEF "
        "index_letter=B mode=USB pan=0x40000001 tx=1 active=1", 0, 0);

    smartsdr_mock_forget(&m);
    cfg->type = RIG_STREAM_TYPE_IQ_RX;
    cfg->format = RIG_STREAM_FORMAT_IQ_CF32;
    cfg->sample_rate = 48000;
    cfg->channels = 1;
    TEST_CHECK(rig_stream_open(rig, cfg, &iq) == -RIG_ENAVAIL);
    TEST_CHECK(iq == NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "dax iq s 2 pan=0x40000001"));
    TEST_CHECK(smartsdr_mock_saw(&m, "stream remove 0x84000010"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan remove 0x40000001"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000001 center="));
    assert_no_published_rx_stream(priv);

    rig_stream_config_free(cfg);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_receive_iq_slice_loss_during_initial_center_unwinds_and_fails(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    struct rig_stream_config *cfg = rig_stream_config_alloc();
    rig_stream_t *iq = NULL;

    TEST_ASSERT(cfg != NULL);
    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.074000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=DIGU pan=0x40000001 "
        "tx=1 active=1 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.074000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=DIGU pan=0x40000001 "
        "tx=1 active=1 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000001 center=14.100000 bandwidth=0.200000", 0, 0);
    smartsdr_mock_reply(&m, "stream create", "0x84000011");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR_IQ);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    priv = priv_of(rig);

    /* Slice B is lost during the initial pan centering transaction at the end
     * of smartsdr_stream_open_locked(). */
    smartsdr_mock_on_cmd_status(
        &m, "display pan set 0x40000001 center=", "slice 1 in_use=0", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "display pan set 0x40000001 center=",
        "slice 1 in_use=1 RF_frequency=21.074000 client_handle=0xDEADBEEF "
        "index_letter=B mode=USB pan=0x40000001 tx=1 active=1", 0, 0);

    smartsdr_mock_forget(&m);
    cfg->type = RIG_STREAM_TYPE_IQ_RX;
    cfg->format = RIG_STREAM_FORMAT_IQ_CF32;
    cfg->sample_rate = 48000;
    cfg->channels = 1;
    TEST_CHECK(rig_stream_open(rig, cfg, &iq) == -RIG_ENAVAIL);
    TEST_CHECK(iq == NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000001 center=14.074000"));
    TEST_CHECK(smartsdr_mock_saw(&m, "stream remove 0x84000011"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan remove 0x40000001"));
    assert_no_published_rx_stream(priv);

    rig_stream_config_free(cfg);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_receive_iq_slice_loss_during_failed_panafall_skips_fallbacks(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    struct rig_stream_config *cfg = rig_stream_config_alloc();
    rig_stream_t *iq = NULL;

    TEST_ASSERT(cfg != NULL);
    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000001 center=14.100000 bandwidth=0.200000 "
        "waterfall=0x42000001", 0, 0);
    smartsdr_mock_reply(&m, "stream create", "0x84000012");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR_IQ);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    priv = priv_of(rig);

    /* First binding attempt (panafall) fails AND slice ownership is lost
     * before its reply arrives. No subsequent waterfall/pan/dax fallback
     * commands may be sent against the lost pan/slice. */
    smartsdr_mock_fail(&m, "display panafall set", "50000001");
    smartsdr_mock_on_cmd_status(
        &m, "display panafall set", "slice 1 in_use=0", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "display panafall set",
        "slice 1 in_use=1 RF_frequency=21.074000 client_handle=0xDEADBEEF "
        "index_letter=B mode=USB pan=0x40000001 tx=1 active=1", 0, 0);

    smartsdr_mock_forget(&m);
    cfg->type = RIG_STREAM_TYPE_IQ_RX;
    cfg->format = RIG_STREAM_FORMAT_IQ_CF32;
    cfg->sample_rate = 48000;
    cfg->channels = 1;
    TEST_CHECK(rig_stream_open(rig, cfg, &iq) == -RIG_ENAVAIL);
    TEST_CHECK(iq == NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "display panafall set 0x42000001 daxiq_channel=2"));
    TEST_CHECK(smartsdr_mock_saw(&m, "stream remove 0x84000012"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "display waterfall set"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000001 daxiq_channel="));
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000001 daxiq="));
    TEST_CHECK(!smartsdr_mock_saw(&m, "dax iq s"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan remove 0x40000001"));
    assert_no_published_rx_stream(priv);

    rig_stream_config_free(cfg);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_receive_iq_borrowed_pan_change_during_open_unwinds_and_reopens(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    struct rig_stream_config *cfg = rig_stream_config_alloc();
    rig_stream_t *iq = NULL;

    TEST_ASSERT(cfg != NULL);
    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000001 "
        "tx=1 active=1 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000001 center=14.100000 bandwidth=0.200000", 0, 0);
    smartsdr_mock_reply(&m, "stream create", "0x84000013");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR_IQ);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    priv = priv_of(rig);

    /* Slice keeps index, incarnation and owner, but moves to a new pan during
     * stream create. Opening against the stale borrowed pan must fail cleanly
     * without binding 0x40000001. */
    smartsdr_mock_on_cmd_status(
        &m, "stream create",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x40000002 "
        "tx=1 active=1", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "stream create",
        "display pan 0x40000002 center=14.100000 bandwidth=0.200000", 0, 0);

    smartsdr_mock_forget(&m);
    cfg->type = RIG_STREAM_TYPE_IQ_RX;
    cfg->format = RIG_STREAM_FORMAT_IQ_CF32;
    cfg->sample_rate = 48000;
    cfg->channels = 1;
    TEST_CHECK(rig_stream_open(rig, cfg, &iq) == -RIG_ENAVAIL);
    TEST_CHECK(iq == NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "stream remove 0x84000013"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000001 daxiq_channel="));
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000001 daxiq="));
    TEST_CHECK(!smartsdr_mock_saw(&m, "dax iq s 2 pan=0x40000001"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan remove"));
    assert_no_published_rx_stream(priv);

    /* Subsequent open succeeds cleanly against the current owned pan 0x40000002. */
    smartsdr_mock_clear_cmd_status(&m);
    smartsdr_mock_reply(&m, "stream create", "0x84000014");
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_stream_open(rig, cfg, &iq) == RIG_OK);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan set 0x40000002 daxiq_channel=2"));
    TEST_CHECK(smartsdr_mock_saw(&m, "dax iq s 2 pan=0x40000002"));
    smartsdr_state_lock(priv);
    TEST_CHECK(priv->iq_pan_id == 0x40000002U);
    smartsdr_state_unlock(priv);

    TEST_CHECK(rig_stream_close(rig, iq) == RIG_OK);
    rig_stream_config_free(cfg);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_receive_iq_slice_loss_during_pan_bind_removes_created_pan(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    struct rig_stream_config *cfg = rig_stream_config_alloc();
    rig_stream_t *iq = NULL;

    TEST_ASSERT(cfg != NULL);
    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x0 "
        "tx=1 active=1 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.100000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB pan=0x0 "
        "tx=1 active=1 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_reply(&m, "display pan c", "0x40000007");
    smartsdr_mock_reply(&m, "stream create", "0x84000015");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR_IQ);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    priv = priv_of(rig);

    /* Slice B is lost during dax iq s after we created both pan 0x40000007
     * and radio stream 0x84000015. Both must be removed on unwind. */
    smartsdr_mock_on_cmd_status(&m, "dax iq s", "slice 1 in_use=0", 0, 0);

    smartsdr_mock_forget(&m);
    cfg->type = RIG_STREAM_TYPE_IQ_RX;
    cfg->format = RIG_STREAM_FORMAT_IQ_CF32;
    cfg->sample_rate = 48000;
    cfg->channels = 1;
    TEST_CHECK(rig_stream_open(rig, cfg, &iq) == -RIG_ENAVAIL);
    TEST_CHECK(iq == NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "stream remove 0x84000015"));
    TEST_CHECK(smartsdr_mock_saw(&m, "display pan remove 0x40000007"));
    assert_no_published_rx_stream(priv);
    smartsdr_state_lock(priv);
    TEST_CHECK(priv->pan_center_hz == 0.0);
    smartsdr_state_unlock(priv);

    rig_stream_config_free(cfg);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_receive_iq_borrowed_pan_move_while_active_skips_old_pan_and_clears_center(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    struct rig_stream_config *cfg = rig_stream_config_alloc();
    rig_stream_t *iq = NULL;
    hamlib_token_t tok;

    TEST_ASSERT(cfg != NULL);
    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    m.slice_status[0] = '\0';
    smartsdr_mock_on_cmd_status(
        &m, "sub slice all",
        "slice 1 in_use=1 RF_frequency=14.074000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=DIGU pan=0x40000001 "
        "tx=1 active=1 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.074000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=DIGU pan=0x40000001 "
        "tx=1 active=1 rxant=ANT1 txant=ANT1 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub pan all",
        "display pan 0x40000001 center=14.074000 bandwidth=0.200000", 0, 0);
    smartsdr_mock_reply(&m, "stream create", "0x84000016");

    rig = rig_on_mock(&m, RIG_MODEL_SMARTSDR_IQ);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    priv = priv_of(rig);
    tok = rig_token_lookup(rig, "iq_center");
    TEST_ASSERT(tok != RIG_CONF_END);

    cfg->type = RIG_STREAM_TYPE_IQ_RX;
    cfg->format = RIG_STREAM_FORMAT_IQ_CF32;
    cfg->sample_rate = 48000;
    cfg->channels = 1;
    TEST_ASSERT(rig_stream_open(rig, cfg, &iq) == RIG_OK);
    TEST_ASSERT(iq != NULL);

    /* Borrowed slice moves to a new pan while IQ is open. */
    smartsdr_mock_push_status(
        &m,
        "slice 1 in_use=1 RF_frequency=14.074000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=DIGU pan=0x40000002 "
        "tx=1 active=1");
    pump(rig);

    /* Subsequent iq_center / tune must not recenter the abandoned pan 0x40000001. */
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_conf(rig, tok, "14090000") == -RIG_ENAVAIL);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 7074000.0) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "display pan set 0x40000001 center="));

    /* Closing clears stale pan_center_hz because slice_pan_id moved off 0x40000001. */
    TEST_CHECK(rig_stream_close(rig, iq) == RIG_OK);
    smartsdr_state_lock(priv);
    TEST_CHECK(priv->pan_center_hz == 0.0);
    smartsdr_state_unlock(priv);

    rig_stream_config_free(cfg);
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_slice_pan_survives_client_handle_reassignment(void)
{
    struct smartsdr_priv_data priv;

    memset(&priv, 0, sizeof(priv));
    priv.slicenum = 1;
    priv.split_created_slice = -1;
    priv.split_tx_slice = -1;
    priv.opened_slice = -1;
    priv.client_handle = 0x1234ABCDU;

    smartsdr_slice_info_absorb(
        &priv, 1,
        "SDEADBEEF|slice 1 in_use=1 client_handle=0xDEADBEEF pan=0x40000000");
    TEST_CHECK(priv.slices[1].pan_id == 0x40000000U);

    smartsdr_slice_info_absorb(
        &priv, 1,
        "S1234ABCD|slice 1 in_use=1 pan=0x40000009 client_handle=0x1234ABCD");
    TEST_CHECK(priv.slices[1].client_handle == 0x1234ABCDU);
    TEST_CHECK(priv.slices[1].pan_id == 0x40000009U);
}


TEST_LIST =
{
    { "transverter_tuning", test_transverter_tuning },
    { "transverter_receive_ranges", test_transverter_receive_ranges },
    { "refused_tune_preserves_frequency", test_refused_tune_preserves_frequency },
    { "malformed_status_lines_leave_state_alone", test_malformed_status_lines_leave_state_alone },
    { "slice_create_empty_body_is_not_slice_zero", test_slice_create_empty_body_is_not_slice_zero },
    { "slice_missing_fail_does_not_create",   test_slice_missing_fail_does_not_create },
    { "status_for_another_slice_does_not_leak", test_status_for_another_slice_does_not_leak },
    { "meter_definitions_several_on_one_line", test_meter_definitions_several_on_one_line },
    { "meter_definition_with_zero_fps",       test_meter_definition_with_zero_fps },
    { "slice_create_body_names_the_created_slice", test_slice_create_body_names_the_created_slice },
    { "keepalive_timeout_disconnects_and_fails_open_streams", test_keepalive_timeout_disconnects_and_fails_open_streams },
    { "reconnect_reestablishes_and_restarts_keepalive", test_reconnect_reestablishes_and_restarts_keepalive },
    { "status_is_absorbed_with_no_command_in_flight", test_status_is_absorbed_with_no_command_in_flight },
    { "concurrent_callers_get_their_own_replies", test_concurrent_callers_get_their_own_replies },
    { "a_command_with_no_reply_times_out",    test_a_command_with_no_reply_times_out },
    { "a_reply_is_not_lost_when_it_arrives_at_once", test_a_reply_is_not_lost_when_it_arrives_at_once },
    { "a_late_reply_is_discarded",            test_a_late_reply_is_discarded },
    { "open_reports_client_limit",            test_open_reports_client_limit },
    { "open_fails_when_a_step_is_refused",    test_open_fails_when_a_step_is_refused },
    { "slice_adopted_when_none_was_named",    test_slice_adopted_when_none_was_named },
    { "named_slice_is_not_swapped_for_another", test_named_slice_is_not_swapped_for_another },
    { "session_loss_wakes_indefinite_reader", test_session_loss_wakes_indefinite_reader },
    { "second_disconnect_fails_new_stream_while_meters_active", test_second_disconnect_fails_new_stream_while_meters_active },
    { "closing_stale_stream_after_reconnect_keeps_replacement", test_closing_stale_stream_after_reconnect_keeps_replacement },
    { "closing_stale_tx_stream_after_reconnect_skips_radio_cleanup", test_closing_stale_tx_stream_after_reconnect_skips_radio_cleanup },
    { "own_client_handle_survives_other_client_slice_status", test_own_client_handle_survives_other_client_slice_status },
    { "receive_iq_adopts_own_client_slice_without_creating", test_receive_iq_adopts_own_client_slice_without_creating },
    { "receive_iq_waits_for_late_own_slice_after_foreign_slice", test_receive_iq_waits_for_late_own_slice_after_foreign_slice },
    { "receive_iq_creates_own_slice_and_ignores_foreign_pan", test_receive_iq_creates_own_slice_and_ignores_foreign_pan },
    { "receive_iq_created_slice_zero_ignores_foreign_pan", test_receive_iq_created_slice_zero_ignores_foreign_pan },
    { "receive_iq_reconnect_reacquires_owned_slice_and_retires_stale_pan", test_receive_iq_reconnect_reacquires_owned_slice_and_retires_stale_pan },
    { "receive_iq_failed_open_preserves_foreign_slice", test_receive_iq_failed_open_preserves_foreign_slice },
    { "receive_iq_unbound_after_slice_removal_fails_safely", test_receive_iq_unbound_after_slice_removal_fails_safely },
    { "receive_iq_slice_loss_during_open_iq_skips_dax_and_fails", test_receive_iq_slice_loss_during_open_iq_skips_dax_and_fails },
    { "receive_iq_slice_loss_during_pan_bind_unwinds_and_fails", test_receive_iq_slice_loss_during_pan_bind_unwinds_and_fails },
    { "receive_iq_slice_loss_during_initial_center_unwinds_and_fails", test_receive_iq_slice_loss_during_initial_center_unwinds_and_fails },
    { "receive_iq_slice_loss_during_failed_panafall_skips_fallbacks", test_receive_iq_slice_loss_during_failed_panafall_skips_fallbacks },
    { "receive_iq_borrowed_pan_change_during_open_unwinds_and_reopens", test_receive_iq_borrowed_pan_change_during_open_unwinds_and_reopens },
    { "receive_iq_slice_loss_during_pan_bind_removes_created_pan", test_receive_iq_slice_loss_during_pan_bind_removes_created_pan },
    { "receive_iq_borrowed_pan_move_while_active_skips_old_pan_and_clears_center", test_receive_iq_borrowed_pan_move_while_active_skips_old_pan_and_clears_center },
    { "slice_pan_survives_client_handle_reassignment", test_slice_pan_survives_client_handle_reassignment },
    { NULL, NULL }
};
