/*
 *  Hamlib SmartSDR slice, VFO and split tests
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

/* A slice is a whole receiver, so this radio reaches split by putting a second
 * one on the air rather than by switching a VFO. Which slice each call lands
 * on is the thing worth checking, and it is only visible on the wire, so each
 * case drives the public API against the mock radio and reads back what the
 * radio was told. */

#include "acutest.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include <hamlib/rig.h>
#include <hamlib/riglist.h>
#include <hamlib/rig_state.h>

#include "smartsdr_mock.h"
#include "smartsdr_priv.h"
#include "smartsdr_props.h"
#include "smartsdr_rig.h"
#include "smartsdr_session.h"
#include "smartsdr_slice.h"
#include "stream.h"

#define MOCK_TIMEOUT_MS   "300"
#define MOCK_LIVENESS_MS  "5000"


static struct smartsdr_priv_data *priv_of(RIG *rig)
{
    struct rig_state *rs = (struct rig_state *)rig_data_pointer(rig, RIG_PTRX_STATE);
    return (struct smartsdr_priv_data *)rs->priv;
}


static RIG *open_model_on_mock(struct smartsdr_mock *m, rig_model_t model)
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
    return open_model_on_mock(m, RIG_MODEL_SMARTSDR);
}


static void close_on_mock(RIG *rig, struct smartsdr_mock *m)
{
    rig_close(rig);
    rig_cleanup(rig);
    smartsdr_mock_stop(m);
}


/* ================================================================== */
/* Which VFO names mean the second receiver                            */
/* ================================================================== */

/* The radio letters its slices A-H, so Main and Sub name the two receivers.
 * A and B are accepted as the names an application is most likely to use, and
 * TX means whichever slice holds the transmitter. Anything else is refused
 * rather than silently treated as the first receiver. */
void test_vfo_names_map_to_the_right_receiver(void)
{
    TEST_CHECK(smartsdr_vfo_is_sub(RIG_VFO_MAIN) == 0);
    TEST_CHECK(smartsdr_vfo_is_sub(RIG_VFO_MAIN_A) == 0);
    TEST_CHECK(smartsdr_vfo_is_sub(RIG_VFO_A) == 0);
    TEST_CHECK(smartsdr_vfo_is_sub(RIG_VFO_CURR) == 0);

    TEST_CHECK(smartsdr_vfo_is_sub(RIG_VFO_SUB) == 1);
    TEST_CHECK(smartsdr_vfo_is_sub(RIG_VFO_SUB_A) == 1);
    TEST_CHECK(smartsdr_vfo_is_sub(RIG_VFO_B) == 1);
    TEST_CHECK(smartsdr_vfo_is_sub(RIG_VFO_TX) == 1);

    TEST_CHECK(smartsdr_vfo_is_sub(RIG_VFO_C) < 0);
    TEST_MSG("a VFO this radio has no receiver for must be refused");
}


/* ================================================================== */
/* Selecting a receiver                                                */
/* ================================================================== */

/* The mock radio has one slice, so there is no second receiver to select and
 * saying so beats addressing the first one by accident. */
void test_selecting_sub_without_a_second_slice_is_refused(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = open_on_mock(&m);
    smartsdr_mock_forget(&m);

    TEST_CHECK(rig_set_vfo(rig, RIG_VFO_SUB) == -RIG_ENAVAIL);

    close_on_mock(rig, &m);
}


void test_reading_the_vfo_reports_main_with_one_slice(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    vfo_t vfo = RIG_VFO_NONE;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = open_on_mock(&m);

    TEST_CHECK(rig_get_vfo(rig, &vfo) == RIG_OK);
    TEST_CHECK(vfo == RIG_VFO_MAIN);
    TEST_MSG("with no active second receiver the answer is Main");

    close_on_mock(rig, &m);
}


/* ================================================================== */
/* Split                                                               */
/* ================================================================== */

/* Turning split on puts a second slice on the air: the radio is asked for one
 * and the transmitter is moved to it. Setting tx=1 anywhere clears it
 * everywhere else, so the first slice needs no separate command. */
void test_split_on_creates_a_slice_and_gives_it_the_transmitter(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "slice create", "1");

    rig = open_on_mock(&m);
    smartsdr_mock_forget(&m);

    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                 RIG_VFO_SUB) == RIG_OK);

    TEST_CHECK(smartsdr_mock_saw(&m, "slice create"));
    TEST_MSG("split needs a second receiver to transmit on");
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 1 tx=1"));
    TEST_MSG("the transmitter must move to the slice that was created");

    close_on_mock(rig, &m);
}


/* Asking twice must not leave a second slice behind on the radio. */
void test_split_on_twice_creates_only_one_slice(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "slice create", "1");

    rig = open_on_mock(&m);
    rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON, RIG_VFO_SUB);
    smartsdr_mock_forget(&m);

    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                 RIG_VFO_SUB) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice create"));
    TEST_MSG("already split, so nothing more should be asked of the radio");

    close_on_mock(rig, &m);
}


/* Turning split off brings the transmitter home and hands back the slice this
 * backend borrowed, rather than leaving the operator an extra receiver. */
void test_split_off_returns_the_transmitter_and_the_slice(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "slice create", "1");

    rig = open_on_mock(&m);
    rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON, RIG_VFO_SUB);
    smartsdr_mock_forget(&m);

    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_OFF,
                                 RIG_VFO_CURR) == RIG_OK);

    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 0 tx=1"));
    TEST_MSG("the transmitter belongs back on this rig's own slice");
    TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 1"));
    TEST_MSG("a slice this backend created must be given back");

    close_on_mock(rig, &m);
}


/* A slice the operator already had is not this backend's to remove. */
void test_split_off_leaves_a_slice_it_did_not_create(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = open_on_mock(&m);
    smartsdr_mock_forget(&m);

    /* No split was turned on here, so nothing was borrowed. */
    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_OFF,
                                 RIG_VFO_CURR) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove"));

    close_on_mock(rig, &m);
}


/* ================================================================== */
/* Tuning the transmit slice                                           */
/* ================================================================== */

/* The split frequency belongs to whichever slice holds the transmitter, which
 * is the whole point of split; tuning this rig's own slice would move the
 * receiver instead. */
void test_split_freq_tunes_the_transmit_slice(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    freq_t freq = 0;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "slice create", "1");

    rig = open_on_mock(&m);
    rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON, RIG_VFO_SUB);
    smartsdr_mock_forget(&m);

    TEST_CHECK(rig_set_split_freq(rig, RIG_VFO_CURR, 14200000.0) == RIG_OK);

    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 1 14.200000"));
    TEST_MSG("the transmit slice is the one that moves");
    smartsdr_mock_fail(&m, "slice tune 1 70.154000", "5000000C");
    TEST_CHECK(rig_set_split_freq(rig, RIG_VFO_CURR, 70154000.0) == -RIG_ERJCTED);
    TEST_CHECK(rig_get_split_freq(rig, RIG_VFO_CURR, &freq) == RIG_OK);
    TEST_CHECK(freq == 14200000.0);
    TEST_CHECK(rig_set_split_freq(rig, RIG_VFO_CURR, 10368100000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 1 10368.100000 autopan=1"));
    TEST_CHECK(rig_set_split_freq(rig, RIG_VFO_CURR, 0) == -RIG_EINVAL);
    TEST_CHECK(smartsdr_mock_count(&m, "slice tune ") == 3);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune 0"));
    TEST_MSG("the receive slice must stay where it is");

    close_on_mock(rig, &m);
}


/* Setting a mode makes the radio reset that slice's filters to the mode's
 * default, so a width supplied in the same call has to be sent afterwards or it
 * is thrown away. Nothing pinned the order, and both commands are sent either
 * way, so presence alone cannot tell a working sequence from a broken one. */
void test_split_mode_sends_the_width_after_the_mode(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "slice create", "1");

    rig = open_on_mock(&m);
    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                 RIG_VFO_SUB) == RIG_OK);
    smartsdr_mock_forget(&m);

    TEST_CHECK(rig_set_split_mode(rig, RIG_VFO_SUB, RIG_MODE_LSB,
                                  2400) == RIG_OK);

    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 1 mode=LSB"));
    TEST_MSG("the transmit slice's mode must be set");
    TEST_CHECK(smartsdr_mock_saw(&m, "filt 1 0 2400"));
    TEST_MSG("the width must be sent");
    TEST_CHECK(smartsdr_mock_saw_before(&m, "mode=LSB", "filt 1"));
    TEST_MSG("the width must follow the mode; sent first the radio discards it");

    close_on_mock(rig, &m);
}


/* A width of NOCHANGE must not send a filter command at all -- sending one
 * would overwrite whatever the operator had set. */
void test_split_mode_without_a_width_leaves_the_filters_alone(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    smartsdr_mock_reply(&m, "slice create", "1");

    rig = open_on_mock(&m);
    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                 RIG_VFO_SUB) == RIG_OK);
    smartsdr_mock_forget(&m);

    TEST_CHECK(rig_set_split_mode(rig, RIG_VFO_SUB, RIG_MODE_USB,
                                  RIG_PASSBAND_NOCHANGE) == RIG_OK);

    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 1 mode=USB"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "filt 1"));
    TEST_MSG("no width was asked for, so none should have been sent");

    close_on_mock(rig, &m);
}


/* Enabling split when another slice already holds TX must preserve that
 * slice as the TX target through subsequent PTT, and disabling split must
 * update local TX state immediately without removing a pre-existing slice. */
void test_split_on_preserves_existing_tx_slice_through_ptt(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    split_t split = RIG_SPLIT_ON;
    vfo_t tx_vfo = RIG_VFO_SUB;
    int waited, ready = 0;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = open_on_mock(&m);
    priv = priv_of(rig);

    smartsdr_mock_push_status(&m, "slice 0 tx=0");
    smartsdr_mock_push_status(&m,
                              "slice 1 in_use=1 RF_frequency=14.200000 "
                              "client_handle=0x" SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB tx=1 active=0");

    for (waited = 0; waited < 1000 && !ready; waited += 10)
    {
        usleep(10 * 1000);
        smartsdr_state_lock(priv);
        ready = priv->slices[1].in_use && smartsdr_tx_slice(priv) == 1;
        smartsdr_state_unlock(priv);
    }

    TEST_ASSERT(ready);
    TEST_CHECK(rig_get_split_vfo(rig, RIG_VFO_CURR, &split, &tx_vfo) == RIG_OK);
    smartsdr_mock_forget(&m);

    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                 RIG_VFO_SUB) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice create"));

    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set 0 tx=1"));
    TEST_MSG("PTT reclaimed slice 0 instead of preserving pre-existing split slice 1");
    TEST_CHECK(smartsdr_mock_saw(&m, "xmit 1"));

    TEST_CHECK(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_OFF) == RIG_OK);
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_OFF,
                                 RIG_VFO_MAIN) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 0 tx=1"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove 1"));

    TEST_CHECK(rig_get_split_vfo(rig, RIG_VFO_CURR, &split, &tx_vfo)
               == RIG_OK);
    TEST_CHECK(split == RIG_SPLIT_OFF);
    TEST_MSG("split still read ON immediately after split-off");

    close_on_mock(rig, &m);
}


/* Removing a slice (in_use=0) must clear its stale tx flag and drop it from
 * smartsdr_tx_slice(). */
void test_removed_slice_clears_stale_tx_flag(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    int waited, ready = 0;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = open_on_mock(&m);
    priv = priv_of(rig);

    smartsdr_mock_push_status(&m, "slice 0 tx=0");
    smartsdr_mock_push_status(&m,
                              "slice 1 in_use=1 RF_frequency=14.200000 "
                              "client_handle=0x" SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB tx=1 active=0");

    for (waited = 0; waited < 1000 && !ready; waited += 10)
    {
        usleep(10 * 1000);
        smartsdr_state_lock(priv);
        ready = priv->slices[1].in_use && smartsdr_tx_slice(priv) == 1;
        smartsdr_state_unlock(priv);
    }

    TEST_ASSERT(ready);

    smartsdr_state_lock(priv);
    TEST_CHECK(smartsdr_tx_slice(priv) == 1);
    smartsdr_slice_info_absorb(priv, 1, "slice 1 in_use=0");
    TEST_CHECK(priv->slices[1].tx_order == 0);
    TEST_CHECK(smartsdr_tx_slice(priv) != 1);
    smartsdr_state_unlock(priv);

    close_on_mock(rig, &m);
}


/* If SmartSDR GUI moves tx=1 to a third slice while this rig is split on B,
 * split frequency tuning and PTT must still resolve the same slice instead of
 * tuning C and transmitting on B. */
void test_split_freq_and_ptt_stay_aligned_after_gui_moves_tx(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    struct smartsdr_priv_data *priv;
    int waited, ready = 0;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);

    rig = open_on_mock(&m);
    priv = priv_of(rig);

    smartsdr_mock_push_status(&m, "slice 0 tx=0");
    smartsdr_mock_push_status(&m,
                              "slice 1 in_use=1 RF_frequency=14.200000 "
                              "client_handle=0x" SMARTSDR_MOCK_HANDLE " index_letter=B mode=USB tx=1 active=0");

    for (waited = 0; waited < 1000 && !ready; waited += 10)
    {
        usleep(10 * 1000);
        smartsdr_state_lock(priv);
        ready = priv->slices[1].in_use && smartsdr_tx_slice(priv) == 1;
        smartsdr_state_unlock(priv);
    }

    TEST_ASSERT(ready);
    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                 RIG_VFO_SUB) == RIG_OK);

    /* GUI moves TX to slice 2 (C) while Hamlib's split slice is 1 (B). */
    smartsdr_mock_push_status(&m, "slice 1 tx=0");
    smartsdr_mock_push_status(&m,
                              "slice 2 in_use=1 RF_frequency=14.300000 "
                              "client_handle=0x" SMARTSDR_MOCK_HANDLE " index_letter=C mode=USB tx=1 active=0");

    ready = 0;

    for (waited = 0; waited < 1000 && !ready; waited += 10)
    {
        usleep(10 * 1000);
        smartsdr_state_lock(priv);
        ready = priv->slices[2].in_use && priv->slices[2].tx_order;
        smartsdr_state_unlock(priv);
    }

    TEST_ASSERT(ready);
    smartsdr_mock_forget(&m);

    TEST_CHECK(rig_set_split_freq(rig, RIG_VFO_CURR, 14251000) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 1 14.251000"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune 2"));
    TEST_MSG("split tuning targeted slice 2 while PTT targets slice 1");

    TEST_CHECK(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 1 tx=1"));
    TEST_CHECK(smartsdr_mock_saw(&m, "xmit 1"));
    TEST_CHECK(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_OFF) == RIG_OK);

    close_on_mock(rig, &m);
}


static void wait_for_slice_frequency(RIG *rig, int slice, double hz)
{
    struct smartsdr_priv_data *priv = priv_of(rig);
    int64_t deadline = smartsdr_now_ms() + 5000;
    int ready;

    do
    {
        smartsdr_state_lock(priv);
        ready = priv->slices[slice].in_use && priv->slices[slice].freq_hz == hz;
        smartsdr_state_unlock(priv);
        if (ready)
        {
            return;
        }
        usleep(10000);
    }
    while (smartsdr_now_ms() < deadline);
    TEST_ASSERT(ready);
}


static RIG *open_with_login_slice(struct smartsdr_mock *m, rig_model_t model)
{
    RIG *rig;

    smartsdr_mock_start(m);
    TEST_ASSERT(m->started);
    strcpy(m->slice_status, "slice 0 in_use=1 RF_frequency=10368.200000 "
           "client_handle=0xDEADBEEF mode=USB tx=1 active=1 txant=XVTA");
    smartsdr_mock_on_cmd_status(m, "sub slice all",
                                "slice 1 in_use=1 RF_frequency=14.100000 "
                                "client_handle=0x" SMARTSDR_MOCK_HANDLE
                                " mode=USB tx=1 active=1 txant=ANT1", 0, 0);
    rig = open_model_on_mock(m, model);
    TEST_ASSERT(rig_set_cache_timeout_ms(rig, HAMLIB_CACHE_ALL, 0) == RIG_OK);
    wait_for_slice_frequency(rig, 1, 14100000);
    smartsdr_mock_forget(m);
    return rig;
}


static void check_main(RIG *rig, split_t expected, freq_t freq)
{
    split_t split;
    vfo_t vfo, tx;
    freq_t current;

    TEST_ASSERT(rig_get_split_vfo(rig, RIG_VFO_CURR, &split, &tx) == RIG_OK);
    TEST_CHECK(split == expected);
    TEST_CHECK(tx == (expected == RIG_SPLIT_ON ? RIG_VFO_SUB : RIG_VFO_MAIN));
    TEST_ASSERT(rig_get_vfo(rig, &vfo) == RIG_OK);
    TEST_CHECK(vfo == RIG_VFO_MAIN);
    TEST_ASSERT(rig_get_freq(rig, RIG_VFO_CURR, &current) == RIG_OK);
    TEST_CHECK(current == freq);
}


static void test_login_slice_is_not_a_second_vfo(void)
{
    struct smartsdr_mock m;
    RIG *rig = open_with_login_slice(&m, RIG_MODEL_SMARTSDR);

    check_main(rig, RIG_SPLIT_OFF, 10368200000.0);
    TEST_CHECK(rig_vfo_op(rig, RIG_VFO_CURR, RIG_OP_TOGGLE) == -RIG_ENAVAIL);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice create"));
    TEST_ASSERT(rig_set_freq(rig, RIG_VFO_A, 10368100000.0) == RIG_OK);
    check_main(rig, RIG_SPLIT_OFF, 10368100000.0);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 0 10368.100000"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune 1"));
    close_on_mock(rig, &m);
}


static void test_sub_frequency_never_aliases_main(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    freq_t freq;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    rig = open_on_mock(&m);
    TEST_ASSERT(rig_set_cache_timeout_ms(rig, HAMLIB_CACHE_ALL, 0) == RIG_OK);
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_get_freq(rig, RIG_VFO_SUB, &freq) == -RIG_ENAVAIL);
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_SUB, 14230000) == -RIG_ENAVAIL);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice create"));
    check_main(rig, RIG_SPLIT_OFF, 14100000);

    smartsdr_mock_reply(&m, "slice create", "1");
    TEST_ASSERT(rig_set_split_freq(rig, RIG_VFO_CURR, 14230000) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 1 14.230000"));
    TEST_ASSERT(rig_set_freq(rig, RIG_VFO_SUB, 14240000) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 1 14.240000"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune 0"));
    check_main(rig, RIG_SPLIT_ON, 14100000);
    close_on_mock(rig, &m);
}


static void test_invalid_sub_mode_does_not_create_split(void)
{
    struct smartsdr_mock m;
    RIG *rig = open_with_login_slice(&m, RIG_MODEL_SMARTSDR);

    smartsdr_mock_reply(&m, "slice create", "2");
    TEST_CHECK(rig_set_mode(rig, RIG_VFO_SUB, RIG_MODE_WFM,
                            RIG_PASSBAND_NORMAL) == -RIG_EINVAL);
    TEST_CHECK(rig_set_split_mode(rig, RIG_VFO_CURR, RIG_MODE_WFM,
                                  RIG_PASSBAND_NORMAL) == -RIG_EINVAL);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice create"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set"));
    check_main(rig, RIG_SPLIT_OFF, 10368200000.0);
    close_on_mock(rig, &m);
}


static void test_refused_split_mode_preserves_routing(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    rig = open_on_mock(&m);
    TEST_ASSERT(rig_set_cache_timeout_ms(rig, HAMLIB_CACHE_ALL, 0) == RIG_OK);
    smartsdr_mock_reply(&m, "slice create", "1");
    smartsdr_mock_fail(&m, "slice set 1 mode=", "5000000D");
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_split_mode(rig, RIG_VFO_SUB, RIG_MODE_LSB,
                                  RIG_PASSBAND_NORMAL) == -RIG_ERJCTED);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 1"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set 1 tx=1"));
    check_main(rig, RIG_SPLIT_OFF, 14100000);

    smartsdr_mock_fail(&m, "filt 1 ", "5000000D");
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_split_freq_mode(rig, RIG_VFO_CURR, 14230000,
                                       RIG_MODE_LSB, 2400) == -RIG_ERJCTED);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 1"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set 1 tx=1"));
    check_main(rig, RIG_SPLIT_OFF, 14100000);

    smartsdr_mock_fail(&m, "slice tune 1 ", "5000000D");
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_split_freq_mode(rig, RIG_VFO_CURR, 14230000,
                                       RIG_MODE_LSB, 2400) == -RIG_ERJCTED);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 1"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set 1 mode="));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set 1 tx=1"));
    check_main(rig, RIG_SPLIT_OFF, 14100000);

    smartsdr_mock_fail(&m, NULL, NULL);
    smartsdr_mock_forget(&m);
    TEST_ASSERT(rig_set_split_mode(rig, RIG_VFO_SUB, RIG_MODE_LSB, 2400) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw_before(&m, "filt 1 0 2400", "slice set 1 tx=1"));
    check_main(rig, RIG_SPLIT_ON, 14100000);

    smartsdr_mock_fail(&m, "slice set 1 mode=", "5000000D");
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_split_mode(rig, RIG_VFO_SUB, RIG_MODE_USB,
                                  RIG_PASSBAND_NORMAL) == -RIG_ERJCTED);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove"));
    TEST_ASSERT(rig_set_split_freq(rig, RIG_VFO_CURR, 14240000) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 1 14.240000"));
    close_on_mock(rig, &m);
}


static void test_split_beside_another_station(void)
{
    struct smartsdr_mock m;
    RIG *rig = open_with_login_slice(&m, RIG_MODEL_SMARTSDR);
    vfo_t vfo;
    ptt_t ptt = RIG_PTT_OFF;
    char ping[] = "ping";

    check_main(rig, RIG_SPLIT_OFF, 10368200000.0);
    smartsdr_mock_reply(&m, "slice create", "2");
    smartsdr_mock_fail(&m, "slice set 0 active=1", "5000000D");
    TEST_ASSERT(rig_set_split_freq_mode(rig, RIG_VFO_CURR, 10368201500.0,
                                         RIG_MODE_PKTUSB, RIG_PASSBAND_NOCHANGE) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw_before(&m, "slice set 2 txant=XVTA", "slice set 2 tx=1"));
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 2 10368.201500"));
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 2 mode=DIGU"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set 0 active=1"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set 0 tx=1"));
    check_main(rig, RIG_SPLIT_ON, 10368200000.0);

    /* Keying while split beside another station targets our created slice 2
     * (DAX + xmit 1), never touching foreign slice 0, and get_ptt ignores
     * interlock transmissions from the other station. */
    smartsdr_mock_forget(&m);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "dax audio set 3 slice=2 tx=1"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "dax audio set 1 slice=0 tx=1"));
    TEST_CHECK(smartsdr_mock_saw(&m, "xmit 1"));
    smartsdr_mock_push_status(&m,
                              "interlock tx_client_handle=0xDEADBEEF "
                              "state=TRANSMITTING source=SW");
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    TEST_CHECK(rig_get_ptt(rig, RIG_VFO_CURR, &ptt) == RIG_OK);
    TEST_CHECK(ptt == RIG_PTT_OFF);
    smartsdr_mock_push_status(&m,
                              "interlock tx_client_handle=0x"
                              SMARTSDR_MOCK_HANDLE
                              " state=TRANSMITTING source=SW");
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    TEST_CHECK(rig_get_ptt(rig, RIG_VFO_CURR, &ptt) == RIG_OK);
    TEST_CHECK(ptt == RIG_PTT_ON);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_OFF) == RIG_OK);

    smartsdr_mock_fail(&m, NULL, NULL);
    smartsdr_mock_on_cmd_status(&m, "slice set 2 active=1", "slice 2 active=1", 0, 0);
    smartsdr_mock_on_cmd_status(&m, "slice set 0 active=1", "slice 0 active=1", 0, 0);
    TEST_ASSERT(rig_set_vfo(rig, RIG_VFO_SUB) == RIG_OK);
    TEST_ASSERT(rig_get_vfo(rig, &vfo) == RIG_OK);
    TEST_CHECK(vfo == RIG_VFO_SUB);
    TEST_ASSERT(rig_set_vfo(rig, RIG_VFO_MAIN) == RIG_OK);
    check_main(rig, RIG_SPLIT_ON, 10368200000.0);

    smartsdr_mock_fail(&m, "slice set 0 tx=1", "5000000D");
    smartsdr_mock_forget(&m);
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_OFF,
                                  RIG_VFO_MAIN) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set 0 tx=1"));
    TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 2"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove 1"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune 1"));
    smartsdr_mock_push_status(&m, "slice 1 tx=1 active=1 RF_frequency=14.125");
    wait_for_slice_frequency(rig, 1, 14125000);
    check_main(rig, RIG_SPLIT_OFF, 10368200000.0);

    /* Back in simplex on foreign slice 0, PTT must refuse rather than keying
     * our login slice 1 on 14.125 MHz. */
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == -RIG_ENAVAIL);
    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit 1"));
    close_on_mock(rig, &m);
}


/* If foreign Main disappears while slice set <created> tx=1 is in flight,
 * split creation must reject and clean up the created slice rather than
 * attaching split to a gone or replaced Main receiver. */
static void test_foreign_main_loss_during_split_create_cleans_up(void)
{
    struct smartsdr_mock m;
    RIG *rig = open_with_login_slice(&m, RIG_MODEL_SMARTSDR);
    split_t split = RIG_SPLIT_ON;
    vfo_t tx_vfo = RIG_VFO_SUB;

    smartsdr_mock_reply(&m, "slice create", "2");
    smartsdr_mock_on_cmd_status(&m, "slice set 2 tx=1",
                                "slice 0 in_use=0", 0, 0);
    smartsdr_mock_forget(&m);

    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                 RIG_VFO_SUB) == -RIG_ENAVAIL);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 2"));
    TEST_ASSERT(rig_get_split_vfo(rig, RIG_VFO_CURR, &split, &tx_vfo) == RIG_OK);
    TEST_CHECK(split == RIG_SPLIT_OFF);
    close_on_mock(rig, &m);
}


/* If Main learns a foreign owner mid-split-create, the backend must re-check
 * ownership before sending cross-client active=1. */
static void test_main_foreign_owner_learned_during_split_create(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    strcpy(m.slice_status, "slice 0 in_use=1 RF_frequency=10368.200000 "
           "mode=DIGU tx=1 active=1 txant=XVTA");
    rig = open_model_on_mock(&m, RIG_MODEL_SMARTSDR);
    TEST_ASSERT(rig_set_cache_timeout_ms(rig, HAMLIB_CACHE_ALL, 0) == RIG_OK);
    smartsdr_mock_reply(&m, "slice create", "2");
    smartsdr_mock_on_cmd_status(&m, "slice create",
                                "slice 0 client_handle=0xDEADBEEF", 0, 0);
    smartsdr_mock_fail(&m, "slice set 0 active=1", "5000000D");
    smartsdr_mock_forget(&m);

    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set 0 active=1"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set 0 tx=1"));
    check_main(rig, RIG_SPLIT_ON, 10368200000.0);
    close_on_mock(rig, &m);
}


/* If removing the owned split slice fails on foreign-Main teardown, live split
 * routing must stay intact so the backend matches the radio and retry works. */
static void test_failed_foreign_split_teardown_preserves_routing(void)
{
    struct smartsdr_mock m;
    RIG *rig = open_with_login_slice(&m, RIG_MODEL_SMARTSDR);

    smartsdr_mock_reply(&m, "slice create", "2");
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    check_main(rig, RIG_SPLIT_ON, 10368200000.0);

    smartsdr_mock_fail(&m, "slice remove 2", "5000000D");
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_OFF,
                                 RIG_VFO_MAIN) != RIG_OK);
    check_main(rig, RIG_SPLIT_ON, 10368200000.0);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_OFF) == RIG_OK);

    smartsdr_mock_fail(&m, NULL, NULL);
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_OFF,
                                  RIG_VFO_MAIN) == RIG_OK);
    check_main(rig, RIG_SPLIT_OFF, 10368200000.0);
    close_on_mock(rig, &m);
}


static void test_configured_split_beside_another_station(void)
{
    struct smartsdr_mock m;
    RIG *rig = open_with_login_slice(&m, RIG_MODEL_SMARTSDR);
    vfo_t vfo;

    TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "split_slice"), "B") == RIG_OK);
    check_main(rig, RIG_SPLIT_ON, 10368200000.0);
    TEST_ASSERT(rig_set_vfo(rig, RIG_VFO_SUB) == RIG_OK);
    smartsdr_mock_fail(&m, "slice set 0 active=1", "5000000D");
    TEST_CHECK(rig_set_vfo(rig, RIG_VFO_MAIN) != RIG_OK);
    TEST_ASSERT(rig_get_vfo(rig, &vfo) == RIG_OK);
    TEST_CHECK(vfo == RIG_VFO_SUB);
    smartsdr_mock_fail(&m, NULL, NULL);
    TEST_ASSERT(rig_set_vfo(rig, RIG_VFO_MAIN) == RIG_OK);
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_OFF,
                                  RIG_VFO_MAIN) == RIG_OK);
    check_main(rig, RIG_SPLIT_OFF, 10368200000.0);
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    TEST_ASSERT(rig_set_split_freq(rig, RIG_VFO_CURR, 10368100000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 1 10368.100000"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice create"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "txant="));
    close_on_mock(rig, &m);
}


static void test_main_slice_loss_discards_split(void)
{
    struct smartsdr_mock m;
    RIG *rig = open_with_login_slice(&m, RIG_MODEL_SMARTSDR);
    freq_t freq;
    char ping[] = "ping";

    TEST_ASSERT(rig_set_cache_timeout_ms(rig, HAMLIB_CACHE_ALL, 60000) == RIG_OK);
    smartsdr_mock_reply(&m, "slice create", "2");
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    check_main(rig, RIG_SPLIT_ON, 10368200000.0);
    TEST_ASSERT(rig_set_vfo(rig, RIG_VFO_SUB) == RIG_OK);
    smartsdr_mock_push_status(&m, "slice 0 in_use=0");
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    TEST_CHECK(rig_get_freq(rig, RIG_VFO_A, &freq) != RIG_OK);
    TEST_CHECK(rig_get_freq(rig, RIG_VFO_CURR, &freq) != RIG_OK);
    TEST_CHECK(rig_vfo_op(rig, RIG_VFO_CURR, RIG_OP_TOGGLE) == -RIG_ENAVAIL);
    smartsdr_mock_push_status(&m, "slice 0 in_use=1 client_handle=0xCAFECAFE "
                              "RF_frequency=28.074000 tx=1 active=1 mode=USB");
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    check_main(rig, RIG_SPLIT_OFF, 28074000);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune"));
    close_on_mock(rig, &m);
}


void test_multiflex_split_respects_slice_owner(void)
{
    struct smartsdr_mock m;
    split_t split;
    vfo_t tx_vfo;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    rig = open_on_mock(&m);
    smartsdr_mock_reply(&m, "slice create", "2");
    smartsdr_mock_push_status(&m, "slice 1 in_use=1 RF_frequency=7.125 "
                              "client_handle=0xDEADBEEF tx=1");
    wait_for_slice_frequency(rig, 1, 7125000);
    TEST_CHECK(rig_get_split_vfo(rig, RIG_VFO_CURR, &split, &tx_vfo) == RIG_OK);
    TEST_CHECK(split == RIG_SPLIT_OFF);
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 2 tx=1"));
    TEST_CHECK(rig_set_split_freq(rig, RIG_VFO_CURR, 14251000) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 2 14.251000"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune 1"));
    close_on_mock(rig, &m);
}


void test_split_tracks_owner_reported_after_tx(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    rig = open_on_mock(&m);
    smartsdr_mock_push_status(&m, "slice 1 in_use=1 tx=1");
    smartsdr_mock_push_status(&m, "slice 2 in_use=1 tx=1");
    smartsdr_mock_push_status(&m, "slice 2 client_handle=0x" SMARTSDR_MOCK_HANDLE);
    smartsdr_mock_push_status(&m, "slice 1 client_handle=0x" SMARTSDR_MOCK_HANDLE
                              " RF_frequency=7.125");
    wait_for_slice_frequency(rig, 1, 7125000);
    smartsdr_mock_forget(&m);
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    TEST_CHECK(rig_set_split_freq(rig, RIG_VFO_CURR, 14251000) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 2 14.251000"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice create"));
    close_on_mock(rig, &m);
}


void test_reopen_discards_previous_split_selection(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    rig = open_on_mock(&m);
    smartsdr_mock_push_status(&m, "slice 1 in_use=1 tx=1 RF_frequency=7.125 "
                              "client_handle=0x" SMARTSDR_MOCK_HANDLE);
    wait_for_slice_frequency(rig, 1, 7125000);
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    TEST_ASSERT(rig_close(rig) == RIG_OK);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    smartsdr_mock_reply(&m, "slice create", "2");
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 2 tx=1"));
    close_on_mock(rig, &m);
}


void test_failed_split_assignment_releases_slice_and_can_retry(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    rig = open_on_mock(&m);
    smartsdr_mock_reply(&m, "slice create", "1");
    smartsdr_mock_fail(&m, "slice set 1 tx=1", "5000000D");
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) != RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 1"));

    smartsdr_mock_reply(&m, "slice create", "2");
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 2 tx=1"));
    close_on_mock(rig, &m);
}


void test_split_recreates_removed_slice_after_foreign_reuse(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    rig = open_on_mock(&m);
    smartsdr_mock_reply(&m, "slice create", "1");
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    smartsdr_mock_push_status(&m, "slice 1 in_use=0");
    smartsdr_mock_push_status(&m, "slice 0 tx=1");
    smartsdr_mock_push_status(&m, "slice 1 in_use=1 RF_frequency=7.125 "
                              "client_handle=0xDEADBEEF tx=0");
    wait_for_slice_frequency(rig, 1, 7125000);
    smartsdr_mock_reply(&m, "slice create", "2");
    smartsdr_mock_forget(&m);
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 2 tx=1"));
    TEST_CHECK(rig_set_split_freq(rig, RIG_VFO_CURR, 14251000) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 2 14.251000"));
    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_OFF,
                                 RIG_VFO_MAIN) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove 1"));
    close_on_mock(rig, &m);
}


void test_split_create_preserves_txant_and_restores_main_active(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    vfo_t vfo = RIG_VFO_NONE;
    freq_t freq = 0;
    ant_t curr = RIG_ANT_NONE, tx = RIG_ANT_NONE, rx = RIG_ANT_NONE;
    value_t opt = {0};

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    strcpy(m.slice_status, "slice 0 in_use=1 RF_frequency=14.074000 mode=DIGU "
           "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
           "rxant=RX_A txant=ANT2 ant_list=ANT1,ANT2,RX_A,XVTA,XVTB "
           "tx_ant_list=ANT1,ANT2,XVTA,XVTB");
    smartsdr_mock_reply(&m, "slice create", "1");

    rig = open_on_mock(&m);
    smartsdr_mock_forget(&m);

    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice create freq=14.074000 ant=RX_A mode=DIGU"));
    TEST_CHECK(smartsdr_mock_saw_before(&m, "slice set 1 txant=ANT2",
                                        "slice set 1 tx=1"));
    TEST_CHECK(smartsdr_mock_saw_before(&m, "slice set 1 tx=1",
                                        "slice set 0 active=1"));

    TEST_CHECK(rig_set_split_freq(rig, RIG_VFO_CURR, 14073000.0) == RIG_OK);
    TEST_CHECK(rig_get_vfo(rig, &vfo) == RIG_OK);
    TEST_CHECK(vfo == RIG_VFO_MAIN);
    TEST_MSG("split creation must keep active VFO on Main, got %s",
             rig_strvfo(vfo));

    TEST_CHECK(rig_get_freq(rig, RIG_VFO_CURR, &freq) == RIG_OK);
    TEST_CHECK(freq == 14074000.0);
    TEST_MSG("RIG_VFO_CURR freq drifted to %.0f", freq);

    TEST_CHECK(rig_get_ant(rig, RIG_VFO_CURR, RIG_ANT_CURR, &opt,
                           &curr, &tx, &rx) == RIG_OK);
    TEST_CHECK(curr == RIG_ANT_3 && rx == RIG_ANT_3 && tx == RIG_ANT_2);
    TEST_MSG("antennas curr/rx/tx=%d/%d/%d, expected RX_A/RX_A/ANT2",
             curr, rx, tx);

    close_on_mock(rig, &m);
}


void test_split_create_skips_txant_when_bound_txant_unknown(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    strcpy(m.slice_status, "slice 0 in_use=1 RF_frequency=14.074000 mode=DIGU "
           "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 rxant=RX_A");
    smartsdr_mock_reply(&m, "slice create", "1");

    rig = open_on_mock(&m);
    smartsdr_mock_forget(&m);

    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "txant="));
    TEST_CHECK(smartsdr_mock_saw_before(&m, "slice set 1 tx=1",
                                        "slice set 0 active=1"));

    close_on_mock(rig, &m);
}


void test_split_create_rolls_back_on_txant_or_active_refusal(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    split_t split = RIG_SPLIT_ON;
    vfo_t tx_vfo = RIG_VFO_SUB;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    strcpy(m.slice_status, "slice 0 in_use=1 RF_frequency=14.074000 mode=DIGU "
           "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=1 active=1 "
           "rxant=RX_A txant=ANT2 tx_ant_list=ANT1,ANT2");
    rig = open_on_mock(&m);

    smartsdr_mock_reply(&m, "slice create", "1");
    smartsdr_mock_fail(&m, "slice set 1 txant=ANT2", "5000000D");
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                 RIG_VFO_SUB) != RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set 1 tx=1"));
    TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 1"));
    TEST_CHECK(rig_get_split_vfo(rig, RIG_VFO_CURR, &split, &tx_vfo) == RIG_OK);
    TEST_CHECK(split == RIG_SPLIT_OFF);

    smartsdr_mock_reply(&m, "slice create", "2");
    smartsdr_mock_fail(&m, "slice set 0 active=1", "5000000D");
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                 RIG_VFO_SUB) != RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 2 txant=ANT2"));
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 2 tx=1"));
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 0 tx=1"));
    TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 2"));
    TEST_CHECK(rig_get_split_vfo(rig, RIG_VFO_CURR, &split, &tx_vfo) == RIG_OK);
    TEST_CHECK(split == RIG_SPLIT_OFF);

    close_on_mock(rig, &m);
}


void test_split_reuse_leaves_existing_slice_txant_and_active_alone(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    ant_t curr = RIG_ANT_NONE, tx = RIG_ANT_NONE, rx = RIG_ANT_NONE;
    value_t opt = {0};

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    strcpy(m.slice_status, "slice 0 in_use=1 RF_frequency=14.074000 mode=DIGU "
           "client_handle=0x" SMARTSDR_MOCK_HANDLE " tx=0 active=1 "
           "rxant=RX_A txant=ANT2 tx_ant_list=ANT1,ANT2");
    smartsdr_mock_push_status(&m, "slice 1 in_use=1 RF_frequency=14.200000 "
                              "client_handle=0x" SMARTSDR_MOCK_HANDLE " mode=USB "
                              "tx=1 active=0 rxant=ANT1 txant=XVTA "
                              "tx_ant_list=ANT1,XVTA");

    rig = open_on_mock(&m);
    wait_for_slice_frequency(rig, 1, 14200000);
    smartsdr_mock_forget(&m);

    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice create"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "txant="));
    TEST_CHECK(!smartsdr_mock_saw(&m, "active="));

    TEST_CHECK(rig_get_ant(rig, RIG_VFO_CURR, RIG_ANT_CURR, &opt,
                           &curr, &tx, &rx) == RIG_OK);
    TEST_CHECK(rx == RIG_ANT_3 && tx == RIG_ANT_4);

    close_on_mock(rig, &m);
}


static void test_receive_iq_simplex_and_rig_split_with_foreign_slice(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    char path[64];
    split_t split = RIG_SPLIT_ON;
    vfo_t tx_vfo = RIG_VFO_NONE;
    ant_t curr = RIG_ANT_NONE, tx = RIG_ANT_NONE, rx = RIG_ANT_NONE;
    value_t opt = {0};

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
        "slice 1 in_use=1 RF_frequency=14.074000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=DIGU pan=0x40000001 "
        "tx=1 active=1 rxant=RX_A txant=ANT2 tx_ant_list=ANT1,ANT2", 0, 0);
    smartsdr_mock_on_cmd_status(
        &m, "sub slice 1",
        "slice 1 in_use=1 RF_frequency=14.074000 client_handle=0x"
        SMARTSDR_MOCK_HANDLE " index_letter=B mode=DIGU pan=0x40000001 "
        "tx=1 active=1 rxant=RX_A txant=ANT2 tx_ant_list=ANT1,ANT2", 0, 0);

    rig = rig_init(RIG_MODEL_SMARTSDR_IQ);
    TEST_ASSERT(rig != NULL);
    smartsdr_mock_pathname(&m, path, sizeof(path));
    rig_set_conf(rig, rig_token_lookup(rig, "rig_pathname"), path);
    rig_set_conf(rig, rig_token_lookup(rig, "timeout"), "200");
    rig_set_conf(rig, rig_token_lookup(rig, "retry"), "0");
    rig_set_conf(rig, rig_token_lookup(rig, "timeout_retry"), "0");
    TEST_ASSERT(rig_open(rig) == RIG_OK);

    /* Simplex / Fake It start: single owned slice with TX on itself. */
    TEST_CHECK(rig_get_split_vfo(rig, RIG_VFO_CURR, &split, &tx_vfo) == RIG_OK);
    TEST_CHECK(split == RIG_SPLIT_OFF);
    TEST_CHECK(rig_get_ant(rig, RIG_VFO_CURR, RIG_ANT_CURR, &opt,
                           &curr, &tx, &rx) == RIG_OK);
    TEST_CHECK(rx == RIG_ANT_3 && tx == RIG_ANT_2);

    /* Rig split creates a second slice (C) without touching foreign Slice A. */
    smartsdr_mock_reply(&m, "slice create", "2");
    smartsdr_mock_forget(&m);
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice create"));
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 2 txant=ANT2"));
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 2 tx=1"));
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 1 active=1"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set 0 "));

    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_split_freq(rig, RIG_VFO_CURR, 14075500.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 2 14.075500"));
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14074000.0) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 1 14.074000"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune 0 "));

    /* Calling rig_get_split_vfo first populates the frontend split cache;
     * rig_set_split_vfo must still reach the backend for RIG_MODEL_SMARTSDR_IQ. */
    TEST_CHECK(rig_get_split_vfo(rig, RIG_VFO_CURR, &split, &tx_vfo) == RIG_OK);
    TEST_CHECK(split == RIG_SPLIT_ON);
    smartsdr_mock_forget(&m);
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_OFF,
                                  RIG_VFO_MAIN) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice set 1 tx=1"));
    TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 2"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove 0"));

    close_on_mock(rig, &m);
}


/* ================================================================== */
/* Working for the station of a SmartSDR                               */
/* ================================================================== */

#define STATION       "0x1C78FD60"
#define OTHER_STATION "0x2B000001"
#define STATION_A     "slice 0 in_use=1 RF_frequency=14.074000 client_handle=" \
                      STATION " index_letter=A mode=DIGU txant=ANT1 active=1 "
#define STATION_C     "slice 5 in_use=1 RF_frequency=14.075000 client_handle=" \
                      STATION " index_letter=C mode=DIGU txant=ANT1 "
#define ON_THE_AIR    "interlock state=TRANSMITTING tx_client_handle="

static RIG *rig_for_model(struct smartsdr_mock *m, rig_model_t model,
                          const char *station)
{
    RIG *rig = rig_init(model);
    char path[64];

    TEST_ASSERT(rig != NULL);
    smartsdr_mock_pathname(m, path, sizeof(path));
    rig_set_conf(rig, rig_token_lookup(rig, "rig_pathname"), path);
    rig_set_conf(rig, rig_token_lookup(rig, "timeout"), MOCK_TIMEOUT_MS);
    rig_set_conf(rig, rig_token_lookup(rig, "retry"), "0");
    rig_set_conf(rig, rig_token_lookup(rig, "timeout_retry"), "0");
    rig_set_conf(rig, rig_token_lookup(rig, "liveness_timeout"),
                 MOCK_LIVENESS_MS);
    TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "station"), station)
                == RIG_OK);
    return rig;
}


static RIG *rig_for_station(struct smartsdr_mock *m, const char *station)
{
    return rig_for_model(m, RIG_MODEL_SMARTSDR_A, station);
}


/* The radio as a connection finds it: slice A, and what else is given. */
static void set_station(struct smartsdr_mock *m, const char *slice_a,
                        const char *slice_c, const char *interlock)
{
    smartsdr_mock_clear_cmd_status(m);
    smartsdr_mock_station(m, STATION, "HERE", "127.0.0.1");
    strcpy(m->slice_status, slice_a);
    if (slice_c)
    {
        smartsdr_mock_on_cmd_status(m, "sub slice all", slice_c, 0, 0);
    }
    if (interlock)
    {
        smartsdr_mock_on_cmd_status(m, "sub slice all", interlock, 0, 0);
    }
}


static RIG *open_attached(struct smartsdr_mock *m)
{
    RIG *rig = rig_for_station(m, "");

    TEST_ASSERT(rig_open(rig) == RIG_OK);
    TEST_ASSERT(priv_of(rig)->attached_handle != 0U);
    return rig;
}


static void start_station(struct smartsdr_mock *m)
{
    smartsdr_mock_start(m);
    TEST_ASSERT(m->started);
    set_station(m, STATION_A "tx=1", NULL, NULL);
    smartsdr_mock_reply(m, "slice create", "5");
    smartsdr_mock_reply(m, "stream create", "0x84000001");
}


static void test_station_choice(void)
{
    static char host[256];
    static const struct
    {
        const char *name, *ip, *other_ip, *setting, *bound, *station, *program,
                   *program2;
    } cases[] =
    {
        { "alone, here",            "127.0.0.1", NULL,        "",      STATION },
        { "alone, elsewhere",       "192.0.2.1", NULL,        "",      NULL },
        { "alone, named",           "192.0.2.1", NULL,        "first", STATION },
        { "alone, another named",   "127.0.0.1", NULL,        "THIRD", NULL },
        { "two, second here",       "192.0.2.1", "127.0.0.1", "",      OTHER_STATION },
        { "two, first named",       "192.0.2.1", "127.0.0.1", "FIRST", STATION },
        { "two, neither here",      "192.0.2.1", "192.0.2.2", "",      NULL },
        { "two, both here",         "127.0.0.1", "127.0.0.1", "",      NULL },
        { "here by name",           "192.0.2.1", NULL,        "",      STATION, host },
        { "accented name",          "192.0.2.1", NULL,        "B\xC3\x9CRO", STATION, "B\xC3\x9CRO" },
        { "part of a name",         "192.0.2.1", NULL,        "B",     NULL, "B\xC3\x9CRO" },
        { "elsewhere, DAX here", "192.0.2.1", NULL, "", STATION, NULL,
          "stream 0x0400000A type=dax_rx dax_channel=1 slice=A client_handle=0x0DA00001 ip=127.0.0.1" },
        { "elsewhere, DAX there", "192.0.2.1", NULL, "", NULL, NULL,
          "stream 0x0400000A type=dax_rx dax_channel=1 slice=A client_handle=0x0DA00001 ip=192.0.2.1" },
        { "elsewhere, DAX unused", "192.0.2.1", NULL, "", NULL, NULL,
          "stream 0x0400000A type=dax_rx dax_channel=1 slice=   client_handle=0x0DA00001 ip=127.0.0.1" },
        { "elsewhere, DAX TX here", "192.0.2.1", NULL, "", STATION, NULL,
          "stream 0x84000001 type=dax_tx client_handle=0x0DA00001 tx=1 ip=127.0.0.1" },
        { "elsewhere, DAX TX here, not active", "192.0.2.1", NULL, "", STATION, NULL,
          "stream 0x84000001 type=dax_tx client_handle=0x0DA00001 tx=0 ip=127.0.0.1" },
        { "elsewhere, DAX IQ here", "192.0.2.1", NULL, "", NULL, NULL,
          "stream 0x20000000 type=dax_iq daxiq_channel=1 client_handle=0x0DA00001 ip=127.0.0.1" },
        { "elsewhere, TX of another Hamlib, then DAX", "192.0.2.1", NULL, "", STATION, NULL,
          "stream 0x84000001 type=dax_tx client_handle=0x0DA00002 tx=1 ip=127.0.0.1",
          "stream 0x84000002 type=dax_tx client_handle=0x0DA00001 tx=0 ip=127.0.0.1" },
        { "elsewhere, DAX TX there", "192.0.2.1", NULL, "", NULL, NULL,
          "stream 0x84000001 type=dax_tx client_handle=0x0DA00001 tx=1 ip=192.0.2.1" },
        { "elsewhere, TX of another Hamlib", "192.0.2.1", NULL, "", NULL, NULL,
          "stream 0x84000001 type=dax_tx client_handle=0x0DA00002 tx=1 ip=127.0.0.1" },
        { "elsewhere, DAX here, another named", "192.0.2.1", NULL, "THIRD", NULL, NULL,
          "stream 0x0400000A type=dax_rx dax_channel=1 slice=A client_handle=0x0DA00001 ip=127.0.0.1" },
        { "two, neither here, DAX here", "192.0.2.1", "192.0.2.2", "", NULL, NULL,
          "stream 0x0400000A type=dax_rx dax_channel=1 slice=A client_handle=0x0DA00001 ip=127.0.0.1" },
        { "two, second here, DAX here", "192.0.2.1", "127.0.0.1", "", OTHER_STATION, NULL,
          "stream 0x0400000A type=dax_rx dax_channel=1 slice=A client_handle=0x0DA00001 ip=127.0.0.1" },
        { "elsewhere, own slice of another Hamlib", "192.0.2.1", NULL, "", NULL, NULL,
          "stream 0x0400000A type=dax_rx dax_channel=1 slice=A client_handle=0x0DA00002 ip=127.0.0.1" },
    };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        struct smartsdr_mock m;
        RIG *rig;
        char bind[64];

        TEST_CASE(cases[i].name);
        smartsdr_mock_start(&m);
        TEST_ASSERT(m.started);
        TEST_ASSERT(gethostname(host, sizeof(host) - 1) == 0);
        host[strcspn(host, ".")] = '\0';    /* SmartSDR's name has no domain */
        smartsdr_mock_station(&m, STATION, cases[i].station ? cases[i].station
                              : "FIRST", cases[i].ip);
        if (cases[i].program)
        {
            smartsdr_mock_on_cmd_status(&m, "sub audio all", cases[i].program, 0, 0);
            smartsdr_mock_on_cmd_status(&m, "sub client all",
                                        "client 0x0DA00002 connected client_id=ID-H "
                                        "program=Hamlib station=Hamlib", 0, 0);
        }
        if (cases[i].program2)
        {
            smartsdr_mock_on_cmd_status(&m, "sub audio all", cases[i].program2, 0, 0);
        }
        strcpy(m.slice_status, STATION_A "tx=1");
        if (cases[i].other_ip)
        {
            smartsdr_mock_station(&m, OTHER_STATION, "SECOND", cases[i].other_ip);
            smartsdr_mock_on_cmd_status(&m, "sub slice all",
                                        "slice 2 in_use=1 RF_frequency=7.074000 "
                                        "client_handle=" OTHER_STATION
                                        " index_letter=A mode=DIGU tx=1", 0, 0);
        }
        rig = rig_for_station(&m, cases[i].setting);

        if (cases[i].bound)
        {
            snprintf(bind, sizeof(bind), "client bind client_id=ID-%s", cases[i].bound);
            TEST_CHECK(rig_open(rig) == RIG_OK);
            TEST_CHECK(smartsdr_mock_saw(&m, bind));
            TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 7076000) == RIG_OK);
            TEST_CHECK(smartsdr_mock_saw(&m, strcmp(cases[i].bound, STATION) == 0
                                         ? "slice tune 0" : "slice tune 2"));
            rig_close(rig);
        }
        else
        {
            TEST_CHECK(rig_open(rig) != RIG_OK);
            TEST_CHECK(!smartsdr_mock_saw(&m, "client bind"));
        }
        TEST_CHECK(!smartsdr_mock_saw(&m, "client gui"));
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
    }
}


/* DAX has to be there each time the rig opens, and the station has to have said
 * which program it is. */
static void test_station_elsewhere_reopened(void)
{
    static const char dax[] = "stream 0x84000001 type=dax_tx "
                              "client_handle=0x0DA00001 tx=1 ip=127.0.0.1";
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    strcpy(m.slice_status, STATION_A "tx=1");
    smartsdr_mock_station(&m, STATION, "FIRST", "192.0.2.1");
    smartsdr_mock_on_cmd_status(&m, "sub audio all", dax, 0, 0);
    rig = rig_for_station(&m, "");
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    rig_close(rig);

    smartsdr_mock_clear_cmd_status(&m);
    smartsdr_mock_station(&m, STATION, "FIRST", "192.0.2.1");
    TEST_CHECK(rig_open(rig) != RIG_OK);
    TEST_MSG("DAX of an earlier connection was still counted");
    rig_cleanup(rig);

    smartsdr_mock_clear_cmd_status(&m);
    smartsdr_mock_on_cmd_status(&m, "sub client all", "client " STATION
                                " connected local_ptt=0 client_id=ID-" STATION, 0, 0);
    smartsdr_mock_on_cmd_status(&m, "sub audio all", dax, 0, 0);
    rig = rig_for_station(&m, "");
    TEST_CHECK(rig_open(rig) != RIG_OK);
    TEST_MSG("joined a client that had not named its program");
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* The operator may have put the transmitter on another slice meanwhile. */
static void test_attached_split_off_leaves_the_transmitter(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    split_t split;
    vfo_t tx;

    start_station(&m);
    rig = open_attached(&m);
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_OFF,
                                 RIG_VFO_MAIN) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 5"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "tx=1"));
    TEST_CHECK(rig_get_split_vfo(rig, RIG_VFO_CURR, &split, &tx) == RIG_OK);
    TEST_CHECK(split == RIG_SPLIT_OFF);
    close_on_mock(rig, &m);
}


static void test_attached_refused_ptt(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    start_station(&m);
    rig = open_attached(&m);
    smartsdr_mock_fail(&m, "xmit 1", "50000043");
    TEST_CHECK(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) != RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "xmit 1"));
    rig_close(rig);
    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit 0"));
    TEST_MSG("closing unkeyed a station this rig had not keyed");
    rig_cleanup(rig);

    smartsdr_mock_fail(&m, NULL, NULL);
    rig = open_attached(&m);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    smartsdr_mock_fail(&m, "xmit 0", "50000043");
    TEST_CHECK(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_OFF) != RIG_OK);
    smartsdr_mock_fail(&m, NULL, NULL);
    smartsdr_mock_forget(&m);
    rig_close(rig);
    TEST_CHECK(smartsdr_mock_saw(&m, "xmit 0"));
    TEST_MSG("the station was left keyed");
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void lose_connection(struct smartsdr_mock *m, RIG *rig, int seconds_ago)
{
    int waited;

    smartsdr_mock_disconnect(m);
    for (waited = 0; waited < 5000 && !priv_of(rig)->session_lost; waited += 10)
    {
        usleep(10000);
    }
    TEST_ASSERT(priv_of(rig)->session_lost);
    priv_of(rig)->session_lost_ms -= seconds_ago * 1000;
    rig_close(rig);
    rig_cleanup(rig);
}


struct late_interlock
{
    struct smartsdr_mock *mock;
    const char *line;
};

/* The real radio may say who transmits after the last answer of the login. */
static void *tell_late(void *arg)
{
    struct late_interlock *update = arg;

    if (smartsdr_mock_wait_for(update->mock, "version", 1, 5000))
    {
        usleep(200 * 1000);
        smartsdr_mock_push_status(update->mock, update->line);
    }
    return NULL;
}


static int not_told;

static int count_not_told(enum rig_debug_level_e level, rig_ptr_t arg,
                          const char *format, va_list ap)
{
    (void)level;
    (void)arg;
    (void)ap;
    not_told += strstr(format, "does not say whether") != NULL;
    return RIG_OK;
}


static void test_station_left_keyed(void)
{
    static const struct
    {
        const char *name, *slice_a, *interlock;
        int unkeyed, seconds_ago;
        const char *late;
    } cases[] =
    {
        { "still on the air",   STATION_A "tx=1", ON_THE_AIR STATION, 1 },
        { "told late",          STATION_A "tx=1", NULL, 1, 0, ON_THE_AIR STATION },
        { "TX flag late",       STATION_A, ON_THE_AIR STATION, 1, 0, "slice 0 tx=1" },
        { "handle late",        STATION_A "tx=1", "interlock state=TRANSMITTING",
          1, 0, "interlock tx_client_handle=" STATION },
        { "state late",         STATION_A "tx=1", "interlock tx_client_handle=" STATION,
          1, 0, "interlock state=TRANSMITTING" },
        { "lost long ago",      STATION_A "tx=1", ON_THE_AIR STATION, 0, 180 },
        { "receiving again",    STATION_A "tx=1", "interlock tx_client_handle=" STATION " state=READY", 0 },
        { "another station",    STATION_A "tx=1", ON_THE_AIR OTHER_STATION, 0 },
        { "on another slice",   STATION_A "tx=0", ON_THE_AIR STATION, 0 },
    };
    struct smartsdr_mock m;
    struct late_interlock update = { &m, NULL };
    pthread_t teller;
    RIG *rig;
    size_t i;

    start_station(&m);

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        TEST_CASE(cases[i].name);
        set_station(&m, STATION_A "tx=1", NULL, NULL);
        rig = open_attached(&m);
        TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
        lose_connection(&m, rig, cases[i].seconds_ago);

        set_station(&m, cases[i].slice_a, NULL, cases[i].interlock);
        smartsdr_mock_forget(&m);
        if (cases[i].late)
        {
            update.line = cases[i].late;
            TEST_ASSERT(pthread_create(&teller, NULL, tell_late, &update) == 0);
        }
        not_told = 0;
        rig_set_debug_callback(count_not_told, NULL);
        rig = open_attached(&m);
        TEST_CHECK(not_told == 0);
        TEST_CHECK(smartsdr_mock_saw(&m, "xmit 0") == cases[i].unkeyed);
        if (cases[i].late)
        {
            pthread_join(teller, NULL);
        }
        rig_close(rig);
        rig_set_debug_callback(NULL, NULL);
        rig_cleanup(rig);

        /* Once only: from here on the operator may be the one transmitting. */
        smartsdr_mock_forget(&m);
        rig = open_attached(&m);
        TEST_CHECK(!smartsdr_mock_saw(&m, "xmit 0"));
        rig_close(rig);
        rig_cleanup(rig);
    }

    smartsdr_mock_stop(&m);
}


static void test_unconfirmed_tx_retried_on_next_open(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    char ping[] = "ping";

    start_station(&m);
    rig = open_attached(&m);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    lose_connection(&m, rig, 0);

    set_station(&m, STATION_A "tx=1", NULL, "interlock state=TRANSMITTING");
    smartsdr_mock_forget(&m);
    rig = open_attached(&m);
    smartsdr_mock_push_status(&m, "interlock tx_client_handle=" STATION);
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    rig_close(rig);
    rig_cleanup(rig);
    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit 0"));

    set_station(&m, STATION_A "tx=1", NULL, ON_THE_AIR STATION);
    rig = open_attached(&m);
    TEST_CHECK(smartsdr_mock_count(&m, "xmit 0") == 1);
    rig_close(rig);
    rig_cleanup(rig);
    rig = open_attached(&m);
    TEST_CHECK(smartsdr_mock_count(&m, "xmit 0") == 1);

    /* A later READY resolves the uncertainty before another operator MOX. */
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    lose_connection(&m, rig, 0);
    set_station(&m, STATION_A, NULL, ON_THE_AIR STATION);
    smartsdr_mock_forget(&m);
    rig = open_attached(&m);
    smartsdr_mock_push_status(&m, "interlock state=READY");
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    rig_close(rig);
    rig_cleanup(rig);
    set_station(&m, STATION_A "tx=1", NULL, ON_THE_AIR STATION);
    rig = open_attached(&m);
    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit 0"));
    close_on_mock(rig, &m);
}


static void test_keyed_split_survives_route_change(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    hamlib_token_t split;

    start_station(&m);
    set_station(&m, STATION_A "tx=1", STATION_C "tx=0", NULL);
    rig = rig_for_station(&m, "");
    split = rig_token_lookup(rig, "split_slice");
    TEST_ASSERT(rig_set_conf(rig, split, "C") == RIG_OK);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    TEST_ASSERT(smartsdr_mock_saw_before(&m, "slice set 5 tx=1", "xmit 1"));
    TEST_ASSERT(rig_set_conf(rig, split, "") == RIG_OK);
    lose_connection(&m, rig, 0);

    set_station(&m, STATION_A "tx=0", STATION_C "tx=1", ON_THE_AIR STATION);
    smartsdr_mock_forget(&m);
    smartsdr_mock_fail(&m, "xmit 0", "50000043");
    rig = rig_for_station(&m, "");
    TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "split_slice"), "B") == RIG_OK);
    TEST_ASSERT(rig_open(rig) != RIG_OK);
    rig_cleanup(rig);
    TEST_CHECK(smartsdr_mock_saw(&m, "xmit 0"));

    smartsdr_mock_fail(&m, NULL, NULL);
    smartsdr_mock_forget(&m);
    rig = open_attached(&m);
    TEST_CHECK(smartsdr_mock_count(&m, "xmit 0") == 1);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove"));
    close_on_mock(rig, &m);
}


static void test_failed_unkey_preserves_created_split(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    start_station(&m);
    smartsdr_mock_on_cmd_status(&m, "slice create", STATION_C "tx=0", 0, 0);
    rig = open_attached(&m);
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    TEST_ASSERT(rig_set_split_freq(rig, RIG_VFO_CURR, 14075000) == RIG_OK);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    lose_connection(&m, rig, 0);

    set_station(&m, STATION_A "tx=0", STATION_C "tx=1", ON_THE_AIR STATION);
    smartsdr_mock_forget(&m);
    smartsdr_mock_fail(&m, "xmit 0", "50000043");
    rig = rig_for_station(&m, "");
    TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "split_slice"), "B") == RIG_OK);
    TEST_ASSERT(rig_open(rig) != RIG_OK);
    rig_cleanup(rig);
    TEST_CHECK(smartsdr_mock_saw(&m, "xmit 0"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice remove"));

    smartsdr_mock_fail(&m, NULL, NULL);
    smartsdr_mock_forget(&m);
    rig = open_attached(&m);
    TEST_CHECK(smartsdr_mock_saw_before(&m, "xmit 0", "slice remove 5"));
    close_on_mock(rig, &m);
}


static void test_split_slice_left_behind(void)
{
    static const struct
    {
        const char *name, *slice_c;
        int removed;
    } cases[] =
    {
        { "as it was",  STATION_C "tx=1", 1 },
        { "same frequency, different letter",
                        "slice 5 in_use=1 RF_frequency=14.075000 client_handle="
                        STATION " index_letter=B mode=DIGU tx=1", 0 },
        { "retuned",    "slice 5 in_use=1 RF_frequency=7.040000 client_handle="
                        STATION " index_letter=C mode=CW tx=1", 0 },
        { "another station's",
                        "slice 5 in_use=1 RF_frequency=14.075000 client_handle="
                        OTHER_STATION " index_letter=C mode=DIGU tx=1", 0 },
    };
    struct smartsdr_mock m;
    RIG *rig;
    size_t i;

    start_station(&m);

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        TEST_CASE(cases[i].name);
        set_station(&m, STATION_A "tx=1", NULL, NULL);
        smartsdr_mock_on_cmd_status(&m, "slice create", STATION_C "tx=0", 0, 0);
        rig = open_attached(&m);
        TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                      RIG_VFO_SUB) == RIG_OK);
        TEST_ASSERT(rig_set_split_freq(rig, RIG_VFO_CURR, 14075000) == RIG_OK);
        lose_connection(&m, rig, 0);

        set_station(&m, STATION_A "tx=0", cases[i].slice_c, NULL);
        smartsdr_mock_forget(&m);
        rig = open_attached(&m);
        TEST_CHECK(smartsdr_mock_saw(&m, "slice remove 5") == cases[i].removed);
        rig_close(rig);
        rig_cleanup(rig);
    }

    smartsdr_mock_stop(&m);
}


/* The same connection coming back by itself. */
static void test_station_left_keyed_after_automatic_reconnect(void)
{
    struct smartsdr_mock m;
    RIG *rig = NULL;

    start_station(&m);
    rig = rig_for_station(&m, "");
    rig_set_conf(rig, rig_token_lookup(rig, "auto_reconnect"), "1");
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    set_station(&m, STATION_A "tx=1", NULL, ON_THE_AIR STATION);
    smartsdr_mock_forget(&m);
    smartsdr_session_lost(rig, RIG_COMM_REASON_LINK_TIMEOUT);
    TEST_CHECK(smartsdr_mock_wait_for(&m, "xmit 0", 1, 8000) == 1);
    close_on_mock(rig, &m);
}


static rig_stream_t *open_tx_stream(RIG *rig, int expected)
{
    struct rig_stream_config *cfg = rig_stream_config_alloc();
    rig_stream_t *tx = NULL;

    TEST_ASSERT(cfg != NULL);
    cfg->type = RIG_STREAM_TYPE_AUDIO_TX;
    cfg->format = RIG_STREAM_FORMAT_PCM_F32;
    cfg->sample_rate = 24000;
    cfg->channels = 2;
    TEST_CHECK(rig_stream_open(rig, cfg, &tx) == expected);
    rig_stream_config_free(cfg);
    return tx;
}


static void test_attached_tx_needs_current_dax_status(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx;
    int64_t started;

    start_station(&m);
    set_station(&m, STATION_A "tx=1", "transmit dax=0", "interlock state=READY");
    rig = open_attached(&m);
    TEST_ASSERT(rig_close(rig) == RIG_OK);

    /* The old session's OFF value cannot stand in for the new report. */
    set_station(&m, STATION_A "tx=1", NULL, "interlock state=READY");
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    smartsdr_mock_forget(&m);
    started = smartsdr_now_ms();
    TEST_CHECK(open_tx_stream(rig, -RIG_ENAVAIL) == NULL);
    TEST_CHECK(smartsdr_now_ms() - started >= 1000);
    TEST_CHECK(!smartsdr_mock_saw(&m, "stream create"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "transmit set dax="));

    smartsdr_mock_push_status(&m, "transmit dax=1");
    tx = open_tx_stream(rig, RIG_OK);
    TEST_ASSERT(tx != NULL);
    TEST_CHECK(rig_stream_close(rig, tx) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "transmit set dax=0"));
    close_on_mock(rig, &m);
}


static void test_attached_dax_recovery(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx;

    start_station(&m);
    set_station(&m, STATION_A "tx=1", "transmit dax=0", "interlock state=READY");
    rig = rig_for_station(&m, "");
    TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "auto_reconnect"), "1")
                == RIG_OK);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    tx = open_tx_stream(rig, RIG_OK);
    TEST_ASSERT(tx != NULL);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    set_station(&m, STATION_A "tx=1", "transmit dax=1", ON_THE_AIR STATION);
    smartsdr_mock_on_cmd_status(&m, "xmit 0", "interlock state=READY", 0, 0);
    smartsdr_mock_forget(&m);
    smartsdr_session_lost(rig, RIG_COMM_REASON_LINK_TIMEOUT);
    TEST_CHECK(smartsdr_mock_wait_for(&m, "transmit set dax=0", 1, 8000) == 1);
    TEST_CHECK(smartsdr_mock_saw_before(&m, "xmit 0", "transmit set dax=0"));
    rig_stream_close(rig, tx);
    rig_close(rig);
    rig_cleanup(rig);
    TEST_CHECK(smartsdr_mock_count(&m, "transmit set dax=0") == 1);

    /* A stream alone can leave work for a fresh RIG without a PTT or split. */
    set_station(&m, STATION_A "tx=1", "transmit dax=0", "interlock state=READY");
    rig = open_attached(&m);
    TEST_ASSERT(open_tx_stream(rig, RIG_OK) != NULL);
    lose_connection(&m, rig, 0);
    set_station(&m, STATION_A "tx=1", "transmit dax=1", ON_THE_AIR STATION);
    smartsdr_mock_forget(&m);
    rig = open_attached(&m);
    TEST_CHECK(!smartsdr_mock_saw(&m, "transmit set dax=0"));
    smartsdr_mock_push_status(&m, "interlock state=READY");
    TEST_ASSERT(smartsdr_mock_wait_for(&m, "transmit set dax=0", 1, 5000));
    TEST_ASSERT(smartsdr_transaction(rig, "ping") == RIG_OK);
    smartsdr_state_lock(priv_of(rig));
    TEST_CHECK(priv_of(rig)->left_behind_ms == 0);
    smartsdr_state_unlock(priv_of(rig));
    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit "));
    close_on_mock(rig, &m);
}


static void test_attached_dax_retry_on_close(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx;

    start_station(&m);
    set_station(&m, STATION_A "tx=1", "transmit dax=0", "interlock state=READY");
    rig = open_attached(&m);
    tx = open_tx_stream(rig, RIG_OK);
    TEST_ASSERT(tx != NULL);
    smartsdr_mock_fail(&m, "transmit set dax=0", "50000001");
    TEST_CHECK(rig_stream_close(rig, tx) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "transmit set dax=0"));

    smartsdr_mock_forget(&m);
    smartsdr_mock_fail(&m, NULL, NULL);
    TEST_CHECK(rig_close(rig) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "transmit set dax=0"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit "));
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


static void test_attached_dax_waits_for_mox_release(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx;
    char ping[] = "ping";

    start_station(&m);
    set_station(&m, STATION_A "tx=1", "transmit dax=0", NULL);
    rig = open_attached(&m);
    tx = open_tx_stream(rig, RIG_OK);
    TEST_ASSERT(tx != NULL);
    TEST_ASSERT(rig_stream_close(rig, tx) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "transmit set dax=0"));

    tx = open_tx_stream(rig, RIG_OK);
    TEST_ASSERT(tx != NULL);
    smartsdr_mock_push_status(&m, "transmit dax=1");
    smartsdr_mock_push_status(&m, ON_THE_AIR STATION);
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);

    TEST_ASSERT(rig_stream_close(rig, tx) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "stream remove"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "transmit set dax=0"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit 0"));

    smartsdr_mock_push_status(&m, "interlock state=READY");
    TEST_CHECK(smartsdr_mock_wait_for(&m, "transmit set dax=0", 1, 5000) == 1);
    TEST_CHECK(rig_close(rig) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit 0"));
    TEST_CHECK(smartsdr_mock_count(&m, "transmit set dax=0") == 1);
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


struct unkey_call
{
    RIG *rig;
    int result;
};

static void *unkey_station(void *arg)
{
    struct unkey_call *call = arg;

    call->result = rig_set_ptt(call->rig, RIG_VFO_CURR, RIG_PTT_OFF);
    return NULL;
}


static void test_attached_dax_restore_excludes_replacement(void)
{
    struct smartsdr_mock m;
    struct unkey_call call;
    RIG *rig;
    rig_stream_t *tx;
    pthread_t thread;
    pthread_mutex_t *session;
    char ping[] = "ping";
    int rc;

    start_station(&m);
    set_station(&m, STATION_A "tx=1", "transmit dax=0", "interlock state=READY");
    rig = rig_for_station(&m, "");
    TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "timeout"), "10000")
                == RIG_OK);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    tx = open_tx_stream(rig, RIG_OK);
    TEST_ASSERT(tx != NULL);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    TEST_ASSERT(rig_stream_close(rig, tx) == RIG_OK);

    smartsdr_mock_push_status(&m, "transmit dax=1");
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    smartsdr_mock_forget(&m);
    smartsdr_mock_hold(&m, "transmit set dax=0");
    call.rig = rig;
    TEST_ASSERT(pthread_create(&thread, NULL, unkey_station, &call) == 0);
    TEST_CHECK(smartsdr_mock_wait_held(&m, 5000));
    /* The replacement stream must be excluded until the radio answers. */
    session = &priv_of(rig)->stream_session_mutex;
    rc = pthread_mutex_trylock(session);
    if (rc == 0)
    {
        pthread_mutex_unlock(session);
    }
    smartsdr_mock_release(&m);
    pthread_join(thread, NULL);
    TEST_CHECK(rc == EBUSY);
    TEST_ASSERT(call.result == RIG_OK);

    tx = open_tx_stream(rig, RIG_OK);
    TEST_ASSERT(tx != NULL);
    TEST_CHECK(smartsdr_mock_saw_before(&m, "transmit set dax=0",
                                        "transmit set dax=1"));
    TEST_CHECK(smartsdr_mock_count(&m, "transmit set dax=0") == 1);
    TEST_CHECK(rig_stream_close(rig, tx) == RIG_OK);
    TEST_CHECK(smartsdr_mock_count(&m, "transmit set dax=0") == 2);
    close_on_mock(rig, &m);
}


static void test_attached_audio_source(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *tx;
    char ping[] = "ping";

    /* The operator's DAX is on and nobody transmits: nothing to switch off. */
    start_station(&m);
    smartsdr_mock_on_cmd_status(&m, "sub slice all", "transmit dax=1", 0, 0);
    rig = open_attached(&m);
    smartsdr_mock_forget(&m);
    tx = open_tx_stream(rig, RIG_OK);
    TEST_CHECK(smartsdr_mock_saw_before(&m, "stream set", "transmit set dax=1"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "transmit set dax=0"));
    rig_stream_close(rig, tx);
    TEST_CHECK(!smartsdr_mock_saw(&m, "transmit set dax=0"));

    /* Keyed, the switch has to go off and on for the radio to follow. */
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    smartsdr_mock_forget(&m);
    tx = open_tx_stream(rig, RIG_OK);
    TEST_CHECK(smartsdr_mock_saw_before(&m, "transmit set dax=0", "transmit set dax=1"));
    rig_stream_close(rig, tx);

    /* If it does not go on again, the microphone is on the air: keep trying. */
    smartsdr_mock_fail(&m, "transmit set dax=1", "50000001");
    smartsdr_mock_forget(&m);
    (void)open_tx_stream(rig, -RIG_ERJCTED);
    TEST_CHECK(smartsdr_mock_count(&m, "transmit set dax=1") == 2);
    smartsdr_mock_fail(&m, NULL, NULL);
    smartsdr_mock_forget(&m);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_OFF) == RIG_OK);
    TEST_CHECK(smartsdr_mock_count(&m, "transmit set dax=1") == 1);
    rig_close(rig);
    rig_cleanup(rig);

    /* The operator's DAX is off: off again, but not before the unkeying. */
    set_station(&m, STATION_A "tx=1", "transmit dax=0", "interlock state=READY");
    rig = open_attached(&m);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    smartsdr_mock_forget(&m);
    tx = open_tx_stream(rig, RIG_OK);
    rig_stream_close(rig, tx);
    TEST_CHECK(!smartsdr_mock_saw(&m, "transmit set dax=0"));

    /* Another stream in the same transmission finds DAX on, by our doing. */
    smartsdr_mock_push_status(&m, "transmit dax=1");
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    TEST_ASSERT(priv_of(rig)->station_dax);
    tx = open_tx_stream(rig, RIG_OK);
    rig_stream_close(rig, tx);
    smartsdr_mock_forget(&m);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_OFF) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw_before(&m, "xmit 0", "transmit set dax=0"));

    /* Unkeyed with the stream still open, it is needed for the next over. */
    smartsdr_mock_push_status(&m, "transmit dax=0");
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    TEST_ASSERT(!priv_of(rig)->station_dax);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    smartsdr_mock_forget(&m);
    tx = open_tx_stream(rig, RIG_OK);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_OFF) == RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "transmit set dax=0"));
    rig_stream_close(rig, tx);
    TEST_CHECK(smartsdr_mock_saw(&m, "transmit set dax=0"));
    close_on_mock(rig, &m);
}


/* Which models need a SmartSDR, and what each does with one. */
static void test_models_and_smartsdr(void)
{
    static const struct
    {
        const char *name;
        rig_model_t model;
        const char *ip, *slice;
        int opens, bound;
    } cases[] =
    {
        { "slice A, no SmartSDR",      RIG_MODEL_SMARTSDR_A, NULL,        "A", 0, 0 },
        { "slice B is not open",       RIG_MODEL_SMARTSDR_B, "127.0.0.1", "B", 0, 1 },
        { "general, no SmartSDR",      RIG_MODEL_SMARTSDR,   NULL,        "A", 1, 0 },
        { "general, here",             RIG_MODEL_SMARTSDR,   "127.0.0.1", "A", 1, 1 },
        { "general, slice not open",   RIG_MODEL_SMARTSDR,   "127.0.0.1", "B", 0, 1 },
        { "general, elsewhere",        RIG_MODEL_SMARTSDR,   "192.0.2.1", "A", 0, 0 },
        { "Receive IQ, here",          RIG_MODEL_SMARTSDR_IQ, "127.0.0.1", "A", 1, 0 },
    };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        struct smartsdr_mock m;
        RIG *rig;

        TEST_CASE(cases[i].name);
        smartsdr_mock_start(&m);
        TEST_ASSERT(m.started);
        strcpy(m.slice_status, STATION_A "tx=1");
        smartsdr_mock_reply(&m, "slice create", "5");
        if (cases[i].ip)
        {
            smartsdr_mock_station(&m, STATION, "HERE", cases[i].ip);
        }
        rig = rig_for_model(&m, cases[i].model, "");
        TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "slice"),
                                 cases[i].slice) == RIG_OK);
        TEST_CHECK((rig_open(rig) == RIG_OK) == cases[i].opens);
        TEST_CHECK(smartsdr_mock_saw(&m, "client bind") == cases[i].bound);
        TEST_CHECK(smartsdr_mock_saw(&m, "client gui")
                   == (cases[i].opens && !cases[i].bound));
        if (cases[i].opens)
        {
            rig_close(rig);
        }
        rig_cleanup(rig);
        smartsdr_mock_stop(&m);
    }
}


static ptt_t ptt_after(struct smartsdr_mock *m, RIG *rig, const char *status)
{
    char ping[] = "ping";
    ptt_t ptt = RIG_PTT_OFF;

    smartsdr_mock_push_status(m, status);
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    TEST_ASSERT(rig_get_ptt(rig, RIG_VFO_CURR, &ptt) == RIG_OK);
    return ptt;
}


/* Whoever keys the station, this rig's transmit slice is on the air. */
static void test_attached_ptt_readback(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    start_station(&m);
    rig = open_attached(&m);
    rig_set_cache_timeout_ms(rig, HAMLIB_CACHE_ALL, 0);
    TEST_CHECK(ptt_after(&m, rig, ON_THE_AIR STATION) == RIG_PTT_ON);
    TEST_CHECK(ptt_after(&m, rig, ON_THE_AIR OTHER_STATION) == RIG_PTT_OFF);
    TEST_CHECK(ptt_after(&m, rig, "interlock state=READY tx_client_handle=0x00000000")
               == RIG_PTT_OFF);

    smartsdr_mock_on_cmd_status(&m, "slice create", STATION_C "tx=0", 0, 0);
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    smartsdr_mock_push_status(&m, "slice 0 tx=0");
    smartsdr_mock_push_status(&m, "slice 5 tx=1");
    TEST_CHECK(ptt_after(&m, rig, ON_THE_AIR STATION) == RIG_PTT_ON);
    TEST_CHECK(ptt_after(&m, rig, ON_THE_AIR OTHER_STATION) == RIG_PTT_OFF);
    close_on_mock(rig, &m);
}


/* Another station has slice number 0, so letters and numbers differ. */
#define FOREIGN_0     "slice 0 in_use=1 RF_frequency=7.074000 client_handle=" \
                      OTHER_STATION " index_letter=A mode=DIGU tx=1"
#define SECOND_A      "slice 1 in_use=1 RF_frequency=14.074000 client_handle=" \
                      STATION " index_letter=A mode=DIGU tx=1 active=1"
#define THIRD_B       "slice 2 in_use=1 RF_frequency=14.075000 client_handle=" \
                      STATION " index_letter=B mode=DIGU tx=0"

static void test_attached_split_slice_is_a_letter_of_the_station(void)
{
    struct smartsdr_mock m;
    char letter[8];
    RIG *rig;

    start_station(&m);
    set_station(&m, FOREIGN_0, SECOND_A, THIRD_B);
    rig = rig_for_station(&m, "");
    TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "split_slice"), "B") == RIG_OK);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    TEST_CHECK(rig_get_conf2(rig, rig_token_lookup(rig, "slice"), letter,
                             sizeof(letter)) == RIG_OK);
    TEST_CHECK(strcmp(letter, "A") == 0);
    TEST_MSG("slice reads back as %s", letter);
    TEST_CHECK(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON, RIG_VFO_SUB) == RIG_OK);
    TEST_CHECK(rig_set_split_freq(rig, RIG_VFO_CURR, 14076000) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 2"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice create"));
    TEST_CHECK(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw_before(&m, "slice set 2 tx=1", "xmit 1"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "dax audio set"));
    TEST_CHECK(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_OFF) == RIG_OK);

    /* Named again while open: still the station's letters. */
    TEST_CHECK(rig_set_conf(rig, rig_token_lookup(rig, "split_slice"), "C") != RIG_OK);
    TEST_CHECK(rig_set_conf(rig, rig_token_lookup(rig, "slice"), "B") != RIG_OK);
    TEST_CHECK(rig_set_conf(rig, rig_token_lookup(rig, "slice"), "A") == RIG_OK);
    rig_close(rig);
    rig_cleanup(rig);

    set_station(&m, FOREIGN_0, SECOND_A, NULL);
    rig = rig_for_station(&m, "");
    TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "split_slice"), "B") == RIG_OK);
    TEST_CHECK(rig_open(rig) != RIG_OK);
    TEST_MSG("opened although the slice to transmit on is not there");
    rig_cleanup(rig);
    smartsdr_mock_stop(&m);
}


/* Slice numbers are used again, by any station and for any letter. */
static void test_attached_slice_number_is_used_again(void)
{
    static const struct
    {
        const char *name, *slice;
    } cases[] =
    {
        { "by another station", FOREIGN_0 },
        { "for another letter", "slice 0 in_use=1 RF_frequency=7.074000 client_handle="
                                STATION " index_letter=B mode=DIGU tx=1" },
    };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        struct smartsdr_mock m;
        char ping[] = "ping";
        RIG *rig;

        TEST_CASE(cases[i].name);
        start_station(&m);
        rig = open_attached(&m);
        TEST_CHECK(smartsdr_prop_set(rig, SMARTSDR_P_AUDIO_MUTE, "1") == RIG_OK);
        smartsdr_mock_push_status(&m, "slice 0 in_use=0");
        smartsdr_mock_push_status(&m, cases[i].slice);
        TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
        smartsdr_mock_forget(&m);
        TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 7076000) != RIG_OK);
        TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune"));
        TEST_CHECK(smartsdr_prop_set(rig, SMARTSDR_P_AUDIO_MUTE, "1") != RIG_OK);
        TEST_CHECK(!smartsdr_mock_saw(&m, "audio_mute"));
        TEST_CHECK(!smartsdr_prop_valid(priv_of(rig), SMARTSDR_P_RF_FREQUENCY));
        close_on_mock(rig, &m);
    }
}


static void test_attached_reconnect_preserves_identity(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    int waited;
    char ping[] = "ping";

    start_station(&m);
    set_station(&m, STATION_A "tx=1", THIRD_B, NULL);
    rig = rig_for_station(&m, "");
    TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "auto_reconnect"), "1") == RIG_OK);
    TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "split_slice"), "B") == RIG_OK);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON, RIG_VFO_SUB) == RIG_OK);

    /* Same GUI, new handle. The raw index for B belongs to someone else. */
    smartsdr_mock_clear_cmd_status(&m);
    smartsdr_mock_forget(&m);
    smartsdr_mock_on_cmd_status(&m, "sub client all", "client 0x77 connected "
                                "client_id=ID-" STATION " program=SmartSDR-Win station=HERE", 0, 0);
    strcpy(m.slice_status, "slice 1 in_use=1 index_letter=B client_handle=" OTHER_STATION);
    smartsdr_mock_on_cmd_status(&m, "sub slice all", "slice 0 in_use=1 index_letter=A "
                                "RF_frequency=14.074000 client_handle=0x77", 0, 0);
    smartsdr_mock_on_cmd_status(&m, "sub slice all", "slice 2 in_use=1 index_letter=B "
                                "RF_frequency=14.076000 client_handle=0x77", 0, 0);
    smartsdr_mock_hold(&m, "sub pan all");
    smartsdr_session_lost(rig, RIG_COMM_REASON_LINK_TIMEOUT);
    TEST_ASSERT(smartsdr_mock_wait_held(&m, 8000));
    TEST_CHECK(rig_set_split_freq(rig, RIG_VFO_CURR, 14077000) != RIG_OK);
    smartsdr_mock_release(&m);
    for (waited = 0; waited < 10000 && priv_of(rig)->session_lost; waited += 10)
    {
        usleep(10000);
    }
    TEST_ASSERT(!priv_of(rig)->session_lost);
    TEST_ASSERT(rig_set_split_freq(rig, RIG_VFO_CURR, 14078000) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "slice tune 2"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune 1"));

    smartsdr_mock_push_status(&m, "slice 2 index_letter=C");
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_set_split_freq(rig, RIG_VFO_CURR, 14079000) != RIG_OK);
    TEST_CHECK(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) != RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice tune"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit 1"));

    smartsdr_mock_clear_cmd_status(&m);
    smartsdr_mock_station(&m, OTHER_STATION, "REMOTE", "192.0.2.1");
    smartsdr_mock_on_cmd_status(&m, "sub audio all",
                                "stream 0x84000001 type=dax_tx client_handle=0x88 ip=127.0.0.1", 0, 0);
    smartsdr_session_lost(rig, RIG_COMM_REASON_LINK_TIMEOUT);
    TEST_CHECK(smartsdr_mock_wait_for(&m, "sub client all", 2, 12000) >= 2);
    TEST_CHECK(!smartsdr_mock_saw(&m, "client bind"));
    close_on_mock(rig, &m);
}


static void test_attached_morse_goes_out_on_our_slice(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    start_station(&m);
    set_station(&m, STATION_A "tx=0", STATION_C "tx=1", NULL);
    rig = open_attached(&m);
    TEST_CHECK(smartsdr_send_morse(rig, RIG_VFO_CURR, "TEST") == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw_before(&m, "slice set 0 tx=1", "cwx send"));
    smartsdr_mock_forget(&m);
    smartsdr_mock_push_status(&m, "slice 0 tx=0");
    smartsdr_mock_push_status(&m, "slice 5 tx=1");
    TEST_ASSERT(smartsdr_transaction(rig, (char *)"ping") == RIG_OK);
    smartsdr_mock_fail(&m, "slice set 0 tx=1", "50000001");
    TEST_CHECK(smartsdr_send_morse(rig, RIG_VFO_CURR, "TEST") != RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "cwx send"));
    close_on_mock(rig, &m);
}


/* An open that fails after it learned what was left behind passes it on. */
static void test_station_left_keyed_through_a_failed_open(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    start_station(&m);
    rig = open_attached(&m);
    TEST_ASSERT(rig_set_ptt(rig, RIG_VFO_CURR, RIG_PTT_ON) == RIG_OK);
    lose_connection(&m, rig, 0);

    set_station(&m, STATION_A "tx=1", NULL, ON_THE_AIR STATION);
    smartsdr_mock_fail(&m, "xmit 0", "50000043");
    rig = rig_for_station(&m, "");
    TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "split_slice"), "B") == RIG_OK);
    TEST_ASSERT(rig_open(rig) != RIG_OK);
    rig_cleanup(rig);

    smartsdr_mock_fail(&m, NULL, NULL);
    smartsdr_mock_forget(&m);
    rig = open_attached(&m);
    TEST_CHECK(smartsdr_mock_saw(&m, "xmit 0"));
    TEST_MSG("the station was left keyed");
    close_on_mock(rig, &m);
}


static rig_stream_t *open_iq_stream(RIG *rig, int *rc)
{
    struct rig_stream_config *cfg = rig_stream_config_alloc();
    rig_stream_t *iq = NULL;

    TEST_ASSERT(cfg != NULL);
    cfg->type = RIG_STREAM_TYPE_IQ_RX;
    cfg->format = RIG_STREAM_FORMAT_IQ_CF32;
    cfg->sample_rate = 48000;
    cfg->channels = 1;
    *rc = rig_stream_open(rig, cfg, &iq);
    rig_stream_config_free(cfg);
    return iq;
}


#define STATION_PAN "display pan 0x40000000 client_handle=" STATION " "
#define IQ_STREAM   0x84000001U
#define PCC_IQ_48K  0x02E4
#define OTHER_PAN   "display pan 0x40000002 client_handle=" OTHER_STATION \
                    " center=7.100000 bandwidth=0.200000 daxiq_channel=1"

static void check_station_in_use(RIG *rig, const char *expected)
{
    hamlib_token_t token = rig_token_lookup(rig, "station_in_use");
    char name[64] = "?";

    TEST_CHECK(rig_get_conf2(rig, token, name, sizeof(name)) == RIG_OK);
    TEST_CHECK(strcmp(name, expected) == 0);
    TEST_MSG("station_in_use is \"%s\", expected \"%s\"", name, expected);
    TEST_CHECK(rig_set_conf(rig, token, "OTHER") == -RIG_EINVAL);
}


static void test_attached_iq_changes_nothing_in_smartsdr(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *iq;
    hamlib_token_t center;
    char ping[] = "ping";
    int rc;

    /* The other station's panadapter is reported first. */
    start_station(&m);
    set_station(&m, STATION_A "tx=1 pan=0x40000000", NULL, NULL);
    smartsdr_mock_on_cmd_status(&m, "sub pan all", OTHER_PAN, 0, 0);
    smartsdr_mock_on_cmd_status(&m, "sub pan all", STATION_PAN
                                "center=14.080000 bandwidth=0.200000 "
                                "daxiq_channel=2", 0, 0);
    rig = open_attached(&m);
    check_station_in_use(rig, "HERE");
    center = rig_token_lookup(rig, "iq_center");
    smartsdr_mock_forget(&m);
    iq = open_iq_stream(rig, &rc);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "stream create type=dax_iq daxiq_channel=2"));
    TEST_CHECK(smartsdr_mock_saw(&m, "daxiq_rate=48000"));
    TEST_CHECK(iq->center_freq == 14080000.0);

    /* Tuning out of the stream leaves the panadapter where it is. */
    TEST_CHECK(rig_set_freq(rig, RIG_VFO_CURR, 14150000.0) == RIG_OK);
    TEST_CHECK(rig_set_conf(rig, center, "14090000") == -RIG_ENAVAIL);
    TEST_CHECK(rig_set_conf(rig, center, "0") == RIG_OK);

    /* The operator moves the panadapter, and another station moves its own. */
    smartsdr_mock_push_status(&m, "display pan 0x40000000 center=14.140000");
    smartsdr_mock_push_status(&m, "display pan 0x40000002 center=7.050000");
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    TEST_CHECK(priv_of(rig)->pan_center_hz == 14140000.0);

    TEST_CHECK(rig_stream_close(rig, iq) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "stream remove 0x84000001"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "display "));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "dax iq"));

    /* Opened again, it starts from where the panadapter is now. */
    iq = open_iq_stream(rig, &rc);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(iq->center_freq == 14140000.0);
    rig_stream_close(rig, iq);
    TEST_CHECK(rig_close(rig) == RIG_OK);
    check_station_in_use(rig, "");
    close_on_mock(rig, &m);
}


/* The stream still delivers. The dispatcher looks at the panadapter before it
 * waits for a packet, so only the second one shows that it kept the stream. */
static int iq_arrives(struct smartsdr_mock *m, RIG *rig, rig_stream_t *iq)
{
    static char buf[65536];
    int packet, i;

    if (!smartsdr_mock_wait_udp(m, 2000))
    {
        return 0;
    }

    for (packet = 0; packet < 2; packet++)
    {
        size_t got = 0;

        smartsdr_mock_send_samples(m, IQ_STREAM, PCC_IQ_48K, (uint8_t)packet, 256);

        for (i = 0; i < 100 && got == 0; i++)
        {
            if (rig_stream_read(rig, iq, buf, sizeof(buf), &got, 20, NULL)
                    != RIG_OK)
            {
                got = 0;
            }
        }

        if (got == 0)
        {
            return 0;
        }
    }

    return 1;
}


static void test_attached_iq_fails_when_smartsdr_ends_it(void)
{
    static const char *const ends[] =
    {
        "display pan 0x40000000 removed",
        "display pan 0x40000000 daxiq_channel=0",
        "display pan 0x40000000 daxiq_channel=4",
        "slice 0 in_use=0 tx=1 active=0",
        "slice 0 pan=0x40000002",
        "slice 0 client_handle=" OTHER_STATION,
        /* another station got the number while the stream was running */
        "slice 0 client_handle=" OTHER_STATION " in_use=1 pan=0x40000000",
    };
    char ping[] = "ping";
    size_t n;

    for (n = 0; n < sizeof(ends) / sizeof(ends[0]); n++)
    {
        struct smartsdr_mock m;
        RIG *rig;
        rig_stream_t *iq;
        int rc, i;

        TEST_CASE(ends[n]);
        start_station(&m);
        set_station(&m, STATION_A "tx=1 pan=0x40000000", NULL, NULL);
        smartsdr_mock_on_cmd_status(&m, "sub pan all", STATION_PAN
                                    "center=14.080000 bandwidth=0.200000 "
                                    "daxiq_channel=2", 0, 0);
        rig = open_attached(&m);
        iq = open_iq_stream(rig, &rc);
        TEST_ASSERT(iq != NULL);

        if (n == 0)
        {
            /* Another panadapter, and moving this one, do not end it. */
            smartsdr_mock_push_status(&m, "display pan 0x40000002 removed");
            smartsdr_mock_push_status(&m, "display pan 0x40000000 center=14.090000");
            TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
            TEST_CHECK(iq_arrives(&m, rig, iq));
            TEST_CHECK(!stream_is_failed(iq));
        }

        smartsdr_mock_push_status(&m, ends[n]);

        for (i = 0; i < 300 && !stream_is_failed(iq); i++)
        {
            usleep(10 * 1000);
        }

        TEST_CHECK(stream_is_failed(iq));
        TEST_CHECK(!priv_of(rig)->session_lost);
        TEST_CHECK(rig_stream_close(rig, iq) == RIG_OK);
        TEST_CHECK(smartsdr_mock_saw(&m, "stream remove 0x84000001"));
        close_on_mock(rig, &m);
    }
}


/* A change that is undone before the dispatcher looks still ended the I/Q. */
static void test_attached_iq_notices_a_change_that_was_undone(void)
{
    static const char *const changes[][2] =
    {
        { "display pan 0x40000000 daxiq_channel=0",
          "display pan 0x40000000 daxiq_channel=2" },
        { "display pan 0x40000000 removed",
          STATION_PAN "center=14.080000 bandwidth=0.200000 daxiq_channel=2" },
    };
    size_t n;

    for (n = 0; n < sizeof(changes) / sizeof(changes[0]); n++)
    {
        struct smartsdr_mock m;
        RIG *rig;
        rig_stream_t *iq;
        char ping[] = "ping";
        int rc, i;

        TEST_CASE(changes[n][0]);
        start_station(&m);
        set_station(&m, STATION_A "tx=1 pan=0x40000000", NULL, NULL);
        smartsdr_mock_on_cmd_status(&m, "sub pan all", STATION_PAN
                                    "center=14.080000 bandwidth=0.200000 "
                                    "daxiq_channel=2", 0, 0);
        rig = open_attached(&m);
        iq = open_iq_stream(rig, &rc);
        TEST_ASSERT(iq != NULL);

        /* The same channel reported again is no change. */
        smartsdr_mock_push_status(&m, changes[n][1]);
        TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
        TEST_CHECK(iq_arrives(&m, rig, iq));
        TEST_CHECK(!stream_is_failed(iq));

        /* The lock keeps the dispatcher from looking in between. */
        pthread_mutex_lock(&priv_of(rig)->stream_lock);
        smartsdr_mock_push_status(&m, changes[n][0]);
        smartsdr_mock_push_status(&m, changes[n][1]);
        rc = smartsdr_transaction(rig, ping);
        pthread_mutex_unlock(&priv_of(rig)->stream_lock);
        TEST_ASSERT(rc == RIG_OK);

        for (i = 0; i < 300 && !stream_is_failed(iq); i++)
        {
            usleep(10 * 1000);
        }

        TEST_CHECK(stream_is_failed(iq));
        TEST_CHECK(rig_stream_close(rig, iq) == RIG_OK);

        /* A new stream works. */
        iq = open_iq_stream(rig, &rc);
        TEST_ASSERT(iq != NULL);
        TEST_CHECK(iq_arrives(&m, rig, iq));
        rig_stream_close(rig, iq);
        close_on_mock(rig, &m);
    }
}


/* The operator changes the channel while the stream is being opened: before it
 * is created, and after that. */
static void test_attached_iq_notices_a_change_while_opening(void)
{
    static const char *const when[] = { "client udpport", "stream set 0x" };
    size_t n;

    for (n = 0; n < sizeof(when) / sizeof(when[0]); n++)
    {
        struct smartsdr_mock m;
        RIG *rig;
        rig_stream_t *iq;
        int rc;

        TEST_CASE(when[n]);
        start_station(&m);
        set_station(&m, STATION_A "tx=1 pan=0x40000000", NULL, NULL);
        smartsdr_mock_on_cmd_status(&m, "sub pan all", STATION_PAN
                                    "center=14.080000 bandwidth=0.200000 "
                                    "daxiq_channel=2", 0, 0);
        rig = open_attached(&m);
        smartsdr_mock_forget(&m);
        smartsdr_mock_on_cmd_status(&m, when[n],
                                    "display pan 0x40000000 daxiq_channel=4", 0, 0);
        TEST_CHECK(open_iq_stream(rig, &rc) == NULL);
        TEST_CHECK(rc == -RIG_ENAVAIL);
        TEST_MSG("got %d", rc);
        /* What was created is removed again. */
        TEST_CHECK(smartsdr_mock_saw(&m, "stream create") == (n == 1));
        TEST_CHECK(smartsdr_mock_saw(&m, "stream remove 0x84000001") == (n == 1));

        /* The next try takes the new channel. */
        smartsdr_mock_clear_cmd_status(&m);
        smartsdr_mock_forget(&m);
        iq = open_iq_stream(rig, &rc);
        TEST_ASSERT(iq != NULL);
        TEST_CHECK(smartsdr_mock_saw(&m, "stream create type=dax_iq daxiq_channel=4"));
        rig_stream_close(rig, iq);
        close_on_mock(rig, &m);
    }
}


/* Slice A is closed and a new one opened on another panadapter, and the radio
 * tells its panadapter before its letter. The old panadapter is still there. */
static void check_reopened_slice(const char *while_opening, double center_hz)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *iq;
    char ping[] = "ping";
    int rc;

    TEST_CASE(while_opening ? while_opening : "nothing while opening");
    start_station(&m);
    set_station(&m, STATION_A "tx=1 pan=0x40000000", NULL, NULL);
    smartsdr_mock_on_cmd_status(&m, "sub pan all", STATION_PAN
                                "center=14.080000 bandwidth=0.200000 "
                                "daxiq_channel=2", 0, 0);
    smartsdr_mock_on_cmd_status(&m, "sub pan all", "display pan 0x40000004 "
                                "client_handle=" STATION " center=7.080000 "
                                "bandwidth=0.200000 daxiq_channel=3", 0, 0);
    rig = open_attached(&m);
    smartsdr_mock_push_status(&m, "slice 0 in_use=0");
    smartsdr_mock_push_status(&m, "slice 0 in_use=1 RF_frequency=7.074000 "
                              "client_handle=" STATION " pan=0x40000004");
    smartsdr_mock_push_status(&m, "slice 0 index_letter=A");
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    smartsdr_mock_forget(&m);

    if (while_opening)
    {
        smartsdr_mock_on_cmd_status(&m, "stream create", while_opening, 0, 0);
    }

    iq = open_iq_stream(rig, &rc);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "stream create type=dax_iq daxiq_channel=3"));
    TEST_CHECK(iq->center_freq == center_hz);
    TEST_MSG("center %.0f, expected %.0f", (double)iq->center_freq, center_hz);
    TEST_CHECK(iq_arrives(&m, rig, iq));
    TEST_CHECK(!stream_is_failed(iq));
    TEST_CHECK(iq->center_freq == center_hz);
    rig_stream_close(rig, iq);
    close_on_mock(rig, &m);
}


static void test_attached_iq_uses_the_panadapter_of_the_reopened_slice(void)
{
    check_reopened_slice(NULL, 7080000.0);
    /* the old panadapter is moved, the new one is, the slice is reported again */
    check_reopened_slice("display pan 0x40000000 center=14.200000", 7080000.0);
    check_reopened_slice("display pan 0x40000004 center=7.100000", 7100000.0);
    check_reopened_slice("slice 0 pan=0x40000004", 7080000.0);
}


static void test_attached_iq_needs_a_channel_chosen_in_smartsdr(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *iq;
    char ping[] = "ping";
    int rc;

    start_station(&m);
    set_station(&m, STATION_A "tx=1 pan=0x40000000", NULL, NULL);
    smartsdr_mock_on_cmd_status(&m, "sub pan all", OTHER_PAN, 0, 0);
    smartsdr_mock_on_cmd_status(&m, "sub pan all", STATION_PAN
                                "center=14.080000 bandwidth=0.200000 "
                                "daxiq_channel=0", 0, 0);
    rig = open_attached(&m);
    smartsdr_mock_forget(&m);
    TEST_CHECK(open_iq_stream(rig, &rc) == NULL);
    TEST_CHECK(rc == -RIG_ECONF);
    /* Applications try again until a channel is chosen: that sends nothing. */
    TEST_CHECK(!smartsdr_mock_saw(&m, "stream create"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "display "));
    TEST_CHECK(!smartsdr_mock_saw(&m, "client udpport"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "sub "));

    /* The operator chooses one. */
    smartsdr_mock_push_status(&m, "display pan 0x40000000 daxiq_channel=3");
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);

    /* The setting that refuses it. */
    TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "pan_iq"), "0")
                == RIG_OK);
    TEST_CHECK(open_iq_stream(rig, &rc) == NULL);
    TEST_CHECK(rc == -RIG_ENAVAIL);
    TEST_ASSERT(rig_set_conf(rig, rig_token_lookup(rig, "pan_iq"), "1")
                == RIG_OK);

    iq = open_iq_stream(rig, &rc);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(smartsdr_mock_saw(&m, "stream create type=dax_iq daxiq_channel=3"));
    rig_stream_close(rig, iq);

    /* The panadapter goes away with SmartSDR. */
    smartsdr_mock_push_status(&m, "display pan 0x40000000 removed");
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    smartsdr_mock_clear_cmd_status(&m);
    TEST_CHECK(open_iq_stream(rig, &rc) == NULL);
    TEST_CHECK(rc == -RIG_ENAVAIL);
    close_on_mock(rig, &m);
}


/* Neither a slice without a panadapter nor one whose number another station
 * has taken over gets that station's panadapter. */
static void test_attached_iq_never_uses_another_stations_panadapter(void)
{
    struct smartsdr_mock m;
    RIG *rig;
    rig_stream_t *iq;
    char ping[] = "ping";
    int rc;

    start_station(&m);
    set_station(&m, STATION_A "tx=1 pan=0x0", NULL, NULL);
    smartsdr_mock_on_cmd_status(&m, "sub pan all", OTHER_PAN, 0, 0);
    rig = open_attached(&m);
    smartsdr_mock_forget(&m);
    TEST_CHECK(open_iq_stream(rig, &rc) == NULL);
    TEST_CHECK(rc == -RIG_ENAVAIL);
    /* The radio is asked for it once, not at every try. */
    TEST_CHECK(smartsdr_mock_saw(&m, "sub pan all"));
    smartsdr_mock_forget(&m);
    TEST_CHECK(open_iq_stream(rig, &rc) == NULL);
    TEST_CHECK(rc == -RIG_ENAVAIL);
    TEST_CHECK(!smartsdr_mock_saw(&m, "sub pan all"));

    smartsdr_mock_push_status(&m, "slice 0 in_use=0");
    smartsdr_mock_push_status(&m, "slice 0 in_use=1 RF_frequency=7.074000 "
                              "client_handle=" OTHER_STATION " pan=0x40000002");
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    TEST_CHECK(open_iq_stream(rig, &rc) == NULL);
    TEST_CHECK(rc == -RIG_ENAVAIL);
    TEST_CHECK(!smartsdr_mock_saw(&m, "stream create"));

    /* The station's own slice again, now with a panadapter. */
    smartsdr_mock_push_status(&m, "slice 0 in_use=0");
    smartsdr_mock_push_status(&m, STATION_A "tx=1 pan=0x40000000");
    smartsdr_mock_push_status(&m, STATION_PAN "center=14.080000 "
                              "bandwidth=0.200000 daxiq_channel=2");
    TEST_ASSERT(smartsdr_transaction(rig, ping) == RIG_OK);
    iq = open_iq_stream(rig, &rc);
    TEST_ASSERT(iq != NULL);
    TEST_CHECK(iq->center_freq == 14080000.0);
    rig_stream_close(rig, iq);
    close_on_mock(rig, &m);
}


/* The operator's station names come before the tuner in this reply. */
#define TUNER_INFO "model=\"FLEX-8600\",name=\"" \
    "a long name, a long name, a long name, a long name, a long name, a long name, " \
    "a long name, a long name, a long name, a long name, a long name, a long name, " \
    "a long name, a long name, a long name, a long name, a long name, a long name, " \
    "a long name, a long name, a long name, a long name, a long name, a long name\"" \
    ",atu_present=1,num_tx=1"

/* A radio with an antenna tuner and the given slice. */
static RIG *open_with_tuner(struct smartsdr_mock *m, const char *slice)
{
    smartsdr_mock_start(m);
    TEST_ASSERT(m->started);
    strcpy(m->slice_status, slice);
    smartsdr_mock_reply(m, "info", TUNER_INFO);
    return open_on_mock(m);
}


static int atu_status_becomes(RIG *rig, const char *expected)
{
    char status[64] = "";
    int waited;

    for (waited = 0; waited < 1000; waited += 10)
    {
        rig_get_conf2(rig, rig_token_lookup(rig, "atu_status"), status,
                      sizeof(status));

        if (strcmp(status, expected) == 0)
        {
            return 1;
        }

        usleep(10 * 1000);
    }

    TEST_MSG("atu_status is \"%s\", expected \"%s\"", status, expected);
    return 0;
}


#define TUNER_SLICE "slice 0 in_use=1 RF_frequency=14.100000 index_letter=A " \
                    "mode=USB active=1 client_handle=0x"

static void test_tuner_start_and_result(void)
{
    struct smartsdr_mock m;
    RIG *rig = open_with_tuner(&m, TUNER_SLICE SMARTSDR_MOCK_HANDLE " tx=0");

    TEST_CHECK(atu_status_becomes(rig, ""));
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_vfo_op(rig, RIG_VFO_CURR, RIG_OP_TUNE) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw_before(&m, "slice set 0 tx=1", "atu start"));
    TEST_CHECK(smartsdr_mock_saw_before(&m, "sub atu all", "atu start"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "xmit"));
    TEST_CHECK(atu_status_becomes(rig, "TUNE_IN_PROGRESS"));

    /* A subscription first repeats how the cycle before this one ended. */
    smartsdr_mock_push_status(&m, "atu status=TUNE_FAIL atu_enabled=0");
    smartsdr_mock_push_status(&m, "atu status=TUNE_IN_PROGRESS atu_enabled=1");
    smartsdr_mock_push_status(&m, "atu status=TUNE_SUCCESSFUL atu_enabled=1");
    TEST_CHECK(atu_status_becomes(rig, "TUNE_SUCCESSFUL"));

    /* A new connection knows nothing of it. */
    TEST_ASSERT(rig_close(rig) == RIG_OK);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    TEST_CHECK(atu_status_becomes(rig, ""));

    /* Refused: no result may be expected. */
    smartsdr_mock_fail(&m, "atu start", "50000043");
    TEST_CHECK(rig_vfo_op(rig, RIG_VFO_CURR, RIG_OP_TUNE) == -RIG_ERJCTED);
    TEST_CHECK(atu_status_becomes(rig, ""));

    close_on_mock(rig, &m);
}


static void test_tuner_start_stays_off_another_stations_slice(void)
{
    struct smartsdr_mock m;
    RIG *rig = open_with_tuner(&m, TUNER_SLICE SMARTSDR_MOCK_HANDLE " tx=1");
    int waited, gone = 0;

    smartsdr_mock_push_status(&m, "slice 0 client_handle=0xDEADBEEF");

    for (waited = 0; waited < 1000 && !gone; waited += 10)
    {
        usleep(10 * 1000);
        smartsdr_state_lock(priv_of(rig));
        gone = priv_of(rig)->slices[0].client_handle == 0xDEADBEEFU;
        smartsdr_state_unlock(priv_of(rig));
    }

    TEST_ASSERT(gone);
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_vfo_op(rig, RIG_VFO_CURR, RIG_OP_TUNE) != RIG_OK);
    TEST_CHECK(!smartsdr_mock_saw(&m, "atu start"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set"));
    close_on_mock(rig, &m);
}


static void test_tuner_start_leaves_smartsdr_settings(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    start_station(&m);
    smartsdr_mock_reply(&m, "info", TUNER_INFO);
    rig = open_attached(&m);
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_vfo_op(rig, RIG_VFO_CURR, RIG_OP_TUNE) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "atu start"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "dax audio set"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "transmit set"));
    close_on_mock(rig, &m);
}


static void test_tuner_start_uses_the_split_transmit_slice(void)
{
    struct smartsdr_mock m;
    RIG *rig = open_with_tuner(&m, TUNER_SLICE SMARTSDR_MOCK_HANDLE " tx=1");

    smartsdr_mock_reply(&m, "slice create", "1");
    TEST_ASSERT(rig_set_split_vfo(rig, RIG_VFO_CURR, RIG_SPLIT_ON,
                                  RIG_VFO_SUB) == RIG_OK);
    smartsdr_mock_forget(&m);
    TEST_CHECK(rig_vfo_op(rig, RIG_VFO_CURR, RIG_OP_TUNE) == RIG_OK);
    TEST_CHECK(smartsdr_mock_saw(&m, "atu start"));
    TEST_CHECK(!smartsdr_mock_saw(&m, "slice set 0 tx=1"));
    close_on_mock(rig, &m);
}


static int offers_tuner(RIG *rig)
{
    struct rig_state *rs = (struct rig_state *)rig_data_pointer(rig, RIG_PTRX_STATE);
    return (rs->vfo_ops & RIG_OP_TUNE) != 0;
}


static void test_no_tuner_no_start(void)
{
    struct smartsdr_mock m;
    RIG *rig;

    smartsdr_mock_start(&m);
    TEST_ASSERT(m.started);
    rig = open_on_mock(&m);              /* its info reply names no tuner */
    TEST_CHECK(!offers_tuner(rig));

    /* The next open may find another radio. */
    TEST_ASSERT(rig_close(rig) == RIG_OK);
    smartsdr_mock_reply(&m, "info", TUNER_INFO);
    TEST_ASSERT(rig_open(rig) == RIG_OK);
    TEST_CHECK(offers_tuner(rig));
    close_on_mock(rig, &m);
}


TEST_LIST =
{
    { "attached_reconnect_preserves_identity", test_attached_reconnect_preserves_identity },
    { "attached_iq_never_uses_another_stations_panadapter", test_attached_iq_never_uses_another_stations_panadapter },
    { "attached_iq_changes_nothing_in_smartsdr", test_attached_iq_changes_nothing_in_smartsdr },
    { "attached_iq_fails_when_smartsdr_ends_it", test_attached_iq_fails_when_smartsdr_ends_it },
    { "attached_iq_notices_a_change_that_was_undone", test_attached_iq_notices_a_change_that_was_undone },
    { "attached_iq_notices_a_change_while_opening", test_attached_iq_notices_a_change_while_opening },
    { "attached_iq_uses_the_panadapter_of_the_reopened_slice", test_attached_iq_uses_the_panadapter_of_the_reopened_slice },
    { "attached_iq_needs_a_channel_chosen_in_smartsdr", test_attached_iq_needs_a_channel_chosen_in_smartsdr },
    { "tuner_start_and_result", test_tuner_start_and_result },
    { "tuner_start_stays_off_another_stations_slice", test_tuner_start_stays_off_another_stations_slice },
    { "tuner_start_leaves_smartsdr_settings", test_tuner_start_leaves_smartsdr_settings },
    { "tuner_start_uses_the_split_transmit_slice", test_tuner_start_uses_the_split_transmit_slice },
    { "no_tuner_no_start", test_no_tuner_no_start },
    { "station_choice", test_station_choice },
    { "station_elsewhere_reopened", test_station_elsewhere_reopened },
    { "attached_split_off_leaves_the_transmitter", test_attached_split_off_leaves_the_transmitter },
    { "attached_refused_ptt", test_attached_refused_ptt },
    { "station_left_keyed", test_station_left_keyed },
    { "unconfirmed_tx_retried_on_next_open", test_unconfirmed_tx_retried_on_next_open },
    { "keyed_split_survives_route_change", test_keyed_split_survives_route_change },
    { "failed_unkey_preserves_created_split", test_failed_unkey_preserves_created_split },
    { "split_slice_left_behind", test_split_slice_left_behind },
    { "station_left_keyed_after_automatic_reconnect", test_station_left_keyed_after_automatic_reconnect },
    { "attached_tx_needs_current_dax_status", test_attached_tx_needs_current_dax_status },
    { "attached_dax_recovery", test_attached_dax_recovery },
    { "attached_dax_retry_on_close", test_attached_dax_retry_on_close },
    { "attached_dax_waits_for_mox_release", test_attached_dax_waits_for_mox_release },
    { "attached_dax_restore_excludes_replacement", test_attached_dax_restore_excludes_replacement },
    { "attached_audio_source", test_attached_audio_source },
    { "models_and_smartsdr", test_models_and_smartsdr },
    { "attached_ptt_readback", test_attached_ptt_readback },
    { "attached_split_slice_is_a_letter_of_the_station", test_attached_split_slice_is_a_letter_of_the_station },
    { "attached_slice_number_is_used_again", test_attached_slice_number_is_used_again },
    { "attached_morse_goes_out_on_our_slice", test_attached_morse_goes_out_on_our_slice },
    { "station_left_keyed_through_a_failed_open", test_station_left_keyed_through_a_failed_open },
    { "login_slice_is_not_a_second_vfo", test_login_slice_is_not_a_second_vfo },
    { "sub_frequency_never_aliases_main", test_sub_frequency_never_aliases_main },
    { "invalid_sub_mode_does_not_create_split", test_invalid_sub_mode_does_not_create_split },
    { "refused_split_mode_preserves_routing", test_refused_split_mode_preserves_routing },
    { "split_beside_another_station", test_split_beside_another_station },
    { "foreign_main_loss_during_split_create_cleans_up", test_foreign_main_loss_during_split_create_cleans_up },
    { "main_foreign_owner_learned_during_split_create", test_main_foreign_owner_learned_during_split_create },
    { "failed_foreign_split_teardown_preserves_routing", test_failed_foreign_split_teardown_preserves_routing },
    { "configured_split_beside_another_station", test_configured_split_beside_another_station },
    { "main_slice_loss_discards_split", test_main_slice_loss_discards_split },
    { "split_mode_sends_the_width_after_the_mode", test_split_mode_sends_the_width_after_the_mode },
    { "split_mode_without_a_width_leaves_the_filters_alone", test_split_mode_without_a_width_leaves_the_filters_alone },
    { "vfo_names_map_to_the_right_receiver", test_vfo_names_map_to_the_right_receiver },
    { "selecting_sub_without_a_second_slice_is_refused", test_selecting_sub_without_a_second_slice_is_refused },
    { "reading_the_vfo_reports_main_with_one_slice", test_reading_the_vfo_reports_main_with_one_slice },
    { "split_on_creates_a_slice_and_gives_it_the_transmitter", test_split_on_creates_a_slice_and_gives_it_the_transmitter },
    { "split_on_twice_creates_only_one_slice", test_split_on_twice_creates_only_one_slice },
    { "split_off_returns_the_transmitter_and_the_slice", test_split_off_returns_the_transmitter_and_the_slice },
    { "split_off_leaves_a_slice_it_did_not_create", test_split_off_leaves_a_slice_it_did_not_create },
    { "split_freq_tunes_the_transmit_slice", test_split_freq_tunes_the_transmit_slice },
    { "split_on_preserves_existing_tx_slice_through_ptt", test_split_on_preserves_existing_tx_slice_through_ptt },
    { "removed_slice_clears_stale_tx_flag", test_removed_slice_clears_stale_tx_flag },
    { "split_freq_and_ptt_stay_aligned_after_gui_moves_tx", test_split_freq_and_ptt_stay_aligned_after_gui_moves_tx },
    { "multiflex_split_respects_slice_owner", test_multiflex_split_respects_slice_owner },
    { "split_tracks_owner_reported_after_tx", test_split_tracks_owner_reported_after_tx },
    { "reopen_discards_previous_split_selection", test_reopen_discards_previous_split_selection },
    { "failed_split_assignment_releases_slice_and_can_retry", test_failed_split_assignment_releases_slice_and_can_retry },
    { "split_recreates_removed_slice_after_foreign_reuse", test_split_recreates_removed_slice_after_foreign_reuse },
    { "split_create_preserves_txant_and_restores_main_active", test_split_create_preserves_txant_and_restores_main_active },
    { "split_create_skips_txant_when_bound_txant_unknown", test_split_create_skips_txant_when_bound_txant_unknown },
    { "split_create_rolls_back_on_txant_or_active_refusal", test_split_create_rolls_back_on_txant_or_active_refusal },
    { "split_reuse_leaves_existing_slice_txant_and_active_alone", test_split_reuse_leaves_existing_slice_txant_and_active_alone },
    { "receive_iq_simplex_and_rig_split_with_foreign_slice", test_receive_iq_simplex_and_rig_split_with_foreign_slice },
    { NULL, NULL }
};
