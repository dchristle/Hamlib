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
    RIG *rig = open_with_login_slice(&m, RIG_MODEL_SMARTSDR_A);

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
    RIG *rig = open_with_login_slice(&m, RIG_MODEL_SMARTSDR_A);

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
    RIG *rig = open_with_login_slice(&m, RIG_MODEL_SMARTSDR_A);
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
    rig = open_model_on_mock(&m, RIG_MODEL_SMARTSDR_A);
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
    RIG *rig = open_with_login_slice(&m, RIG_MODEL_SMARTSDR_A);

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
    RIG *rig = open_with_login_slice(&m, RIG_MODEL_SMARTSDR_A);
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
    RIG *rig = open_with_login_slice(&m, RIG_MODEL_SMARTSDR_A);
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


TEST_LIST =
{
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
