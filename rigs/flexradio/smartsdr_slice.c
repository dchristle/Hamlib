/*
 *  Hamlib SmartSDR slices: split, VFO selection and VFO operations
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

/* A SmartSDR slice is a complete receiver with one frequency, and the radio */
/* owns as many as eight of them independently of any client. Hamlib expects */
/* two VFOs and one rig. This file reconciles the two: which slice this rig  */
/* drives, which one holds the transmitter, and how to make one appear when  */
/* Hamlib asks for something the radio has no slice for.                     */

#include <limits.h>
#include <math.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hamlib/rig.h"
#include "hamlib/rig_state.h"
#include "hamlib/port.h"
#include "misc.h"
#include "cache.h"
#include "smartsdr_priv.h"
#include "smartsdr_props.h"
#include "smartsdr_rig.h"
#include "smartsdr_session.h"
#include "smartsdr_slice.h"
#include "smartsdr_stream.h"


void smartsdr_finish_recovery(struct smartsdr_priv_data *priv)
{
    if (!priv->attached_keyed && priv->split_created_slice < 0
            && priv->restore_station_dax == SMARTSDR_DAX_KEEP)
    {
        priv->left_behind_ms = 0;
    }
}


static void forget_slice(struct smartsdr_priv_data *priv, int slice)
{
    uint64_t next = priv->slices[slice].incarnation + 1;
    memset(&priv->slices[slice], 0, sizeof(priv->slices[slice]));
    priv->slices[slice].incarnation = next;
    if (priv->split_created_slice == slice)
    {
        priv->split_created_slice = -1;
        smartsdr_finish_recovery(priv);
    }
    if (priv->selected_sub == slice || priv->slicenum == slice)
    {
        priv->selected_sub = -1;
    }
    if (priv->split_tx_slice == slice || priv->slicenum == slice)
    {
        if (priv->attached_handle && priv->split_tx_slice >= 0)
        {
            priv->split_route_lost = 1;
        }
        priv->split_tx_slice = -1;
    }
    if (priv->slicenum == slice)
    {
        smartsdr_props_clear_slice(priv);
        if (priv->own_slice)
        {
            priv->own_slice_bound = 0;
            priv->slice_pan_id = 0U;
            priv->slice_waterfall_id = 0U;
            priv->pan_waterfall_bind_pan_id = 0U;
            priv->iq_pan_id = 0U;
            priv->iq_center_pending = 0;
            priv->pan_center_hz = 0.0;
        }
    }
    if (priv->opened_slice == slice)
    {
        priv->opened_slice = -1;
    }
    if (priv->dax_tx_routed_slice == slice)
    {
        priv->dax_tx_routed_slice = -1;
    }
}

/* The TX flag and its owner may arrive in separate status lines. The last
 * selection for that station wins regardless of when each owner is learned. */
static void reconcile_tx_owner(struct smartsdr_priv_data *priv, int slice)
{
    uint32_t owner = priv->slices[slice].client_handle;
    int i, newest = slice;

    if (owner)
    {
        for (i = 0; i < SMARTSDR_MAX_SLICES; i++)
        {
            if (i != slice && priv->slices[i].client_handle == owner)
            {
                if (priv->slices[i].tx_order > priv->slices[newest].tx_order)
                {
                    priv->slices[newest].tx_order = 0;
                    newest = i;
                }
                else
                {
                    priv->slices[i].tx_order = 0;
                }
            }
        }
    }
    if (smartsdr_main_slice_bound(priv)
            && (newest == priv->slicenum
                || (owner && priv->slices[priv->slicenum].client_handle == owner)))
    {
        priv->props[SMARTSDR_P_TX].ival = (newest == priv->slicenum);
        priv->props[SMARTSDR_P_TX].seen = 1;
    }
}

static void note_tx_slice(struct smartsdr_priv_data *priv, int slice)
{
    priv->slices[slice].tx_seen = 1;
    priv->slices[slice].tx_order = ++priv->tx_order;
    reconcile_tx_owner(priv, slice);
}


void smartsdr_slice_info_absorb(struct smartsdr_priv_data *priv, int slicenum,
                                const char *line)
{
    const char *v;
    long l;
    double d;
    int owner_changed = 0;

    if (priv == NULL || line == NULL
            || slicenum < 0 || slicenum >= SMARTSDR_MAX_SLICES)
    {
        return;
    }

    v = smartsdr_status_find(line, "index_letter");
    if (priv->attached_handle && v && *v >= 'A' && *v <= 'H'
            && priv->slices[slicenum].letter && priv->slices[slicenum].letter != *v)
    {
        forget_slice(priv, slicenum);
    }

    v = smartsdr_status_find(line, "client_handle");
    if (v)
    {
        char *end;
        unsigned long long handle = strtoull(v, &end, 0);
        if (end != v && handle <= UINT32_MAX
                && (*end == ' ' || *end == '\0' || *end == '\r' || *end == '\n'))
        {
            if (priv->slices[slicenum].client_handle
                    && priv->slices[slicenum].client_handle != (uint32_t)handle)
            {
                forget_slice(priv, slicenum);
            }
            if (!priv->slices[slicenum].client_handle && handle)
            {
                priv->slices[slicenum].client_handle = (uint32_t)handle;
                owner_changed = 1;
            }
        }
    }

    if (smartsdr_status_as_long(smartsdr_status_find(line, "in_use"), &l))
    {
        if (!l)
        {
            forget_slice(priv, slicenum);
            return;
        }
        priv->slices[slicenum].in_use = 1;
    }

    v = smartsdr_status_find(line, "index_letter");
    if (v && *v >= 'A' && *v <= 'H')
    {
        priv->slices[slicenum].letter = *v;
        if (priv->attached_keyed && !priv->key_target.letter
                && priv->key_target.slice == slicenum
                && priv->key_target.generation == priv->session_gen
                && priv->key_target.incarnation == priv->slices[slicenum].incarnation)
        {
            priv->key_target.letter = *v;
        }
    }

    v = smartsdr_status_find(line, "pan");
    if (v)
    {
        char *end;
        unsigned long long pan = strtoull(v, &end, 0);
        if (end != v && pan <= UINT32_MAX
                && (*end == ' ' || *end == '\0' || *end == '\r' || *end == '\n'))
        {
            priv->slices[slicenum].pan_id = (uint32_t)pan;
        }
    }

    if (smartsdr_status_as_long(smartsdr_status_find(line, "tx"), &l))
    {
        if (l)
        {
            note_tx_slice(priv, slicenum);
        }
        else
        {
            priv->slices[slicenum].tx_seen = 1;
            priv->slices[slicenum].tx_order = 0;
        }
    }
    else if (owner_changed && priv->slices[slicenum].tx_order)
    {
        reconcile_tx_owner(priv, slicenum);
    }

    if (smartsdr_status_as_double(smartsdr_status_find(line, "RF_frequency"), &d))
    {
        priv->slices[slicenum].freq_hz = d * 1e6;
    }

    if (smartsdr_status_as_long(smartsdr_status_find(line, "active"), &l))
    {
        priv->slices[slicenum].active = (uint8_t)(l != 0);
    }

    if (smartsdr_status_as_long(smartsdr_status_find(line, "filter_lo"), &l))
    {
        priv->slices[slicenum].filter_lo = (int)l;
    }

    if (smartsdr_status_as_long(smartsdr_status_find(line, "filter_hi"), &l))
    {
        priv->slices[slicenum].filter_hi = (int)l;
    }

    v = smartsdr_status_find(line, "mode");

    if (v != NULL)
    {
        char name[24];
        size_t n = 0;
        rmode_t m;

        while (v[n] != '\0' && v[n] != ' ' && v[n] != '\n'
                && n + 1 < sizeof(name))
        {
            name[n] = v[n];
            n++;
        }

        name[n] = '\0';

        if (smartsdr_parse_mode_status_value(name, &m) == 0)
        {
            priv->slices[slicenum].mode = m;
            priv->slices[slicenum].mode_seen = 1;
        }
    }
}


/* The station whose slices this client creates and keys. */
uint32_t smartsdr_station_handle(const struct smartsdr_priv_data *priv)
{
    return priv->attached_handle != 0U ? priv->attached_handle
           : priv->client_handle;
}


static int main_owned_by_client(const struct smartsdr_priv_data *priv)
{
    return smartsdr_main_slice_bound(priv) && priv->client_handle
           && priv->slices[priv->slicenum].client_handle == priv->client_handle;
}


int smartsdr_tx_slice(const struct smartsdr_priv_data *priv)
{
    int i;

    /* Each GUI client can have its own active TX slice at login. It only
     * implies split when this client also owns the receive slice. */
    if (!main_owned_by_client(priv))
    {
        return -1;
    }

    for (i = 0; i < SMARTSDR_MAX_SLICES; i++)
    {
        if (priv->slices[i].in_use && priv->slices[i].tx_order
                && priv->slices[i].client_handle == priv->client_handle)
        {
            return i;
        }
    }

    return -1;
}


int smartsdr_effective_tx_slice(const struct smartsdr_priv_data *priv)
{
    int own = smartsdr_own_split_slice(priv);
    return own >= 0 ? own : smartsdr_tx_slice(priv);
}


/* Hamlib addresses two VFOs; this radio has one receiver per slice. Main is
 * the slice this rig is bound to, Sub is the transmit slice. A/B are accepted
 * as aliases because vfo_fixup rewrites them into the Main family only when
 * the current VFO is already Main-ish, so the backend cannot rely on it. */
int smartsdr_vfo_is_sub(vfo_t vfo)
{
    switch (vfo)
    {
    case RIG_VFO_SUB:
    case RIG_VFO_SUB_A:
    case RIG_VFO_B:
    case RIG_VFO_MAIN_B:
    case RIG_VFO_TX:
        return 1;

    case RIG_VFO_MAIN:
    case RIG_VFO_MAIN_A:
    case RIG_VFO_A:
    case RIG_VFO_CURR:
    case RIG_VFO_NONE:
        return 0;

    default:
        return -1;
    }
}


/* The slice behind the Sub VFO. With create, one is made when neither the
 * override nor tx=1 gives a usable slice; without it, an absent slice is
 * reported unavailable rather than quietly conjured by a read. */
int smartsdr_sub_slice(RIG *rig, int create)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    int slice;

    smartsdr_state_lock(priv);
    if (priv->session_lost)
    {
        smartsdr_state_unlock(priv);
        return -1;
    }
    slice = smartsdr_effective_tx_slice(priv);

    if (slice == priv->slicenum)
    {
        slice = -1;
    }

    smartsdr_state_unlock(priv);

    if (slice >= 0 || !create)
    {
        return slice;
    }

    if (smartsdr_create_split_slice(rig) != RIG_OK)
    {
        return -1;
    }

    smartsdr_state_lock(priv);
    slice = smartsdr_effective_tx_slice(priv);
    smartsdr_state_unlock(priv);

    return slice;
}


/* The classic operating values, derived from the tracked properties so there
 * is one place where radio status becomes rig state. */
freq_t smartsdr_slice_freq(const struct smartsdr_priv_data *priv)
{
    /* The radio reports RF_frequency in MHz. */
    return (freq_t)(priv->props[SMARTSDR_P_RF_FREQUENCY].dval * 1e6);
}


void smartsdr_slice_set_freq(struct smartsdr_priv_data *priv, freq_t hz)
{
    priv->props[SMARTSDR_P_RF_FREQUENCY].dval = (double)hz / 1e6;
    priv->props[SMARTSDR_P_RF_FREQUENCY].ival = (int)((double)hz / 1e6);
    priv->props[SMARTSDR_P_RF_FREQUENCY].seen = 1;
    priv->props[SMARTSDR_P_RF_FREQUENCY].stamp_ms = smartsdr_now_ms();
}


rmode_t smartsdr_slice_mode(const struct smartsdr_priv_data *priv)
{
    rmode_t mode = RIG_MODE_NONE;

    if (priv->props[SMARTSDR_P_MODE].seen
            && smartsdr_parse_mode_status_value(priv->props[SMARTSDR_P_MODE].sval,
                                                &mode) == 0)
    {
        return mode;
    }

    return RIG_MODE_NONE;
}


pbwidth_t smartsdr_slice_width(const struct smartsdr_priv_data *priv)
{
    /* The radio reports the passband as filter edges relative to the carrier,
     * and both are negative for the lower-sideband modes, so the width is the
     * span rather than the upper edge. */
    return (pbwidth_t)(priv->props[SMARTSDR_P_FILTER_HI].ival
                       - priv->props[SMARTSDR_P_FILTER_LO].ival);
}


int smartsdr_own_split_slice(const struct smartsdr_priv_data *priv)
{
    int slice = priv->split_tx_slice;

    if (slice < 0 || slice >= SMARTSDR_MAX_SLICES || slice == priv->slicenum)
    {
        return -1;
    }
    if (priv->attached_handle)
    {
        if (priv->slices[slice].client_handle != priv->attached_handle
                || (priv->split_slice_override >= 0
                    && priv->slices[slice].letter != 'A' + priv->split_slice_override))
        {
            return -1;
        }
    }
    else if (slice == priv->split_slice_override)
    {
        return slice;
    }
    return priv->slices[slice].in_use ? slice : -1;
}


int smartsdr_station_slice(const struct smartsdr_priv_data *priv, char letter)
{
    int i;

    for (i = 0; i < SMARTSDR_MAX_SLICES; i++)
    {
        if (priv->slices[i].in_use
                && priv->slices[i].client_handle == priv->attached_handle
                && priv->slices[i].letter == letter)
        {
            return i;
        }
    }

    return -1;
}


/* The slice to use for split: the one split_slice names, or else the one in
 * use as the transmit slice, -1 if there is none. Called with the state lock
 * held. */
static int choose_split_slice(const struct smartsdr_priv_data *priv, int *slice)
{
    if (priv->split_slice_override < 0)
    {
        *slice = smartsdr_effective_tx_slice(priv);
        return RIG_OK;
    }

    if (priv->attached_handle == 0U)
    {
        *slice = priv->split_slice_override;
        return RIG_OK;
    }

    *slice = smartsdr_station_slice(priv, (char)('A' + priv->split_slice_override));
    return *slice >= 0 ? RIG_OK : -RIG_ENAVAIL;
}


int smartsdr_main_slice_bound(const struct smartsdr_priv_data *priv)
{
    if (priv->slicenum < 0 || priv->slicenum >= SMARTSDR_MAX_SLICES)
    {
        return 0;
    }

    return priv->slices[priv->slicenum].in_use
           && (!priv->own_slice || priv->own_slice_bound)
           /* Once the slice is closed, its number can go to another one, of
            * any station. */
           && (priv->attached_handle == 0U
               || (priv->slices[priv->slicenum].client_handle
                   == priv->attached_handle
                   && priv->slices[priv->slicenum].letter
                   == priv->wanted_letter));
}


int smartsdr_ptt_slice(const struct smartsdr_priv_data *priv)
{
    int split = smartsdr_own_split_slice(priv);

    if (priv->split_route_lost)
    {
        return -1;
    }

    if (split >= 0)
    {
        return split;
    }

    return smartsdr_main_slice_bound(priv) ? priv->slicenum : -1;
}


int smartsdr_slice_owned_by_other(const struct smartsdr_priv_data *priv,
                                  int slice)
{
    uint32_t self = smartsdr_station_handle(priv);

    return slice >= 0 && slice < SMARTSDR_MAX_SLICES
           && self != 0U
           && priv->slices[slice].client_handle != 0U
           && priv->slices[slice].client_handle != self;
}


/* Transmitting counts for this rig when its resolved TX slice holds TX and,
 * if the interlock reports a transmitting client, that handle matches the
 * slice's owner rather than another multiFLEX station. */
int smartsdr_slice_ptt(const struct smartsdr_priv_data *priv)
{
    int tx_slice = smartsdr_ptt_slice(priv);
    uint32_t slice_owner;

    if (tx_slice < 0 || !smartsdr_slice_holds_tx(priv, tx_slice))
    {
        return 0;
    }

    if (strcmp(priv->props[SMARTSDR_P_STATE].sval, "TRANSMITTING") != 0)
    {
        return 0;
    }

    slice_owner = priv->slices[tx_slice].client_handle;
    if (priv->interlock_tx_client_handle_seen && slice_owner != 0U
            && priv->interlock_tx_client_handle != slice_owner)
    {
        return 0;
    }

    return 1;
}


int smartsdr_slice_holds_tx(const struct smartsdr_priv_data *priv, int slice)
{
    if (slice < 0 || slice >= SMARTSDR_MAX_SLICES)
    {
        return 0;
    }

    /* This rig's own slice is tracked in its properties; the others only in
     * the slice table. */
    if (slice == priv->slicenum && smartsdr_main_slice_bound(priv)
            && priv->props[SMARTSDR_P_TX].seen)
    {
        return priv->props[SMARTSDR_P_TX].ival != 0;
    }

    return priv->slices[slice].tx_order != 0;
}


/* ------------------------------------------------------------------ */
/* Split                                                               */
/* ------------------------------------------------------------------ */

/* SmartSDR has no second VFO. A slice is a complete receiver with one
 * frequency, and each station selects one slice for TX. Split is therefore
 * "the transmit slice is not the one I am receiving on", and setting it up
 * can mean creating a second slice -- which is what the radio's own SPLIT button
 * does. */


/* Create the transmit slice on this slice's frequency and hand it the
 * transmitter. The caller sets the transmit frequency separately. */
/* Ask the radio for a new slice and return its number, or negative on failure.
 * A frequency has to be supplied: a bare "slice create" reports success with an
 * empty body and no slice number, which is useless and, read naively, would
 * name slice 0. The radio picks the index itself -- it cannot be requested. */
int smartsdr_slice_create(RIG *rig, double freq_hz, const char *ant,
                          const char *mode)
{
    char cmd[128];
    char resp[SMARTSDR_RESP_LEN];
    const char *body;
    char *end = NULL;
    long created = -1;
    int retval;

    snprintf(cmd, sizeof(cmd), "slice create freq=%.6f ant=%s mode=%s",
             freq_hz / 1e6, ant, mode);
    retval = smartsdr_transaction_resp(rig, cmd, resp, sizeof(resp));

    if (retval != RIG_OK)
    {
        return retval;
    }

    /* The R-line body is the new slice number. An empty body must not be read
     * as slice 0, or turning split off would remove the operator's own slice. */
    body = strrchr(resp, '|');

    if (body != NULL)
    {
        created = strtol(body + 1, &end, 10);

        if (end == body + 1)
        {
            created = -1;
        }
    }

    if (created < 0 || created >= SMARTSDR_MAX_SLICES)
    {
        rig_debug(RIG_DEBUG_ERR,
                  "%s: slice create gave no usable id (resp=\"%s\")\n",
                  __func__, resp);
        return -RIG_EPROTO;
    }

    return (int)created;
}


static int remove_owned_slice(RIG *rig, int *owned)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    char cmd[64];
    int slice, retval;

    smartsdr_state_lock(priv);
    slice = *owned;
    if (slice >= 0 && priv->attached_handle
            && priv->slices[slice].client_handle != priv->attached_handle)
    {
        smartsdr_state_unlock(priv);
        return -RIG_ENAVAIL;
    }
    smartsdr_state_unlock(priv);
    if (slice < 0)
    {
        return RIG_OK;
    }

    snprintf(cmd, sizeof(cmd), "slice remove %d", slice);
    retval = smartsdr_transaction_resp(rig, cmd, NULL, 0);
    smartsdr_state_lock(priv);
    if (retval == RIG_OK && *owned == slice)
    {
        forget_slice(priv, slice);
    }
    smartsdr_state_unlock(priv);
    return retval;
}


struct split_txant_assignment
{
    struct smartsdr_priv_data *priv;
    int slice;
    uint64_t incarnation;
    const char *name;
    int applied;
};

static void accept_split_txant(void *arg)
{
    struct split_txant_assignment *set = arg;
    struct smartsdr_slice_info *info = &set->priv->slices[set->slice];

    smartsdr_state_lock(set->priv);
    if (set->priv->split_created_slice == set->slice
            && info->incarnation == set->incarnation
            && !set->priv->session_lost)
    {
        snprintf(info->txant.sval, sizeof(info->txant.sval), "%s", set->name);
        info->txant.stamp_ms = smartsdr_now_ms();
        info->txant.seen = 1;
        set->applied = 1;
    }
    smartsdr_state_unlock(set->priv);
}


struct split_active_assignment
{
    struct smartsdr_priv_data *priv;
    int created;
    uint64_t created_incarnation;
    int main_slice;
    uint64_t main_incarnation;
    int applied;
};

static void accept_split_active(void *arg)
{
    struct split_active_assignment *set = arg;

    smartsdr_state_lock(set->priv);
    if (set->priv->split_created_slice == set->created
            && set->priv->slices[set->created].incarnation == set->created_incarnation
            && set->priv->slices[set->main_slice].incarnation == set->main_incarnation
            && !set->priv->session_lost)
    {
        set->priv->slices[set->created].active = 0;
        set->priv->slices[set->main_slice].active = 1;
        set->applied = 1;
    }
    smartsdr_state_unlock(set->priv);
}


struct split_settings
{
    freq_t freq;
    rmode_t mode;
    pbwidth_t width;
};

static int configure_split_slice(RIG *rig, int slice, const struct split_settings *settings);


static int create_split_slice(RIG *rig, const struct split_settings *settings)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    char cmd[128];
    char ant[sizeof(priv->slices[0].rxant.sval)];
    char txant[sizeof(priv->slices[0].txant.sval)] = "";
    char mode[sizeof(priv->props[0].sval)];
    freq_t freq;
    int created, main_slice;
    int have_txant = 0, newly_created = 0, main_foreign = 0;
    uint64_t created_incarnation = 0, main_incarnation;
    int retval;

    smartsdr_state_lock(priv);
    if (!smartsdr_main_slice_bound(priv))
    {
        smartsdr_state_unlock(priv);
        return -RIG_ENAVAIL;
    }
    created = priv->split_created_slice;
    main_slice = priv->slicenum;
    main_incarnation = priv->slices[main_slice].incarnation;
    main_foreign = smartsdr_slice_owned_by_other(priv, main_slice);
    if (created >= 0)
    {
        created_incarnation = priv->slices[created].incarnation;
    }
    freq = smartsdr_slice_freq(priv);
    snprintf(ant, sizeof(ant), "%s", priv->slices[main_slice].rxant.seen
             ? priv->slices[main_slice].rxant.sval : "ANT1");
    if (smartsdr_value_valid(priv, &priv->slices[main_slice].txant)
            && priv->slices[main_slice].txant.sval[0] != '\0')
    {
        snprintf(txant, sizeof(txant), "%s", priv->slices[main_slice].txant.sval);
        have_txant = 1;
    }
    snprintf(mode, sizeof(mode), "%s", priv->props[SMARTSDR_P_MODE].seen
             ? priv->props[SMARTSDR_P_MODE].sval : "USB");
    smartsdr_state_unlock(priv);

    if (created < 0)
    {
        created = smartsdr_slice_create(rig, (double)freq, ant, mode);
        if (created < 0)
        {
            return created;
        }

        smartsdr_state_lock(priv);
        priv->split_created_slice = created;
        priv->slices[created].in_use = 1;
        priv->slices[created].client_handle = smartsdr_station_handle(priv);
        priv->slices[created].freq_hz = (double)freq;
        created_incarnation = priv->slices[created].incarnation;
        smartsdr_state_unlock(priv);
        newly_created = 1;
    }

    if (newly_created && have_txant)
    {
        struct split_txant_assignment txant_set = {
            priv, created, created_incarnation, txant, 0
        };

        if (smartsdr_prop_build_set_cmd(SMARTSDR_P_TXANT, created, txant,
                                        cmd, sizeof(cmd)) < 0)
        {
            (void)remove_owned_slice(rig, &priv->split_created_slice);
            return -RIG_EINVAL;
        }

        retval = smartsdr_transaction_on_success(rig, cmd,
                                                 accept_split_txant, &txant_set);
        if (retval == RIG_OK && !txant_set.applied)
        {
            retval = -RIG_ENAVAIL;
        }
        if (retval != RIG_OK)
        {
            (void)remove_owned_slice(rig, &priv->split_created_slice);
            return retval;
        }
    }

    /* Keep the original transmitter until the radio accepts the request. */
    if (settings)
    {
        retval = configure_split_slice(rig, created, settings);
        smartsdr_state_lock(priv);
        if (retval == RIG_OK && (priv->split_created_slice != created
                                 || priv->slices[created].incarnation != created_incarnation
                                 || priv->slices[main_slice].incarnation != main_incarnation))
        {
            retval = -RIG_ENAVAIL;
        }
        smartsdr_state_unlock(priv);
        if (retval != RIG_OK)
        {
            if (newly_created)
            {
                (void)remove_owned_slice(rig, &priv->split_created_slice);
            }
            return retval;
        }
    }

    snprintf(cmd, sizeof(cmd), "slice set %d tx=1", created);
    retval = smartsdr_transaction_resp(rig, cmd, NULL, 0);
    if (retval != RIG_OK)
    {
        (void)remove_owned_slice(rig, &priv->split_created_slice);
        return retval;
    }

    /* Re-check Main's identity and ownership after the blocking setup commands
     * above: Main may have disappeared or learned a foreign owner in flight. */
    {
        int valid;

        smartsdr_state_lock(priv);
        valid = priv->split_created_slice == created
                && priv->slices[created].incarnation == created_incarnation
                && smartsdr_main_slice_bound(priv)
                && priv->slicenum == main_slice
                && priv->slices[main_slice].incarnation == main_incarnation;
        main_foreign = smartsdr_slice_owned_by_other(priv, main_slice);
        smartsdr_state_unlock(priv);
        if (!valid)
        {
            (void)remove_owned_slice(rig, &priv->split_created_slice);
            return -RIG_ENAVAIL;
        }
    }

    /* Creating a slice on SmartSDR makes it the active slice for this client.
     * When this client also owns the bound receiver, restore Main as active so
     * get_vfo() stays on Main. When another station owns Main, leave its
     * active slice untouched; get_vfo() already tracks selected_sub instead. */
    if (!main_foreign)
    {
        struct split_active_assignment active_set = {
            priv, created, created_incarnation, main_slice, main_incarnation, 0
        };

        snprintf(cmd, sizeof(cmd), "slice set %d active=1", main_slice);
        retval = smartsdr_transaction_on_success(rig, cmd,
                                                 accept_split_active, &active_set);
        if (retval == RIG_OK && !active_set.applied)
        {
            retval = -RIG_ENAVAIL;
        }
        if (retval != RIG_OK)
        {
            int restore_main_tx;

            smartsdr_state_lock(priv);
            restore_main_tx = smartsdr_main_slice_bound(priv)
                              && priv->slicenum == main_slice
                              && priv->slices[main_slice].incarnation == main_incarnation
                              && !smartsdr_slice_owned_by_other(priv, main_slice);
            smartsdr_state_unlock(priv);
            if (restore_main_tx)
            {
                snprintf(cmd, sizeof(cmd), "slice set %d tx=1", main_slice);
                (void)smartsdr_transaction_resp(rig, cmd, NULL, 0);
            }
            (void)remove_owned_slice(rig, &priv->split_created_slice);
            return retval;
        }
    }

    smartsdr_state_lock(priv);
    if (priv->split_created_slice == created
            && priv->slices[created].incarnation == created_incarnation
            && smartsdr_main_slice_bound(priv)
            && priv->slicenum == main_slice
            && priv->slices[main_slice].incarnation == main_incarnation)
    {
        note_tx_slice(priv, created);
        priv->split_tx_slice = created;
        priv->split_route_lost = 0;
        priv->selected_sub = -1;
    }
    else
    {
        retval = -RIG_ENAVAIL;
    }
    smartsdr_state_unlock(priv);

    if (retval != RIG_OK)
    {
        (void)remove_owned_slice(rig, &priv->split_created_slice);
    }

    return retval;
}


int smartsdr_create_split_slice(RIG *rig)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    int retval;

    pthread_mutex_lock(&priv->stream_session_mutex);
    retval = priv->session_lost ? -RIG_EIO : create_split_slice(rig, NULL);
    pthread_mutex_unlock(&priv->stream_session_mutex);
    return retval;
}


/* ------------------------------------------------------------------ */
/* Left behind by a lost connection                                    */
/* ------------------------------------------------------------------ */

/* The radio undoes nothing when a client that works for a station goes away:
 * the station can stay keyed and keeps the split slice. An application reopens
 * with a new RIG, so what is left behind is remembered outside of it. */
#define LEFT_BEHIND_MAX    8
#define LEFT_BEHIND_MS     (2 * 60 * 1000)
#define TX_STATUS_WAIT_MS  1000

struct left_behind
{
    char radio[HAMLIB_FILPATHLEN];
    uint32_t station;       /* zero when the entry is free */
    char client_id[40];
    char keyed_letter;
    char split_letter;
    uint8_t restore_dax;
    int keyed_slice;        /* slice the station was keyed on, else -1 */
    int split_slice;        /* split slice created there, else -1 */
    double split_hz;
    int64_t when_ms;
};

static struct left_behind left_behind[LEFT_BEHIND_MAX];
static pthread_mutex_t left_behind_lock = PTHREAD_MUTEX_INITIALIZER;


static void save_note(struct left_behind note);

void smartsdr_note_left_behind(RIG *rig, int64_t when_ms)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    struct left_behind note;

    memset(&note, 0, sizeof(note));
    SNPRINTF(note.radio, sizeof(note.radio), "%s", RIGPORT(rig)->pathname);

    smartsdr_state_lock(priv);
    note.when_ms = priv->left_behind_ms ? priv->left_behind_ms : when_ms;
    note.station = priv->attached_handle;
    note.restore_dax = priv->restore_station_dax;
    memcpy(note.client_id, priv->station_id, sizeof(note.client_id));
    note.keyed_slice = priv->attached_keyed ? priv->key_target.slice : -1;
    note.keyed_letter = priv->key_target.letter;
    note.split_slice = priv->split_created_slice;
    if (note.split_slice >= 0)
    {
        note.split_hz = priv->slices[note.split_slice].freq_hz;
        note.split_letter = priv->slices[note.split_slice].letter;
    }
    smartsdr_state_unlock(priv);

    save_note(note);
}


static void save_note(struct left_behind note)
{
    int i, slot = 0;

    if (note.station == 0U || (note.keyed_slice < 0 && note.split_slice < 0
                                && note.restore_dax == SMARTSDR_DAX_KEEP))
    {
        return;
    }

    pthread_mutex_lock(&left_behind_lock);
    for (i = 0; i < LEFT_BEHIND_MAX; i++)
    {
        /* Every attempt to reconnect notes the same again. */
        if (left_behind[i].station == note.station
                && strcmp(left_behind[i].client_id, note.client_id) == 0
                && left_behind[i].keyed_slice == note.keyed_slice
                && left_behind[i].split_slice == note.split_slice
                && strcmp(left_behind[i].radio, note.radio) == 0)
        {
            slot = i;
            break;
        }
        if (left_behind[slot].station != 0U && left_behind[i].station == 0U)
        {
            slot = i;
        }
        else if (left_behind[slot].station != 0U
                 && left_behind[i].when_ms < left_behind[slot].when_ms)
        {
            slot = i;
        }
    }
    left_behind[slot] = note;
    pthread_mutex_unlock(&left_behind_lock);
}


void smartsdr_clear_pending_key(RIG *rig)
{
    struct smartsdr_priv_data *priv = STATE(rig)->priv;
    int i;

    priv->pending_key = 0;
    smartsdr_finish_recovery(priv);
    pthread_mutex_lock(&left_behind_lock);
    for (i = 0; i < LEFT_BEHIND_MAX; i++)
    {
        if (left_behind[i].station == priv->attached_handle
                && strcmp(left_behind[i].client_id, priv->station_id) == 0
                && strcmp(left_behind[i].radio, RIGPORT(rig)->pathname) == 0)
        {
            left_behind[i].keyed_slice = -1;
        }
    }
    pthread_mutex_unlock(&left_behind_lock);
}


static int take_left_behind(const char *radio, uint32_t station, const char *id,
                            struct left_behind *note)
{
    int i, found = 0;

    pthread_mutex_lock(&left_behind_lock);
    for (i = 0; i < LEFT_BEHIND_MAX && !found; i++)
    {
        if (left_behind[i].station == station
                && strcmp(left_behind[i].client_id, id) == 0
                && strcmp(left_behind[i].radio, radio) == 0)
        {
            *note = left_behind[i];
            left_behind[i].station = 0U;
            found = smartsdr_now_ms() - note->when_ms < LEFT_BEHIND_MS;
        }
    }
    pthread_mutex_unlock(&left_behind_lock);
    return found;
}


/* The radio tells a new client who transmits in its own time, which can be
 * after it has answered every subscription. */
static int tx_status_complete(struct smartsdr_priv_data *priv,
                              const struct left_behind *note)
{
    const char *state = priv->props[SMARTSDR_P_STATE].sval;
    const struct smartsdr_slice_info *slice;

    if (!priv->tx_status_seen)
    {
        return 0;
    }
    if (!strcmp(state, "READY") || !strcmp(state, "RECEIVE"))
    {
        return 1;
    }
    if (strcmp(state, "TRANSMITTING") || !priv->interlock_tx_client_handle_seen
            || !priv->interlock_tx_client_handle)
    {
        return 0;
    }
    if (priv->interlock_tx_client_handle != note->station || note->keyed_slice < 0)
    {
        return 1;
    }

    slice = &priv->slices[note->keyed_slice];
    return slice->in_use && slice->client_handle && slice->letter && slice->tx_seen;
}


/* Keep the decision and the recovery snapshot under the same state lock. */
static int wait_for_tx_status(struct smartsdr_priv_data *priv,
                              const struct left_behind *note)
{
    int64_t deadline = smartsdr_now_ms() + TX_STATUS_WAIT_MS;
    while (!tx_status_complete(priv, note))
    {
        if (smartsdr_now_ms() >= deadline)
        {
            return 0;
        }
        smartsdr_state_unlock(priv);
        hl_usleep(20 * 1000);
        smartsdr_state_lock(priv);
    }
    return 1;
}


/* Undo what an earlier connection left at the attached station, as far as the
 * radio still shows it: the operator may have dealt with it, and may be the
 * one transmitting now. */
static void undo_left_behind(RIG *rig)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    struct left_behind note;
    uint32_t station;

    smartsdr_state_lock(priv);
    station = priv->attached_handle;
    priv->attached_keyed = 0;
    smartsdr_state_unlock(priv);

    while (take_left_behind(RIGPORT(rig)->pathname, station, priv->station_id, &note))
    {
        int keyed, slice = note.split_slice;

        smartsdr_state_lock(priv);
        if ((note.keyed_slice >= 0 || note.restore_dax == SMARTSDR_DAX_OFF)
                && !wait_for_tx_status(priv, &note))
        {
            /* Never unkey asynchronously on a later, possibly unrelated MOX. */
            save_note(note);
            priv->pending_key = note.keyed_slice >= 0;
            smartsdr_state_unlock(priv);
            rig_debug(RIG_DEBUG_WARN, "%s: the radio does not say whether it still "
                      "transmits; a lost connection may have left it keyed\n",
                      __func__);
            return;
        }

        priv->left_behind_ms = note.when_ms;
        priv->restore_station_dax = note.restore_dax;
        keyed = note.keyed_slice >= 0
                && strcmp(priv->props[SMARTSDR_P_STATE].sval, "TRANSMITTING") == 0
                && priv->interlock_tx_client_handle_seen
                && priv->interlock_tx_client_handle == station
                && note.keyed_letter && priv->slices[note.keyed_slice].in_use
                && priv->slices[note.keyed_slice].letter == note.keyed_letter
                && priv->slices[note.keyed_slice].client_handle == station
                && priv->slices[note.keyed_slice].tx_order != 0;
        if (keyed)
        {
            /* Until it is unkeyed, so that closing tries again. */
            priv->attached_keyed = 1;
            priv->key_target.slice = note.keyed_slice;
            priv->key_target.letter = note.keyed_letter;
        }
        if (slice >= 0 && priv->slices[slice].in_use
                && priv->slices[slice].client_handle == station
                && note.split_letter && priv->slices[slice].letter == note.split_letter
                && priv->slices[slice].letter != priv->wanted_letter
                && fabs(priv->slices[slice].freq_hz - note.split_hz) < 2.0)
        {
            priv->split_created_slice = slice;
        }
        smartsdr_state_unlock(priv);

        if (keyed)
        {
            rig_debug(RIG_DEBUG_WARN, "%s: unkeying the station, which the lost "
                      "connection left keyed\n", __func__);
            if (smartsdr_transaction(rig, "xmit 0") != RIG_OK)
            {
                return;
            }
            smartsdr_state_lock(priv);
            priv->attached_keyed = 0;
            smartsdr_state_unlock(priv);
        }

        smartsdr_restore_station_dax(rig);
        if (remove_owned_slice(rig, &priv->split_created_slice) != RIG_OK
                || priv->restore_station_dax != SMARTSDR_DAX_KEEP)
        {
            return;
        }
        smartsdr_state_lock(priv);
        smartsdr_finish_recovery(priv);
        smartsdr_state_unlock(priv);
    }
}


/* Default state for a slice created because the configured one was absent.
 * A frequency is required (see smartsdr_slice_create), and nothing is known
 * about the operator's setup at this point, so these are plain defaults the
 * application is expected to change immediately. */
#define SMARTSDR_NEW_SLICE_HZ    14100000.0
#define SMARTSDR_NEW_SLICE_ANT   "ANT1"
#define SMARTSDR_NEW_SLICE_MODE  "USB"

/* The radio gives every new GUI client a slice of its own (slice A, 14.100 MHz,
 * carrying the transmit flag) as soon as it has said "client gui". Return an
 * owned slice belonging to this connection, preferring an active non-split
 * slice and falling back to the lowest-numbered owned non-split slice, or -1.
 * A slice of another station is never returned. Called with the state lock held. */
static int own_client_slice(const struct smartsdr_priv_data *priv)
{
    int i;
    int first = -1;

    if (priv->client_handle == 0U)
    {
        return -1;
    }

    for (i = 0; i < SMARTSDR_MAX_SLICES; i++)
    {
        if (!priv->slices[i].in_use
                || priv->slices[i].client_handle != priv->client_handle
                || i == priv->split_created_slice)
        {
            continue;
        }

        if (priv->slices[i].active)
        {
            return i;
        }

        if (first < 0)
        {
            first = i;
        }
    }

    return first;
}

/* Bind priv->slicenum to slice for an own-slice or newly created slice and
 * discard any slice-scoped state left behind from another slice or session.
 * Called with the state lock held. */
static void bind_slice_state(struct smartsdr_priv_data *priv, int slice)
{
    priv->slicenum = slice;
    if (priv->own_slice)
    {
        priv->own_slice_bound = 1;
    }
    smartsdr_props_clear_slice(priv);
    priv->initial_slice_freq_hz = priv->slices[slice].freq_hz;
    priv->slice_user_tuned = 0;
    if (priv->slices[slice].freq_hz > 0.0)
    {
        smartsdr_slice_set_freq(priv, (freq_t)priv->slices[slice].freq_hz);
    }
    if (priv->slices[slice].tx_order > 0)
    {
        priv->props[SMARTSDR_P_TX].ival = 1;
        priv->props[SMARTSDR_P_TX].seen = 1;
        priv->props[SMARTSDR_P_TX].stamp_ms = smartsdr_now_ms();
    }
    priv->slice_pan_id = priv->slices[slice].pan_id;
    priv->slice_waterfall_id = 0U;
    priv->pan_center_hz = 0.0;
}

/* Make sure the slice this rig is bound to actually exists. Slices come and go
 * on the radio, and a rig addressing one that is not there accepts every
 * command and does nothing, which is the failure this guards against. */
int smartsdr_ensure_slice(RIG *rig)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    int created;
    int in_use;
    int adopted = -1;
    int old_slice;

    if (priv->attached_handle != 0U)
    {
        undo_left_behind(rig);
    }

    smartsdr_state_lock(priv);
    if (priv->attached_handle != 0U)
    {
        char missing = '\0';
        int main_slice = smartsdr_station_slice(priv, priv->wanted_letter);
        int split = -1;

        if (main_slice < 0)
        {
            missing = priv->wanted_letter;
        }
        else if (choose_split_slice(priv, &split) != RIG_OK)
        {
            missing = (char)('A' + priv->split_slice_override);
        }
        else
        {
            bind_slice_state(priv, main_slice);
            priv->split_tx_slice = priv->split_slice_override >= 0 ? split : -1;
        }
        smartsdr_state_unlock(priv);

        if (missing != '\0')
        {
            rig_debug(RIG_DEBUG_ERR, "%s: slice %c is not open in SmartSDR\n",
                      __func__, missing);
            return -RIG_ENAVAIL;
        }

        (void)smartsdr_sync_display_slice_status(rig);
        return RIG_OK;
    }
    old_slice = priv->slicenum;
    if (priv->own_slice)
    {
        in_use = priv->own_slice_bound
                 && priv->slicenum >= 0
                 && priv->slicenum < SMARTSDR_MAX_SLICES
                 && priv->slices[priv->slicenum].in_use
                 && priv->client_handle != 0U
                 && priv->slices[priv->slicenum].client_handle == priv->client_handle;
        if (!in_use)
        {
            adopted = own_client_slice(priv);
            if (adopted >= 0)
            {
                bind_slice_state(priv, adopted);
            }
        }
    }
    else
    {
        in_use = priv->slices[priv->slicenum].in_use;
    }
    smartsdr_state_unlock(priv);

    if (in_use)
    {
        return RIG_OK;
    }

    if (priv->own_slice && adopted < 0)
    {
        /* A client-gui slice's status may arrive asynchronously after the
         * initial subscription response (especially when another client's
         * slices appeared first). Resubscribe and flush once before creating. */
        char resp[SMARTSDR_RESP_LEN];

        (void)smartsdr_transaction_resp(rig, "sub slice all", resp, sizeof(resp));
        (void)smartsdr_transaction_resp(rig, "ping", resp, sizeof(resp));

        smartsdr_state_lock(priv);
        adopted = own_client_slice(priv);
        if (adopted >= 0)
        {
            bind_slice_state(priv, adopted);
        }
        smartsdr_state_unlock(priv);
    }

    if (adopted >= 0)
    {
        rig_debug(RIG_DEBUG_VERBOSE, "%s: using the slice the radio gave this client: %c\n",
                  __func__, 'A' + adopted);
        (void)smartsdr_sync_display_slice_status(rig);
        return RIG_OK;
    }

    if (priv->slice_missing_fails)
    {
        if (priv->own_slice)
        {
            rig_debug(RIG_DEBUG_ERR,
                      "%s: no slice owned by this client exists on the radio\n",
                      __func__);
        }
        else
        {
            rig_debug(RIG_DEBUG_ERR, "%s: slice %c does not exist on the radio\n",
                      __func__, 'A' + priv->slicenum);
        }
        return -RIG_ENAVAIL;
    }

    created = smartsdr_slice_create(rig, SMARTSDR_NEW_SLICE_HZ,
                                    SMARTSDR_NEW_SLICE_ANT,
                                    SMARTSDR_NEW_SLICE_MODE);

    if (created < 0)
    {
        /* The radio limits how many slices may exist, so being refused here is
         * an ordinary outcome rather than a protocol error. */
        rig_debug(RIG_DEBUG_ERR, "%s: could not create a slice for %c\n",
                  __func__, 'A' + priv->slicenum);
        return -RIG_ENAVAIL;
    }

    smartsdr_state_lock(priv);
    priv->slices[created].in_use = 1;
    priv->slices[created].client_handle = priv->client_handle;
    priv->opened_slice = created;
    smartsdr_state_unlock(priv);

    if (created == old_slice)
    {
        if (priv->own_slice)
        {
            smartsdr_state_lock(priv);
            bind_slice_state(priv, created);
            smartsdr_state_unlock(priv);
            (void)smartsdr_sync_display_slice_status(rig);
        }
        return RIG_OK;
    }

    /* The radio chooses the index; it cannot be asked for one. Taking a
     * different slice than the one that was named would quietly control the
     * wrong receiver, so that is only acceptable when no slice was named. */
    if (priv->slice_explicit && !priv->own_slice)
    {
        (void)remove_owned_slice(rig, &priv->opened_slice);
        rig_debug(RIG_DEBUG_ERR,
                  "%s: slice %c does not exist and the radio gave %c instead\n",
                  __func__, 'A' + priv->slicenum, 'A' + created);
        return -RIG_ENAVAIL;
    }

    rig_debug(RIG_DEBUG_WARN, "%s: no slice was named, using %c\n", __func__,
              'A' + created);
    smartsdr_state_lock(priv);
    bind_slice_state(priv, created);
    smartsdr_state_unlock(priv);

    /* Status lines for the new slice may have arrived while this rig still
     * pointed at another index. Subscribing to the bound slice and pans again
     * refreshes its properties and panadapter without inheriting another
     * client's state. */
    (void)smartsdr_sync_display_slice_status(rig);
    return RIG_OK;
}


/* Remove a slice created because the configured one was absent. One that was
 * already on the radio is left alone. */
void smartsdr_release_opened_slice(RIG *rig)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    pthread_mutex_lock(&priv->stream_session_mutex);
    if (!priv->session_lost)
    {
        if (!priv->attached_keyed)
        {
            (void)remove_owned_slice(rig, &priv->split_created_slice);
        }
        (void)remove_owned_slice(rig, &priv->opened_slice);
    }
    pthread_mutex_unlock(&priv->stream_session_mutex);
}


int smartsdr_get_split_vfo(RIG *rig, vfo_t vfo, split_t *split, vfo_t *tx_vfo)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    int tx_slice;

    ENTERFUNC;

    smartsdr_state_lock(priv);
    tx_slice = smartsdr_effective_tx_slice(priv);
    *split = (tx_slice >= 0 && tx_slice != priv->slicenum)
             ? RIG_SPLIT_ON : RIG_SPLIT_OFF;
    smartsdr_state_unlock(priv);

    *tx_vfo = (*split == RIG_SPLIT_ON) ? RIG_VFO_SUB : RIG_VFO_MAIN;

    RETURNFUNC(RIG_OK);
}


int smartsdr_get_split_freq(RIG *rig, vfo_t vfo, freq_t *tx_freq)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    int tx_slice;

    ENTERFUNC;

    smartsdr_state_lock(priv);
    tx_slice = smartsdr_effective_tx_slice(priv);

    if (tx_slice < 0 || tx_slice == priv->slicenum)
    {
        smartsdr_state_unlock(priv);
        RETURNFUNC(-RIG_ENAVAIL);
    }

    *tx_freq = (freq_t)priv->slices[tx_slice].freq_hz;
    smartsdr_state_unlock(priv);

    RETURNFUNC(RIG_OK);
}


/* A refused zero tune can still move the slice. Only the radio knows its
 * transverter bands. The slice property cache stores whole MHz in an int. */
int smartsdr_valid_tune_freq(freq_t freq)
{
    return isfinite(freq) && freq >= kHz(30) && freq <= MHz(INT_MAX);
}


static int tune_slice(RIG *rig, int tx_slice, freq_t tx_freq, uint64_t incarnation)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    char cmd[96];
    int retval;

    snprintf(cmd, sizeof(cmd), "slice tune %d %.6f autopan=1", tx_slice,
             (double)tx_freq / 1e6);
    retval = smartsdr_transaction_resp(rig, cmd, NULL, 0);

    if (retval == RIG_OK)
    {
        smartsdr_state_lock(priv);
        if (priv->slices[tx_slice].incarnation == incarnation)
        {
            priv->slices[tx_slice].freq_hz = (double)tx_freq;
        }
        else
        {
            retval = -RIG_ENAVAIL;
        }
        smartsdr_state_unlock(priv);
    }

    return retval;
}


int smartsdr_set_split_freq(RIG *rig, vfo_t vfo, freq_t tx_freq)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    int slice;
    uint64_t incarnation;

    ENTERFUNC;
    if (!smartsdr_valid_tune_freq(tx_freq))
    {
        RETURNFUNC(-RIG_EINVAL);
    }
    smartsdr_state_lock(priv);
    if (priv->session_lost)
    {
        smartsdr_state_unlock(priv);
        RETURNFUNC(-RIG_EIO);
    }
    slice = smartsdr_effective_tx_slice(priv);
    if (slice < 0 || slice == priv->slicenum)
    {
        smartsdr_state_unlock(priv);
        RETURNFUNC(-RIG_ENAVAIL);
    }
    incarnation = priv->slices[slice].incarnation;
    smartsdr_state_unlock(priv);
    RETURNFUNC(tune_slice(rig, slice, tx_freq, incarnation));
}


static int set_split(RIG *rig, split_t split)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    char cmd[64];
    int tx_slice, retval;

    if (split == RIG_SPLIT_OFF)
    {
        int main_slice;
        int leave_tx;

        smartsdr_state_lock(priv);
        if (!smartsdr_main_slice_bound(priv))
        {
            smartsdr_state_unlock(priv);
            return -RIG_ENAVAIL;
        }
        main_slice = priv->slicenum;
        /* An attached station's operator may have TX on a slice of their own.
         * Keying moves it when it has to. */
        leave_tx = smartsdr_slice_owned_by_other(priv, main_slice)
                   || priv->attached_handle != 0U;
        smartsdr_state_unlock(priv);

        if (leave_tx)
        {
            /* Keep live split routing intact if removing the owned split
             * slice fails, so the backend stays aligned with the radio. */
            retval = remove_owned_slice(rig, &priv->split_created_slice);
            if (retval != RIG_OK)
            {
                return retval;
            }
            smartsdr_state_lock(priv);
            priv->split_tx_slice = -1;
            priv->split_route_lost = 0;
            priv->selected_sub = -1;
            smartsdr_state_unlock(priv);
            return RIG_OK;
        }

        snprintf(cmd, sizeof(cmd), "slice set %d tx=1", main_slice);
        retval = smartsdr_transaction_resp(rig, cmd, NULL, 0);
        if (retval != RIG_OK)
        {
            return retval;
        }
        smartsdr_state_lock(priv);
        if (smartsdr_main_slice_bound(priv) && priv->slicenum == main_slice)
        {
            note_tx_slice(priv, main_slice);
        }
        priv->split_tx_slice = -1;
        priv->selected_sub = -1;
        smartsdr_state_unlock(priv);
        return remove_owned_slice(rig, &priv->split_created_slice);
    }

    smartsdr_state_lock(priv);
    retval = choose_split_slice(priv, &tx_slice);
    if (retval != RIG_OK)
    {
        smartsdr_state_unlock(priv);
        return retval;
    }
    if (tx_slice >= 0 && tx_slice != priv->slicenum)
    {
        priv->split_tx_slice = tx_slice;
        priv->split_route_lost = 0;
        smartsdr_state_unlock(priv);
        return RIG_OK;
    }
    smartsdr_state_unlock(priv);
    return create_split_slice(rig, NULL);
}


int smartsdr_set_split_vfo(RIG *rig, vfo_t vfo, split_t split, vfo_t tx_vfo)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    int retval;
    ENTERFUNC;

    pthread_mutex_lock(&priv->stream_session_mutex);
    retval = priv->session_lost ? -RIG_EIO : set_split(rig, split);
    pthread_mutex_unlock(&priv->stream_session_mutex);
    RETURNFUNC(retval);
}


/* ------------------------------------------------------------------ */
/* VFO selection                                                        */
/* ------------------------------------------------------------------ */

int smartsdr_set_vfo(RIG *rig, vfo_t vfo)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    int is_sub = smartsdr_vfo_is_sub(vfo);
    char cmd[64];
    int slice, main_slice, retval;
    uint64_t incarnation, main_incarnation;

    ENTERFUNC;

    if (is_sub < 0)
    {
        RETURNFUNC(-RIG_EINVAL);
    }

    slice = is_sub ? smartsdr_sub_slice(rig, 1) : -1;
    smartsdr_state_lock(priv);
    main_slice = priv->slicenum;
    if (!is_sub)
    {
        slice = main_slice;
    }
    if (priv->session_lost || !smartsdr_main_slice_bound(priv) || slice < 0
            || (is_sub && slice != smartsdr_effective_tx_slice(priv)))
    {
        smartsdr_state_unlock(priv);
        RETURNFUNC(-RIG_ENAVAIL);
    }
    incarnation = priv->slices[slice].incarnation;
    main_incarnation = priv->slices[main_slice].incarnation;
    smartsdr_state_unlock(priv);
    snprintf(cmd, sizeof(cmd), "slice set %d active=1", slice);
    retval = smartsdr_transaction_resp(rig, cmd, NULL, 0);
    if (retval == RIG_OK)
    {
        smartsdr_state_lock(priv);
        if (priv->slicenum == main_slice && priv->slices[slice].incarnation == incarnation
                && priv->slices[main_slice].incarnation == main_incarnation)
        {
            priv->selected_sub = is_sub ? slice : -1;
        }
        else
        {
            retval = -RIG_ENAVAIL;
        }
        smartsdr_state_unlock(priv);
    }
    RETURNFUNC(retval);
}


int smartsdr_get_vfo(RIG *rig, vfo_t *vfo)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    int sub;

    ENTERFUNC;

    smartsdr_state_lock(priv);
    sub = smartsdr_effective_tx_slice(priv);
    /* Both stations can report active=1 simultaneously. */
    *vfo = (sub >= 0 && sub != priv->slicenum
            && (main_owned_by_client(priv) ? priv->slices[sub].active
                : priv->selected_sub == sub)) ? RIG_VFO_SUB : RIG_VFO_MAIN;
    smartsdr_state_unlock(priv);

    RETURNFUNC(RIG_OK);
}


/* ------------------------------------------------------------------ */
/* Split mode                                                          */
/* ------------------------------------------------------------------ */

static int configure_split_slice(RIG *rig, int slice, const struct split_settings *settings)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    char cmd[96];
    rmode_t mode = settings->mode;
    pbwidth_t width = settings->width;
    const char *name = smartsdr_mode_name(mode);
    int retval;
    uint64_t incarnation;

    smartsdr_state_lock(priv);
    if (priv->attached_handle && (priv->slices[slice].client_handle != priv->attached_handle
            || (slice != priv->split_created_slice
                && priv->slices[slice].letter != 'A' + priv->split_slice_override)))
    {
        smartsdr_state_unlock(priv);
        return -RIG_ENAVAIL;
    }
    incarnation = priv->slices[slice].incarnation;
    smartsdr_state_unlock(priv);

    if (settings->freq)
    {
        retval = tune_slice(rig, slice, settings->freq, incarnation);
        if (retval != RIG_OK)
        {
            return retval;
        }
    }

    snprintf(cmd, sizeof(cmd), "slice set %d mode=%s", slice, name);
    retval = smartsdr_transaction_resp(rig, cmd, NULL, 0);

    if (retval != RIG_OK)
    {
        return retval;
    }

    /* Only this rig's own slice has its properties tracked from status, so
     * record what the transmit slice accepted, as prop_set does for ours. */
    smartsdr_state_lock(priv);
    if (priv->slices[slice].incarnation != incarnation)
    {
        smartsdr_state_unlock(priv);
        return -RIG_ENAVAIL;
    }
    priv->slices[slice].mode = mode;
    priv->slices[slice].mode_seen = 1;
    smartsdr_state_unlock(priv);

    if (width != RIG_PASSBAND_NOCHANGE && width != RIG_PASSBAND_NORMAL)
    {
        snprintf(cmd, sizeof(cmd), "filt %d 0 %ld", slice, (long)width);
        retval = smartsdr_transaction_resp(rig, cmd, NULL, 0);

        if (retval == RIG_OK)
        {
            smartsdr_state_lock(priv);
            if (priv->slices[slice].incarnation != incarnation)
            {
                smartsdr_state_unlock(priv);
                return -RIG_ENAVAIL;
            }
            priv->slices[slice].filter_lo = 0;
            priv->slices[slice].filter_hi = (int)width;
            smartsdr_state_unlock(priv);
        }
    }

    return retval;
}


static int prepare_split(RIG *rig, const struct split_settings *settings)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    int slice, retval;

    if (!smartsdr_mode_name(settings->mode))
    {
        return -RIG_EINVAL;
    }

    pthread_mutex_lock(&priv->stream_session_mutex);
    smartsdr_state_lock(priv);
    retval = choose_split_slice(priv, &slice);
    if (slice == priv->slicenum)
    {
        slice = -1;
    }
    smartsdr_state_unlock(priv);
    if (priv->session_lost)
    {
        retval = -RIG_EIO;
    }
    else if (retval != RIG_OK)
    {
        /* The slice split_slice names is not open. */
    }
    else if (slice < 0)
    {
        retval = create_split_slice(rig, settings);
    }
    else
    {
        retval = configure_split_slice(rig, slice, settings);
    }
    pthread_mutex_unlock(&priv->stream_session_mutex);
    return retval;
}


int smartsdr_set_split_mode(RIG *rig, vfo_t vfo, rmode_t mode, pbwidth_t width)
{
    const struct split_settings settings = {0, mode, width};
    return prepare_split(rig, &settings);
}


int smartsdr_set_split_freq_mode(RIG *rig, vfo_t vfo, freq_t freq, rmode_t mode,
                                 pbwidth_t width)
{
    const struct split_settings settings = {freq, mode, width};
    return smartsdr_valid_tune_freq(freq) ? prepare_split(rig, &settings) : -RIG_EINVAL;
}


int smartsdr_get_split_mode(RIG *rig, vfo_t vfo, rmode_t *mode, pbwidth_t *width)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    int slice = smartsdr_sub_slice(rig, 0);

    ENTERFUNC;

    if (slice < 0)
    {
        RETURNFUNC(-RIG_ENAVAIL);
    }

    smartsdr_state_lock(priv);

    /* Only this rig's own slice has its properties tracked in full, so the
     * transmit slice's mode is reported from the per-slice table. */
    if (!priv->slices[slice].mode_seen)
    {
        smartsdr_state_unlock(priv);
        RETURNFUNC(-RIG_ENAVAIL);
    }

    *mode = priv->slices[slice].mode;
    *width = (pbwidth_t)(priv->slices[slice].filter_hi
                         - priv->slices[slice].filter_lo);
    smartsdr_state_unlock(priv);

    RETURNFUNC(RIG_OK);
}


/* ------------------------------------------------------------------ */
/* VFO operations                                                      */
/* ------------------------------------------------------------------ */

int smartsdr_vfo_op(RIG *rig, vfo_t vfo, vfo_op_t op)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    char cmd[96];
    int slice;
    freq_t mine;
    int retval;

    ENTERFUNC;

    /* Before the transmit slice of a split is looked up: tuning needs none. */
    if (op == RIG_OP_TUNE)
    {
        RETURNFUNC(smartsdr_atu_start(rig));
    }

    slice = smartsdr_sub_slice(rig, op == RIG_OP_CPY);

    if (slice < 0)
    {
        RETURNFUNC(-RIG_ENAVAIL);
    }

    smartsdr_state_lock(priv);
    if (!smartsdr_main_slice_bound(priv))
    {
        smartsdr_state_unlock(priv);
        RETURNFUNC(-RIG_ENAVAIL);
    }
    mine = smartsdr_slice_freq(priv);
    smartsdr_state_unlock(priv);

    switch (op)
    {
    case RIG_OP_CPY:
        /* Main -> Sub */
        snprintf(cmd, sizeof(cmd), "slice tune %d %.6f autopan=1", slice,
                 (double)mine / 1e6);
        retval = smartsdr_transaction_resp(rig, cmd, NULL, 0);

        if (retval == RIG_OK)
        {
            smartsdr_state_lock(priv);
            priv->slices[slice].freq_hz = (double)mine;
            smartsdr_state_unlock(priv);
        }

        RETURNFUNC(retval);

    case RIG_OP_TOGGLE:
    {
        /* Exchange the two slices' frequencies. */
        freq_t theirs;
        int main_slice;
        int autopan;

        smartsdr_state_lock(priv);
        if (!smartsdr_main_slice_bound(priv))
        {
            smartsdr_state_unlock(priv);
            RETURNFUNC(-RIG_ENAVAIL);
        }
        main_slice = priv->slicenum;
        autopan = !(priv->iq_pan_id != 0U && priv->iq_held_center_hz > 0.0);
        theirs = (freq_t)priv->slices[slice].freq_hz;
        smartsdr_state_unlock(priv);

        snprintf(cmd, sizeof(cmd), "slice tune %d %.6f autopan=1", slice,
                 (double)mine / 1e6);
        retval = smartsdr_transaction_resp(rig, cmd, NULL, 0);

        if (retval != RIG_OK)
        {
            RETURNFUNC(retval);
        }

        smartsdr_state_lock(priv);
        if (!smartsdr_main_slice_bound(priv) || priv->slicenum != main_slice
                || smartsdr_effective_tx_slice(priv) != slice || priv->session_lost)
        {
            smartsdr_state_unlock(priv);
            RETURNFUNC(-RIG_ENAVAIL);
        }
        priv->slices[slice].freq_hz = (double)mine;
        smartsdr_state_unlock(priv);

        snprintf(cmd, sizeof(cmd), "slice tune %d %.6f autopan=%d",
                 main_slice, (double)theirs / 1e6, autopan);
        retval = smartsdr_transaction_resp(rig, cmd, NULL, 0);

        if (retval == RIG_OK)
        {
            smartsdr_state_lock(priv);
            if (smartsdr_main_slice_bound(priv) && priv->slicenum == main_slice)
            {
                smartsdr_slice_set_freq(priv, theirs);
            }
            smartsdr_state_unlock(priv);
            rig_set_cache_freq(rig, RIG_VFO_A, theirs);
            smartsdr_iq_follow_freq(rig, (double)theirs);
        }

        RETURNFUNC(retval);
    }

    default:
        RETURNFUNC(-RIG_ENIMPL);
    }
}
