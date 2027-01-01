/*
 *  Hamlib SmartSDR classic rig controls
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

/* What an operator turns on the front panel: frequency, mode, PTT, the RIT  */
/* and XIT offsets, the tuning step and the keyer. Also the conversion       */
/* between Hamlib modes and the names SmartSDR uses for them, which every    */
/* other layer needs in one direction or the other.                          */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

#include "hamlib/rig.h"
#include "hamlib/rig_state.h"
#include "misc.h"
#include "cache.h"
#include "smartsdr_priv.h"
#include "smartsdr_props.h"
#include "smartsdr_rig.h"
#include "smartsdr_session.h"
#include "smartsdr_slice.h"
#include "smartsdr_stream.h"


int smartsdr_set_freq(RIG *rig, vfo_t vfo, freq_t freq)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    char cmd[64];
    int retval;
    ENTERFUNC;

    /* VFO B addresses the transmit slice, which is how Hamlib reaches the
     * second frequency on a radio whose slices each have only one. */
    if (priv->session_lost)
    {
        RETURNFUNC(-RIG_EIO);
    }

    if (smartsdr_vfo_is_sub(vfo) == 1)
    {
        RETURNFUNC(smartsdr_set_split_freq(rig, vfo, freq));
    }

    if (smartsdr_vfo_is_sub(vfo) < 0)
    {
        rig_debug(RIG_DEBUG_ERR, "%s: unsupported vfo=%s\n", __func__,
                  rig_strvfo(vfo));
        RETURNFUNC(-RIG_EINVAL);
    }

    if (!smartsdr_valid_tune_freq(freq))
    {
        RETURNFUNC(-RIG_EINVAL);
    }

    {
        int slicenum;
        int autopan;

        smartsdr_state_lock(priv);
        if (!smartsdr_main_slice_bound(priv))
        {
            smartsdr_state_unlock(priv);
            RETURNFUNC(-RIG_ENAVAIL);
        }
        slicenum = priv->slicenum;
        autopan = !(priv->iq_pan_id != 0U && priv->iq_held_center_hz > 0.0);
        smartsdr_state_unlock(priv);

        snprintf(cmd, sizeof(cmd), "slice tune %d %.6f autopan=%d", slicenum,
                 freq / 1e6, autopan);
    }
    retval = smartsdr_transaction(rig, cmd);

    if (retval != RIG_OK)
    {
        RETURNFUNC(retval);
    }

    rig_set_cache_freq(rig, RIG_VFO_A, freq);

    smartsdr_state_lock(priv);
    if (smartsdr_main_slice_bound(priv))
    {
        smartsdr_slice_set_freq(priv, freq);
        if (priv->iq_pan_id != 0U)
        {
            priv->slice_user_tuned = 1;
        }
        else
        {
            priv->slice_user_tuned =
                (priv->initial_slice_freq_hz <= 0.0
                 || fabs((double)freq - priv->initial_slice_freq_hz) >= 1.0);
        }
    }
    smartsdr_state_unlock(priv);

    smartsdr_iq_follow_freq(rig, (double)freq);

    RETURNFUNC(RIG_OK);
}




/* The radio's mode spellings, in one place because they are needed in both
 * directions: parsing what a status line reports, and naming a mode in a
 * command. Keeping two lists let them drift.
 *
 * "emit" marks the spelling to send for a mode. The entries below it are
 * spellings the radio also reports which map onto a mode already named above,
 * so they are accepted but never sent. */
static const struct
{
    rmode_t mode;
    const char *name;
    int emit;
} smartsdr_mode_names[] =
{
    { RIG_MODE_CW,     "CW",   1 },
    { RIG_MODE_USB,    "USB",  1 },
    { RIG_MODE_LSB,    "LSB",  1 },
    { RIG_MODE_PKTUSB, "DIGU", 1 },
    { RIG_MODE_PKTLSB, "DIGL", 1 },
    { RIG_MODE_AM,     "AM",   1 },
    { RIG_MODE_FM,     "FM",   1 },
    { RIG_MODE_FMN,    "NFM",  1 },
    { RIG_MODE_SAM,    "SAM",  1 },
    { RIG_MODE_RTTY,   "RTTY", 1 },
    /* DFM is the radio's FM for data: it carries its own pre/de-emphasis
     * setting (dfm_pre_de_emphasis) rather than the voice network, which is
     * what Hamlib means by PKTFM -- Yaesu spells it DATA-FM, Icom FM-D. */
    { RIG_MODE_PKTFM,  "DFM",  1 },
};

#define SMARTSDR_MODE_NAME_COUNT \
    (int)(sizeof(smartsdr_mode_names) / sizeof(smartsdr_mode_names[0]))


/* Compare a already-lowercased token against a table spelling. */
static int smartsdr_mode_name_matches(const char *lowered, const char *name)
{
    int i;

    for (i = 0; lowered[i] != '\0' && name[i] != '\0'; i++)
    {
        if (lowered[i] != tolower((unsigned char)name[i]))
        {
            return 0;
        }
    }

    return lowered[i] == '\0' && name[i] == '\0';
}


static int smartsdr_mode_numeric_index(unsigned u, rmode_t *out)
{
    /* Typical Flex slice mode ordering (numeric status lines). */
    switch (u)
    {
    case 0:
        *out = RIG_MODE_LSB;
        return 0;

    case 1:
        *out = RIG_MODE_USB;
        return 0;

    case 3:
    case 4:
        *out = RIG_MODE_CW;
        return 0;

    case 5:
        *out = RIG_MODE_FM;
        return 0;

    case 6:
        *out = RIG_MODE_AM;
        return 0;

    case 7:
        *out = RIG_MODE_PKTLSB;
        return 0;

    case 8:
        *out = RIG_MODE_PKTUSB;
        return 0;

    case 9:
        *out = RIG_MODE_SAM;
        return 0;

    case 11:
        *out = RIG_MODE_FMN;
        return 0;

    case 12:
        *out = RIG_MODE_RTTY;
        return 0;

    default:
        return 1;
    }
}


int smartsdr_parse_mode_status_value(const char *value, rmode_t *out_mode)
{
    char low[32];
    size_t j;
    static int warned_unknown;

    if (value == NULL || out_mode == NULL)
    {
        return -1;
    }

    while (*value == ' ' || *value == '\t')
    {
        value++;
    }

    if (*value == '\0')
    {
        return -1;
    }

    j = 0;

    while (value[j] != '\0' && j < sizeof(low) - 1)
    {
        low[j] = (char)tolower((unsigned char)value[j]);
        j++;
    }

    low[j] = '\0';

    {
        int i;

        for (i = 0; i < SMARTSDR_MODE_NAME_COUNT; i++)
        {
            if (smartsdr_mode_name_matches(low, smartsdr_mode_names[i].name))
            {
                *out_mode = smartsdr_mode_names[i].mode;
                return 0;
            }
        }
    }

    {
        const char *q = value;
        int all_digit = 1;

        if (*q == '\0')
        {
            all_digit = 0;
        }

        while (*q != '\0')
        {
            if (!isdigit((unsigned char)*q))
            {
                all_digit = 0;
                break;
            }

            q++;
        }

        if (all_digit)
        {
            unsigned long u = strtoul(value, NULL, 10);
            rmode_t m;

            if (smartsdr_mode_numeric_index((unsigned)u, &m) == 0)
            {
                *out_mode = m;
                return 0;
            }
        }
    }

    if (!warned_unknown)
    {
        rig_debug(RIG_DEBUG_WARN,
                  "%s: unknown mode token \"%s\" (ignored)\n", __func__, value);
        warned_unknown = 1;
    }

    return 1;
}


int smartsdr_get_freq(RIG *rig, vfo_t vfo, freq_t *freq)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    ENTERFUNC;

    if (smartsdr_vfo_is_sub(vfo) == 1)
    {
        RETURNFUNC(smartsdr_get_split_freq(rig, vfo, freq));
    }

    if (smartsdr_vfo_is_sub(vfo) < 0)
    {
        rig_debug(RIG_DEBUG_ERR, "%s: unsupported vfo=%s\n", __func__,
                  rig_strvfo(vfo));
        RETURNFUNC(-RIG_EINVAL);
    }

    smartsdr_state_lock(priv);
    if (!smartsdr_main_slice_bound(priv))
    {
        smartsdr_state_unlock(priv);
        RETURNFUNC(-RIG_ENAVAIL);
    }
    *freq = smartsdr_slice_freq(priv);
    smartsdr_state_unlock(priv);

    RETURNFUNC(RIG_OK);
}

static int tx_prepare_recheck_locked(const struct smartsdr_priv_data *priv,
                                     uint64_t generation, int tx_slice,
                                     uint64_t tx_incarnation)
{
    if (priv->session_gen != generation)
    {
        return -RIG_EIO;
    }

    if (!smartsdr_main_slice_bound(priv)
            || smartsdr_ptt_slice(priv) != tx_slice
            || priv->slices[tx_slice].incarnation != tx_incarnation
            || smartsdr_slice_owned_by_other(priv, tx_slice))
    {
        return -RIG_ENAVAIL;
    }

    return RIG_OK;
}

/* Puts in place what keying needs, so that keying itself is only xmit 1:
 * this slice's DAX audio routed to the transmitter, and the transmitter on
 * the slice this rig means. Each is skipped when already so. Moving the
 * transmitter to the slice that holds it still takes the radio some 80 ms,
 * and asking for it on every key started every burst that late. A scheduled
 * burst calls this ahead of its start. */
static int prepare_tx(RIG *rig, struct smartsdr_key_target *target)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    char cmd[64];
    int tx_slice;
    int holds_tx;
    int routed;
    int attached;
    uint64_t generation;
    uint64_t tx_incarnation;
    int retval;

    /* The transmit slice of a split this rig set up, otherwise its own
     * slice -- so each program running on its own slice transmits there. A
     * transmit slice set up by someone else is not followed; split_slice
     * pins one. */
    smartsdr_state_lock(priv);
    if (!smartsdr_main_slice_bound(priv))
    {
        smartsdr_state_unlock(priv);
        return -RIG_ENAVAIL;
    }
    generation = priv->session_gen;
    attached = priv->attached_handle != 0U;
    tx_slice = smartsdr_ptt_slice(priv);

    if (tx_slice < 0)
    {
        smartsdr_state_unlock(priv);
        return -RIG_ENAVAIL;
    }

    /* In multiFLEX each GUI client keys its own station's TX slice when it
     * sends xmit 1. Refuse rather than keying this client's login slice on
     * another band/antenna when the target slice belongs to another station. */
    if (smartsdr_slice_owned_by_other(priv, tx_slice))
    {
        uint32_t owner = priv->slices[tx_slice].client_handle;
        uint32_t self = smartsdr_station_handle(priv);
        smartsdr_state_unlock(priv);
        rig_debug(RIG_DEBUG_ERR,
                  "%s: refusing PTT on slice number %d owned by station 0x%x "
                  "(this rig works for 0x%x)\n",
                  __func__, tx_slice, (unsigned)owner, (unsigned)self);
        return -RIG_ENAVAIL;
    }

    routed = (priv->dax_tx_routed_slice == tx_slice);
    if (!routed)
    {
        /* A timed-out or failed reroute may still have taken effect on the
         * radio, so invalidate the prior cached route before sending. */
        priv->dax_tx_routed_slice = -1;
    }
    tx_incarnation = priv->slices[tx_slice].incarnation;
    if (target)
    {
        target->slice = tx_slice;
        target->letter = priv->slices[tx_slice].letter;
        target->generation = generation;
        target->incarnation = tx_incarnation;
    }
    holds_tx = smartsdr_slice_holds_tx(priv, tx_slice);
    smartsdr_state_unlock(priv);

    /* slice= is not optional: the radio rejects the command outright unless
     * it accompanies tx=, so both operands are needed to route the transmit
     * slice's DAX audio to the transmitter. DAX channels are 1-based.
     * An attached rig leaves it alone: the station has its own routing, and
     * this command would move the slice to another DAX channel. */
    if (!routed && !attached)
    {
        SNPRINTF(cmd, sizeof(cmd), "dax audio set %d slice=%d tx=1",
                 tx_slice + 1, tx_slice);
        retval = smartsdr_transaction(rig, cmd);

        if (retval != RIG_OK)
        {
            return retval;
        }

        smartsdr_state_lock(priv);
        retval = tx_prepare_recheck_locked(priv, generation, tx_slice,
                                           tx_incarnation);
        if (retval != RIG_OK)
        {
            smartsdr_state_unlock(priv);
            return retval;
        }
        priv->dax_tx_routed_slice = tx_slice;
        holds_tx = smartsdr_slice_holds_tx(priv, tx_slice);
        smartsdr_state_unlock(priv);
    }

    /* Claimed only when the status says another slice has it, which also
     * takes it back if another client moved it. */
    if (!holds_tx)
    {
        SNPRINTF(cmd, sizeof(cmd), "slice set %d tx=1", tx_slice);
        retval = smartsdr_transaction(rig, cmd);

        if (retval != RIG_OK)
        {
            return retval;
        }

        smartsdr_state_lock(priv);
        retval = tx_prepare_recheck_locked(priv, generation, tx_slice,
                                           tx_incarnation);
        smartsdr_state_unlock(priv);
        if (retval != RIG_OK)
        {
            return retval;
        }
    }

    return RIG_OK;
}


int smartsdr_tx_prepare(RIG *rig)
{
    return prepare_tx(rig, NULL);
}


static int set_ptt_locked(RIG *rig, ptt_t ptt)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    struct smartsdr_key_target target, previous;
    uint8_t was_keyed;
    int retval;
    ENTERFUNC;

    if (priv->session_lost)
    {
        RETURNFUNC(-RIG_EIO);
    }

    /* Unkeying is never refused and never moves the transmitter: a refused
     * unkey leaves the radio on the air, and claiming tx= here would undo a
     * split. */
    if (!ptt)
    {
        retval = smartsdr_transaction(rig, "xmit 0");

        if (retval == RIG_OK)
        {
            smartsdr_state_lock(priv);
            priv->attached_keyed = 0;
            smartsdr_clear_pending_key(rig);
            smartsdr_state_unlock(priv);
            smartsdr_restore_station_dax(rig);
        }

        RETURNFUNC(retval);
    }

    retval = prepare_tx(rig, &target);

    if (retval != RIG_OK)
    {
        RETURNFUNC(retval);
    }

    smartsdr_state_lock(priv);
    retval = tx_prepare_recheck_locked(priv, target.generation, target.slice,
                                       target.incarnation);
    if (retval != RIG_OK || priv->session_lost)
    {
        smartsdr_state_unlock(priv);
        RETURNFUNC(-RIG_ENAVAIL);
    }
    previous = priv->key_target;
    was_keyed = priv->attached_keyed;
    priv->key_target = target;
    priv->attached_keyed = priv->attached_handle != 0U;
    smartsdr_state_unlock(priv);

    retval = smartsdr_transaction(rig, "xmit 1");

    /* Refused, so there is nothing to unkey later: by then it could be the
     * operator who is transmitting. Without an answer it may be keyed. */
    if (retval == -RIG_ERJCTED || retval == -RIG_ENAVAIL
            || retval == -RIG_EINVAL)
    {
        smartsdr_state_lock(priv);
        if (priv->session_gen == target.generation)
        {
            priv->attached_keyed = was_keyed;
            priv->key_target = previous;
        }
        smartsdr_state_unlock(priv);
    }

    RETURNFUNC(retval);
}

int smartsdr_set_ptt(RIG *rig, vfo_t vfo, ptt_t ptt)
{
    struct smartsdr_priv_data *priv = STATE(rig)->priv;
    int rc;

    pthread_mutex_lock(&priv->stream_session_mutex);
    rc = set_ptt_locked(rig, ptt);
    pthread_mutex_unlock(&priv->stream_session_mutex);
    return rc;
}

static int atu_start_locked(RIG *rig)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    struct smartsdr_key_target target;
    int retval;

    if (priv->session_lost)
    {
        return -RIG_EIO;
    }

    retval = prepare_tx(rig, &target);

    if (retval == RIG_OK)
    {
        smartsdr_state_lock(priv);
        retval = tx_prepare_recheck_locked(priv, target.generation, target.slice,
                                           target.incarnation);
        smartsdr_state_unlock(priv);
    }

    if (retval != RIG_OK)
    {
        return retval;
    }

    /* Without the subscription the tuner still works, but its result stays
     * unknown. */
    if (smartsdr_transaction(rig, "sub atu all") != RIG_OK)
    {
        rig_debug(RIG_DEBUG_WARN, "%s: no tuner status\n", __func__);
    }

    smartsdr_state_lock(priv);
    priv->atu_ran = 0;
    SNPRINTF(priv->atu_status, sizeof(priv->atu_status), "TUNE_IN_PROGRESS");
    smartsdr_state_unlock(priv);

    retval = smartsdr_transaction(rig, "atu start");

    if (retval != RIG_OK)
    {
        smartsdr_state_lock(priv);
        priv->atu_status[0] = '\0';
        smartsdr_state_unlock(priv);
    }

    return retval;
}

/* Start an antenna tuner cycle. The radio transmits a carrier on its transmit
 * slice, so that is prepared as for keying. Its answer says only whether the
 * cycle started; how it ends is read with the atu_status token. */
int smartsdr_atu_start(RIG *rig)
{
    struct smartsdr_priv_data *priv = STATE(rig)->priv;
    int rc;

    pthread_mutex_lock(&priv->stream_session_mutex);
    rc = atu_start_locked(rig);
    pthread_mutex_unlock(&priv->stream_session_mutex);
    return rc;
}

int smartsdr_get_ptt(RIG *rig, vfo_t vfo, ptt_t *ptt)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    ENTERFUNC;

    smartsdr_state_lock(priv);
    *ptt = smartsdr_slice_ptt(priv) ? RIG_PTT_ON : RIG_PTT_OFF;
    smartsdr_state_unlock(priv);

    rig_debug(RIG_DEBUG_VERBOSE, "%s: ptt=%d\n", __func__, *ptt);
    RETURNFUNC(RIG_OK);
}

const char *smartsdr_mode_name(rmode_t mode)
{
    int i;

    for (i = 0; i < SMARTSDR_MODE_NAME_COUNT; i++)
    {
        if (smartsdr_mode_names[i].emit && smartsdr_mode_names[i].mode == mode)
        {
            return smartsdr_mode_names[i].name;
        }
    }

    return NULL;
}


int smartsdr_set_mode(RIG *rig, vfo_t vfo, rmode_t mode, pbwidth_t width)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    char cmd[64];
    const char *rmode = smartsdr_mode_name(mode);
    uint64_t incarnation;
    int slicenum;
    int retval;
    ENTERFUNC;

    if (smartsdr_vfo_is_sub(vfo) == 1)
    {
        RETURNFUNC(smartsdr_set_split_mode(rig, vfo, mode, width));
    }

    if (priv->session_lost)
    {
        RETURNFUNC(-RIG_EIO);
    }

    if (rmode == NULL)
    {
        rig_debug(RIG_DEBUG_ERR, "%s: unsupported mode=%s\n", __func__,
                  rig_strrmode(mode));
        RETURNFUNC(-RIG_EINVAL);
    }

    smartsdr_state_lock(priv);
    if (!smartsdr_main_slice_bound(priv))
    {
        smartsdr_state_unlock(priv);
        RETURNFUNC(-RIG_ENAVAIL);
    }
    slicenum = priv->slicenum;
    incarnation = priv->slices[slicenum].incarnation;
    smartsdr_state_unlock(priv);

    snprintf(cmd, sizeof(cmd), "slice set %d mode=%s", slicenum, rmode);
    retval = smartsdr_transaction(rig, cmd);

    if (retval != RIG_OK)
    {
        RETURNFUNC(retval);
    }

    if (width != RIG_PASSBAND_NOCHANGE && width != RIG_PASSBAND_NORMAL)
    {
        smartsdr_state_lock(priv);
        if (!smartsdr_main_slice_bound(priv) || priv->slicenum != slicenum
                || priv->slices[slicenum].incarnation != incarnation || priv->session_lost)
        {
            smartsdr_state_unlock(priv);
            RETURNFUNC(-RIG_ENAVAIL);
        }
        smartsdr_state_unlock(priv);
        snprintf(cmd, sizeof(cmd), "filt %d 0 %ld", slicenum, (long)width);
        retval = smartsdr_transaction(rig, cmd);

        if (retval != RIG_OK)
        {
            RETURNFUNC(retval);
        }
    }

    RETURNFUNC(RIG_OK);
}

int smartsdr_get_mode(RIG *rig, vfo_t vfo, rmode_t *mode, pbwidth_t *width)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    ENTERFUNC;

    if (smartsdr_vfo_is_sub(vfo) == 1)
    {
        RETURNFUNC(smartsdr_get_split_mode(rig, vfo, mode, width));
    }

    if (smartsdr_vfo_is_sub(vfo) < 0)
    {
        rig_debug(RIG_DEBUG_ERR, "%s: unsupported vfo=%s\n", __func__,
                  rig_strvfo(vfo));
        RETURNFUNC(-RIG_EINVAL);
    }

    smartsdr_state_lock(priv);
    *mode = smartsdr_slice_mode(priv);
    *width = smartsdr_slice_width(priv);
    smartsdr_state_unlock(priv);

    RETURNFUNC(RIG_OK);
}


int smartsdr_send_morse(RIG *rig, vfo_t vfo, const char *msg)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    ENTERFUNC;

    int retval;
    size_t msg_len = strlen(msg);
    size_t buf_len = msg_len + 20;

    char *newmsg = malloc(msg_len + 1);
    char *cmd;

    if (!newmsg)
    {
        RETURNFUNC(-RIG_ENOMEM);
    }

    smartsdr_state_lock(priv);
    int attached = priv->attached_handle != 0U;
    smartsdr_state_unlock(priv);
    if (priv->session_lost)
    {
        free(newmsg);
        RETURNFUNC(-RIG_EIO);
    }

    /* The station sends on its transmit slice, which can be the operator's. */
    if (attached)
    {
        retval = smartsdr_tx_prepare(rig);

        if (retval != RIG_OK)
        {
            free(newmsg);
            RETURNFUNC(retval);
        }
    }

    memcpy(newmsg, msg, msg_len + 1);

    /* The radio's CWX buffer uses 0x7f as the word separator. */
    for (size_t i = 0; newmsg[i] != '\0'; i++)
    {
        if (newmsg[i] == ' ')
        {
            newmsg[i] = 0x7f;
        }
    }

    cmd = malloc(buf_len);

    if (!cmd)
    {
        free(newmsg);
        RETURNFUNC(-RIG_ENOMEM);
    }

    snprintf(cmd, buf_len, "cwx send \"%s\"", newmsg);

    free(newmsg);

    retval = smartsdr_transaction(rig, cmd);

    free(cmd);

    RETURNFUNC(retval);
}


int smartsdr_stop_morse(RIG *rig, vfo_t vfo)
{
    int retval;
    ENTERFUNC;

    retval = smartsdr_transaction(rig, "cwx clear");

    RETURNFUNC(retval);

}


/* Ask the radio what it is. "info" reports model and serial, "version" the
 * firmware; both answer in the R-line body. Called once at open. */
void smartsdr_query_info(RIG *rig)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    /* The info reply carries the operator's station names ahead of some of the
     * fields, so it can outgrow the usual reply buffer. */
    char resp[1024];
    int atu_present = 0;
    char model[64] = "";
    char serial[64] = "";
    char fw[64] = "";
    const char *p;

    if (smartsdr_transaction_resp(rig, "info", resp, sizeof(resp)) == RIG_OK)
    {
        p = strstr(resp, "model=\"");

        if (p != NULL)
        {
            sscanf(p + 7, "%63[^\"]", model);
        }

        p = strstr(resp, "chassis_serial=\"");

        if (p != NULL)
        {
            sscanf(p + 16, "%63[^\"]", serial);
        }

        atu_present = strstr(resp, ",atu_present=1") != NULL;
    }

    /* The tuner is an option on some models. Start from the capabilities each
     * time: a later open may find a different radio. */
    STATE(rig)->vfo_ops = rig->caps->vfo_ops;

    if (!atu_present)
    {
        STATE(rig)->vfo_ops &= ~RIG_OP_TUNE;
    }

    if (smartsdr_transaction_resp(rig, "version", resp, sizeof(resp)) == RIG_OK)
    {
        p = strstr(resp, "SmartSDR-MB=");

        if (p != NULL)
        {
            sscanf(p + 12, "%63[^#\r\n]", fw);
        }
    }

    snprintf(priv->info, sizeof(priv->info), "%s%s%s%s%s%s",
             model[0] ? model : "FlexRadio",
             serial[0] ? " s/n " : "", serial,
             fw[0] ? " firmware " : "", fw,
             "");
}


const char *smartsdr_get_info(RIG *rig)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;

    return priv->info[0] ? priv->info : NULL;
}


/* ------------------------------------------------------------------ */
/* RIT / XIT / tuning step                                             */
/* ------------------------------------------------------------------ */

/* The radio keeps the offset and its enable separately, so a zero offset also
 * clears the enable to match Hamlib, where zero means the offset is off. */
static int offset_set(RIG *rig, int freq_prop, int on_prop, shortfreq_t offset)
{
    char value[32];
    int retval;

    snprintf(value, sizeof(value), "%ld", (long)offset);
    retval = smartsdr_prop_set(rig, freq_prop, value);

    if (retval != RIG_OK)
    {
        return retval;
    }

    return smartsdr_prop_set(rig, on_prop, offset != 0 ? "1" : "0");
}


int smartsdr_set_rit(RIG *rig, vfo_t vfo, shortfreq_t rit)
{
    ENTERFUNC;
    RETURNFUNC(offset_set(rig, SMARTSDR_P_RIT_FREQ, SMARTSDR_P_RIT_ON, rit));
}


int smartsdr_get_rit(RIG *rig, vfo_t vfo, shortfreq_t *rit)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;

    ENTERFUNC;

    smartsdr_state_lock(priv);

    if (!smartsdr_prop_valid(priv, SMARTSDR_P_RIT_FREQ))
    {
        smartsdr_state_unlock(priv);
        RETURNFUNC(-RIG_ENAVAIL);
    }

    *rit = priv->props[SMARTSDR_P_RIT_ON].ival
           ? (shortfreq_t)priv->props[SMARTSDR_P_RIT_FREQ].ival : 0;
    smartsdr_state_unlock(priv);

    RETURNFUNC(RIG_OK);
}


int smartsdr_set_xit(RIG *rig, vfo_t vfo, shortfreq_t xit)
{
    ENTERFUNC;
    RETURNFUNC(offset_set(rig, SMARTSDR_P_XIT_FREQ, SMARTSDR_P_XIT_ON, xit));
}


int smartsdr_get_xit(RIG *rig, vfo_t vfo, shortfreq_t *xit)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;

    ENTERFUNC;

    smartsdr_state_lock(priv);

    if (!smartsdr_prop_valid(priv, SMARTSDR_P_XIT_FREQ))
    {
        smartsdr_state_unlock(priv);
        RETURNFUNC(-RIG_ENAVAIL);
    }

    *xit = priv->props[SMARTSDR_P_XIT_ON].ival
           ? (shortfreq_t)priv->props[SMARTSDR_P_XIT_FREQ].ival : 0;
    smartsdr_state_unlock(priv);

    RETURNFUNC(RIG_OK);
}


int smartsdr_set_ts(RIG *rig, vfo_t vfo, shortfreq_t ts)
{
    char value[32];

    ENTERFUNC;

    snprintf(value, sizeof(value), "%ld", (long)ts);
    RETURNFUNC(smartsdr_prop_set(rig, SMARTSDR_P_STEP, value));
}


int smartsdr_get_ts(RIG *rig, vfo_t vfo, shortfreq_t *ts)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;

    ENTERFUNC;

    smartsdr_state_lock(priv);

    if (!smartsdr_prop_valid(priv, SMARTSDR_P_STEP))
    {
        smartsdr_state_unlock(priv);
        RETURNFUNC(-RIG_ENAVAIL);
    }

    *ts = (shortfreq_t)priv->props[SMARTSDR_P_STEP].ival;
    smartsdr_state_unlock(priv);

    RETURNFUNC(RIG_OK);
}
