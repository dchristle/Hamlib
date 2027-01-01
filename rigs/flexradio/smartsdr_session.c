/*
 *  Hamlib SmartSDR control session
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

/* The TCP control session with a SmartSDR radio. Commands go out numbered and */
/* come back as an R-line, interleaved with unsolicited S-lines of status that */
/* arrive whenever the radio feels like it, so this file reassembles the byte  */
/* stream into lines, routes each line to the layer that wants it, and keeps   */
/* the session alive -- rebuilding it after a loss when asked to.              */

#ifdef HAVE_CONFIG_H
#  include "config.h"
#endif

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <errno.h>
#include <time.h>
#include <pthread.h>
#include <unistd.h>

/* Socket headers come from stream_proto.h, which picks the right set for the
 * host; do not include them directly. */
#include "stream_proto.h"

#include "hamlib/rig.h"
#include "hamlib/port.h"
#include "hamlib/rig_state.h"
#include "misc.h"
#include "rig_internal.h"
#include "cache.h"
#include "network.h"
#include "iofunc.h"
#include "smartsdr_priv.h"
#include "smartsdr_props.h"
#include "smartsdr_rig.h"
#include "smartsdr_session.h"
#include "smartsdr_slice.h"
#include "smartsdr_stream.h"

static int smartsdr_parse_S(RIG *rig, char *s);
static void smartsdr_report_session_loss(RIG *rig, unsigned reason,
                                       const uint64_t *expected_generation);

/* Reconnect backoff: doubles after each failed attempt, then holds at the cap. */
#define SMARTSDR_RECONNECT_MIN_MS  1000
#define SMARTSDR_RECONNECT_MAX_MS 30000

/* Slowest the keepalive may ping, and how finely the wait between pings is
 * broken up so that closing the rig does not have to sit through a whole
 * interval. The radio drops a client that has not spoken for about fifteen
 * seconds, which is what caps the cadence. */
#define SMARTSDR_KEEPALIVE_MAX_INTERVAL_MS 10000
#define SMARTSDR_KEEPALIVE_SLICE_MS          100

/* How long the control thread waits for the socket before looking at its run
 * flag again, so that closing the rig does not wait for the radio to speak. */
#define SMARTSDR_CONTROL_POLL_MS 50


static int smartsdr_tcp_append(struct smartsdr_priv_data *priv,
                               const char *data, size_t n)
{
    if (priv->tcp_asm_len + n + 1U > sizeof(priv->tcp_asm_buf))
    {
        rig_debug(RIG_DEBUG_ERR, "%s: TCP reassembly overflow\n", __func__);
        priv->tcp_asm_len = 0;
        priv->tcp_asm_buf[0] = 0;
        return -1;
    }

    memcpy(priv->tcp_asm_buf + priv->tcp_asm_len, data, n);
    priv->tcp_asm_len += n;
    priv->tcp_asm_buf[priv->tcp_asm_len] = 0;
    return 0;
}


static int smartsdr_tcp_pop_line(struct smartsdr_priv_data *priv,
                                 char *line_out, size_t line_out_sz)
{
    char *nl;
    size_t linelen;

    if (priv->tcp_asm_len == 0)
    {
        return 0;
    }

    nl = memchr(priv->tcp_asm_buf, '\n', priv->tcp_asm_len);

    if (nl == NULL)
    {
        return 0;
    }

    linelen = (size_t)(nl - priv->tcp_asm_buf);

    if (linelen + 1U >= line_out_sz)
    {
        rig_debug(RIG_DEBUG_ERR, "%s: line too long (%zu)\n", __func__,
                  linelen);
        priv->tcp_asm_len = 0;
        priv->tcp_asm_buf[0] = 0;
        return -1;
    }

    memcpy(line_out, priv->tcp_asm_buf, linelen);
    line_out[linelen] = 0;
    if (linelen > 0 && line_out[linelen - 1] == '\r')
    {
        line_out[linelen - 1] = 0;
    }

    {
        size_t rest = priv->tcp_asm_len - linelen - 1U;

        if (rest > 0)
        {
            memmove(priv->tcp_asm_buf, nl + 1, rest);
        }

        priv->tcp_asm_len = rest;
        priv->tcp_asm_buf[priv->tcp_asm_len] = 0;
    }

    return 1;
}


/* ------------------------------------------------------------------ */
/* Control connection reader                                           */
/* ------------------------------------------------------------------ */

/* Take a waiter out of the list. Call with reply_lock held. */
static void smartsdr_reply_unlink(struct smartsdr_priv_data *priv,
                                  struct smartsdr_reply_waiter *waiter)
{
    struct smartsdr_reply_waiter **pp = &priv->reply_waiters;

    while (*pp != NULL)
    {
        if (*pp == waiter)
        {
            *pp = waiter->next;
            waiter->next = NULL;
            return;
        }

        pp = &(*pp)->next;
    }
}


/* Hand an R-line to the caller waiting for that sequence number. A reply
 * nobody is waiting for is what a caller that has already given up leaves
 * behind, so it is dropped rather than mistaken for someone else's. */
static void smartsdr_reply_deliver(struct smartsdr_priv_data *priv,
                                   const char *line)
{
    struct smartsdr_reply_waiter *waiter;
    char *bar, *end;
    long seq = strtol(line + 1, &bar, 10);
    if (bar == line + 1 || *bar != '|' || seq < 0 || seq > 999999)
    {
        return;
    }

    /* A malformed status must never acknowledge a write to the radio. */
    const char *word = bar + 1;
    unsigned long status = strtoul(word, &end, 16);
    if (!isxdigit((unsigned char)*word) || end - word > 8 ||
            (*end != '|' && *end != '\0'))
    {
        rig_debug(RIG_DEBUG_WARN, "%s: invalid reply status: %s\n", __func__, line);
        return;
    }

    pthread_mutex_lock(&priv->reply_lock);

    for (waiter = priv->reply_waiters; waiter != NULL; waiter = waiter->next)
    {
        if (waiter->seq != seq || waiter->answered)
        {
            continue;
        }

        waiter->status = status;

        if (waiter->resp_buf != NULL && waiter->resp_buf_len > 0)
        {
            strncpy(waiter->resp_buf, line, (size_t)waiter->resp_buf_len - 1U);
            waiter->resp_buf[waiter->resp_buf_len - 1] = 0;
        }

        if (status == 0 && waiter->on_success)
        {
            waiter->on_success(waiter->on_success_arg);
        }
        waiter->answered = 1;
        break;
    }

    pthread_cond_broadcast(&priv->reply_cond);
    pthread_mutex_unlock(&priv->reply_lock);

    if (waiter == NULL)
    {
        rig_debug(RIG_DEBUG_TRACE, "%s: nobody waiting for R%ld\n", __func__,
                  seq);
    }
}


/* Route one line from the radio: status is absorbed here and now, a reply
 * goes to its caller, and the connect banner is only noted. */
static void smartsdr_control_dispatch(RIG *rig, char *line)
{
    struct smartsdr_priv_data *priv =
        (struct smartsdr_priv_data *)STATE(rig)->priv;

    if (line[0] == 'S')
    {
        smartsdr_parse_S(rig, line);
    }
    else if (line[0] == 'R')
    {
        smartsdr_reply_deliver(priv, line);
    }
    else if (line[0] == 'H')
    {
        char *end = NULL;
        unsigned long h = strtoul(line + 1, &end, 16);

        if (end != line + 1
                && (*end == '\0' || *end == '\r' || *end == '\n'
                    || *end == ' ' || *end == '.'))
        {
            smartsdr_state_lock(priv);
            priv->client_handle = (uint32_t)h;
            smartsdr_state_unlock(priv);
        }

        rig_debug(RIG_DEBUG_TRACE, "%s: banner %s\n", __func__, line);
    }
    else if (line[0] == 'V' || line[0] == 'M')
    {
        rig_debug(RIG_DEBUG_TRACE, "%s: banner %s\n", __func__, line);
    }
    else if (line[0] != 0)
    {
        rig_debug(RIG_DEBUG_WARN, "%s: Unknown packet type=%s\n", __func__,
                  line);
    }
}


/* Wait up to timeout_ms for the control socket to have something, then take
 * whatever is there. Returns the byte count, 0 when nothing arrived, or
 * negative when the connection is gone. */
static int smartsdr_control_recv(RIG *rig, char *buf, size_t buf_len,
                                 int timeout_ms)
{
    hamlib_port_t *rp = RIGPORT(rig);
    int fd = rp->fd;
    struct timeval tv;
    fd_set rfds;
    int n;

    if (fd < 0)
    {
        return -1;
    }

    FD_ZERO(&rfds);
    FD_SET(fd, &rfds);
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (long)(timeout_ms % 1000) * 1000;

    n = select(fd + 1, &rfds, NULL, NULL, &tv);

    if (n == 0)
    {
        return 0;
    }

    if (n < 0)
    {
        return (errno == EINTR) ? 0 : -1;
    }

    n = (int)recv(fd, buf, (int)buf_len, 0);

    /* The radio closing the connection reads as end of file. */
    if (n == 0)
    {
        return -1;
    }

    if (n < 0)
    {
        return (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)
               ? 0 : -1;
    }

    return n;
}


/* The reader for the control connection. Everything the radio sends arrives
 * here: status is absorbed as it comes rather than when a command next
 * happens to look, replies go to their callers, and the time of the last byte
 * is what says the radio is still there. */
static void *smartsdr_control_thread(void *arg)
{
    RIG *rig = (RIG *)arg;
    struct smartsdr_priv_data *priv =
        (struct smartsdr_priv_data *)STATE(rig)->priv;
    char chunk[12288];
    char line[16384];

    rig_debug(RIG_DEBUG_VERBOSE, "%s: control thread started\n", __func__);

    while (priv->control_running)
    {
        int n = smartsdr_control_recv(rig, chunk, sizeof(chunk),
                                      SMARTSDR_CONTROL_POLL_MS);

        if (n < 0)
        {
            /* The socket failed, which is unambiguous. Pause before looking
             * again so that a dead connection does not spin. */
            smartsdr_session_lost(rig, RIG_COMM_REASON_SOCKET_ERROR);
            hl_usleep(SMARTSDR_CONTROL_POLL_MS * 1000);
            continue;
        }

        if (n > 0)
        {
            /* Anything at all from the radio is proof of life. */
            priv->last_heard_ms = smartsdr_now_ms();

            if (smartsdr_tcp_append(priv, chunk, (size_t)n) == 0)
            {
                while (smartsdr_tcp_pop_line(priv, line, sizeof(line)) > 0)
                {
                    smartsdr_control_dispatch(rig, line);
                }
            }
        }

        /* The radio answers everything and is pinged twice within this
         * budget, so silence is the one symptom that does not also describe a
         * slow radio. */
        if (smartsdr_now_ms() - priv->last_heard_ms
                > priv->liveness_timeout_ms)
        {
            smartsdr_session_lost(rig, RIG_COMM_REASON_LINK_TIMEOUT);
        }
    }

    rig_debug(RIG_DEBUG_VERBOSE, "%s: control thread exiting\n", __func__);
    return NULL;
}


int smartsdr_control_start(RIG *rig)
{
    struct smartsdr_priv_data *priv =
        (struct smartsdr_priv_data *)STATE(rig)->priv;

    if (priv->control_started)
    {
        return RIG_OK;
    }

    smartsdr_state_lock(priv);
    memset(priv->slices, 0, sizeof(priv->slices));
    memset(priv->pans, 0, sizeof(priv->pans));
    priv->pans_asked = 0;
    smartsdr_props_clear_slice(priv);
    priv->split_created_slice = -1;
    priv->split_tx_slice = priv->session_lost && priv->station_id[0]
                           ? -1 : priv->split_slice_override;
    priv->split_route_lost = 0;
    priv->selected_sub = -1;
    priv->opened_slice = -1;
    priv->dax_tx_routed_slice = -1;
    priv->interlock_tx_client_handle = 0U;
    priv->interlock_tx_client_handle_seen = 0;
    priv->tx_status_seen = 0;
    priv->atu_status[0] = '\0';
    priv->own_slice_bound = 0;
    priv->client_handle = 0;
    memset(priv->stations, 0, sizeof(priv->stations));
    memset(priv->local_handles, 0, sizeof(priv->local_handles));
    memset(priv->dax_handles, 0, sizeof(priv->dax_handles));
    priv->attached_handle = 0U;
    priv->attached_keyed = 0;
    priv->attached_tx_stream = 0;
    priv->pending_key = 0;
    priv->dax_wait_rx = 0;
    priv->station_dax_seen = 0;
    priv->station_dax = 0;
    priv->restore_station_dax = SMARTSDR_DAX_KEEP;
    priv->left_behind_ms = 0;
    priv->slice_pan_id = 0U;
    priv->slice_waterfall_id = 0U;
    priv->pan_waterfall_bind_pan_id = 0U;
    priv->pan_center_hz = 0.0;
    priv->iq_pan_id = 0U;
    priv->iq_sample_rate = 0;
    priv->iq_session_gen = 0;
    priv->iq_stream = NULL;
    priv->iq_center_pending = 0;
    priv->initial_slice_freq_hz = 0.0;
    priv->slice_user_tuned = 0;
    smartsdr_state_unlock(priv);

    /* Whatever was half-read belonged to a connection that is gone. */
    priv->tcp_asm_len = 0;
    priv->tcp_asm_buf[0] = 0;
    priv->last_heard_ms = smartsdr_now_ms();
    priv->control_running = 1;

    if (pthread_create(&priv->control_thread, NULL, smartsdr_control_thread,
                       rig) != 0)
    {
        priv->control_running = 0;
        rig_debug(RIG_DEBUG_ERR, "%s: control thread create failed\n",
                  __func__);
        return -RIG_EINTERNAL;
    }

    priv->control_started = 1;
    return RIG_OK;
}


void smartsdr_control_stop(RIG *rig)
{
    struct smartsdr_priv_data *priv =
        (struct smartsdr_priv_data *)STATE(rig)->priv;

    if (!priv->control_started)
    {
        return;
    }

    priv->control_running = 0;
    pthread_join(priv->control_thread, NULL);
    priv->control_started = 0;

    /* No reply can arrive now, so release anyone still waiting for one. */
    pthread_mutex_lock(&priv->reply_lock);
    pthread_cond_broadcast(&priv->reply_cond);
    pthread_mutex_unlock(&priv->reply_lock);
}


/* ------------------------------------------------------------------ */
/* Commanding the radio                                                */
/* ------------------------------------------------------------------ */

static void smartsdr_reply_deadline(struct timespec *deadline, int timeout_ms)
{
    struct timespec now;

    /* pthread_cond_timedwait measures against the wall clock. */
    clock_gettime(CLOCK_REALTIME, &now);
    deadline->tv_sec = now.tv_sec + timeout_ms / 1000;
    deadline->tv_nsec = now.tv_nsec + (long)(timeout_ms % 1000) * 1000000L;

    if (deadline->tv_nsec >= 1000000000L)
    {
        deadline->tv_sec++;
        deadline->tv_nsec -= 1000000000L;
    }
}


/* Wait for the control thread to deliver this caller's reply, and take the
 * waiter out of the list either way. Returns 1 when the reply arrived. */
static int smartsdr_reply_await(struct smartsdr_priv_data *priv,
                                struct smartsdr_reply_waiter *waiter,
                                int timeout_ms)
{
    struct timespec deadline;
    int answered;

    smartsdr_reply_deadline(&deadline, timeout_ms);

    pthread_mutex_lock(&priv->reply_lock);

    while (!waiter->answered && priv->control_running)
    {
        if (pthread_cond_timedwait(&priv->reply_cond, &priv->reply_lock,
                                   &deadline) != 0)
        {
            break;
        }
    }

    answered = waiter->answered;
    smartsdr_reply_unlink(priv, waiter);
    pthread_mutex_unlock(&priv->reply_lock);

    return answered;
}


/* Send a command whose result the caller has no way to act on, but whose
 * rejection must not pass in silence. A refused setup command leaves the
 * radio configured differently from what was asked with nothing else to show
 * for it, which is how a transmit routing command went unnoticed while every
 * key silently failed. Teardown uses a plain (void) instead: there is nothing
 * to salvage once a stream is going away. */
void smartsdr_command_or_warn(RIG *rig, char *cmd)
{
    int retval = smartsdr_transaction_resp(rig, cmd, NULL, 0);

    if (retval != RIG_OK)
    {
        rig_debug(RIG_DEBUG_WARN, "%s: radio refused \"%s\": %s\n",
                  __func__, cmd, rigerror(retval));
    }
}


/* The radio answered, and refused: the link is fine, so the error has to be a
 * soft one. Reporting it as a protocol error made rigctld take it for an I/O
 * failure and reopen the rig, and a reopen loses the session's slices, split
 * and streams -- one out-of-range value from a client tore all of that down.
 * Codes are SL_ERROR_BASE (0x50000000) plus the offsets in FlexRadio's
 * "Known API Responses". */
int smartsdr_status_to_rig_err(uint32_t status)
{
    switch (status)
    {
    case 0x50000016U:   /* SL_MALFORMED_COMMAND */
    case 0x50000031U:   /* SL_RFGAIN_OUT_OF_RANGE */
    case 0x50000033U:   /* SL_PARAM_OUT_OF_RANGE */
        return -RIG_EINVAL;

    case 0x50000061U:   /* SL_INVALID_DSP_ALG_FOR_MODE */
        return -RIG_ENAVAIL;

    default:
        return -RIG_ERJCTED;
    }
}


static int smartsdr_send_command(RIG *rig, char *cmd_buf,
                                 char *resp_buf, int resp_buf_len,
                                 void (*on_success)(void *), void *arg)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    struct smartsdr_reply_waiter waiter;
    uint64_t generation;
    char cmd[4096];
    int retval;

    if (resp_buf && resp_buf_len > 0)
    {
        resp_buf[0] = 0;
    }

    /* Status is absorbed by the control thread the moment it arrives, so a
     * call that sends nothing has nothing left to do. */
    if (cmd_buf == NULL)
    {
        return RIG_OK;
    }

    memset(&waiter, 0, sizeof(waiter));
    waiter.resp_buf = resp_buf;
    waiter.resp_buf_len = resp_buf_len;

    /* Writers take turns with each other; the reader is a thread of its own
     * and never waits for this. */
    pthread_mutex_lock(&priv->tcp_mutex);

    smartsdr_state_lock(priv);
    generation = priv->session_gen;
    smartsdr_state_unlock(priv);

    if (priv->seqnum > 999999) { priv->seqnum = 0; }

    waiter.seq = priv->seqnum++;
    waiter.on_success = on_success;
    waiter.on_success_arg = arg;

    /* Enrol before the command goes out: the radio can answer it before this
     * thread runs again. */
    pthread_mutex_lock(&priv->reply_lock);
    waiter.next = priv->reply_waiters;
    priv->reply_waiters = &waiter;
    pthread_mutex_unlock(&priv->reply_lock);

    snprintf(cmd, sizeof(cmd), "C%d|%s%c", waiter.seq, cmd_buf, 0x0a);
    retval = write_block(RIGPORT(rig), (unsigned char *)cmd, strlen(cmd));

    pthread_mutex_unlock(&priv->tcp_mutex);

    if (retval != RIG_OK)
    {
        pthread_mutex_lock(&priv->reply_lock);
        smartsdr_reply_unlink(priv, &waiter);
        pthread_mutex_unlock(&priv->reply_lock);

        rig_debug(RIG_DEBUG_ERR, "%s: SmartSDR write_block err=0x%x\n",
                  __func__, retval);
        /* A failed write is unambiguous: the link is gone. Reporting it
         * here means the caller's own command notices, rather than
         * waiting for the silence to be noticed. */
        smartsdr_report_session_loss(rig, RIG_COMM_REASON_SOCKET_ERROR, &generation);
        return retval;
    }

    /* Some commands earn no R-line at all, so the wait has to be allowed to
     * end without one. */
    if (!smartsdr_reply_await(priv, &waiter, RIGPORT(rig)->timeout))
    {
        return -RIG_ETIMEOUT;
    }

    if (waiter.status == 0U)
    {
        return RIG_OK;
    }

    /* A radio that has not been told about this client refuses to record the
     * program name and then carries on regardless, so the session is good. */
    if (strncmp(cmd_buf, "client program", 14) == 0
            && waiter.status == 0x10000002U)
    {
        rig_debug(RIG_DEBUG_VERBOSE,
                  "%s: client program not in radio whitelist (continuing)\n",
                  __func__);
        return RIG_OK;
    }

    rig_debug(RIG_DEBUG_ERR, "%s: SmartSDR err=0x%x for '%s'\n", __func__,
              waiter.status, cmd_buf);

    if (waiter.status == 0xf3000001U && strcmp(cmd_buf, "client gui") == 0)
    {
        return -RIG_ELIMIT;
    }

    return smartsdr_status_to_rig_err(waiter.status);
}


static unsigned smartsdr_r_line_status(const char *r_line)
{
    const char *p;

    if (!r_line || r_line[0] != 'R')
    {
        return 0U;
    }

    p = strchr(r_line, '|');

    if (p == NULL || p[1] == 0)
    {
        return 0U;
    }

    p++;
    {
        unsigned v = 0U;

        if (sscanf(p, "%x", &v) != 1)
        {
            return 0U;
        }

        return v;
    }
}


int smartsdr_sync_display_slice_status(RIG *rig)
{
    struct smartsdr_priv_data *priv =
        (struct smartsdr_priv_data *)STATE(rig)->priv;
    char resp[SMARTSDR_RESP_LEN];
    char cmd[48];
    int r1;
    int r2;
    int r3;

    snprintf(cmd, sizeof(cmd), "sub slice %d", priv->slicenum);
    r1 = smartsdr_transaction_resp(rig, cmd, resp, sizeof(resp));
    r2 = smartsdr_transaction_resp(rig, "sub pan all", resp, sizeof(resp));
    r3 = smartsdr_transaction_resp(rig, "ping", resp, sizeof(resp));

    if (r1 != RIG_OK || r2 != RIG_OK || r3 != RIG_OK)
    {
        rig_debug(RIG_DEBUG_VERBOSE,
                  "%s: sub/ping returned r1=%d r2=%d r3=%d\n", __func__,
                  r1, r2, r3);
    }

    return RIG_OK;
}


static int smartsdr_parse_third_field_hex_id(const char *r_line, uint32_t *id)
{
    const char *p;
    unsigned u;

    if (!r_line || r_line[0] != 'R' || !id)
    {
        return -1;
    }

    p = strchr(r_line, '|');

    if (p == NULL)
    {
        return -1;
    }

    p++;

    p = strchr(p, '|');

    if (p == NULL)
    {
        return -1;
    }

    p++;

    while (*p == ' ' || *p == '\t')
    {
        p++;
    }

    if (strncmp(p, "pan=", 4) == 0)
    {
        p += 4;
    }

    if (sscanf(p, "%x", &u) != 1)
    {
        return -1;
    }

    *id = (uint32_t)u;
    return 0;
}


/* Third field of R-line may be "0xPAN" or "0xPAN,0xWATERFALL" (Flex create). */
static int smartsdr_parse_r_line_pan_waterfall(const char *r_line,
        uint32_t *pan_id,
        uint32_t *waterfall_id)
{
    const char *p;
    char *endp = NULL;
    unsigned long pan_ul;
    unsigned long wf_ul = 0UL;

    if (!r_line || r_line[0] != 'R' || !pan_id || !waterfall_id)
    {
        return -1;
    }

    *waterfall_id = 0U;
    p = strchr(r_line, '|');

    if (p == NULL)
    {
        return -1;
    }

    p = strchr(p + 1, '|');

    if (p == NULL)
    {
        return -1;
    }

    p++;

    while (*p == ' ' || *p == '\t')
    {
        p++;
    }

    pan_ul = strtoul(p, &endp, 0);

    if (endp == p || pan_ul == 0UL)
    {
        return -1;
    }

    *pan_id = (uint32_t)pan_ul;

    if (*endp == ',')
    {
        wf_ul = strtoul(endp + 1, &endp, 0);

        if (wf_ul != 0UL)
        {
            *waterfall_id = (uint32_t)wf_ul;
        }
    }

    return 0;
}


/* The slice already has a panadapter: tune it and let the pan follow, rather
 * than building one. Reached twice -- once when the pan id is already known,
 * and again when the radio answers a create with "already exists" -- so it
 * lives here instead of being written out both times. Returns 1 when it
 * handled the request. */
static int smartsdr_slice_tune_existing_pan(RIG *rig,
                                            struct smartsdr_priv_data *priv,
                                            double freq_mhz)
{
    char cmd[128];

    if (priv->slice_pan_id == 0U)
    {
        return 0;
    }

    snprintf(cmd, sizeof(cmd), "slice tune %d %.6f autopan=1",
             priv->slicenum, freq_mhz);
    smartsdr_command_or_warn(rig, cmd);
    smartsdr_slice_set_freq(priv, freq_mhz * 1e6);
    rig_set_cache_freq(rig, RIG_VFO_A, smartsdr_slice_freq(priv));
    priv->pan_waterfall_bind_pan_id = 0U;

    /* A pan with no waterfall of its own sends nothing until it is told how
     * often to. */
    if (priv->slice_waterfall_id == 0U)
    {
        snprintf(cmd, sizeof(cmd), "display pan set 0x%x fps=10",
                 (unsigned)priv->slice_pan_id);
        smartsdr_command_or_warn(rig, cmd);
    }

    snprintf(cmd, sizeof(cmd), "sub slice %d", priv->slicenum);
    smartsdr_command_or_warn(rig, cmd);
    return 1;
}


int smartsdr_prepare_slice_panafall(RIG *rig, double freq_mhz)
{
    struct smartsdr_priv_data *priv =
        (struct smartsdr_priv_data *)STATE(rig)->priv;
    char cmd[192];
    char resp[SMARTSDR_RESP_LEN];
    uint32_t pan_id = 0;
    uint32_t wf_id = 0;
    int retval;

    ENTERFUNC;

    if (!priv || freq_mhz <= 0.0)
    {
        RETURNFUNC(-RIG_EINVAL);
    }

    snprintf(cmd, sizeof(cmd), "sub slice %d", priv->slicenum);
    smartsdr_command_or_warn(rig, cmd);

    if (smartsdr_slice_tune_existing_pan(rig, priv, freq_mhz))
    {
        RETURNFUNC(RIG_OK);
    }

    snprintf(cmd, sizeof(cmd),
             "display pan c freq=%.6f ant=ANT1 x=100 y=100", freq_mhz);
    retval = smartsdr_transaction_resp(rig, cmd, resp, sizeof(resp));

    if (retval != RIG_OK)
    {
        snprintf(cmd, sizeof(cmd),
                 "display pan create x=100 y=100 center=%.6f "
                 "bandwidth=0.048",
                 freq_mhz);
        retval = smartsdr_transaction_resp(rig, cmd, resp, sizeof(resp));
    }

    if (retval != RIG_OK)
    {
        snprintf(cmd, sizeof(cmd),
                 "display panafall c freq=%.6f ant=ANT1 x=100 y=100",
                 freq_mhz);
        retval = smartsdr_transaction_resp(rig, cmd, resp, sizeof(resp));
    }

    if (retval != RIG_OK)
    {
        snprintf(cmd, sizeof(cmd),
                 "display panafall create x=100 y=100");
        retval = smartsdr_transaction_resp(rig, cmd, resp, sizeof(resp));
    }

    if (retval != RIG_OK)
    {
        snprintf(cmd, sizeof(cmd),
                 "display pan create x=100 y=100 fps=10 center=%.6f "
                 "bandwidth=0.048 min_dbm=-130 max_dbm=-50",
                 freq_mhz);
        retval = smartsdr_transaction_resp(rig, cmd, resp, sizeof(resp));
    }

    if (retval != RIG_OK)
    {
        if (smartsdr_r_line_status(resp) == 0x50000009U)
        {
            (void)smartsdr_sync_display_slice_status(rig);

            if (smartsdr_slice_tune_existing_pan(rig, priv, freq_mhz))
            {
                RETURNFUNC(RIG_OK);
            }
        }

        rig_debug(RIG_DEBUG_WARN, "%s: panadapter create failed\n", __func__);
        RETURNFUNC(retval);
    }

    if (smartsdr_parse_r_line_pan_waterfall(resp, &pan_id, &wf_id) < 0)
    {
        if (smartsdr_parse_third_field_hex_id(resp, &pan_id) < 0)
        {
            rig_debug(RIG_DEBUG_ERR, "%s: bad R-line for pan id: %s\n",
                      __func__, resp);
            RETURNFUNC(-RIG_EPROTO);
        }
    }

    snprintf(cmd, sizeof(cmd),
             "display pan set 0x%x xpixels=1024 ypixels=700", pan_id);
    smartsdr_command_or_warn(rig, cmd);

    snprintf(cmd, sizeof(cmd),
             "display pan set 0x%x fps=10 min_dbm=-130 max_dbm=-50",
             pan_id);
    smartsdr_command_or_warn(rig, cmd);

    snprintf(cmd, sizeof(cmd), "slice create pan=0x%x freq=%.6f",
             pan_id, freq_mhz);
    retval = smartsdr_transaction_resp(rig, cmd, resp, sizeof(resp));

    if (retval != RIG_OK)
    {
        snprintf(cmd, sizeof(cmd), "slice set %d pan=0x%x",
                 priv->slicenum, pan_id);
        smartsdr_command_or_warn(rig, cmd);
    }

    priv->pan_waterfall_bind_pan_id = 0U;
    priv->slice_pan_id = pan_id;
    priv->slice_waterfall_id = wf_id;
    smartsdr_slice_set_freq(priv, freq_mhz * 1e6);
    rig_set_cache_freq(rig, RIG_VFO_A, smartsdr_slice_freq(priv));

    snprintf(cmd, sizeof(cmd), "sub slice %d", priv->slicenum);
    smartsdr_command_or_warn(rig, cmd);

    RETURNFUNC(RIG_OK);
}


int smartsdr_transaction_resp(RIG *rig, char *cmd_buf,
                              char *resp_buf, int resp_buf_len)
{
    return smartsdr_send_command(rig, cmd_buf, resp_buf, resp_buf_len, NULL, NULL);
}

int smartsdr_transaction_on_success(RIG *rig, char *cmd,
        void (*on_success)(void *), void *arg)
{
    return smartsdr_send_command(rig, cmd, NULL, 0, on_success, arg);
}

int smartsdr_transaction(RIG *rig, char *buf)
{
    return smartsdr_transaction_resp(rig, buf, NULL, 0);
}


/* NAT traversal backstop: re-assert the client's UDP endpoint over TCP now and
 * then. This cannot refresh a NAT mapping by itself — only a UDP datagram from
 * the client can, which the stream threads send — so it runs rarely. */
static void *smartsdr_wan_register_loop(void *arg)
{
    RIG *rig = (RIG *)arg;
    struct smartsdr_priv_data *priv =
        (struct smartsdr_priv_data *)STATE(rig)->priv;
    unsigned elapsed_ms = 0;

    rig_debug(RIG_DEBUG_VERBOSE, "%s: NAT re-register thread started\n",
              __func__);

    while (priv->wan_register_running)
    {
        hl_usleep(100000);

        if (!priv->wan_register_running)
        {
            break;
        }

        if (!priv->nat_traversal || priv->client_handle == 0)
        {
            elapsed_ms = 0;
            continue;
        }

        elapsed_ms += 100;

        if (elapsed_ms >= SMARTSDR_NAT_REREGISTER_INTERVAL_MS)
        {
            char cmd[96];

            elapsed_ms = 0;
            snprintf(cmd, sizeof(cmd), "client udp_register handle=0x%x",
                     (unsigned)priv->client_handle);
            smartsdr_command_or_warn(rig, cmd);
        }
    }

    rig_debug(RIG_DEBUG_VERBOSE, "%s: NAT re-register thread exiting\n",
              __func__);
    return NULL;
}


/* Record that the radio is gone. Recorded once: later failures do not
 * overwrite the first reason, which is the one that explains what happened. */
static void smartsdr_report_session_loss(RIG *rig, unsigned reason,
                                       const uint64_t *expected_generation)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;

    uint64_t generation;

    smartsdr_state_lock(priv);

    if (priv->session_lost || (expected_generation
            && *expected_generation != priv->session_gen))
    {
        smartsdr_state_unlock(priv);
        return;
    }

    priv->session_lost_reason = reason;
    priv->session_lost_ms = smartsdr_now_ms();
    priv->session_lost = 1;
    generation = priv->session_gen;

    /* Reason before status: an application polls the status and then reads
     * the reason, so writing them the other way round lets it pair a fresh
     * status with the previous reason. */
    STATE(rig)->comm_reason = (rig_comm_reason_t)reason;
    rig_comm_status_store(STATE(rig), RIG_COMM_STATUS_DISCONNECTED);
    smartsdr_state_unlock(priv);

    smartsdr_fail_open_streams(priv, generation, reason);

    rig_debug(RIG_DEBUG_ERR, "%s: lost the radio: %s\n", __func__,
              rig_strcommreason((rig_comm_reason_t)reason));
}


void smartsdr_session_lost(RIG *rig, unsigned reason)
{
    smartsdr_report_session_loss(rig, reason, NULL);
}


/* Ping twice within the silence budget, so that a link which is merely quiet
 * still proves itself before the budget runs out, and never less often than
 * the radio tolerates. */
static int smartsdr_keepalive_interval_ms(const struct smartsdr_priv_data *priv)
{
    int half = priv->liveness_timeout_ms / 2;

    return half < SMARTSDR_KEEPALIVE_MAX_INTERVAL_MS
           ? half : SMARTSDR_KEEPALIVE_MAX_INTERVAL_MS;
}


/* The radio drops a client that has not spoken for about fifteen seconds, so
 * something has to keep talking to it. Whether the answer comes back is the
 * control thread's business: it hears every byte the radio sends and declares
 * the loss from silence. */
static void *smartsdr_keepalive(void *arg)
{
    RIG *rig = (RIG *)arg;
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;

    rig_debug(RIG_DEBUG_VERBOSE, "%s: keepalive thread started\n", __func__);

    while (priv->keepalive_running)
    {
        /* Sleep in slices so closing the rig does not wait out the interval,
         * the same reason the reconnect loop does it. */
        {
            int interval = smartsdr_keepalive_interval_ms(priv);
            int slept;

            for (slept = 0; slept < interval && priv->keepalive_running;
                    slept += SMARTSDR_KEEPALIVE_SLICE_MS)
            {
                int restore;

                hl_usleep(SMARTSDR_KEEPALIVE_SLICE_MS * 1000);
                smartsdr_state_lock(priv);
                restore = priv->dax_wait_rx && priv->tx_status_seen
                          && (!strcmp(priv->props[SMARTSDR_P_STATE].sval, "READY")
                              || !strcmp(priv->props[SMARTSDR_P_STATE].sval, "RECEIVE"));
                smartsdr_state_unlock(priv);
                if (restore && pthread_mutex_trylock(&priv->stream_session_mutex) == 0)
                {
                    if (!priv->session_lost && priv->keepalive_running)
                    {
                        smartsdr_restore_station_dax(rig);
                    }
                    pthread_mutex_unlock(&priv->stream_session_mutex);
                }
            }
        }

        if (!priv->keepalive_running)
        {
            break;
        }

        /* Keepalive: a failed ping is what the session-loss detection is
         * for, so there is nothing useful to do with the result here. */
        (void)smartsdr_transaction(rig, "ping");
    }

    rig_debug(RIG_DEBUG_VERBOSE, "%s: keepalive thread exiting\n", __func__);
    return NULL;
}

/* Status words end at a space; the radio writes a space inside one as 0x7f. */
static void copy_status_word(char *to, size_t size, const char *from)
{
    size_t n = 0;

    while (from && (unsigned char)from[n] > ' ' && n + 1 < size)
    {
        to[n] = from[n] == 0x7f ? ' ' : from[n];
        n++;
    }

    to[n] = '\0';
}


/* Which stations are connected, and which clients stream to this computer.
 * Called with the state lock held. */
static void smartsdr_absorb_station_status(RIG *rig, const char *line)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    const char *sub = strstr(line, "|client 0x");
    int i;

    if (sub != NULL)
    {
        uint32_t handle = (uint32_t)strtoul(sub + 8, NULL, 16);
        struct smartsdr_station *entry = NULL;

        for (i = 0; i < SMARTSDR_MAX_STATIONS; i++)
        {
            if (priv->stations[i].handle == handle)
            {
                entry = &priv->stations[i];
                break;
            }

            if (entry == NULL && priv->stations[i].handle == 0U)
            {
                entry = &priv->stations[i];
            }
        }

        if (entry == NULL || handle == 0U)
        {
            return;
        }

        memset(entry, 0, sizeof(*entry));

        if (strstr(sub, " disconnected") == NULL)
        {
            entry->handle = handle;
            copy_status_word(entry->client_id, sizeof(entry->client_id),
                             smartsdr_status_find(line, "client_id"));
            copy_status_word(entry->program, sizeof(entry->program),
                             smartsdr_status_find(line, "program"));
            copy_status_word(entry->name, sizeof(entry->name),
                             smartsdr_status_find(line, "station"));
        }

        return;
    }

    if (strstr(line, "|stream 0x") != NULL)
    {
        const char *type = smartsdr_status_find(line, "type");
        const char *h = smartsdr_status_find(line, "client_handle");
        uint32_t handle = h ? (uint32_t)strtoul(h, NULL, 16) : 0U;
        uint32_t *handles = NULL;
        char ip[INET_ADDRSTRLEN], slice[4];
        struct sockaddr_in here;
        socklen_t len = sizeof(here);

        copy_status_word(ip, sizeof(ip), smartsdr_status_find(line, "ip"));
        copy_status_word(slice, sizeof(slice), smartsdr_status_find(line, "slice"));

        /* SmartSDR's own audio carries its station's handle. That of the DAX
         * program carries the program's, and can be for a station that is
         * elsewhere. Its receive stream is there only while a program uses
         * the sound device, its transmit stream as long as TX is on in DAX. */
        if (type != NULL && strncmp(type, "remote_audio_rx", 15) == 0)
        {
            handles = priv->local_handles;
        }
        else if (type != NULL
                 && (strncmp(type, "dax_tx", 6) == 0
                     || (strncmp(type, "dax_rx", 6) == 0 && slice[0] != '\0')))
        {
            handles = priv->dax_handles;
        }

        if (handles == NULL || handle == 0U || ip[0] == '\0'
                || getsockname(RIGPORT(rig)->fd, (struct sockaddr *)&here, &len) != 0
                || here.sin_family != AF_INET
                || strcmp(ip, inet_ntoa(here.sin_addr)) != 0)
        {
            return;
        }

        for (i = 0; i < SMARTSDR_MAX_STATIONS; i++)
        {
            if (handles[i] == handle || handles[i] == 0U)
            {
                handles[i] = handle;
                return;
            }
        }
    }
}


/* SmartSDR names its station after the computer: the Windows name, which has
 * no domain and at most 15 characters. */
static int station_named_after(const char *station, const char *host)
{
    size_t n = strcspn(host, ".");

    if (n > 0 && strlen(station) == n && strncasecmp(station, host, n) == 0)
    {
        return 1;
    }

    return n > 15 && strlen(station) == 15
           && strncasecmp(station, host, 15) == 0;
}


/* Whether DAX on this computer carries audio. The streams of a station of its
 * own, as another Hamlib can be, say nothing about SmartSDR. The transmit
 * stream of a Hamlib here that joined a station cannot be told from DAX's.
 * Called with the state lock held. */
static int dax_runs_here(const struct smartsdr_priv_data *priv)
{
    int i, j;

    for (i = 0; i < SMARTSDR_MAX_STATIONS && priv->dax_handles[i] != 0U; i++)
    {
        for (j = 0; j < SMARTSDR_MAX_STATIONS; j++)
        {
            if (priv->stations[j].handle == priv->dax_handles[i])
            {
                break;
            }
        }

        if (j == SMARTSDR_MAX_STATIONS)
        {
            return 1;
        }
    }

    return 0;
}


/* The network address set for the rig is the radio's, which every SmartSDR
 * shares, so it cannot tell whose slices are meant. Unless a station is named
 * that is the SmartSDR on this computer: another one may have an operator of
 * its own, who must not be tuned or keyed. The exception is the only one
 * connected when DAX runs here: that is the one the operator can mean, even if
 * DAX is still set to a station that has gone. Returns how many stations fit
 * and sets connected to how many there are. */
static int smartsdr_choose_station(struct smartsdr_priv_data *priv,
                                   struct smartsdr_station *chosen,
                                   int *connected, const char *name)
{
    char host[256] = "";
    const struct smartsdr_station *last = NULL;
    int i, j, fits = 0;

    *connected = 0;
    (void)gethostname(host, sizeof(host) - 1);
    smartsdr_state_lock(priv);

    for (i = 0; i < SMARTSDR_MAX_STATIONS; i++)
    {
        const struct smartsdr_station *s = &priv->stations[i];
        int wanted;

        if (s->handle == 0U || s->handle == priv->client_handle
                || s->client_id[0] == '\0' || strcmp(s->program, "Hamlib") == 0)
        {
            continue;
        }

        (*connected)++;
        last = s;

        if (priv->station_id[0])
        {
            wanted = strcmp(s->client_id, priv->station_id) == 0;
        }
        else if (name[0])
        {
            wanted = strcasecmp(s->name, name) == 0;
        }
        else
        {
            wanted = station_named_after(s->name, host);

            for (j = 0; j < SMARTSDR_MAX_STATIONS; j++)
            {
                wanted |= priv->local_handles[j] == s->handle;
            }
        }

        if (wanted)
        {
            *chosen = *s;
            fits++;
        }
    }

    /* A client is listed before it has named its program, and could still turn
     * out to be another Hamlib. */
    if (*connected == 1 && fits == 0 && !name[0] && !priv->station_id[0]
            && last->program[0] != '\0' && dax_runs_here(priv))
    {
        *chosen = *last;
        fits = 1;
    }

    smartsdr_state_unlock(priv);
    return fits;
}


static int smartsdr_model_names_slice(const RIG *rig)
{
    return rig->caps->rig_model >= RIG_MODEL_SMARTSDR_A
           && rig->caps->rig_model <= RIG_MODEL_SMARTSDR_H;
}


/* The radio keys the station of the client that asks, and a station's DAX
 * audio reaches only that station's transmitter. Every model but Receive IQ
 * therefore works for a connected SmartSDR rather than as a station of its
 * own. Returns 1 when attached, 0 when there is none to attach to and the
 * model can do without, or a negative error code. */
static int smartsdr_attach_station(RIG *rig)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    struct smartsdr_station station;
    char cmd[80];
    int count, connected, rc;
    char name[sizeof(priv->station)];

    smartsdr_state_lock(priv);
    memcpy(name, priv->station, sizeof(name));
    smartsdr_state_unlock(priv);

    rc = smartsdr_transaction(rig, "sub client all");

    if (rc == RIG_OK)
    {
        rc = smartsdr_transaction(rig, "sub audio all");
    }

    if (rc == RIG_OK)
    {
        rc = smartsdr_transaction(rig, "ping");
    }

    if (rc != RIG_OK)
    {
        return rc;
    }

    count = smartsdr_choose_station(priv, &station, &connected, name);

    if (!count && priv->station_id[0])
    {
        rig_debug(RIG_DEBUG_WARN, "%s: waiting for the original SmartSDR station\n",
                  __func__);
        return -RIG_ENAVAIL;
    }

    if (count == 0 && name[0])
    {
        rig_debug(RIG_DEBUG_ERR, "%s: station %s is not connected to the radio\n",
                  __func__, name);
        return -RIG_ENAVAIL;
    }

    if (count == 0 && connected > 0)
    {
        rig_debug(RIG_DEBUG_ERR, "%s: SmartSDR is connected, but not recognized "
                  "as being on this computer; %s\n", __func__,
                  connected == 1 ? "run DAX on this computer with TX on, or name "
                  "the station in the station setting"
                  : "more than one is connected, so name one in the station "
                  "setting");
        return -RIG_ENAVAIL;
    }

    if (count == 0)
    {
        /* A slice A-H model means a slice in SmartSDR. As a station of its own
         * it would open another slice A, and stay on that one when SmartSDR
         * came back. */
        if (smartsdr_model_names_slice(rig))
        {
            rig_debug(RIG_DEBUG_ERR, "%s: SmartSDR is not connected\n", __func__);
            return -RIG_ENAVAIL;
        }

        return 0;
    }

    if (count > 1)
    {
        rig_debug(RIG_DEBUG_ERR, "%s: %d connected SmartSDR stations fit; give "
                  "them different names and name one in the station setting\n",
                  __func__, count);
        return -RIG_ENAVAIL;
    }

    SNPRINTF(cmd, sizeof(cmd), "client bind client_id=%s", station.client_id);
    rc = smartsdr_transaction(rig, cmd);

    if (rc != RIG_OK)
    {
        return rc;
    }

    smartsdr_state_lock(priv);
    priv->attached_handle = station.handle;
    priv->attached_tx_stream = 0;
    memcpy(priv->station_id, station.client_id, sizeof(priv->station_id));
    priv->iq_held_center_hz = 0.0;      /* its panadapter stays where it is */
    smartsdr_state_unlock(priv);
    rig_debug(RIG_DEBUG_VERBOSE, "%s: working for %s at station %s\n", __func__,
              station.program, station.name);
    return 1;
}


/* Registration and subscriptions. Without these the radio grants no stream
 * privileges and sends no status, so a failure here is fatal to the session
 * rather than something to carry on from. Shared by open and reconnect. */
int smartsdr_register_session(RIG *rig)
{
    static const char *const setup[] =
    {
        "client gui",          /* required before creating streams */
        "client program Hamlib",
        /* Set station + DAX/MTU before subscribing to streams. */
        "client station " SMARTSDR_OWN_STATION,
        "client set send_reduced_bw_dax=1",
        "client set enforce_network_mtu=1 network_mtu=1500",
        "keepalive enable",
        "sub slice all",
        "sub pan all",
        "sub audio all",
        "sub daxiq all",
        "sub tx all",       /* transmit object: RF power, mic, CW, VOX */
        "sub radio all",    /* radio object: which oscillator disciplines it */
    };
    const struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    size_t i = 0;

    if (!priv->own_slice && (!priv->session_lost || priv->station_id[0]))
    {
        int attached = smartsdr_attach_station(rig);

        if (attached < 0)
        {
            return attached;
        }

        if (attached)
        {
            i = 3;              /* the three lines that make a station */
        }
    }

    for (; i < sizeof(setup) / sizeof(setup[0]); i++)
    {
        int rc = smartsdr_transaction(rig, (char *)setup[i]);

        if (rc != RIG_OK)
        {
            rig_debug(RIG_DEBUG_ERR, "%s: \"%s\" failed: %s\n",
                      __func__, setup[i], rigerror(rc));
            return rc;
        }
    }

    return RIG_OK;
}




/* Keep what a status line says about a panadapter. The slice it belongs to may
 * not be known yet, so every panadapter is kept. rest is the line after the id.
 * Called with the state lock held. */
static void smartsdr_record_pan(struct smartsdr_priv_data *priv, uint32_t id,
                                const char *rest)
{
    struct smartsdr_pan_info *pan = NULL;
    const char *p;
    double center_mhz;
    int i;

    for (i = 0; i < SMARTSDR_MAX_SLICES; i++)
    {
        if (priv->pans[i].id == id)
        {
            pan = &priv->pans[i];
            break;
        }

        if (pan == NULL && priv->pans[i].id == 0U)
        {
            pan = &priv->pans[i];
        }
    }

    if (pan == NULL)
    {
        return;
    }

    if (strncmp(rest, " removed", 8) == 0)
    {
        memset(pan, 0, sizeof(*pan));
        return;
    }

    pan->id = id;
    p = strstr(rest, " daxiq_channel=");

    if (p != NULL)
    {
        int channel = (int)strtol(p + 15, NULL, 10);

        /* Off and on again ends the I/Q too, and so does a panadapter that got
         * the id of a removed one, so the value alone does not tell. */
        if (channel != pan->daxiq_channel)
        {
            pan->daxiq_channel = channel;
            pan->revision = ++priv->pan_revision;
        }
    }

    p = strstr(rest, " center=");

    if (p != NULL && smartsdr_status_as_double(p + 8, &center_mhz)
            && center_mhz > 0.0)
    {
        pan->center_hz = center_mhz * 1e6;
    }
}


static void smartsdr_absorb_display_pan_status(RIG *rig, const char *line)
{
    struct smartsdr_priv_data *priv =
        (struct smartsdr_priv_data *)STATE(rig)->priv;
    const char *sub;
    const char *wf;
    char *endp;
    unsigned long pan_ul;
    unsigned long wf_ul;

    sub = strstr(line, "|display pan ");

    if (sub == NULL)
    {
        return;
    }

    sub += (int)strlen("|display pan ");

    if (strncmp(sub, "removed", 7) == 0)
    {
        return;
    }

    pan_ul = strtoul(sub, &endp, 0);

    if (endp == sub || pan_ul == 0UL)
    {
        return;
    }

    smartsdr_record_pan(priv, (uint32_t)pan_ul, endp);

    /* DAX-IQ is referenced to the panadapter centre rather than the slice
     * frequency; they differ whenever the slice is not centred in its pan. */
    {
        uint32_t target_pan = priv->iq_pan_id != 0U
                              ? priv->iq_pan_id : priv->slice_pan_id;

        if (target_pan != 0U && (uint32_t)pan_ul == target_pan)
        {
            const char *c = strstr(sub, " center=");

            if (c != NULL)
            {
                double center_mhz;

                if (smartsdr_status_as_double(c + 8, &center_mhz) && center_mhz > 0.0)
                {
                    priv->pan_center_hz = center_mhz * 1e6;
                }
            }
        }
    }

    /* A spectrum line reports the panadapter's own span and level range, and
     * the operator can change either while it is being read. */
    if (priv->spectrum_pan_id != 0U && (uint32_t)pan_ul == priv->spectrum_pan_id)
    {
        const char *center = strstr(sub, " center=");
        const char *bandwidth = strstr(sub, " bandwidth=");
        const char *min_dbm = strstr(sub, " min_dbm=");
        const char *max_dbm = strstr(sub, " max_dbm=");
        const char *y_pixels = strstr(sub, " y_pixels=");

        if (center != NULL)
        {
            priv->spectrum_center_hz = strtod(center + 8, NULL) * 1e6;
        }

        if (bandwidth != NULL)
        {
            priv->spectrum_span_hz = strtod(bandwidth + 11, NULL) * 1e6;
        }

        if (min_dbm != NULL)
        {
            priv->spectrum_min_dbm = strtod(min_dbm + 9, NULL);
        }

        if (max_dbm != NULL)
        {
            priv->spectrum_max_dbm = strtod(max_dbm + 9, NULL);
        }

        if (y_pixels != NULL)
        {
            priv->spectrum_height = (int)strtol(y_pixels + 10, NULL, 10);
        }
    }

    {
        int pan_matches = (priv->slice_pan_id != 0U
                           && (uint32_t)pan_ul == priv->slice_pan_id);
        int bind_matches = (priv->pan_waterfall_bind_pan_id != 0U
                            && (uint32_t)pan_ul
                            == priv->pan_waterfall_bind_pan_id);
        int infer_pan = (!priv->own_slice
                         && priv->attached_handle == 0U
                         && priv->slice_pan_id == 0U
                         && priv->pan_waterfall_bind_pan_id == 0U);

        if (!pan_matches && !bind_matches && !infer_pan)
        {
            return;
        }

        if (infer_pan)
        {
            priv->slice_pan_id = (uint32_t)pan_ul;
        }
    }

    wf = strstr(line, "waterfall=");

    if (wf == NULL)
    {
        return;
    }

    wf_ul = strtoul(wf + 10, &endp, 0);

    if (endp == wf + 10 || wf_ul == 0UL)
    {
        return;
    }

    priv->slice_waterfall_id = (uint32_t)wf_ul;
    rig_debug(RIG_DEBUG_VERBOSE, "%s: pan=0x%lx waterfall=0x%lx\n",
              __func__, pan_ul, wf_ul);
}


int smartsdr_parse_status_line(RIG *rig, char *line)
{
    return smartsdr_parse_S(rig, line);
}


/* Meter status lines name the radio's meters and give each an index, which is
 * the ID carried in the meter data packets. Fields are separated by '#' and
 * each is prefixed by the index it belongs to, and one line may describe
 * several meters:
 *
 *   S<handle>|meter 16.src=SLC#16.nam=LEVEL#16.unit=dBm#16.fps=10#17.src=...
 *
 * Indices differ between radios, firmware and even sessions, so the meters of
 * interest are matched by name and their indices recorded. */
static void smartsdr_absorb_meter_status(struct smartsdr_priv_data *priv,
        const char *s)
{
    static const struct { const char *nam; int slot; } wanted[] =
    {
        { "LEVEL",     SMARTSDR_MTR_LEVEL  },
        { "SWR",       SMARTSDR_MTR_SWR    },
        { "ALC",       SMARTSDR_MTR_ALC    },
        { "FWDPWR",    SMARTSDR_MTR_FWDPWR },
        { "PATEMP",    SMARTSDR_MTR_PATEMP },
        { "+13.8B",    SMARTSDR_MTR_VOLTS  },
        { "PACURRENT", SMARTSDR_MTR_AMPS   },
    };
    const char *line = strstr(s, "|meter ");
    const char *nam;

    if (line == NULL)
    {
        return;
    }

    for (nam = strstr(line, ".nam="); nam != NULL;
            nam = strstr(nam + 5, ".nam="))
    {
        const char *digits = nam;
        const char *value = nam + 5;
        char fps_key[24];
        const char *fps;
        long idx;
        size_t i;

        /* The index is the run of digits immediately before the '.'. */
        while (digits > line && isdigit((unsigned char)digits[-1]))
        {
            digits--;
        }

        if (digits == nam)
        {
            continue;
        }

        idx = strtol(digits, NULL, 10);

        if (idx < 0 || idx > INT16_MAX)
        {
            continue;
        }

        for (i = 0; i < sizeof(wanted) / sizeof(wanted[0]); i++)
        {
            size_t len = strlen(wanted[i].nam);

            /* The value runs to the next '#', so compare only that far. */
            if (strncmp(value, wanted[i].nam, len) != 0
                    || (value[len] != '#' && value[len] != '\0'
                        && value[len] != '\n' && value[len] != ' '))
            {
                continue;
            }

            /* The radio sends a meter on a timer at this rate, or only as it
             * changes when the rate is zero. */
            snprintf(fps_key, sizeof(fps_key), "%ld.fps=", idx);
            fps = strstr(line, fps_key);
            priv->meter_fps[wanted[i].slot] =
                fps ? (int16_t)strtol(fps + strlen(fps_key), NULL, 10) : 0;

            /* The wire id is what marks the meter resolved, so it is written
             * last: whoever sees it has the rate that belongs with it. */
            priv->meter_wire_id[wanted[i].slot] = (int16_t)idx;
            break;
        }
    }
}


/* A subscription first repeats how the last cycle ended, so a result counts
 * only after the cycle started here has been seen to run. */
static void smartsdr_absorb_atu_status(struct smartsdr_priv_data *priv,
                                       const char *s)
{
    const char *p = strstr(s, "|atu ");
    char status[sizeof(priv->atu_status)];

    if (p == NULL || (p = strstr(p, " status=")) == NULL
            || sscanf(p + 8, "%31[A-Z_]", status) != 1
            || strcmp(priv->atu_status, "TUNE_IN_PROGRESS") != 0)
    {
        return;
    }

    if (strcmp(status, "TUNE_IN_PROGRESS") == 0)
    {
        priv->atu_ran = 1;
    }
    else if (priv->atu_ran)
    {
        SNPRINTF(priv->atu_status, sizeof(priv->atu_status), "%s", status);
    }
}


/* Apply one status line to the model. The control thread is the only caller,
 * and it holds the state lock for exactly this: one line in, then out again,
 * so a reader never waits for more than a line's worth of parsing. The
 * frontend cache is mirrored afterwards, outside the lock, because that call
 * takes locks of its own. */
static int smartsdr_parse_S(RIG *rig, char *s)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    char *end;
    long slice;
    const char *slicep;
    const char *p;
    freq_t cache_freq = 0;
    rmode_t cache_mode = RIG_MODE_NONE;
    pbwidth_t cache_width = 0;
    int mirror_freq = 0;
    int mirror_mode = 0;
    int main_slice, routed, invalidate, reset_route = 0;
    uint64_t incarnation;

    smartsdr_state_lock(priv);

    smartsdr_absorb_display_pan_status(rig, s);
    smartsdr_absorb_meter_status(priv, s);
    smartsdr_absorb_station_status(rig, s);

    /* The radio object says which oscillator it has, which is what decides
     * whether its timestamps are traceable to UTC or merely stable. */
    if (strstr(s, "|radio ") != NULL)
    {
        const char *v;

        v = strstr(s, "gpsdo_present=");

    if (v != NULL)
        {
            priv->gpsdo_present = (uint8_t)(strtol(v + 14, NULL, 10) != 0);
        }

        v = strstr(s, "tcxo_present=");

    if (v != NULL)
        {
            priv->tcxo_present = (uint8_t)(strtol(v + 13, NULL, 10) != 0);
        }
    }

    /* "transmit band <n>" lines are per-band presets, each carrying its own
     * rfpower; they describe a different object from the live settings. */
    {
        const char *transmit = strstr(s, "|transmit ");
        const char *transmit_band = strstr(s, "|transmit band ");

        if (transmit != NULL && transmit_band == NULL)
        {
            long dax;

            smartsdr_props_absorb(priv, SMARTSDR_OBJ_TRANSMIT, s);

            if (smartsdr_status_as_long(smartsdr_status_find(s, "dax"), &dax)
                    && (dax == 0 || dax == 1))
            {
                priv->station_dax_seen = 1;
                priv->station_dax = dax != 0;
            }
        }
    }

    /* The interlock object carries the radio-wide transmit state. */
    if (strstr(s, "|interlock ") != NULL)
    {
        const char *v;

        smartsdr_props_absorb(priv, SMARTSDR_OBJ_INTERLOCK, s);
        if (smartsdr_status_find(s, "state") != NULL)
        {
            priv->tx_status_seen = 1;
            if (priv->pending_key
                    && (!strcmp(priv->props[SMARTSDR_P_STATE].sval, "READY")
                        || !strcmp(priv->props[SMARTSDR_P_STATE].sval, "RECEIVE")))
            {
                smartsdr_clear_pending_key(rig);
            }
        }
        v = smartsdr_status_find(s, "tx_client_handle");
        if (v != NULL)
        {
            char *end;
            unsigned long long handle = strtoull(v, &end, 0);

            if (end != v && handle <= UINT32_MAX
                    && (*end == ' ' || *end == '\0'
                        || *end == '\r' || *end == '\n'))
            {
                priv->interlock_tx_client_handle = (uint32_t)handle;
                priv->interlock_tx_client_handle_seen = 1;
            }
        }
        else if (smartsdr_status_find(s, "state") != NULL
                 && priv->props[SMARTSDR_P_STATE].seen
                 && (strcmp(priv->props[SMARTSDR_P_STATE].sval, "RECEIVE") == 0
                     || strcmp(priv->props[SMARTSDR_P_STATE].sval, "READY") == 0))
        {
            priv->interlock_tx_client_handle = 0U;
            priv->interlock_tx_client_handle_seen = 0;
        }
    }

    smartsdr_absorb_atu_status(priv, s);

    slicep = strstr(s, "|slice ");

    if (!slicep)
    {
        smartsdr_state_unlock(priv);
        return RIG_OK;
    }

    slice = strtol(slicep + 7, &end, 10);
    if (end == slicep + 7 || *end != ' ' || slice < 0 || slice >= SMARTSDR_MAX_SLICES)
    {
        smartsdr_state_unlock(priv);
        return RIG_OK;
    }
    main_slice = slice == priv->slicenum;
    routed = priv->slices[slice].in_use
             && (main_slice || slice == smartsdr_effective_tx_slice(priv));
    incarnation = priv->slices[slice].incarnation;
    smartsdr_slice_info_absorb(priv, (int)slice, s);
    invalidate = routed && incarnation != priv->slices[slice].incarnation;
    if (invalidate)
    {
        int tx = smartsdr_effective_tx_slice(priv);
        reset_route = tx < 0 || tx == priv->slicenum;
    }
    if (!priv->slices[slice].in_use && smartsdr_status_find(s, "in_use"))
    {
        goto mirror_cache;
    }

    smartsdr_slice_props_absorb(priv, (int)slice, s);
    if ((priv->own_slice && !priv->own_slice_bound) || slice != priv->slicenum
            || (priv->attached_handle != 0U && !smartsdr_main_slice_bound(priv)))
    {
        goto mirror_cache;
    }

    /* Use " pan=" so audio_pan=... is not mistaken for pan=. */
    p = strstr(s, " pan=");

    if (p != NULL)
    {
        char *pan_end;
        unsigned long long np = strtoull(p + 5, &pan_end, 0);

        if (pan_end != p + 5 && np <= UINT32_MAX
                && (*pan_end == ' ' || *pan_end == '\0'
                    || *pan_end == '\r' || *pan_end == '\n'))
        {
            if ((uint32_t)np != priv->slice_pan_id)
            {
                priv->slice_waterfall_id = 0U;
                if (priv->iq_pan_id == 0U)
                {
                    priv->pan_center_hz = 0.0;
                }
            }

            priv->slice_pan_id = (uint32_t)np;
        }
    }

    if (priv->props[SMARTSDR_P_RF_FREQUENCY].seen)
    {
        mirror_freq = 1;
        cache_freq = smartsdr_slice_freq(priv);
        if (priv->initial_slice_freq_hz <= 0.0 && cache_freq > 0.0)
        {
            priv->initial_slice_freq_hz = (double)cache_freq;
        }
    }

    if (priv->props[SMARTSDR_P_MODE].seen)
    {
        mirror_mode = 1;
        cache_mode = smartsdr_slice_mode(priv);
        cache_width = smartsdr_slice_width(priv);
    }

mirror_cache:
    smartsdr_state_unlock(priv);

    /* A released slice number can immediately name a different receiver. */
    if (invalidate)
    {
        rig_invalidate_cache(rig);
        if (main_slice)
        {
            rig_set_cache_freq(rig, RIG_VFO_MAIN, RIG_FREQ_NONE);
        }
        rig_set_cache_freq(rig, RIG_VFO_SUB, RIG_FREQ_NONE);
        if (reset_route)
        {
            rig_observe_current_vfo(rig, RIG_VFO_MAIN);
            rig_set_split_routing_state(rig, RIG_SPLIT_OFF, RIG_VFO_MAIN, RIG_VFO_MAIN);
        }
    }
    if (mirror_freq)
    {
        rig_set_cache_freq(rig, RIG_VFO_A, cache_freq);
    }

    if (mirror_mode)
    {
        rig_set_cache_mode(rig, RIG_VFO_A, cache_mode, cache_width);
    }

    return RIG_OK;
}


/* Rebuild the control session after the radio came back. Streams are not
 * restored: their stream IDs died with the session and the radio has no memory
 * of them, so an application must reopen them. That is why they were failed
 * rather than silently stalled. */
static int smartsdr_reestablish(RIG *rig)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    hamlib_port_t *rp = RIGPORT(rig);
    int retval;

    /* Before the slices of the old session are forgotten. */
    pthread_mutex_lock(&priv->stream_session_mutex);
    smartsdr_note_left_behind(rig, priv->session_lost_ms);
    pthread_mutex_unlock(&priv->stream_session_mutex);

    /* The reader must not be looking at a descriptor that is about to be
     * closed and reused, so it is stopped for the swap and started again on
     * the new socket rather than made to tolerate one changing under it. */
    smartsdr_control_stop(rig);

    /* Replacing the socket has to exclude anyone mid-transaction, so hold the
     * same lock the transaction layer uses. It cannot be held across the
     * registration below, which takes it for every command. Advance
     * session_gen before swapping the socket so any concurrent close from the
     * old session cannot issue teardown commands on the new one. */
    pthread_mutex_lock(&priv->stream_session_mutex);
    pthread_mutex_lock(&priv->tcp_mutex);
    smartsdr_state_lock(priv);
    priv->session_gen++;
    priv->tx_dax_enabled = 0;
    priv->dax_tx_routed_slice = -1;
    priv->interlock_tx_client_handle = 0U;
    priv->interlock_tx_client_handle_seen = 0;
    priv->client_handle = 0;
    smartsdr_state_unlock(priv);

    network_close(rp);
    retval = port_open(rp);
    pthread_mutex_unlock(&priv->tcp_mutex);
    pthread_mutex_unlock(&priv->stream_session_mutex);

    if (retval != RIG_OK)
    {
        return retval;
    }

    /* Starting the reader also discards what was half-read from the dead
     * socket and gives the new session a fresh idea of when the radio was
     * last heard from. */
    retval = smartsdr_control_start(rig);

    if (retval != RIG_OK)
    {
        goto close_port;
    }

    retval = smartsdr_register_session(rig);

    if (retval != RIG_OK)
    {
        goto stop_control;
    }

    if (priv->own_slice || priv->attached_handle != 0U)
    {
        char resp[SMARTSDR_RESP_LEN];

        (void)smartsdr_transaction_resp(rig, "ping", resp, sizeof(resp));
        retval = smartsdr_ensure_slice(rig);

        if (retval != RIG_OK)
        {
            goto stop_control;
        }
    }

    /* The radio drops a client that stops pinging, so the rebuilt session
     * needs a keepalive. The one from the old session runs until the rig is
     * closed and pings the new socket just as well, so one is started here
     * only when there is none. */
    if (!priv->keepalive_running)
    {
        priv->keepalive_running = 1;

        if (pthread_create(&priv->keepalive_thread, NULL, smartsdr_keepalive,
                           rig) != 0)
        {
            priv->keepalive_running = 0;
            rig_debug(RIG_DEBUG_ERR, "%s: keepalive thread create failed\n",
                      __func__);
            retval = -RIG_EINTERNAL;
            goto stop_control;
        }
    }

    smartsdr_query_info(rig);

    return RIG_OK;

stop_control:
    smartsdr_control_stop(rig);
close_port:
    /* The keepalive thread can still be writing to the replacement port. */
    pthread_mutex_lock(&priv->tcp_mutex);
    network_close(rp);
    pthread_mutex_unlock(&priv->tcp_mutex);
    return retval;
}


static void *smartsdr_reconnect_loop(void *arg)
{
    RIG *rig = (RIG *)arg;
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;
    int delay_ms = SMARTSDR_RECONNECT_MIN_MS;

    rig_debug(RIG_DEBUG_VERBOSE, "%s: reconnect thread started\n", __func__);

    while (!priv->stop_reconnect)
    {
        int64_t wake;

        if (!priv->session_lost)
        {
            hl_usleep(200 * 1000);
            continue;
        }

        rig_debug(RIG_DEBUG_WARN, "%s: reconnecting in %d ms\n", __func__,
                  delay_ms);

        /* Sleep in slices so closing the rig does not wait out the backoff. */
        wake = smartsdr_now_ms() + delay_ms;

        while (!priv->stop_reconnect && smartsdr_now_ms() < wake)
        {
            hl_usleep(100 * 1000);
        }

        if (priv->stop_reconnect)
        {
            break;
        }

        if (smartsdr_reestablish(rig) == RIG_OK)
        {
            rig_debug(RIG_DEBUG_VERBOSE, "%s: session re-established\n",
                      __func__);
            delay_ms = SMARTSDR_RECONNECT_MIN_MS;
            smartsdr_state_lock(priv);
            priv->session_lost_reason = RIG_COMM_REASON_NONE;
            priv->session_lost = 0;
            STATE(rig)->comm_reason = RIG_COMM_REASON_NONE;
            rig_comm_status_store(STATE(rig), RIG_COMM_STATUS_OK);
            smartsdr_state_unlock(priv);
        }
        else
        {
            delay_ms *= 2;

            if (delay_ms > SMARTSDR_RECONNECT_MAX_MS)
            {
                delay_ms = SMARTSDR_RECONNECT_MAX_MS;
            }
        }
    }

    rig_debug(RIG_DEBUG_VERBOSE, "%s: reconnect thread exiting\n", __func__);
    return NULL;
}


/* ------------------------------------------------------------------ */
/* Background threads                                                  */
/* ------------------------------------------------------------------ */

int smartsdr_session_start_threads(RIG *rig)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;

    if (priv->auto_reconnect)
    {
        priv->stop_reconnect = 0;
        priv->reconnect_running = 1;

        if (pthread_create(&priv->reconnect_thread, NULL,
                           smartsdr_reconnect_loop, rig) != 0)
        {
            priv->reconnect_running = 0;
            rig_debug(RIG_DEBUG_ERR, "%s: reconnect thread create failed\n",
                      __func__);
        }
    }

    /* WAN / SmartLink-style registration (no-op on LAN until status says remote). */
    priv->wan_register_running = 1;

    if (pthread_create(&priv->wan_register_thread, NULL,
                       smartsdr_wan_register_loop, rig) != 0)
    {
        priv->wan_register_running = 0;
        rig_debug(RIG_DEBUG_ERR, "%s: WAN register thread create failed\n",
                  __func__);
    }

    /* Start keepalive thread */
    priv->keepalive_running = 1;
    int err = pthread_create(&priv->keepalive_thread, NULL,
                             smartsdr_keepalive, rig);

    if (err)
    {
        rig_debug(RIG_DEBUG_ERR, "%s: keepalive thread create failed: %s\n",
                  __func__, strerror(err));
        priv->keepalive_running = 0;

        /* Unwind the threads that did start. A failure here fails rig_open,
         * and Hamlib answers that by closing the port and returning -- it does
         * not call the backend's rig_close -- so anything left running outlives
         * the session it belongs to and holds a rig the application is then
         * free to clean up underneath it. */
        if (priv->wan_register_running)
        {
            priv->wan_register_running = 0;
            pthread_join(priv->wan_register_thread, NULL);
        }

        if (priv->reconnect_running)
        {
            priv->stop_reconnect = 1;
            priv->reconnect_running = 0;
            pthread_join(priv->reconnect_thread, NULL);
        }

        return -RIG_EINTERNAL;
    }

    return RIG_OK;
}


void smartsdr_session_stop_reconnect(RIG *rig)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;

    if (priv->reconnect_running)
    {
        priv->stop_reconnect = 1;
        pthread_join(priv->reconnect_thread, NULL);
        priv->reconnect_running = 0;
    }
}


void smartsdr_session_stop_threads(RIG *rig)
{
    struct smartsdr_priv_data *priv = (struct smartsdr_priv_data *)STATE(rig)->priv;

    if (priv->keepalive_running)
    {
        priv->keepalive_running = 0;
        pthread_join(priv->keepalive_thread, NULL);
    }

    if (priv->wan_register_running)
    {
        priv->wan_register_running = 0;
        pthread_join(priv->wan_register_thread, NULL);
    }
}
