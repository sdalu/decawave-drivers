/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The run the application describes, and the records that let a log
 * reproduce it: see <dw1000/probe/run.h>.
 */

#include <inttypes.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <dw1000/dw1000.h>
#include <dw1000/probe/osal.h>
#include <dw1000/probe/record.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/run.h>

#include "fmt.h"
#include "emit.h"
#include "run_impl.h"


/*======================================================================*/
/* The run                                                              */
/*======================================================================*/

static const struct dw1000_probe_run  run_none = { 0 };
static const struct dw1000_probe_run *run_cur  = NULL;

void
dw1000_probe_run_set(const struct dw1000_probe_run *run)
{
    run_cur = run;
}

const struct dw1000_probe_run *
dw1000_probe_run_get(void)
{
    return run_cur != NULL ? run_cur : &run_none;
}

const char *
_dw1000_probe_run_id(void)
{
    return dw1000_probe_run_get()->run;
}


/*======================================================================*/
/* The values                                                           */
/*======================================================================*/

void
dw1000_probe_params_default(struct dw1000_probe_params *p,
                            dw1000_probe_role_t role,
                            uint16_t tx_antenna_delay,
                            uint16_t rx_antenna_delay)
{
    static const struct dw1000_probe_twr_params twr =
        DW1000_PROBE_TWR_PARAMS_DEFAULT;
    static const struct dw1000_probe_settle_params settle =
        DW1000_PROBE_SETTLE_PARAMS_DEFAULT;
    static const struct dw1000_probe_seq_params seq =
        DW1000_PROBE_SEQ_PARAMS_DEFAULT;

    memset(p, 0, sizeof(*p));
    p->role = role;
    dw1000_probe_radio_default(&p->radio, tx_antenna_delay,
                               rx_antenna_delay);
    p->power         = DW1000_TX_POWER_AUTO;
    p->twr           = twr;
    p->count         = 0;
    p->gap_us        = DW1000_PROBE_TX_GAP_US;
    p->interval_ms   = DW1000_PROBE_SAMPLE_INTERVAL_MS;
    p->settle_params = settle;
    p->seq           = seq;
    p->spitime.frame_wait_us = DW1000_PROBE_SPITIME_FRAME_WAIT_US;
    p->check.reads   = DW1000_PROBE_CHECK_READS_DEFAULT;
}

void
_dw1000_probe_params_for(struct dw1000_probe_params *p, dw1000_t *dw,
                         dw1000_probe_role_t role)
{
    const struct dw1000_probe_run *run = dw1000_probe_run_get();

    if (run->params != NULL)
        *p = *run->params;
    else
        dw1000_probe_params_default(p, role, 0, 0);
    p->role        = role;
    p->dblbuff     = dw->config->dblbuff != 0;
    p->rxauto      = dw->config->rxauto != 0;
    p->rearm_stamp = dw->config->rx_rearm_stamp != 0;
}


/*======================================================================*/
/* Writing a line                                                       */
/*======================================================================*/

/* A line written piece by piece with snprintf()'s contract for the
 * whole: at most @p len bytes, NUL included, and @p pos counting every
 * byte the line would have had. */
struct line {
    char   *buf;
    size_t  len;
    size_t  pos;
};

__attribute__((format(printf, 2, 0))) static void
line_vput(struct line *l, const char *fmt, va_list ap)
{
    char  *at   = l->pos < l->len ? l->buf + l->pos : NULL;
    size_t room = l->pos < l->len ? l->len - l->pos : 0;
    int    n    = vsnprintf(at, room, fmt, ap);

    if (n > 0)
        l->pos += (size_t)n;
}

__attribute__((format(printf, 2, 3))) static void
line_put(struct line *l, const char *fmt, ...)
{
    va_list ap;

    va_start(ap, fmt);
    line_vput(l, fmt, ap);
    va_end(ap);
}

/* One character, counted whether it fits or not; terminated. */
static void
line_char(struct line *l, char c)
{
    if (l->pos + 1 < l->len) {
        l->buf[l->pos]     = c;
        l->buf[l->pos + 1] = '\0';
    }
    l->pos++;
}

/* ` node= role= [end=] run=`: the origin, last on every line. */
static void
line_origin(struct line *l, const struct dw1000_probe_origin *origin)
{
    line_put(l, " node=%s role=" DW1000_PROBE_ROLE_FMT " run=%s",
             fmt_str(origin->node), DW1000_PROBE_ROLE_ARGS(origin->role),
             fmt_str(origin->run));
}

/* ` key=` and @p n microsecond values joined by `,`, `-` for none. */
static void
line_list(struct line *l, const char *key, const uint32_t *v, unsigned n)
{
    line_put(l, " %s=", key);
    if (n == 0)
        line_put(l, "-");
    for (unsigned i = 0; i < n; i++)
        line_put(l, "%s%" PRIu32, i ? "," : "", v[i]);
}


/*======================================================================*/
/* PARAMS                                                               */
/*======================================================================*/

static const char *
io_name(enum dw1000_probe_io io)
{
    switch (io) {
    case DW1000_PROBE_IO_NONE:  return "none";
    case DW1000_PROBE_IO_KEEP:  return "keep";
    case DW1000_PROBE_IO_REARM: return "rearm";
    }
    return "invalid";
}

/* The listen keys: the frame, the listen, the idle; `-` for none. */
static void
params_listen(struct line *l, const struct dw1000_probe_twr_params *t)
{
    const unsigned n = t->listen_frame != DW1000_PROBE_TWR_FRAME_NONE &&
                       t->listen_frame < DW1000_PROBE_TWR_FRAME__COUNT;

    line_put(l, " listen=%s", dw1000_probe_twr_frame_names[n != 0
             ? t->listen_frame : DW1000_PROBE_TWR_FRAME_NONE]);
    line_list(l, "listen_us", &t->listen.listen_us, n);
    line_list(l, "listen_idle_us", &t->listen.idle_us, n);
}

/* The settle rule's keys, `-` without the rule. */
static void
params_settle(struct line *l, bool settle,
              const struct dw1000_probe_settle_params *st)
{
    line_put(l, " settle=%d", settle ? 1 : 0);
    if (settle)
        line_put(l, " settle_window_s=%" PRIu32 " settle_windows=%u"
                 " settle_threshold_cdeg=%u settle_give_up_s=%" PRIu32,
                 st->window_s, (unsigned)st->windows,
                 (unsigned)st->threshold_cdeg, st->give_up_s);
    else
        line_put(l, " settle_window_s=- settle_windows=-"
                 " settle_threshold_cdeg=- settle_give_up_s=-");
}

/* The twr keys: @p init picks the initiator's set. */
static void
params_twr(struct line *l, const struct dw1000_probe_twr_params *t, bool init)
{
    line_put(l, " count=%ld", t->count);
    if (init)
        line_put(l, " warmup=%ld", t->warmup);
    line_put(l, " ss=%d cir=%d len=%u own_addr=0x%04x",
             t->ss ? 1 : 0, t->cir ? 1 : 0, (unsigned)t->len,
             (unsigned)t->own_addr);
    if (init) {
        line_put(l, " peer_addr=0x%04x gap_us=%" PRIu32,
                 (unsigned)t->peer_addr, t->gap_us);
        params_listen(l, t);
        line_put(l, " frame_timeout_us=%" PRIu32, t->frame_timeout_us);
    } else {
        line_put(l, " reply=%s reply_us=", dw1000_probe_reply_name(t->reply));
        if (t->reply == DW1000_PROBE_REPLY_IMMEDIATE)
            line_put(l, "-");
        else
            line_put(l, "%" PRIu32, t->reply_us);
        params_listen(l, t);
        line_put(l, " frame_timeout_us=%" PRIu32
                 " first_poll_timeout_us=%" PRIu32
                 " poll_timeout_us=%" PRIu32,
                 t->frame_timeout_us, t->first_poll_timeout_us,
                 t->poll_timeout_us);
    }
    line_put(l, " report_delay_us=%" PRIu32 " report_delay_cir_us=%" PRIu32,
             t->report_delay_us, t->report_delay_cir_us);
    if (init)
        params_settle(l, t->settle, &t->settle_params);
}

/* The role's own keys. */
static void
params_role(struct line *l, const struct dw1000_probe_params *p)
{
    const struct dw1000_probe_settle_params *st = &p->settle_params;
    const struct dw1000_probe_seq_params    *ro = &p->seq;

    switch (p->role) {
    case DW1000_PROBE_ROLE_TWR_INIT:
        params_twr(l, &p->twr, true);
        break;
    case DW1000_PROBE_ROLE_TWR_RESP:
        params_twr(l, &p->twr, false);
        break;
    case DW1000_PROBE_ROLE_TX:
        line_put(l, " count=%ld gap_us=%" PRIu32 " jitter_us=%" PRIu32
                 " len=%u interval_ms=%" PRIu32,
                 p->count, p->gap_us, p->jitter_us, (unsigned)p->len,
                 p->interval_ms);
        break;
    case DW1000_PROBE_ROLE_DSEND:
        line_put(l, " count=%ld gap_us=%" PRIu32 " lead_us=%" PRIu32
                 " io=%s cpu_busy_us=%" PRIu32 " cpu_period_us=%" PRIu32
                 " interval_ms=%" PRIu32,
                 p->count, p->gap_us, p->dsend.lead_us,
                 io_name(p->dsend.io), p->dsend.cpu_busy_us,
                 p->dsend.cpu_period_us, p->interval_ms);
        break;
    case DW1000_PROBE_ROLE_RX:
    case DW1000_PROBE_ROLE_TEMPERATURE:
        line_put(l, " seconds=%" PRIu32 " settle=%d interval_ms=%" PRIu32,
                 p->seconds, p->settle ? 1 : 0,
                 p->settle ? st->interval_ms : p->interval_ms);
        if (p->settle)
            line_put(l, " settle_window_s=%" PRIu32 " settle_windows=%u"
                     " settle_threshold_cdeg=%u settle_give_up_s=%" PRIu32,
                     st->window_s, (unsigned)st->windows,
                     (unsigned)st->threshold_cdeg, st->give_up_s);
        else
            line_put(l, " settle_window_s=- settle_windows=-"
                     " settle_threshold_cdeg=- settle_give_up_s=-");
        if (p->role == DW1000_PROBE_ROLE_TEMPERATURE) {
            if (p->rxoff != 0)
                line_put(l, " rxoff=%" PRIu32, p->rxoff);
            else
                line_put(l, " rxoff=-");
        }
        break;
    case DW1000_PROBE_ROLE_SEQ_RECEIVE:
        line_put(l, " seconds=%" PRIu32, p->seconds);
        break;
    case DW1000_PROBE_ROLE_SEQ_SEND: {
        const unsigned listens = ro->listen.listen_us != 0 ? 1u : 0u;
        char           force[24];

        line_put(l, " cycles=%" PRIu32 " first_us=%" PRIu32
                 " fired_us=%" PRIu32 " gap_us=%" PRIu32 " rxon=%d"
                 " idleoff=%d cancel=%d len=%u",
                 ro->cycles, ro->first_us, ro->fired_us, ro->gap_us,
                 ro->rxon ? 1 : 0, ro->idleoff ? 1 : 0, ro->cancel ? 1 : 0,
                 (unsigned)ro->len);
        line_list(l, "listen_us", &ro->listen.listen_us, listens);
        line_list(l, "listen_idle_us", &ro->listen.idle_us, listens);
        line_list(l, "dsweep_us",  ro->dsweep_us,  ro->dsweeps);
        line_list(l, "sweep_us",   ro->sweep_us,   ro->sweeps);
        line_list(l, "onsweep_us", ro->onsweep_us, ro->onsweeps);
        line_put(l, " force=%s", dw1000_probe_seq_force_format(force, sizeof(force),
                                               ro->force));
        break;
    }
    case DW1000_PROBE_ROLE_SPITIME:
        line_put(l, " side=%s count=%" PRIu32 " frame_wait_us=%" PRIu32
                 " event_wait_us=%" PRIu32,
                 p->spitime.events ? "events" : "calls",
                 p->spitime.count, p->spitime.frame_wait_us,
                 p->spitime.event_wait_us != 0
                 ? p->spitime.event_wait_us
                 : DW1000_PROBE_SPITIME_EVENT_WAIT_US);
        break;
    case DW1000_PROBE_ROLE_CHECK:
        line_put(l, " reads=%" PRIu32 " air=%d", p->check.reads,
                 p->check.air ? 1 : 0);
        break;
    case DW1000_PROBE_ROLE_RXCLEAR:
        break;
    case DW1000_PROBE_ROLE__COUNT:
        break;
    }
}

size_t
dw1000_probe_params_format(char *buf, size_t len,
                           const struct dw1000_probe_params *p,
                           const struct dw1000_probe_run *run,
                           const struct dw1000_probe_origin *origin)
{
    struct line l = { buf, len, 0 };
    const bool  known = run->params != NULL;
    const struct dw1000_probe_radio *r = &p->radio;

    if (len > 0)
        buf[0] = '\0';
    line_put(&l, "PARAMS");
    params_role(&l, p);
    /* check's last key is the application's. */
    if (p->role == DW1000_PROBE_ROLE_CHECK)
        line_put(&l, " force=%s", known ? (p->force ? "1" : "0") : "-");

    if (known) {
        line_put(&l, " channel=%u bitrate=%u prf=%u preamble=%u pac=%u"
                 " tx_code=%u rx_code=%u sfd=%s tx_antd=%u rx_antd=%u",
                 (unsigned)r->channel, (unsigned)r->bitrate_kbps,
                 (unsigned)r->prf_mhz, (unsigned)r->preamble,
                 (unsigned)r->pac, (unsigned)r->tx_code,
                 (unsigned)r->rx_code,
                 r->sfd_decawave ? "decawave" : "standard",
                 (unsigned)r->tx_antenna_delay,
                 (unsigned)r->rx_antenna_delay);
        if (p->power == DW1000_TX_POWER_AUTO)
            line_put(&l, " tx_power_req_db=auto");
        else
            line_put(&l, " tx_power_req_db=%u.%u",
                     ((p->power & 0x7fu) * 5u) / 10,
                     ((p->power & 0x7fu) * 5u) % 10);
    } else {
        line_put(&l, " channel=- bitrate=- prf=- preamble=- pac=-"
                 " tx_code=- rx_code=- sfd=- tx_antd=- rx_antd=-"
                 " tx_power_req_db=-");
    }
    line_put(&l, " dblbuff=%d rxauto=%d rearm_stamp=%d rt=%s",
             p->dblbuff ? 1 : 0, p->rxauto ? 1 : 0, p->rearm_stamp ? 1 : 0,
             known ? (p->rt ? "1" : "0") : "-");
    line_origin(&l, origin);
    return l.pos;
}

unsigned
dw1000_probe_cmd_parts(const struct dw1000_probe_run *run)
{
    const size_t n = run->cmd != NULL ? strlen(run->cmd) : 0;

    return n == 0 ? 1u
                  : (unsigned)((n + DW1000_PROBE_CMD_PART - 1) /
                               DW1000_PROBE_CMD_PART);
}

size_t
dw1000_probe_cmd_format(char *buf, size_t len,
                        const struct dw1000_probe_run *run, unsigned part,
                        const struct dw1000_probe_origin *origin)
{
    struct line    l     = { buf, len, 0 };
    const unsigned parts = dw1000_probe_cmd_parts(run);
    const size_t   n     = run->cmd != NULL ? strlen(run->cmd) : 0;

    if (len > 0)
        buf[0] = '\0';
    line_put(&l, "PARAMS cmd_part=%u/%u", part, parts);

    /* This part's octets, as a shell reads them back: between single
     * quotes, each quote in them closed, escaped and reopened. */
    if (n == 0 || part < 1 || part > parts) {
        line_put(&l, " cmd=-");
    } else {
        const size_t from = (size_t)(part - 1) * DW1000_PROBE_CMD_PART;
        const size_t to   = from + DW1000_PROBE_CMD_PART < n
                          ? from + DW1000_PROBE_CMD_PART : n;

        line_put(&l, " cmd='");
        for (size_t i = from; i < to; i++) {
            if (run->cmd[i] == '\'')
                line_put(&l, "'\\''");
            else
                line_char(&l, run->cmd[i]);
        }
        line_char(&l, '\'');
    }
    line_origin(&l, origin);
    return l.pos;
}


/*======================================================================*/
/* SETUP and PARAMS                                                     */
/*======================================================================*/

void
dw1000_probe_setup_emit(dw1000_t *dw, const struct dw1000_probe_params *p,
                        const char *node_name,
                        dw1000_probe_send_t send, bool cir, uint8_t frame_len)
{
    const struct dw1000_probe_run   *run    = dw1000_probe_run_get();
    const struct dw1000_probe_origin origin = {
        .node = node_name,
        .role = p->role,
        .run  = run->run,
    };
    /* One buffer for every line, each written before the next is made:
     * no RAM beyond the SETUP line's own. */
    char line[DW1000_PROBE_RECORD_MAX];

    dw1000_probe_radio_format(line, sizeof(line), dw, send, cir, frame_len,
                              &run->id, &origin);
    _dw1000_probe_emit_reset();
    dw1000_emit(line);
    dw1000_probe_params_format(line, sizeof(line), p, run, &origin);
    dw1000_emit(line);
    for (unsigned i = 1; i <= dw1000_probe_cmd_parts(run); i++) {
        dw1000_probe_cmd_format(line, sizeof(line), run, i, &origin);
        dw1000_emit(line);
    }
}


/*======================================================================*/
/* END                                                                  */
/*======================================================================*/

void
_dw1000_probe_end_emit(void (*emit_line)(const char *line),
                       const struct dw1000_probe_origin *origin,
                       const char *fmt, ...)
{
    char        buf[DW1000_PROBE_RECORD_MAX];
    struct line l = { buf, sizeof(buf), 0 };
    va_list     ap;

    buf[0] = '\0';
    line_put(&l, "END ");
    va_start(ap, fmt);
    line_vput(&l, fmt, ap);
    va_end(ap);
    line_origin(&l, origin);
    emit_line(buf);
}
