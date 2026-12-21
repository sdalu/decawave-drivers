/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The seq role: a sender's cycle of frames, each after its own radio
 * history, and a receiver that timestamps them. See <dw1000/probe/seq.h>
 * for the contract and probe/DESIGN.md, "The seq role", for the cycle.
 *
 * The sender drives the transmitter by hand and waits for each frame's
 * completion before the next, so that no frame is written while another
 * is on the air (Errata TX-2). Every wait is on the capture's latch and
 * runs the capture's event pass (capture.h), as the other roles' do;
 * the completion is the tx_done count moving.
 */

#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <dw1000/dw1000.h>
#include <dw1000/dw1000_version.h>
#include <dw1000/probe/osal.h>
#include <dw1000/probe/radio.h>
#include <dw1000/probe/record.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/seq.h>

#include "capture.h"
#include "fmt.h"
#include "run_impl.h"


/*======================================================================*/
/* Parameters                                                           */
/*======================================================================*/

#define ROS_CLOCK_MASK ((1ull << DW1000_TIME_CLOCK_BITS) - 1)

/* How long the receiver's loop waits on the latch with nothing coming:
 * a pass on the timeout covers an interrupt edge that was missed. */
#define ROS_TICK_US    50000u

/* The kinds a frame of the role's carries. */
static const char ros_kinds[] = "IDXYWVCL";

const char *const dw1000_probe_seq_force_words[] = {
    "sys", "rx", "pll", "ldo", NULL
};

#if DW1000_WITH_TEST_FORCE
/* The probe's bits are the driver's, passed through as they are. */
_Static_assert(DW1000_PROBE_SEQ_FORCE_SYS == DW1000_TEST_FORCE_SYS &&
               DW1000_PROBE_SEQ_FORCE_RX  == DW1000_TEST_FORCE_RX  &&
               DW1000_PROBE_SEQ_FORCE_PLL == DW1000_TEST_FORCE_PLL &&
               DW1000_PROBE_SEQ_FORCE_LDO == DW1000_TEST_FORCE_LDO,
               "the forced blocks' bits differ from the driver's");
#endif

static bool
ros_in_range(uint32_t us)
{
    return us >= 1 && us <= DW1000_PROBE_SEQ_LEAD_MAX_US;
}

uint32_t
dw1000_probe_seq_cycle_frames(const struct dw1000_probe_seq_params *p)
{
    /* I D I X I D I, the closing I, then each optional event and the I
     * after it: as ros_cycle() sends them. */
    return 8u + (p->idleoff ? 4u : 0u) + (p->cancel ? 2u : 0u) +
           (p->listen.listen_us != 0 ? 2u : 0u) +
           2u * ((uint32_t)p->dsweeps + p->sweeps + p->onsweeps);
}

uint32_t
dw1000_probe_seq_cycles_max(const struct dw1000_probe_seq_params *p)
{
    /* The frame numbers, one a frame, stay inside 32 bits. */
    return UINT32_MAX / dw1000_probe_seq_cycle_frames(p);
}

bool
dw1000_probe_seq_params_valid(const struct dw1000_probe_seq_params *p,
                              const char **why)
{
    const char *w = NULL;

    if (p->cycles == 0)
        w = "at least one cycle";
    else if (!ros_in_range(p->first_us) || !ros_in_range(p->fired_us))
        w = "each lead from 1 us to 40 ms";
    else if (p->fired_us < DW1000_PROBE_SEQ_CANCEL_US ||
             p->fired_us >= p->first_us)
        w = "the short lead from 1 ms (X's margin) and below the long one";
    else if (!ros_in_range(p->gap_us))
        w = "a gap from 1 us to 40 ms";
    else if (p->len != 0 &&
             (p->len < DW1000_PROBE_LEN_MIN || p->len > DW1000_PROBE_LEN_MAX))
        w = "a frame length of 14 to 127 octets";
    else if (p->listen.listen_us == 0 && p->listen.idle_us != 0)
        w = "an idle after a listen needs the listen";
    else if (p->listen.listen_us > DW1000_PROBE_SEQ_LEAD_MAX_US ||
             p->listen.idle_us > DW1000_PROBE_SEQ_LEAD_MAX_US)
        w = "a listen from 1 us to 40 ms, its idle from 0 us to 40 ms";
    else if (p->sweeps > DW1000_PROBE_SEQ_SWEEP_MAX ||
             p->onsweeps > DW1000_PROBE_SEQ_SWEEP_MAX ||
             p->dsweeps > DW1000_PROBE_SEQ_SWEEP_MAX)
        w = "too many sweep values";
    for (unsigned i = 0; w == NULL && i < p->sweeps; i++)
        if (!ros_in_range(p->sweep_us[i]))
            w = "each sweep value from 1 us to 40 ms";
    for (unsigned i = 0; w == NULL && i < p->onsweeps; i++)
        if (!ros_in_range(p->onsweep_us[i]))
            w = "each on time from 1 us to 40 ms";
    for (unsigned i = 0; w == NULL && i < p->dsweeps; i++)
        if (!ros_in_range(p->dsweep_us[i]))
            w = "each D lead from 1 us to 40 ms";
    if (w == NULL &&
        p->cycles > dw1000_probe_seq_cycles_max(p))
        w = "too many cycles: the frame numbers would wrap";
    if (w == NULL && (p->force & ~DW1000_PROBE_SEQ_FORCE_ALL) != 0)
        w = "forced blocks among sys, rx, pll and ldo";
#if !DW1000_WITH_TEST_FORCE
    if (w == NULL && p->force != 0)
        w = "--force needs the driver's forced blocks "
            "(DW1000_WITH_TEST_FORCE)";
#endif

    if (why != NULL)
        *why = w;
    return w == NULL;
}

size_t
dw1000_probe_seq_parse_ms(const char *s, uint32_t *out, size_t max)
{
    size_t n = 0;

    if (s == NULL || *s == '\0')
        return 0;
    for (;;) {
        uint64_t ms = 0;
        uint32_t frac = 0;
        unsigned digits = 0, decimals = 0;

        for (; *s >= '0' && *s <= '9'; s++, digits++) {
            ms = ms * 10 + (uint64_t)(*s - '0');
            /* Past the most already: the bound below refuses it, and
             * the product stays far inside 64 bits. */
            if (ms > DW1000_PROBE_SEQ_LEAD_MAX_US)
                return 0;
        }
        if (*s == '.') {
            for (s++; *s >= '0' && *s <= '9'; s++, decimals++) {
                if (decimals == 3)
                    return 0;
                frac = frac * 10 + (uint32_t)(*s - '0');
            }
            if (decimals == 0)
                return 0;
        }
        if (digits == 0)
            return 0;
        for (; decimals < 3; decimals++)
            frac *= 10;

        const uint64_t us = ms * 1000 + frac;
        if (us < 1 || us > DW1000_PROBE_SEQ_LEAD_MAX_US || n == max)
            return 0;
        out[n++] = (uint32_t)us;

        if (*s == '\0')
            return n;
        if (*s != ',')
            return 0;
        s++;
    }
}


/*======================================================================*/
/* The lines                                                            */
/*======================================================================*/

static void
put_u32le(uint8_t *p, uint32_t v)
{
    for (int i = 0; i < 4; i++)
        p[i] = (uint8_t)(v >> (8 * i));
}

static uint32_t
get_u32le(const uint8_t *p)
{
    return (uint32_t)p[0]         | ((uint32_t)p[1] <<  8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* A list of microseconds as the banner prints it: `100,250`, or `-`. */
static const char *
ros_list(char *buf, size_t len, const uint32_t *v, unsigned n)
{
    size_t used = 0;

    buf[0] = '\0';
    for (unsigned i = 0; i < n && used < len; i++)
        used += (size_t)snprintf(buf + used, len - used, "%s%" PRIu32,
                                 i ? "," : "", v[i]);
    return fmt_str(buf);
}

const char *
dw1000_probe_seq_force_format(char *buf, size_t len, uint8_t force)
{
    size_t n = 0;

    buf[0] = '\0';
    for (unsigned i = 0; dw1000_probe_seq_force_words[i] != NULL; i++)
        if ((force & (1u << i)) && n < len)
            n += (size_t)snprintf(buf + n, len - n, "%s%s", n ? "," : "",
                                  dw1000_probe_seq_force_words[i]);
    return n != 0 ? buf : "-";
}

/* PMSC_CTRL0's octet 0 and RF_CONF as read back, `-` for both when no
 * block is forced. */
static const char *
ros_force_regs(char *buf, size_t len, dw1000_t *dw, uint8_t force)
{
#if DW1000_WITH_TEST_FORCE
    if (force != 0) {
        uint8_t  pm;
        uint32_t rf;

        dw1000_test_force_read(dw, &pm, &rf);
        snprintf(buf, len, "pmsc_ctrl0=0x%02x rf_conf=0x%08" PRIx32, pm, rf);
        return buf;
    }
#else
    (void)dw;
    (void)force;
#endif
    snprintf(buf, len, "pmsc_ctrl0=- rf_conf=-");
    return buf;
}

/* The driver's version, the application's identity and the firmware's
 * commit: which code produced the run, on every platform. */
static void
ros_banner(const struct dw1000_probe_seq_params *p, bool send,
           uint32_t seconds, const char *regs,
           const struct dw1000_probe_origin *o,
           void (*emit_line)(const char *line))
{
    char line[DW1000_PROBE_RECORD_MAX];
    char sweep[96], onsweep[96], dsweep[96], listen[16], idle[16];
    char force[24];

    if (send)
        snprintf(line, sizeof(line),
                 "SEQ cycles=%" PRIu32 " first_us=%" PRIu32
                 " fired_us=%" PRIu32 " gap_us=%" PRIu32 " rxon=%d"
                 " idleoff=%d cancel=%d len=%u listen_us=%s"
                 " listen_idle_us=%s"
                 " dsweep_us=%s sweep_us=%s onsweep_us=%s force=%s %s"
                 " driver=%s app=%s"
                 " firmware=%s node=%s role=" DW1000_PROBE_ROLE_FMT " run=%s",
                 p->cycles, p->first_us, p->fired_us, p->gap_us,
                 p->rxon ? 1 : 0, p->idleoff ? 1 : 0, p->cancel ? 1 : 0,
                 (unsigned)p->len,
                 ros_list(listen, sizeof(listen), &p->listen.listen_us,
                          p->listen.listen_us != 0),
                 ros_list(idle, sizeof(idle), &p->listen.idle_us,
                          p->listen.listen_us != 0),
                 ros_list(dsweep, sizeof(dsweep), p->dsweep_us, p->dsweeps),
                 ros_list(sweep, sizeof(sweep), p->sweep_us, p->sweeps),
                 ros_list(onsweep, sizeof(onsweep), p->onsweep_us,
                          p->onsweeps),
                 dw1000_probe_seq_force_format(force, sizeof(force), p->force), regs,
                 DW1000_VERSION_FULL, fmt_str(p->app), fmt_str(p->firmware),
                 fmt_str(o->node), DW1000_PROBE_ROLE_ARGS(o->role),
                 fmt_str(o->run));
    else
        snprintf(line, sizeof(line),
                 "SEQ seconds=%" PRIu32 " driver=%s app=%s"
                 " firmware=%s node=%s role=" DW1000_PROBE_ROLE_FMT " run=%s",
                 seconds, DW1000_VERSION_FULL, fmt_str(p->app),
                 fmt_str(p->firmware), fmt_str(o->node),
                 DW1000_PROBE_ROLE_ARGS(o->role), fmt_str(o->run));
    emit_line(line);
}


/*======================================================================*/
/* The sender                                                           */
/*======================================================================*/

struct sender {
    dw1000_t                             *dw;
    const struct dw1000_probe_seq_params *p;
    struct dw1000_probe_origin            origin;
    void                                (*emit_line)(const char *line);
    struct dw1000_probe_seq_send_result  *r;
    uint32_t                              seq;    /* the last frame's */
    uint32_t                              cycle;
    uint8_t                               index;  /* the next frame's */
};

/* One frame's start, as its line reports it. */
struct attempt {
    char     kind;
    uint32_t lead_us;   /* the lead the frame carries, as logged     */
    uint32_t wait_us;   /* from the start to its instant, 0 at once  */
    int      rc;        /* dw1000_tx_start()'s                       */
    bool     armed;     /* a delayed start: dx is its instant        */
    bool     cancelled; /* C: taken back on purpose, nothing to wait */
    bool     aired;     /* X, C: out at the first instant, before its
                           TRXOFF: not re-armed                      */
    uint64_t dx;
    bool     has_off;   /* the receiver turned off for this frame   */
    dw1000_time_t t_off; /* ... at this host time                   */
    bool     has_end;   /* the off time ends at t_end, not at the
                           start returning                           */
    dw1000_time_t t_end;
    int64_t  on_us;     /* V: the on time the host measured; -1
                           otherwise                                 */
};

static void
ros_sleep(struct sender *s, uint32_t us)
{
    _dw1000_probe_events_sleep(s->dw, dw1000_now() + us);
}

/* rxon: the receiver off before the next frame is written, and the
 * host time of it noted for the frame's off time. */
static void
ros_rx_off(struct sender *s, struct attempt *a)
{
    if (!s->p->rxon)
        return;
    dw1000_txrx_off(s->dw);
    a->has_off = true;
    a->t_off   = dw1000_now();
}

/* The next frame, numbered, padded to the run's length and written
 * with its frame control. */
static void
ros_load(struct sender *s, char kind, uint32_t lead_us)
{
    uint8_t      f[DW1000_PROBE_LEN_MAX - DW1000_CRC_LENGTH] = { 0 };
    const size_t padded = s->p->len > DW1000_CRC_LENGTH
                        ? (size_t)s->p->len - DW1000_CRC_LENGTH : 0;
    const size_t n = padded > DW1000_PROBE_SEQ_FRAME_LEN &&
                     padded <= sizeof(f)
                   ? padded : DW1000_PROBE_SEQ_FRAME_LEN;

    s->seq++;
    f[0] = 'a'; f[1] = 'd'; f[2] = 'v';
    f[3] = (uint8_t)kind;
    put_u32le(&f[4], s->seq);
    put_u32le(&f[8], s->cycle);
    f[12] = s->index;
    put_u32le(&f[13], lead_us);
    dw1000_tx_write_frame_data(s->dw, f, n, 0);
    (void)dw1000_tx_fctrl(s->dw, n + DW1000_CRC_LENGTH, 0,
                          DW1000_TX_IMMEDIATE);
}

/* A delayed start @p lead_us after a SYS_TIME read: the rc of the start,
 * @p dx the instant programmed. */
static int
ros_arm(struct sender *s, uint32_t lead_us, uint64_t *dx)
{
    *dx = (dw1000_get_system_time(s->dw) +
           DW1000_USEC_TO_CLOCK((uint64_t)lead_us)) & ROS_CLOCK_MASK;
    dw1000_txrx_set_time(s->dw, *dx);
    return dw1000_tx_start(s->dw, DW1000_TX_DELAYED_START);
}

static const char *
ros_u64(char *buf, size_t len, bool has, uint64_t v)
{
    if (!has)
        return "-";
    snprintf(buf, len, "%" PRIu64, v);
    return buf;
}

static const char *
ros_i64(char *buf, size_t len, int64_t v)
{
    return ros_u64(buf, len, v >= 0, (uint64_t)v);
}

/* After a start: its completion waited for, its TX_STAMP read, the
 * receiver back on under rxon, its line emitted, then the gap. A start
 * with no completion within its lead and DW1000_PROBE_SEQ_DONE_US is
 * taken back by TRXOFF, so that the next frame is not refused as busy
 * behind it. @p done_before is the completion count before the start. */
static void
ros_finish(struct sender *s, const struct attempt *a, uint32_t done_before)
{
    dw1000_t   *dw = s->dw;
    const char *status;
    uint64_t    ts = 0;
    bool        has_ts = false;
    char        line[DW1000_PROBE_RECORD_MAX];
    char        b_tx[24], b_dx[24], b_off[24], b_on[24];

    /* The receiver's off time before the frame: from its TRXOFF to the
     * start returning (C, an aired X: to the TRXOFF that took it back),
     * and the wait to its instant of a delayed frame the chip took. */
    const dw1000_time_t end = a->has_end ? a->t_end : dw1000_now();
    const uint32_t wait = (a->rc == 0 && !a->aired) ? a->wait_us : 0;
    const int64_t off_us = a->has_off
        ? (int64_t)(end - a->t_off) + wait : -1;

    if (a->aired) {
        /* Out at its first instant: its TX_STAMP is that send's. */
        ts     = dw1000_tx_get_rmarker_time(dw);
        has_ts = true;
        status = "aired";
        s->r->aired++;
    } else if (a->rc == 0 && a->cancelled) {
        status = "cancelled";
        s->r->cancelled++;
    } else if (a->rc == 0) {
        const dw1000_time_t deadline =
            dw1000_now() + a->wait_us + DW1000_PROBE_SEQ_DONE_US;

        while (_dw1000_probe_tx_count() == done_before &&
               dw1000_now() < deadline)
            _dw1000_probe_events_wait(dw, deadline);
        if (_dw1000_probe_tx_count() != done_before) {
            ts     = dw1000_tx_get_rmarker_time(dw);
            has_ts = true;
            status = "ok";
            s->r->sent++;
        } else {
            status = "lost";
            s->r->lost++;
            dw1000_txrx_off(dw);
        }
    } else if (a->rc == DW1000_TX_ERR_TOO_LATE) {
        status = "late";
        s->r->late++;
    } else {
        status = a->rc == DW1000_TX_ERR_BUSY ? "busy" : "refused";
        s->r->refused++;
    }
    s->r->frames++;
    /* Whatever became of the frame: the next one's TRXOFF then starts
     * its off time from a receiver that was on. */
    if (s->p->rxon)
        (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);

    snprintf(line, sizeof(line),
             "SEQTX kind=%c seq=%" PRIu32 " cycle=%" PRIu32 " index=%u"
             " lead_us=%" PRIu32 " tx=%s dx=%s off_us=%s on_us=%s status=%s"
             " node=%s role=" DW1000_PROBE_ROLE_FMT " run=%s",
             a->kind, s->seq, s->cycle, (unsigned)s->index, a->lead_us,
             ros_u64(b_tx, sizeof(b_tx), has_ts, ts),
             ros_u64(b_dx, sizeof(b_dx), a->armed, a->dx),
             ros_i64(b_off, sizeof(b_off), off_us),
             ros_i64(b_on, sizeof(b_on), a->on_us),
             status, fmt_str(s->origin.node),
             DW1000_PROBE_ROLE_ARGS(s->origin.role), fmt_str(s->origin.run));
    s->emit_line(line);
    s->index++;

    ros_sleep(s, s->p->gap_us);
}

static struct attempt
ros_attempt(char kind, uint32_t lead_us)
{
    return (struct attempt){ .kind = kind, .lead_us = lead_us,
                             .on_us = -1 };
}

/* I: at once. */
static void
ros_immediate(struct sender *s)
{
    struct attempt a = ros_attempt('I', 0);

    ros_rx_off(s, &a);
    ros_load(s, a.kind, 0);
    const uint32_t before = _dw1000_probe_tx_count();
    a.rc = dw1000_tx_start(s->dw, DW1000_TX_IMMEDIATE);
    ros_finish(s, &a, before);
}

/* D: a delayed send @p lead_us ahead. */
static void
ros_delayed(struct sender *s, uint32_t lead_us)
{
    struct attempt a = ros_attempt('D', lead_us);

    ros_rx_off(s, &a);
    ros_load(s, a.kind, lead_us);
    const uint32_t before = _dw1000_probe_tx_count();
    a.wait_us = lead_us;
    a.armed   = true;
    a.rc      = ros_arm(s, lead_us, &a.dx);
    ros_finish(s, &a, before);
}

/* The send armed at the long lead, taken back the short lead short of
 * its instant, counted from the host time before SYS_TIME was read, so
 * no host delay after the arm eats the margin. The transceiver is idled
 * keeping its events and a pass taken before they are dropped: a send
 * that went out at the instant all the same is counted, and says so.
 * True when it went out. */
static bool
ros_take_back(struct sender *s, struct attempt *a, uint64_t *dx)
{
    const struct dw1000_probe_seq_params *p = s->p;
    const uint32_t      before = _dw1000_probe_tx_count();
    const dw1000_time_t t_arm  = dw1000_now();

    a->rc = ros_arm(s, p->first_us, dx);
    if (a->rc != 0) {
        /* Refused: nothing to take back, the off time ends here. */
        a->has_end = true;
        a->t_end   = dw1000_now();
        return false;
    }
    _dw1000_probe_events_sleep(s->dw, t_arm + (p->first_us - p->fired_us));
    dw1000_txrx_idle(s->dw);
    a->has_end = true;
    a->t_end   = dw1000_now();
    _dw1000_probe_events_pass(s->dw);
    dw1000_txrx_off(s->dw);
    a->aired = _dw1000_probe_tx_count() != before;
    return a->aired;
}

/* X: armed at the long lead, taken back by TRXOFF the short lead short
 * of it whatever rxon says, re-armed at the short lead: off for the long
 * lead in all. */
static void
ros_rearmed(struct sender *s)
{
    const struct dw1000_probe_seq_params *p = s->p;
    struct attempt a = ros_attempt('X', p->fired_us);
    uint64_t first_dx;

    ros_rx_off(s, &a);
    ros_load(s, a.kind, p->fired_us);
    const bool aired = ros_take_back(s, &a, &first_dx);
    const uint32_t before = _dw1000_probe_tx_count();
    if (aired) {
        /* Out at the long lead: its line says so. */
        a.lead_us = p->first_us;
        a.dx      = first_dx;
        a.armed   = true;
    } else if (a.rc == 0) {
        /* Re-armed: the off time runs on to the second start. */
        a.has_end = false;
        a.wait_us = p->fired_us;
        a.armed   = true;
        a.rc      = ros_arm(s, p->fired_us, &a.dx);
    }
    ros_finish(s, &a, before);
}

/* Y: idle for the long lead less the short one, then a delayed send at
 * the short lead: off for the long lead in all, as X. */
static void
ros_idle_delayed(struct sender *s)
{
    const struct dw1000_probe_seq_params *p = s->p;
    struct attempt a = ros_attempt('Y', p->fired_us);

    ros_rx_off(s, &a);
    ros_load(s, a.kind, p->fired_us);
    ros_sleep(s, p->first_us - p->fired_us);
    const uint32_t before = _dw1000_probe_tx_count();
    a.wait_us = p->fired_us;
    a.armed   = true;
    a.rc      = ros_arm(s, p->fired_us, &a.dx);
    ros_finish(s, &a, before);
}

/* C: armed at the long lead and taken back by TRXOFF the short lead
 * short of it, as X, and not re-armed: nothing goes on the air. Its off
 * time ends at the TRXOFF; the pair around it says whether the counter
 * advances with the receiver off alone, with no send. */
static void
ros_cancelled(struct sender *s)
{
    const struct dw1000_probe_seq_params *p = s->p;
    struct attempt a = ros_attempt('C', p->first_us);

    ros_rx_off(s, &a);
    ros_load(s, a.kind, p->first_us);
    (void)ros_take_back(s, &a, &a.dx);
    a.armed     = true;
    a.cancelled = true;
    ros_finish(s, &a, _dw1000_probe_tx_count());
}

/* W: idle for @p idle_us, then at once. */
static void
ros_idle_immediate(struct sender *s, uint32_t idle_us)
{
    struct attempt a = ros_attempt('W', idle_us);

    ros_rx_off(s, &a);
    ros_load(s, a.kind, idle_us);
    ros_sleep(s, idle_us);
    const uint32_t before = _dw1000_probe_tx_count();
    a.rc = dw1000_tx_start(s->dw, DW1000_TX_IMMEDIATE);
    ros_finish(s, &a, before);
}

/* V: idle for the long lead, the receiver on for @p on_us whatever rxon
 * says, then off and at once. */
static void
ros_on_immediate(struct sender *s, uint32_t on_us)
{
    struct attempt a = ros_attempt('V', on_us);

    ros_rx_off(s, &a);
    ros_load(s, a.kind, on_us);
    ros_sleep(s, s->p->first_us);
    (void)dw1000_rx_start(s->dw, DW1000_RX_IMMEDIATE);
    const dw1000_time_t t_on = dw1000_now();
    ros_sleep(s, on_us);
    dw1000_txrx_off(s->dw);
    a.has_off = true;
    a.t_off   = dw1000_now();
    a.on_us   = (int64_t)(a.t_off - t_on);
    const uint32_t before = _dw1000_probe_tx_count();
    a.rc = dw1000_tx_start(s->dw, DW1000_TX_IMMEDIATE);
    ros_finish(s, &a, before);
}

/* L: the receiver on for the listen whatever rxon says, then off and
 * the radio idle for the idle time, then the frame written and sent at
 * once: the history of a frame sent after a reception, the twr role's
 * --listen. Its on time is the listen the host measured, its off time
 * from the TRXOFF to the start returning, the frame's writing included,
 * as a twr frame's. */
static void
ros_listened(struct sender *s)
{
    const struct dw1000_probe_listen *l = &s->p->listen;
    struct attempt a = ros_attempt('L', l->listen_us);

    ros_rx_off(s, &a);
    (void)dw1000_rx_start(s->dw, DW1000_RX_IMMEDIATE);
    const dw1000_time_t t_on = dw1000_now();
    ros_sleep(s, l->listen_us);
    dw1000_txrx_off(s->dw);
    a.has_off = true;
    a.t_off   = dw1000_now();
    a.on_us   = (int64_t)(a.t_off - t_on);
    if (l->idle_us != 0)
        ros_sleep(s, l->idle_us);
    ros_load(s, a.kind, l->listen_us);
    const uint32_t before = _dw1000_probe_tx_count();
    a.rc = dw1000_tx_start(s->dw, DW1000_TX_IMMEDIATE);
    ros_finish(s, &a, before);
}

/* The die once per cycle, before its first frame: the chip IDLE, a
 * millisecond after the receiver stopped (under rxon the read takes it
 * down and starts it again), then one gap, so that the cycle's first
 * frame follows a receiver as long on as every other's. A read refused
 * (a send still pending) is no line. */
static void
ros_temp(struct sender *s, dw1000_time_t start)
{
    char                    line[DW1000_PROBE_RECORD_MAX];
    struct dw1000_probe_die die;

    if (_dw1000_probe_die_read(s->dw, DW1000_PROBE_DIE_DOWN_UNKNOWN,
                               s->p->rxon, &die)) {
        dw1000_probe_temp_format(line, sizeof(line),
                                 (uint32_t)((dw1000_now() - start) /
                                            100000u),
                                 die.temp, die.vbat, &s->origin);
        s->emit_line(line);
    }
    ros_sleep(s, s->p->gap_us);
}

static void
ros_cycle(struct sender *s)
{
    const struct dw1000_probe_seq_params *p = s->p;

    ros_immediate(s);
    ros_delayed(s, p->fired_us);
    ros_immediate(s);
    ros_rearmed(s);
    ros_immediate(s);
    ros_delayed(s, p->first_us);
    ros_immediate(s);
    if (p->idleoff) {
        ros_idle_delayed(s);
        ros_immediate(s);
        ros_idle_immediate(s, p->first_us);
        ros_immediate(s);
    }
    if (p->cancel) {
        ros_cancelled(s);
        ros_immediate(s);
    }
    if (p->listen.listen_us != 0) {
        ros_listened(s);
        ros_immediate(s);
    }
    for (unsigned i = 0; i < p->dsweeps; i++) {
        ros_delayed(s, p->dsweep_us[i]);
        ros_immediate(s);
    }
    for (unsigned i = 0; i < p->sweeps; i++) {
        ros_idle_immediate(s, p->sweep_us[i]);
        ros_immediate(s);
    }
    for (unsigned i = 0; i < p->onsweeps; i++) {
        ros_on_immediate(s, p->onsweep_us[i]);
        ros_immediate(s);
    }
    /* With the next cycle's first, a pair with nothing between. */
    ros_immediate(s);
}

struct dw1000_probe_seq_send_result
dw1000_probe_seq_send_run(dw1000_t *dw,
                          const struct dw1000_probe_seq_params *p,
                          const char *node_name,
                          void (*emit_line)(const char *line))
{
    struct dw1000_probe_seq_send_result result = { 0 };
    struct sender s = {
        .dw        = dw,
        .p         = p,
        .origin    = { .node = node_name, .role = DW1000_PROBE_ROLE_SEQ_SEND,
                       .run = _dw1000_probe_run_id() },
        .emit_line = emit_line,
        .r         = &result,
    };

    /* Refused before the SETUP line: a refused run emits nothing. A lead
     * within the preamble airtime is one the chip refuses every time. */
    const uint64_t air = dw1000_tx_get_preamble_airtime(dw);
    if (!dw1000_probe_seq_params_valid(p, NULL))
        result.refusal = DW1000_PROBE_SEQ_REFUSED_PARAMS;
    else if (DW1000_USEC_TO_CLOCK((uint64_t)p->fired_us) <= air ||
             DW1000_USEC_TO_CLOCK((uint64_t)p->first_us) <= air)
        result.refusal = DW1000_PROBE_SEQ_REFUSED_LEAD;
    for (unsigned i = 0;
         result.refusal == DW1000_PROBE_SEQ_REFUSED_NONE && i < p->dsweeps;
         i++)
        if (DW1000_USEC_TO_CLOCK((uint64_t)p->dsweep_us[i]) <= air)
            result.refusal = DW1000_PROBE_SEQ_REFUSED_LEAD;
#if DW1000_WITH_TEST_FORCE
    /* Forced from IDLE, before SETUP: a refusal still emits nothing. */
    if (result.refusal == DW1000_PROBE_SEQ_REFUSED_NONE && p->force != 0) {
        dw1000_txrx_off(dw);
        if (!dw1000_test_force(dw, p->force))
            result.refusal = DW1000_PROBE_SEQ_REFUSED_FORCE;
    }
#endif
    if (result.refusal != DW1000_PROBE_SEQ_REFUSED_NONE) {
        result.failed = true;
        return result;
    }

    struct dw1000_probe_params ran;
    char regs[48];

    _dw1000_probe_params_for(&ran, dw, DW1000_PROBE_ROLE_SEQ_SEND);
    ran.seq = *p;
    dw1000_probe_setup_emit(dw, &ran, node_name,
                            DW1000_PROBE_SEND_DELAYED, false, p->len);
    ros_banner(p, true, 0, ros_force_regs(regs, sizeof(regs), dw, p->force),
               &s.origin, emit_line);
    _dw1000_probe_events_start(dw);

    /* From IDLE; a receiver started by rxon, V or L listens with no
     * chip-side timeout, until the next frame turns it off. */
    dw1000_txrx_off(dw);
    dw1000_rx_set_timeout(dw, 0);

    const dw1000_time_t start = dw1000_now();
    for (s.cycle = 0; s.cycle < p->cycles; s.cycle++) {
        s.index = 0;
        ros_temp(&s, start);
        ros_cycle(&s);
    }

    dw1000_txrx_off(dw);
    _dw1000_probe_end_emit(emit_line, &s.origin,
                           "frames=%" PRIu32 " sent=%" PRIu32 " late=%" PRIu32
                           " refused=%" PRIu32 " lost=%" PRIu32
                           " cancelled=%" PRIu32 " aired=%" PRIu32 " %s",
                           result.frames, result.sent, result.late,
                           result.refused, result.lost, result.cancelled,
                           result.aired,
                           ros_force_regs(regs, sizeof(regs), dw, p->force));
#if DW1000_WITH_TEST_FORCE
    /* Given back from IDLE, which cannot be refused. */
    if (p->force != 0)
        (void)dw1000_test_force(dw, 0);
#endif
    return result;
}


/*======================================================================*/
/* The receiver                                                         */
/*======================================================================*/

struct receiver {
    struct dw1000_probe_origin              origin;
    void                                  (*emit_line)(const char *line);
    struct dw1000_probe_seq_receive_result *r;
    uint32_t                                seen;  /* frames examined */
};

/* A frame of the role's: its line emitted, true; anything else false. */
static bool
ros_frame_line(const struct receiver *v, const struct rx_capture *c)
{
    const uint8_t *f = c->data;
    char line[DW1000_PROBE_RECORD_MAX];
    char b_ci[16];

    if (c->length < DW1000_PROBE_SEQ_FRAME_LEN + DW1000_CRC_LENGTH ||
        memcmp(f, "adv", 3) != 0 || f[3] == '\0' ||
        strchr(ros_kinds, f[3]) == NULL)
        return false;

    /* An integrator the driver reports lost reads 0, which would pass
     * for no offset; its drift is NAN then (double buffered: under
     * RXAUTR, or a frame reported with both buffers held). */
    if (isnan(c->carrier_drift))
        snprintf(b_ci, sizeof(b_ci), "-");
    else
        snprintf(b_ci, sizeof(b_ci), "%" PRId32, c->carrier_integrator);

    /* The timing tracking raw, as the TWR line's init_rxtofs and
     * init_rxttcki: RXTOFS sign-extended by the driver, positive when
     * the receiver's clock runs fast, and RXTTCKI, 0 when the chip
     * has none to report. */
    snprintf(line, sizeof(line),
             "SEQRX kind=%c seq=%" PRIu32 " cycle=%" PRIu32 " index=%u"
             " lead_us=%" PRIu32 " rx=%" PRIu64 " carint=%s rxtofs=%" PRId32
             " rxttcki=%" PRIu32 " node=%s"
             " role=" DW1000_PROBE_ROLE_FMT " run=%s",
             (char)f[3], get_u32le(&f[4]), get_u32le(&f[8]), (unsigned)f[12],
             get_u32le(&f[13]), (uint64_t)(c->rx_time & ROS_CLOCK_MASK), b_ci,
             c->ttck_offset, c->ttck_interval,
             fmt_str(v->origin.node), DW1000_PROBE_ROLE_ARGS(v->origin.role),
             fmt_str(v->origin.run));
    v->emit_line(line);
    return true;
}

/* Every frame captured since the last look: one line each of the
 * role's, the others counted. True when any came. */
static bool
ros_take(struct receiver *v)
{
    const uint32_t upto = _dw1000_probe_rx_count();
    const uint32_t lost = _dw1000_probe_rx_overrun(v->seen);
    bool           came = v->seen != upto;

    v->r->overrun += lost;
    for (v->seen += lost; v->seen != upto; v->seen++) {
        struct rx_capture c;

        _dw1000_probe_rx_frame_at(v->seen, &c);
        if (ros_frame_line(v, &c))
            v->r->received++;
        else
            v->r->foreign++;
    }
    return came;
}

/* The receiver's END line: its counts, the rejections by reason, and
 * whether its receiver failed to start. */
static void
ros_receive_end(const struct receiver *v,
                const struct dw1000_probe_seq_receive_result *r)
{
    const uint32_t *by = r->rejected_by;

    _dw1000_probe_end_emit(v->emit_line, &v->origin,
                           "failed=%d elapsed_s=%" PRIu32 ".%" PRIu32
                           " received=%" PRIu32 " foreign=%" PRIu32
                           " rejected=%" PRIu32 " rej_sfdto=%" PRIu32
                           " rej_phe=%" PRIu32 " rej_rfsl=%" PRIu32
                           " rej_fce=%" PRIu32 " rej_lde=%" PRIu32
                           " rej_filtered=%" PRIu32 " rej_cut=%" PRIu32
                           " overrun=%" PRIu32,
                           r->failed ? 1 : 0, r->elapsed_ds / 10,
                           r->elapsed_ds % 10, r->received, r->foreign,
                           r->rejected, by[DW1000_PROBE_REJECT_SFDTO],
                           by[DW1000_PROBE_REJECT_PHE],
                           by[DW1000_PROBE_REJECT_RFSL],
                           by[DW1000_PROBE_REJECT_FCE],
                           by[DW1000_PROBE_REJECT_LDE],
                           by[DW1000_PROBE_REJECT_FILTERED],
                           by[DW1000_PROBE_REJECT_CUT], r->overrun);
}

struct dw1000_probe_seq_receive_result
dw1000_probe_seq_receive_run(dw1000_t *dw, uint32_t seconds,
                             const struct dw1000_probe_seq_params *p,
                             const char *node_name,
                             void (*emit_line)(const char *line))
{
    struct dw1000_probe_seq_receive_result result = { 0 };
    struct receiver v = {
        .origin    = { .node = node_name,
                       .role = DW1000_PROBE_ROLE_SEQ_RECEIVE,
                       .run = _dw1000_probe_run_id() },
        .emit_line = emit_line,
        .r         = &result,
    };
    const bool rearm = !dw->config->dblbuff;

    struct dw1000_probe_params ran;

    _dw1000_probe_params_for(&ran, dw, DW1000_PROBE_ROLE_SEQ_RECEIVE);
    ran.seconds = seconds;
    dw1000_probe_setup_emit(dw, &ran, node_name,
                            DW1000_PROBE_SEND_NONE, false, 0);
    ros_banner(p, false, seconds, NULL, &v.origin, emit_line);
    _dw1000_probe_events_start(dw);

    const uint32_t err_before = _dw1000_probe_rx_error_count();
    uint32_t       by_before[DW1000_PROBE_REJECT__COUNT];

    for (unsigned k = 0; k < DW1000_PROBE_REJECT__COUNT; k++)
        by_before[k] =
            _dw1000_probe_rx_reject_count((dw1000_probe_reject_t)k);
    v.seen = _dw1000_probe_rx_count();
    dw1000_txrx_off(dw);
    dw1000_rx_set_timeout(dw, 0);
    /* Each frame's DRX_CAR_INT, read in rx_ok: single buffered it stands
     * only until the next enable (dw1000_rx_get_carrier_drift()). Off
     * again on every way out. */
    _dw1000_probe_capture_carrier_integrator_set(true);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) < 0) {
        _dw1000_probe_capture_carrier_integrator_set(false);
        result.failed = true;
        ros_receive_end(&v, &result);
        return result;
    }

    const dw1000_time_t from = dw1000_now();
    const dw1000_time_t end  = from + (dw1000_time_t)seconds * 1000000u;
    for (;;) {
        /* Single buffered, the receiver is re-armed after the pass that
         * took a frame, as the rx role does. */
        if (ros_take(&v) && rearm)
            (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);

        const dw1000_time_t now = dw1000_now();
        if (now >= end)
            break;
        _dw1000_probe_events_wait(dw, end - now > ROS_TICK_US
                                      ? now + ROS_TICK_US : end);
    }

    /* A frame delivered after the receiver stops is not this run's. */
    _dw1000_probe_events_poll(dw);
    dw1000_txrx_off(dw);
    (void)ros_take(&v);
    _dw1000_probe_capture_carrier_integrator_set(false);

    result.rejected   = _dw1000_probe_rx_error_count() - err_before;
    for (unsigned k = 0; k < DW1000_PROBE_REJECT__COUNT; k++)
        result.rejected_by[k] =
            _dw1000_probe_rx_reject_count((dw1000_probe_reject_t)k) -
            by_before[k];
    result.elapsed_ds = (uint32_t)((dw1000_now() - from) / 100000u);
    ros_receive_end(&v, &result);
    return result;
}
