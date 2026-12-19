/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The check role: the reset line, the SPI bus idle and beside the
 * radio, the interrupt line, the chip's clock and its sensors, one CHECK
 * line per check, then the verdict. See <dw1000/probe/check.h> for the
 * contract and probe/DESIGN.md, "The check role", for what each check
 * can and cannot see.
 */

#include <inttypes.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <dw1000/dw1000.h>
#include <dw1000/dw1000_send.h>
#include <dw1000/probe/osal.h>
#include <dw1000/probe/radio.h>
#include <dw1000/probe/record.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/check.h>

#include "capture.h"
#include "fmt.h"
#include "run_impl.h"

/* DEV_ID of a DW1000 (UM 7.2.2): what dw1000_initialise() checks. */
#define CHK_DEV_ID       0xDECA0130u

/* How long the interrupt line is given to follow SYS_MASK, and how often
 * it is read meanwhile. */
#define CHK_IRQ_WAIT_US  10000u
#define CHK_IRQ_POLL_US  100u

/* The host's sleep between the two SYS_TIME reads of `clock`: long
 * enough that the reads' dating, a bracket of some 30 us on a board's
 * bus, weighs a few hundred ppm at most. */
#define CHK_CLOCK_US     100000u

/* Each SYS_TIME read of `clock` is the narrowest of this many, the host
 * clock read on each side: a read the host was preempted in is wide. */
#define CHK_CLOCK_TRIES  5u

#define CHK_CLOCK_MASK   ((1ull << DW1000_TIME_CLOCK_BITS) - 1)

/* The largest register a pattern check writes: USR_SFD. */
#define CHK_REG_MAX      DW1000_LEN_USR_SFD

/* How long past its airtime a send of spi_tx is given to complete: slack
 * for the host to take the interrupt, not a measured bound. */
#define CHK_TX_SETTLE_US 10000u

/* spi_tx's frame: the payload, the chip appending the two octets of CRC.
 * Not const: dw1000_tx_send() takes a non-const buffer. */
static uint8_t chk_tx_payload[DW1000_PROBE_CHECK_TX_OCTETS -
                              DW1000_CRC_LENGTH] = {
    'P', 'R', 'O', 'B', 'E', 'C', 'H', 'E', 'C', 'K',
};

enum chk_result { CHK_OK, CHK_FAIL, CHK_SKIP };

struct chk {
    dw1000_t                          *dw;
    struct dw1000_probe_origin         origin;
    void                             (*emit_line)(const char *line);
    struct dw1000_probe_check_result  *result;
    bool                               ready; /* the chip identified and
                                                 initialised after reset */
};

static const char *
chk_word(enum chk_result r)
{
    switch (r) {
    case CHK_OK:   return "ok";
    case CHK_FAIL: return "fail";
    case CHK_SKIP: return "skip";
    }
    return "invalid";
}

/* One check's line: `CHECK check=<check> <body> result=<r>` and the
 * origin. */
__attribute__((format(printf, 4, 5))) static void
chk_line(struct chk *s, const char *check, enum chk_result r,
         const char *fmt, ...)
{
    char    body[DW1000_PROBE_RECORD_MAX / 2];
    char    line[DW1000_PROBE_RECORD_MAX];
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(body, sizeof(body), fmt, ap);
    va_end(ap);
    snprintf(line, sizeof(line),
             "CHECK check=%s %s result=%s node=%s role="
             DW1000_PROBE_ROLE_FMT " run=%s",
             check, body, chk_word(r), fmt_str(s->origin.node),
             DW1000_PROBE_ROLE_ARGS(s->origin.role), fmt_str(s->origin.run));
    s->emit_line(line);
}

/* A whole check's outcome, counted once. */
static void
chk_count(struct chk *s, enum chk_result r)
{
    s->result->checks++;
    switch (r) {
    case CHK_OK:   s->result->ok++;      break;
    case CHK_FAIL: s->result->failed++;  break;
    case CHK_SKIP: s->result->skipped++; break;
    }
}

/* A check skipped because reset left the chip unidentified: @p keys its
 * line's keys, each `-`. */
static enum chk_result
chk_no_init(struct chk *s, const char *check, const char *keys)
{
    chk_line(s, check, CHK_SKIP, "%s reason=no-init", keys);
    return CHK_SKIP;
}

static enum chk_result
chk_worse(enum chk_result a, enum chk_result b)
{
    return a == CHK_FAIL || b == CHK_FAIL ? CHK_FAIL : a;
}


/*======================================================================*/
/* reset                                                                */
/*======================================================================*/

/* The reset line checked, then the chip brought up again as a host's
 * bring-up does it, with the radio the driver held. */
static enum chk_result
chk_reset(struct chk *s)
{
    dw1000_t                    *dw  = s->dw;
    const dw1000_config_t *const cfg = dw->config;
    struct dw1000_radio          radio = dw->radio;
    uint32_t                     held = 0, after = 0;

    /* Nothing to check and nothing reset: the chip stays as it is. */
    if (cfg->reset == DW1000_IOLINE_NONE) {
        s->ready = dw->id.device == CHK_DEV_ID;
        chk_line(s, "reset", CHK_SKIP, "held=- released=- init=-");
        return CHK_SKIP;
    }

    dw1000_init(dw, cfg);
    const int  rc   = dw1000_hardreset_check(dw, &held, &after);
    const bool init = dw1000_initialise(dw) == 0 &&
                      dw1000_configure(dw, &radio) == 0;
    const enum chk_result r = rc == 0 && init ? CHK_OK : CHK_FAIL;

    /* dw1000_init() cleared the radio the driver held, and a chip that
     * did not come up was not configured with it: put it back, or the
     * next run's reset would have none to configure a sound chip with.
     * Nothing reads it meanwhile: the checks that use the radio skip. */
    if (!init)
        dw->radio = radio;
    s->ready = init;

    chk_line(s, "reset", r, "held=0x%08" PRIx32 " released=0x%08" PRIx32
             " init=%s", held, after, init ? "ok" : "fail");
    return r;
}


/*======================================================================*/
/* The bus                                                              */
/*======================================================================*/

static void
chk_speed(struct chk *s, bool high)
{
    if (high)
        _dw1000_spi_high_speed(s->dw->config->spi);
    else
        _dw1000_spi_low_speed(s->dw->config->spi);
}

/* DEV_ID reads, each one wrong counted by kind. */
struct chk_reads {
    uint32_t count;
    uint32_t ones;
    uint32_t zeros;
    uint32_t other;
};

static void
chk_read_id(struct chk *s, struct chk_reads *rd)
{
    const uint32_t id = _dw1000_reg_read32(s->dw, DW1000_REG_DEV_ID,
                                           DW1000_OFF_NONE);

    rd->count++;
    if (id == CHK_DEV_ID)
        return;
    if (id == UINT32_MAX)
        rd->ones++;
    else if (id == 0)
        rd->zeros++;
    else
        rd->other++;
}

static uint32_t
chk_bad(const struct chk_reads *rd)
{
    return rd->ones + rd->zeros + rd->other;
}

/* `count= bad= ones= zeros= other=` of @p rd, into @p buf. */
static void
chk_reads_format(char *buf, size_t len, const struct chk_reads *rd)
{
    snprintf(buf, len, "count=%" PRIu32 " bad=%" PRIu32 " ones=%" PRIu32
             " zeros=%" PRIu32 " other=%" PRIu32, rd->count, chk_bad(rd),
             rd->ones, rd->zeros, rd->other);
}

/* @p count DEV_ID reads: each one wrong counted, by kind. */
static enum chk_result
chk_spi_read(struct chk *s, const char *head, uint32_t count)
{
    struct chk_reads rd = { 0 };
    char             reads[96];

    for (uint32_t i = 0; i < count; i++)
        chk_read_id(s, &rd);
    const enum chk_result r = chk_bad(&rd) == 0 ? CHK_OK : CHK_FAIL;

    chk_reads_format(reads, sizeof(reads), &rd);
    chk_line(s, head, r, "%s", reads);
    return r;
}

struct chk_reg {
    uint8_t id;
    uint8_t len;
};

/* What the patterns of one check found. */
struct chk_rw {
    uint32_t writes;        /* patterns written and read back          */
    uint32_t bad;           /* of them, read back otherwise            */
    bool     restored;      /* every register read back as saved       */
    bool     first;         /* the first wrong octet, below, is set    */
    uint8_t  first_reg;
    uint8_t  first_off;
    uint8_t  first_want;
    uint8_t  first_got;
};

/* @p pat written to @p r and read back: true when it came back. The
 * check's first wrong octet is kept in @p rw, unless NULL. */
static bool
chk_write_back(struct chk *s, const struct chk_reg *r, const uint8_t *pat,
               struct chk_rw *rw)
{
    uint8_t out[CHK_REG_MAX], back[CHK_REG_MAX];

    memcpy(out, pat, r->len);
    _dw1000_reg_write(s->dw, r->id, DW1000_OFF_NONE, out, r->len);
    _dw1000_reg_read(s->dw, r->id, DW1000_OFF_NONE, back, r->len);
    if (memcmp(back, pat, r->len) == 0)
        return true;
    for (uint8_t i = 0; rw != NULL && !rw->first && i < r->len; i++) {
        if (back[i] == pat[i])
            continue;
        rw->first      = true;
        rw->first_reg  = r->id;
        rw->first_off  = i;
        rw->first_want = pat[i];
        rw->first_got  = back[i];
    }
    return false;
}

static void
chk_pattern(struct chk *s, const struct chk_reg *r, const uint8_t *pat,
            struct chk_rw *rw)
{
    if (!chk_write_back(s, r, pat, rw))
        rw->bad++;
    rw->writes++;
}

/* 0x55..., 0xAA..., a walking one and a walking zero over every bit of
 * @p r; then the value it held put back, whatever the patterns found. */
static void
chk_patterns(struct chk *s, const struct chk_reg *r, struct chk_rw *rw)
{
    uint8_t saved[CHK_REG_MAX], pat[CHK_REG_MAX];

    _dw1000_reg_read(s->dw, r->id, DW1000_OFF_NONE, saved, r->len);

    memset(pat, 0x55, r->len);
    chk_pattern(s, r, pat, rw);
    memset(pat, 0xAA, r->len);
    chk_pattern(s, r, pat, rw);
    for (unsigned bit = 0; bit < 8u * r->len; bit++) {
        memset(pat, 0x00, r->len);
        pat[bit / 8] = (uint8_t)(1u << (bit % 8));
        chk_pattern(s, r, pat, rw);
        memset(pat, 0xFF, r->len);
        pat[bit / 8] = (uint8_t)~(1u << (bit % 8));
        chk_pattern(s, r, pat, rw);
    }

    /* Not counted in writes: the restore is no pattern. */
    if (!chk_write_back(s, r, saved, NULL))
        rw->restored = false;
}

/* The pattern check of @p regs, one line. */
static enum chk_result
chk_spi_rw(struct chk *s, const char *head, const struct chk_reg *regs,
           size_t nregs)
{
    struct chk_rw rw = { .restored = true };
    char          first[24] = "-";

    for (size_t i = 0; i < nregs; i++)
        chk_patterns(s, &regs[i], &rw);
    if (rw.first)
        snprintf(first, sizeof(first), "0x%02x:%u:0x%02x:0x%02x",
                 rw.first_reg, rw.first_off, rw.first_want, rw.first_got);
    const enum chk_result r = rw.bad == 0 && rw.restored ? CHK_OK
                                                         : CHK_FAIL;

    chk_line(s, head, r, "writes=%" PRIu32 " bad=%" PRIu32 " first=%s"
             " restored=%d", rw.writes, rw.bad, first, rw.restored ? 1 : 0);
    return r;
}

/* EUI and DX_TIME: two RW registers of a few octets (UM table 15). */
static const struct chk_reg chk_short_regs[] = {
    { .id = DW1000_REG_EUI,     .len = DW1000_LEN_EUI     },
    { .id = DW1000_REG_DX_TIME, .len = DW1000_LEN_DX_TIME },
};

/* USR_SFD: 41 RW octets (UM table 15), one transfer each way. */
static const struct chk_reg chk_long_regs[] = {
    { .id = DW1000_REG_USR_SFD, .len = DW1000_LEN_USR_SFD },
};

#define CHK_NREGS(a) (sizeof(a) / sizeof((a)[0]))

/* `speeds`: the three bus checks at the low speed, then at the high one,
 * which the chip is left at. */
static enum chk_result
chk_speeds(struct chk *s, uint32_t count)
{
    static const char *const speed[] = { "low", "high" };
    enum chk_result r = CHK_OK;
    char head[48];

    for (unsigned k = 0; k < 2; k++) {
        chk_speed(s, k == 1);
        snprintf(head, sizeof(head), "speeds part=spi_read speed=%s",
                 speed[k]);
        r = chk_worse(r, chk_spi_read(s, head, count));
        snprintf(head, sizeof(head), "speeds part=spi_write speed=%s",
                 speed[k]);
        r = chk_worse(r, chk_spi_rw(s, head, chk_short_regs,
                                    CHK_NREGS(chk_short_regs)));
        snprintf(head, sizeof(head), "speeds part=spi_long speed=%s",
                 speed[k]);
        r = chk_worse(r, chk_spi_rw(s, head, chk_long_regs,
                                    CHK_NREGS(chk_long_regs)));
    }
    return r;
}


/*======================================================================*/
/* The bus beside the radio                                             */
/*======================================================================*/

/* The receiver events the callbacks took and re-armed after: timeouts,
 * rejections, overruns. Frames are apart: single buffered, the check
 * re-arms after them itself. */
static uint32_t
chk_rx_events(void)
{
    return _dw1000_probe_rx_timeout_count() +
           _dw1000_probe_rx_error_count() + _dw1000_probe_rx_ovrr_count();
}

/* `spi_rx`: @p count DEV_ID reads with the receiver on. Nothing is sent;
 * whatever it hears meanwhile goes through the probe's event pass, run
 * between two reads, and the receiver is put back up after it: by the
 * callbacks after a timeout or a rejection, here after a frame single
 * buffered, as the rx role does. The receiver off at the end. */
static enum chk_result
chk_spi_rx(struct chk *s, uint32_t count)
{
    dw1000_t        *dw = s->dw;
    struct chk_reads rd = { 0 };
    char             reads[96];

    _dw1000_probe_events_start(dw);
    dw1000_txrx_off(dw);
    const uint32_t frames0 = _dw1000_probe_rx_count();
    const uint32_t events0 = chk_rx_events();
    uint32_t       seen    = frames0;

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) < 0) {
        chk_line(s, "spi_rx speed=high", CHK_FAIL, "count=- bad=- ones=-"
                 " zeros=- other=- rearms=- frames=- reason=rx-start");
        return CHK_FAIL;
    }
    for (uint32_t i = 0; i < count; i++) {
        chk_read_id(s, &rd);
        _dw1000_probe_events_poll(dw);
        if (!dw->config->dblbuff && _dw1000_probe_rx_count() != seen) {
            seen = _dw1000_probe_rx_count();
            (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
        }
    }
    _dw1000_probe_events_poll(dw);
    dw1000_txrx_off(dw);

    const uint32_t frames = _dw1000_probe_rx_count() - frames0;
    const uint32_t rearms = chk_rx_events() - events0 + frames;
    const enum chk_result r = chk_bad(&rd) == 0 ? CHK_OK : CHK_FAIL;

    chk_reads_format(reads, sizeof(reads), &rd);
    chk_line(s, "spi_rx speed=high", r, "%s rearms=%" PRIu32 " frames=%"
             PRIu32, reads, rearms, frames);
    return r;
}

/* spi_tx's frame on the air, rounded up to the microsecond. */
static uint32_t
chk_tx_air_us(dw1000_t *dw)
{
    const uint64_t ticks = dw1000_tx_get_frame_airtime(dw,
                               DW1000_PROBE_CHECK_TX_OCTETS);

    return (uint32_t)((ticks * 1000000 + DW1000_TIME_CLOCK_HZ - 1)
                      / DW1000_TIME_CLOCK_HZ);
}

/* Whether a completion beyond @p done0 came within @p wait_us, the
 * chip's events taken meanwhile. */
static bool
chk_tx_wait(dw1000_t *dw, uint32_t done0, uint32_t wait_us)
{
    const dw1000_time_t deadline = dw1000_now() + wait_us;

    while (_dw1000_probe_tx_count() == done0) {
        if (dw1000_now() >= deadline)
            return false;
        _dw1000_probe_events_wait(dw, deadline);
    }
    return true;
}

/* Whether @p stamp, the TX_STAMP read after a completion, shows a frame
 * that left: not the all-ones word a silent bus reads, and past @p prev,
 * the previous send's, within half the 40-bit period. A status word read
 * all ones carries TXFRS, so the completion alone proves nothing on the
 * bus this check exists to doubt. */
static bool
chk_tx_stamped(uint64_t stamp, uint64_t prev, bool first)
{
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    const uint64_t half = 1ull << (DW1000_TIME_CLOCK_BITS - 1);
    const uint64_t step = (stamp - prev) & mask;

    if (stamp == mask)
        return false;
    return first || (step != 0 && step < half);
}

/* `spi_tx`: back-to-back sends of a 12-octet frame, each followed by up
 * to DW1000_PROBE_CHECK_TX_READS DEV_ID reads while it goes out, then
 * waited to completion, until @p count reads are made. A send refused,
 * whose completion does not come within its airtime and
 * CHK_TX_SETTLE_US, or whose TX_STAMP does not show it left
 * (chk_tx_stamped()) is lost, and the transceiver idled before the
 * next. Skips, nothing sent, without @p air. */
static enum chk_result
chk_spi_tx(struct chk *s, uint32_t count, bool air)
{
    dw1000_t        *dw = s->dw;
    struct chk_reads rd = { 0 };
    uint32_t         frames = 0, lost = 0;
    uint64_t         prev = 0;
    bool             stamped = false;
    char             reads[96];

    if (!air) {
        chk_line(s, "spi_tx", CHK_SKIP, "count=- bad=- ones=- zeros=-"
                 " other=- frames=- lost=- reason=no-air");
        return CHK_SKIP;
    }

    const uint32_t wait_us = chk_tx_air_us(dw) + CHK_TX_SETTLE_US;

    _dw1000_probe_events_start(dw);
    dw1000_txrx_off(dw);
    while (rd.count < count) {
        const uint32_t done0 = _dw1000_probe_tx_count();
        const int      sent  = dw1000_tx_send(dw, chk_tx_payload,
                                              sizeof(chk_tx_payload),
                                              DW1000_TX_IMMEDIATE);
        const uint32_t left  = count - rd.count;
        const uint32_t n     = left < DW1000_PROBE_CHECK_TX_READS
                             ? left : DW1000_PROBE_CHECK_TX_READS;

        frames++;
        for (uint32_t i = 0; i < n; i++)
            chk_read_id(s, &rd);
        if (sent != 0 || !chk_tx_wait(dw, done0, wait_us)) {
            lost++;
            dw1000_txrx_off(dw);
            continue;
        }
        const uint64_t stamp = dw1000_tx_get_rmarker_time(dw);
        if (!chk_tx_stamped(stamp, prev, !stamped)) {
            lost++;
            continue;
        }
        prev    = stamp;
        stamped = true;
    }
    dw1000_txrx_off(dw);

    const enum chk_result r = chk_bad(&rd) == 0 && lost == 0 ? CHK_OK
                                                             : CHK_FAIL;

    chk_reads_format(reads, sizeof(reads), &rd);
    chk_line(s, "spi_tx speed=high", r, "%s frames=%" PRIu32 " lost=%"
             PRIu32, reads, frames, lost);
    return r;
}


/*======================================================================*/
/* irq                                                                  */
/*======================================================================*/

/* The line's level once it reads @p want, or as it last read after
 * CHK_IRQ_WAIT_US. */
static int
chk_irq_wait(dw1000_t *dw, int want)
{
    const dw1000_time_t deadline = dw1000_now() + CHK_IRQ_WAIT_US;
    int level;

    while ((level = _dw1000_ioline_get(dw->config->irq)) != want &&
           dw1000_now() < deadline)
        dw1000_sleep(CHK_IRQ_POLL_US);
    return level;
}

/* CPLOCK alone unmasked: the line must rise; nothing unmasked: it must
 * fall. SYS_MASK written whole each time, then put back from the
 * driver's copy, not from a read the bus could have damaged. */
static enum chk_result
chk_irq(struct chk *s)
{
    dw1000_t *dw = s->dw;

    /* No line configured, or a port that cannot read it */
    if (_dw1000_ioline_get(dw->config->irq) < 0) {
        chk_line(s, "irq", CHK_SKIP, "pin=no cplock=- high=- low=-");
        return CHK_SKIP;
    }
    const uint32_t status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
                                               DW1000_OFF_NONE);
    if ((status & DW1000_FLG_SYS_STATUS_CPLOCK) == 0) {
        chk_line(s, "irq", CHK_SKIP, "pin=yes cplock=0 high=- low=-");
        return CHK_SKIP;
    }

    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE,
                        DW1000_FLG_SYS_MASK_MCPLOCK);
    const int high = chk_irq_wait(dw, 1);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE, 0);
    const int low = chk_irq_wait(dw, 0);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE,
                        dw1000_interrupt_get_mask(dw));
    /* The rise latched a wake-up: taken, so no role finds it stale. */
    (void)dw1000_wait(0);

    const enum chk_result r = high == 1 && low == 0 ? CHK_OK : CHK_FAIL;
    chk_line(s, "irq", r, "pin=yes cplock=1 high=%d low=%d", high, low);
    return r;
}


/*======================================================================*/
/* clock                                                                */
/*======================================================================*/

/* SYS_TIME, and twice the host time it was read at (the sum of the
 * host clock before and after: its middle, kept in half microseconds),
 * from the narrowest of CHK_CLOCK_TRIES reads; @p width that read's. */
static uint64_t
chk_sys_time(dw1000_t *dw, dw1000_time_t *mid2, dw1000_time_t *width)
{
    uint64_t sys = 0;

    *width = 0;
    for (unsigned k = 0; k < CHK_CLOCK_TRIES; k++) {
        const dw1000_time_t t0 = dw1000_now();
        const uint64_t      v  = dw1000_get_system_time(dw);
        const dw1000_time_t t1 = dw1000_now();

        if (k == 0 || t1 - t0 < *width) {
            sys    = v;
            *mid2  = t0 + t1;
            *width = t1 - t0;
        }
    }
    return sys;
}

/* @p v rounded, held in what a long holds on every host. */
static long
chk_round(double v)
{
    if (v > 999999999.0)
        return 999999999L;
    if (v < -999999999.0)
        return -999999999L;
    return (long)(v + (v >= 0 ? 0.5 : -0.5));
}

static enum chk_result
chk_clock(struct chk *s)
{
    dw1000_time_t m0 = 0, m1 = 0, w0, w1;

    const uint64_t c0 = chk_sys_time(s->dw, &m0, &w0);
    dw1000_sleep(CHK_CLOCK_US);
    const uint64_t c1 = chk_sys_time(s->dw, &m1, &w1);

    const double host_us = (double)(m1 - m0) / 2.0;
    const double chip_us = (double)((c1 - c0) & CHK_CLOCK_MASK) * 1e6 /
                           (double)DW1000_TIME_CLOCK_HZ;
    const long   ppm     = host_us > 0 ? chk_round((chip_us / host_us - 1.0)
                                                   * 1e6)
                                       : -999999999L;
    /* Each read is dated to within its bracket, so the rate is known to
     * within twice the wider bracket over the window: the bound widens
     * by that much, rounded up, or a slow bus fails a sound clock. */
    const dw1000_time_t bracket = w0 > w1 ? w0 : w1;
    const double slack   = host_us > 0 ? 2.0 * (double)bracket * 1e6 / host_us
                                       : 0.0;
    const long   bound   = DW1000_PROBE_CHECK_CLOCK_PPM_MAX +
                           chk_round(slack + 0.5);
    const enum chk_result r = ppm >= -bound && ppm <= bound ? CHK_OK
                                                            : CHK_FAIL;

    chk_line(s, "clock", r, "host_us=%ld chip_us=%ld ppm=%ld limit_ppm=%ld"
             " bracket_us=%" PRIu64, chk_round(host_us), chk_round(chip_us),
             ppm, bound, (uint64_t)bracket);
    return r;
}


/*======================================================================*/
/* tempvbat                                                             */
/*======================================================================*/

static enum chk_result
chk_tempvbat(struct chk *s)
{
    struct dw1000_probe_die die;

    /* The chip IDLE, a millisecond after the receiver stopped: the
     * checks before may have left it on. */
    (void)_dw1000_probe_die_read(s->dw, DW1000_PROBE_DIE_DOWN_UNKNOWN,
                                 false, &die);

    if (!die.read) {
        chk_line(s, "tempvbat", CHK_FAIL, "temp_cdeg=- vbat_mv=-");
        return CHK_FAIL;
    }

    const int16_t  temp = die.temp;
    const uint16_t vbat = die.vbat;
    const bool in = temp >= DW1000_PROBE_CHECK_TEMP_MIN_CDEG &&
                    temp <= DW1000_PROBE_CHECK_TEMP_MAX_CDEG &&
                    vbat >= DW1000_PROBE_CHECK_VBAT_MIN_MV &&
                    vbat <= DW1000_PROBE_CHECK_VBAT_MAX_MV;
    const enum chk_result r = in ? CHK_OK : CHK_FAIL;

    chk_line(s, "tempvbat", r, "temp_cdeg=%d vbat_mv=%u", (int)temp,
             (unsigned)vbat);
    return r;
}


/*======================================================================*/
/* The run                                                              */
/*======================================================================*/

static void
chk_summary(struct chk *s)
{
    char line[DW1000_PROBE_RECORD_MAX];
    const struct dw1000_probe_check_result *r = s->result;

    snprintf(line, sizeof(line),
             "CHECK result=%s checks=%" PRIu32 " ok=%" PRIu32 " failed=%"
             PRIu32 " skipped=%" PRIu32 " node=%s role="
             DW1000_PROBE_ROLE_FMT " run=%s",
             r->failed == 0 ? "ok" : "fail", r->checks, r->ok, r->failed,
             r->skipped, fmt_str(s->origin.node),
             DW1000_PROBE_ROLE_ARGS(s->origin.role), fmt_str(s->origin.run));
    s->emit_line(line);
    _dw1000_probe_end_emit(s->emit_line, &s->origin,
                           "result=%s checks=%" PRIu32 " ok=%" PRIu32
                           " failed=%" PRIu32 " skipped=%" PRIu32,
                           r->failed == 0 ? "ok" : "fail", r->checks, r->ok,
                           r->failed, r->skipped);
}

struct dw1000_probe_check_result
dw1000_probe_check_run(dw1000_t *dw, const struct dw1000_probe_check_params *p,
                       const char *node_name,
                       void (*emit_line)(const char *line))
{
    struct dw1000_probe_check_result result = { 0 };
    struct chk s = {
        .dw = dw, .emit_line = emit_line, .result = &result,
        .origin = { .node = node_name, .role = DW1000_PROBE_ROLE_CHECK,
                    .run = _dw1000_probe_run_id() },
    };

    /* Refused before the SETUP line: a refused run emits nothing. */
    if (p->reads < 1 || p->reads > DW1000_PROBE_CHECK_READS_MAX) {
        result.refused = true;
        return result;
    }
    const uint32_t tenth = p->reads / 10 > 0 ? p->reads / 10 : 1;

    struct dw1000_probe_params ran;

    _dw1000_probe_params_for(&ran, dw, DW1000_PROBE_ROLE_CHECK);
    ran.check = *p;
    dw1000_probe_setup_emit(dw, &ran, node_name,
                            p->air ? DW1000_PROBE_SEND_IMMEDIATE
                                  : DW1000_PROBE_SEND_NONE, false, 0);
    dw1000_txrx_off(dw);

    chk_count(&s, chk_reset(&s));
    dw1000_txrx_off(dw);
    chk_speed(&s, true);
    chk_count(&s, chk_spi_read(&s, "spi_read speed=high", p->reads));
    chk_count(&s, chk_spi_rw(&s, "spi_write speed=high", chk_short_regs,
                             CHK_NREGS(chk_short_regs)));
    chk_count(&s, chk_spi_rw(&s, "spi_long speed=high", chk_long_regs,
                             CHK_NREGS(chk_long_regs)));
    chk_count(&s, chk_speeds(&s, tenth));
    if (s.ready) {
        chk_count(&s, chk_spi_rx(&s, p->reads));
        chk_count(&s, chk_spi_tx(&s, p->reads, p->air));
        chk_count(&s, chk_irq(&s));
        chk_count(&s, chk_clock(&s));
        chk_count(&s, chk_tempvbat(&s));
    } else {
        /* A chip not identified after reset runs the bus checks above,
         * which need nothing of it but the bus; the ones below drive the
         * radio, the event mask or the SAR of an initialised chip, and
         * would only restate reset's failure. */
        chk_count(&s, chk_no_init(&s, "spi_rx", "count=- bad=- ones=-"
                                  " zeros=- other=- rearms=- frames=-"));
        chk_count(&s, chk_no_init(&s, "spi_tx", "count=- bad=- ones=-"
                                  " zeros=- other=- frames=- lost=-"));
        chk_count(&s, chk_no_init(&s, "irq", "pin=- cplock=- high=-"
                                  " low=-"));
        chk_count(&s, chk_no_init(&s, "clock", "host_us=- chip_us=-"
                                  " ppm=- limit_ppm=- bracket_us=-"));
        chk_count(&s, chk_no_init(&s, "tempvbat", "temp_cdeg=-"
                                  " vbat_mv=-"));
    }
    chk_summary(&s);
    return result;
}
