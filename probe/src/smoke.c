/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The smoke role: the reset line, the SPI bus idle and beside the
 * radio, the interrupt line, the chip's clock and its sensors, one SMOKE
 * line per check. See <dw1000/probe/smoke.h> for the contract and
 * probe/DESIGN.md, "The smoke role", for what each check can and cannot
 * see.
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
#include <dw1000/probe/smoke.h>

#include "capture.h"
#include "fmt.h"
#include "run_impl.h"

/* DEV_ID of a DW1000 (UM 7.2.2): what dw1000_initialise() checks. */
#define SMK_DEV_ID       0xDECA0130u

/* How long the interrupt line is given to follow SYS_MASK, and how often
 * it is read meanwhile. */
#define SMK_IRQ_WAIT_US  10000u
#define SMK_IRQ_POLL_US  100u

/* The host's sleep between the two SYS_TIME reads of `clock`: long
 * enough that the reads' dating, a bracket of some 30 us on a board's
 * bus, weighs a few hundred ppm at most. */
#define SMK_CLOCK_US     100000u

/* Each SYS_TIME read of `clock` is the narrowest of this many, the host
 * clock read on each side: a read the host was preempted in is wide. */
#define SMK_CLOCK_TRIES  5u

#define SMK_CLOCK_MASK   ((1ull << DW1000_TIME_CLOCK_BITS) - 1)

/* The largest register a pattern check writes: USR_SFD. */
#define SMK_REG_MAX      DW1000_LEN_USR_SFD

/* How long past its airtime a send of spi_tx is given to complete: slack
 * for the host to take the interrupt, not a measured bound. */
#define SMK_TX_SETTLE_US 10000u

/* spi_tx's frame: the payload, the chip appending the two octets of CRC.
 * Not const: dw1000_tx_send() takes a non-const buffer. */
static uint8_t smk_tx_payload[DW1000_PROBE_SMOKE_TX_OCTETS -
                              DW1000_CRC_LENGTH] = {
    'P', 'R', 'O', 'B', 'E', 'S', 'M', 'O', 'K', 'E',
};

enum smk_result { SMK_OK, SMK_FAIL, SMK_SKIP };

struct smk {
    dw1000_t                          *dw;
    struct dw1000_probe_origin         origin;
    void                             (*emit_line)(const char *line);
    struct dw1000_probe_smoke_result  *result;
    bool                               ready; /* the chip identified and
                                                 initialised after reset */
};

static const char *
smk_word(enum smk_result r)
{
    switch (r) {
    case SMK_OK:   return "ok";
    case SMK_FAIL: return "fail";
    case SMK_SKIP: return "skip";
    }
    return "invalid";
}

/* One check's line: `SMOKE check=<check> <body> result=<r>` and the
 * origin. */
__attribute__((format(printf, 4, 5))) static void
smk_line(struct smk *s, const char *check, enum smk_result r,
         const char *fmt, ...)
{
    char    body[DW1000_PROBE_RECORD_MAX / 2];
    char    line[DW1000_PROBE_RECORD_MAX];
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(body, sizeof(body), fmt, ap);
    va_end(ap);
    snprintf(line, sizeof(line),
             "SMOKE check=%s %s result=%s node=%s role="
             DW1000_PROBE_ROLE_FMT " run=%s",
             check, body, smk_word(r), fmt_str(s->origin.node),
             DW1000_PROBE_ROLE_ARGS(s->origin.role), fmt_str(s->origin.run));
    s->emit_line(line);
}

/* A whole check's outcome, counted once. */
static void
smk_count(struct smk *s, enum smk_result r)
{
    s->result->checks++;
    switch (r) {
    case SMK_OK:   s->result->ok++;      break;
    case SMK_FAIL: s->result->failed++;  break;
    case SMK_SKIP: s->result->skipped++; break;
    }
}

/* A check skipped because reset left the chip unidentified: @p keys its
 * line's keys, each `-`. */
static enum smk_result
smk_no_init(struct smk *s, const char *check, const char *keys)
{
    smk_line(s, check, SMK_SKIP, "%s reason=no-init", keys);
    return SMK_SKIP;
}

static enum smk_result
smk_worse(enum smk_result a, enum smk_result b)
{
    return a == SMK_FAIL || b == SMK_FAIL ? SMK_FAIL : a;
}


/*======================================================================*/
/* reset                                                                */
/*======================================================================*/

/* The reset line checked, then the chip brought up again as a host's
 * bring-up does it, with the radio the driver held. */
static enum smk_result
smk_reset(struct smk *s)
{
    dw1000_t                    *dw  = s->dw;
    const dw1000_config_t *const cfg = dw->config;
    struct dw1000_radio          radio = dw->radio;
    uint32_t                     held = 0, after = 0;

    /* Nothing to check and nothing reset: the chip stays as it is. */
    if (cfg->reset == DW1000_IOLINE_NONE) {
        s->ready = dw->id.device == SMK_DEV_ID;
        smk_line(s, "reset", SMK_SKIP, "held=- released=- init=-");
        return SMK_SKIP;
    }

    dw1000_init(dw, cfg);
    const int  rc   = dw1000_hardreset_check(dw, &held, &after);
    const bool init = dw1000_initialise(dw) == 0 &&
                      dw1000_configure(dw, &radio) == 0;
    const enum smk_result r = rc == 0 && init ? SMK_OK : SMK_FAIL;

    /* dw1000_init() cleared the radio the driver held, and a chip that
     * did not come up was not configured with it: put it back, or the
     * next run's reset would have none to configure a sound chip with.
     * Nothing reads it meanwhile: the checks that use the radio skip. */
    if (!init)
        dw->radio = radio;
    s->ready = init;

    smk_line(s, "reset", r, "held=0x%08" PRIx32 " released=0x%08" PRIx32
             " init=%s", held, after, init ? "ok" : "fail");
    return r;
}


/*======================================================================*/
/* The bus                                                              */
/*======================================================================*/

static void
smk_speed(struct smk *s, bool high)
{
    if (high)
        _dw1000_spi_high_speed(s->dw->config->spi);
    else
        _dw1000_spi_low_speed(s->dw->config->spi);
}

/* DEV_ID reads, each one wrong counted by kind. */
struct smk_reads {
    uint32_t count;
    uint32_t ones;
    uint32_t zeros;
    uint32_t other;
};

static void
smk_read_id(struct smk *s, struct smk_reads *rd)
{
    const uint32_t id = _dw1000_reg_read32(s->dw, DW1000_REG_DEV_ID,
                                           DW1000_OFF_NONE);

    rd->count++;
    if (id == SMK_DEV_ID)
        return;
    if (id == UINT32_MAX)
        rd->ones++;
    else if (id == 0)
        rd->zeros++;
    else
        rd->other++;
}

static uint32_t
smk_bad(const struct smk_reads *rd)
{
    return rd->ones + rd->zeros + rd->other;
}

/* `count= bad= ones= zeros= other=` of @p rd, into @p buf. */
static void
smk_reads_format(char *buf, size_t len, const struct smk_reads *rd)
{
    snprintf(buf, len, "count=%" PRIu32 " bad=%" PRIu32 " ones=%" PRIu32
             " zeros=%" PRIu32 " other=%" PRIu32, rd->count, smk_bad(rd),
             rd->ones, rd->zeros, rd->other);
}

/* @p count DEV_ID reads: each one wrong counted, by kind. */
static enum smk_result
smk_spi_read(struct smk *s, const char *head, uint32_t count)
{
    struct smk_reads rd = { 0 };
    char             reads[96];

    for (uint32_t i = 0; i < count; i++)
        smk_read_id(s, &rd);
    const enum smk_result r = smk_bad(&rd) == 0 ? SMK_OK : SMK_FAIL;

    smk_reads_format(reads, sizeof(reads), &rd);
    smk_line(s, head, r, "%s", reads);
    return r;
}

struct smk_reg {
    uint8_t id;
    uint8_t len;
};

/* What the patterns of one check found. */
struct smk_rw {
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
smk_write_back(struct smk *s, const struct smk_reg *r, const uint8_t *pat,
               struct smk_rw *rw)
{
    uint8_t out[SMK_REG_MAX], back[SMK_REG_MAX];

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
smk_pattern(struct smk *s, const struct smk_reg *r, const uint8_t *pat,
            struct smk_rw *rw)
{
    if (!smk_write_back(s, r, pat, rw))
        rw->bad++;
    rw->writes++;
}

/* 0x55..., 0xAA..., a walking one and a walking zero over every bit of
 * @p r; then the value it held put back, whatever the patterns found. */
static void
smk_patterns(struct smk *s, const struct smk_reg *r, struct smk_rw *rw)
{
    uint8_t saved[SMK_REG_MAX], pat[SMK_REG_MAX];

    _dw1000_reg_read(s->dw, r->id, DW1000_OFF_NONE, saved, r->len);

    memset(pat, 0x55, r->len);
    smk_pattern(s, r, pat, rw);
    memset(pat, 0xAA, r->len);
    smk_pattern(s, r, pat, rw);
    for (unsigned bit = 0; bit < 8u * r->len; bit++) {
        memset(pat, 0x00, r->len);
        pat[bit / 8] = (uint8_t)(1u << (bit % 8));
        smk_pattern(s, r, pat, rw);
        memset(pat, 0xFF, r->len);
        pat[bit / 8] = (uint8_t)~(1u << (bit % 8));
        smk_pattern(s, r, pat, rw);
    }

    /* Not counted in writes: the restore is no pattern. */
    if (!smk_write_back(s, r, saved, NULL))
        rw->restored = false;
}

/* The pattern check of @p regs, one line. */
static enum smk_result
smk_spi_rw(struct smk *s, const char *head, const struct smk_reg *regs,
           size_t nregs)
{
    struct smk_rw rw = { .restored = true };
    char          first[24] = "-";

    for (size_t i = 0; i < nregs; i++)
        smk_patterns(s, &regs[i], &rw);
    if (rw.first)
        snprintf(first, sizeof(first), "0x%02x:%u:0x%02x:0x%02x",
                 rw.first_reg, rw.first_off, rw.first_want, rw.first_got);
    const enum smk_result r = rw.bad == 0 && rw.restored ? SMK_OK
                                                         : SMK_FAIL;

    smk_line(s, head, r, "writes=%" PRIu32 " bad=%" PRIu32 " first=%s"
             " restored=%d", rw.writes, rw.bad, first, rw.restored ? 1 : 0);
    return r;
}

/* EUI and DX_TIME: two RW registers of a few octets (UM table 15). */
static const struct smk_reg smk_short_regs[] = {
    { .id = DW1000_REG_EUI,     .len = DW1000_LEN_EUI     },
    { .id = DW1000_REG_DX_TIME, .len = DW1000_LEN_DX_TIME },
};

/* USR_SFD: 41 RW octets (UM table 15), one transfer each way. */
static const struct smk_reg smk_long_regs[] = {
    { .id = DW1000_REG_USR_SFD, .len = DW1000_LEN_USR_SFD },
};

#define SMK_NREGS(a) (sizeof(a) / sizeof((a)[0]))

/* `speeds`: the three bus checks at the low speed, then at the high one,
 * which the chip is left at. */
static enum smk_result
smk_speeds(struct smk *s, uint32_t count)
{
    static const char *const speed[] = { "low", "high" };
    enum smk_result r = SMK_OK;
    char head[48];

    for (unsigned k = 0; k < 2; k++) {
        smk_speed(s, k == 1);
        snprintf(head, sizeof(head), "speeds part=spi_read speed=%s",
                 speed[k]);
        r = smk_worse(r, smk_spi_read(s, head, count));
        snprintf(head, sizeof(head), "speeds part=spi_write speed=%s",
                 speed[k]);
        r = smk_worse(r, smk_spi_rw(s, head, smk_short_regs,
                                    SMK_NREGS(smk_short_regs)));
        snprintf(head, sizeof(head), "speeds part=spi_long speed=%s",
                 speed[k]);
        r = smk_worse(r, smk_spi_rw(s, head, smk_long_regs,
                                    SMK_NREGS(smk_long_regs)));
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
smk_rx_events(void)
{
    return _dw1000_probe_rx_timeout_count() +
           _dw1000_probe_rx_error_count() + _dw1000_probe_rx_ovrr_count();
}

/* `spi_rx`: @p count DEV_ID reads with the receiver on. Nothing is sent;
 * whatever it hears meanwhile goes through the probe's event pass, run
 * between two reads, and the receiver is put back up after it: by the
 * callbacks after a timeout or a rejection, here after a frame single
 * buffered, as the rx role does. The receiver off at the end. */
static enum smk_result
smk_spi_rx(struct smk *s, uint32_t count)
{
    dw1000_t        *dw = s->dw;
    struct smk_reads rd = { 0 };
    char             reads[96];

    _dw1000_probe_events_start(dw);
    dw1000_txrx_off(dw);
    const uint32_t frames0 = _dw1000_probe_rx_count();
    const uint32_t events0 = smk_rx_events();
    uint32_t       seen    = frames0;

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) < 0) {
        smk_line(s, "spi_rx speed=high", SMK_FAIL, "count=- bad=- ones=-"
                 " zeros=- other=- rearms=- frames=- reason=rx-start");
        return SMK_FAIL;
    }
    for (uint32_t i = 0; i < count; i++) {
        smk_read_id(s, &rd);
        _dw1000_probe_events_poll(dw);
        if (!dw->config->dblbuff && _dw1000_probe_rx_count() != seen) {
            seen = _dw1000_probe_rx_count();
            (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
        }
    }
    _dw1000_probe_events_poll(dw);
    dw1000_txrx_off(dw);

    const uint32_t frames = _dw1000_probe_rx_count() - frames0;
    const uint32_t rearms = smk_rx_events() - events0 + frames;
    const enum smk_result r = smk_bad(&rd) == 0 ? SMK_OK : SMK_FAIL;

    smk_reads_format(reads, sizeof(reads), &rd);
    smk_line(s, "spi_rx speed=high", r, "%s rearms=%" PRIu32 " frames=%"
             PRIu32, reads, rearms, frames);
    return r;
}

/* spi_tx's frame on the air, rounded up to the microsecond. */
static uint32_t
smk_tx_air_us(dw1000_t *dw)
{
    const uint64_t ticks = dw1000_tx_get_frame_airtime(dw,
                               DW1000_PROBE_SMOKE_TX_OCTETS);

    return (uint32_t)((ticks * 1000000 + DW1000_TIME_CLOCK_HZ - 1)
                      / DW1000_TIME_CLOCK_HZ);
}

/* Whether a completion beyond @p done0 came within @p wait_us, the
 * chip's events taken meanwhile. */
static bool
smk_tx_wait(dw1000_t *dw, uint32_t done0, uint32_t wait_us)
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
smk_tx_stamped(uint64_t stamp, uint64_t prev, bool first)
{
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    const uint64_t half = 1ull << (DW1000_TIME_CLOCK_BITS - 1);
    const uint64_t step = (stamp - prev) & mask;

    if (stamp == mask)
        return false;
    return first || (step != 0 && step < half);
}

/* `spi_tx`: back-to-back sends of a 12-octet frame, each followed by up
 * to DW1000_PROBE_SMOKE_TX_READS DEV_ID reads while it goes out, then
 * waited to completion, until @p count reads are made. A send refused,
 * whose completion does not come within its airtime and
 * SMK_TX_SETTLE_US, or whose TX_STAMP does not show it left
 * (smk_tx_stamped()) is lost, and the transceiver idled before the
 * next. Skips, nothing sent, without @p tx. */
static enum smk_result
smk_spi_tx(struct smk *s, uint32_t count, bool tx)
{
    dw1000_t        *dw = s->dw;
    struct smk_reads rd = { 0 };
    uint32_t         frames = 0, lost = 0;
    uint64_t         prev = 0;
    bool             stamped = false;
    char             reads[96];

    if (!tx) {
        smk_line(s, "spi_tx", SMK_SKIP, "count=- bad=- ones=- zeros=-"
                 " other=- frames=- lost=- reason=no-tx");
        return SMK_SKIP;
    }

    const uint32_t wait_us = smk_tx_air_us(dw) + SMK_TX_SETTLE_US;

    _dw1000_probe_events_start(dw);
    dw1000_txrx_off(dw);
    while (rd.count < count) {
        const uint32_t done0 = _dw1000_probe_tx_count();
        const int      sent  = dw1000_tx_send(dw, smk_tx_payload,
                                              sizeof(smk_tx_payload),
                                              DW1000_TX_IMMEDIATE);
        const uint32_t left  = count - rd.count;
        const uint32_t n     = left < DW1000_PROBE_SMOKE_TX_READS
                             ? left : DW1000_PROBE_SMOKE_TX_READS;

        frames++;
        for (uint32_t i = 0; i < n; i++)
            smk_read_id(s, &rd);
        if (sent != 0 || !smk_tx_wait(dw, done0, wait_us)) {
            lost++;
            dw1000_txrx_off(dw);
            continue;
        }
        const uint64_t stamp = dw1000_tx_get_rmarker_time(dw);
        if (!smk_tx_stamped(stamp, prev, !stamped)) {
            lost++;
            continue;
        }
        prev    = stamp;
        stamped = true;
    }
    dw1000_txrx_off(dw);

    const enum smk_result r = smk_bad(&rd) == 0 && lost == 0 ? SMK_OK
                                                             : SMK_FAIL;

    smk_reads_format(reads, sizeof(reads), &rd);
    smk_line(s, "spi_tx speed=high", r, "%s frames=%" PRIu32 " lost=%"
             PRIu32, reads, frames, lost);
    return r;
}


/*======================================================================*/
/* irq                                                                  */
/*======================================================================*/

/* The line's level once it reads @p want, or as it last read after
 * SMK_IRQ_WAIT_US. */
static int
smk_irq_wait(dw1000_t *dw, int want)
{
    const dw1000_time_t deadline = dw1000_now() + SMK_IRQ_WAIT_US;
    int level;

    while ((level = _dw1000_ioline_get(dw->config->irq)) != want &&
           dw1000_now() < deadline)
        dw1000_sleep(SMK_IRQ_POLL_US);
    return level;
}

/* CPLOCK alone unmasked: the line must rise; nothing unmasked: it must
 * fall. SYS_MASK written whole each time, then put back from the
 * driver's copy, not from a read the bus could have damaged. */
static enum smk_result
smk_irq(struct smk *s)
{
    dw1000_t *dw = s->dw;

    /* No line configured, or a port that cannot read it */
    if (_dw1000_ioline_get(dw->config->irq) < 0) {
        smk_line(s, "irq", SMK_SKIP, "pin=no cplock=- high=- low=-");
        return SMK_SKIP;
    }
    const uint32_t status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
                                               DW1000_OFF_NONE);
    if ((status & DW1000_FLG_SYS_STATUS_CPLOCK) == 0) {
        smk_line(s, "irq", SMK_SKIP, "pin=yes cplock=0 high=- low=-");
        return SMK_SKIP;
    }

    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE,
                        DW1000_FLG_SYS_MASK_MCPLOCK);
    const int high = smk_irq_wait(dw, 1);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE, 0);
    const int low = smk_irq_wait(dw, 0);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE,
                        dw1000_interrupt_get_mask(dw));
    /* The rise latched a wake-up: taken, so no role finds it stale. */
    (void)dw1000_wait(0);

    const enum smk_result r = high == 1 && low == 0 ? SMK_OK : SMK_FAIL;
    smk_line(s, "irq", r, "pin=yes cplock=1 high=%d low=%d", high, low);
    return r;
}


/*======================================================================*/
/* clock                                                                */
/*======================================================================*/

/* SYS_TIME, and twice the host time it was read at (the sum of the
 * host clock before and after: its middle, kept in half microseconds),
 * from the narrowest of SMK_CLOCK_TRIES reads; @p width that read's. */
static uint64_t
smk_sys_time(dw1000_t *dw, dw1000_time_t *mid2, dw1000_time_t *width)
{
    uint64_t sys = 0;

    *width = 0;
    for (unsigned k = 0; k < SMK_CLOCK_TRIES; k++) {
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
smk_round(double v)
{
    if (v > 999999999.0)
        return 999999999L;
    if (v < -999999999.0)
        return -999999999L;
    return (long)(v + (v >= 0 ? 0.5 : -0.5));
}

static enum smk_result
smk_clock(struct smk *s)
{
    dw1000_time_t m0 = 0, m1 = 0, w0, w1;

    const uint64_t c0 = smk_sys_time(s->dw, &m0, &w0);
    dw1000_sleep(SMK_CLOCK_US);
    const uint64_t c1 = smk_sys_time(s->dw, &m1, &w1);

    const double host_us = (double)(m1 - m0) / 2.0;
    const double chip_us = (double)((c1 - c0) & SMK_CLOCK_MASK) * 1e6 /
                           (double)DW1000_TIME_CLOCK_HZ;
    const long   ppm     = host_us > 0 ? smk_round((chip_us / host_us - 1.0)
                                                   * 1e6)
                                       : -999999999L;
    /* Each read is dated to within its bracket, so the rate is known to
     * within twice the wider bracket over the window: the bound widens
     * by that much, rounded up, or a slow bus fails a sound clock. */
    const dw1000_time_t bracket = w0 > w1 ? w0 : w1;
    const double slack   = host_us > 0 ? 2.0 * (double)bracket * 1e6 / host_us
                                       : 0.0;
    const long   bound   = DW1000_PROBE_SMOKE_CLOCK_PPM_MAX +
                           smk_round(slack + 0.5);
    const enum smk_result r = ppm >= -bound && ppm <= bound ? SMK_OK
                                                            : SMK_FAIL;

    smk_line(s, "clock", r, "host_us=%ld chip_us=%ld ppm=%ld limit_ppm=%ld"
             " bracket_us=%" PRIu64, smk_round(host_us), smk_round(chip_us),
             ppm, bound, (uint64_t)bracket);
    return r;
}


/*======================================================================*/
/* tempvbat                                                             */
/*======================================================================*/

/* rx_clear: what the event pass's status clear does to a frame that
 * completed after its receiver enable. Double buffered with RXAUTR
 * clear, a trial lets frame B land, enables the receiver again without
 * reading B (the pass's in-pass RXENAB), lets frame C land, which leaves
 * both buffers held and the chip idle, then writes a clear and toggles
 * the host pointer onto C. W1 is the status word before the clear, W2
 * after it, W3 after the toggle: C is lost when W3 shows no RXFCG, the
 * bench's stalled receiver (pointers apart, nothing to report), and kept
 * when it does. Two parts of the same trials: `full` writes the pass's
 * clear of every good-frame bit, `narrow` leaves out the four that swing
 * with the buffer (RXDFR, RXFCG, LDEDONE, RXFCE). Measured, not judged:
 * the check passes once a trial has landed both frames, and skips with no
 * sender. Driven on the registers, the driver's state untouched, and left
 * as dw1000_txrx_off() leaves it. */
static bool
smk_rxclr_landed(dw1000_t *dw, uint32_t from, uint32_t *st)
{
    const dw1000_time_t deadline = dw1000_now() +
                                   DW1000_PROBE_SMOKE_RXCLR_WAIT_US;

    do {
        *st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
        if ((*st ^ from) & DW1000_FLG_SYS_STATUS_ICRBP)
            return true;
    } while (dw1000_now() < deadline);
    return false;
}

#define SMK_RXCLR_SWING (DW1000_FLG_SYS_STATUS_RXDFR   | \
                         DW1000_FLG_SYS_STATUS_RXFCG   | \
                         DW1000_FLG_SYS_STATUS_LDEDONE | \
                         DW1000_FLG_SYS_STATUS_RXFCE)

struct smk_rxclr {
    uint32_t landed, lost, kept;
    uint32_t w1, w2, w3;        /* the first landed trial's */
};

/* One part's trials, @p clear the bits its clear writes. False when the
 * first trial's first frame never came: no sender. */
static bool
smk_rxclr_part(dw1000_t *dw, uint32_t clear, struct smk_rxclr *r)
{
    for (uint32_t i = 0; i < DW1000_PROBE_SMOKE_RXCLR_TRIALS; i++) {
        uint32_t st0, stb, a, b, c;

        dw1000_txrx_off(dw);
        st0 = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
        _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                            DW1000_FLG_SYS_CTRL_RXENAB);
        if (!smk_rxclr_landed(dw, st0, &stb)) {
            if (i == 0)
                return false;
            continue;
        }
        _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                            DW1000_FLG_SYS_CTRL_RXENAB);
        if (!smk_rxclr_landed(dw, stb, &a))
            continue;
        _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
                            clear);
        b = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
        _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, 3,
                           1 << (DW1000_SFT_SYS_CTRL_HRBPT - 24));
        c = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
        if (r->landed++ == 0) {
            r->w1 = a;
            r->w2 = b;
            r->w3 = c;
        }
        if (c & DW1000_FLG_SYS_STATUS_RXFCG)
            r->kept++;
        else
            r->lost++;
    }
    return true;
}

static void
smk_rxclr_line(struct smk *s, const char *part, const struct smk_rxclr *r)
{
    char words[64] = "w1=- w2=- w3=-";

    if (r->landed > 0)
        snprintf(words, sizeof(words), "w1=0x%08" PRIx32 " w2=0x%08" PRIx32
                 " w3=0x%08" PRIx32, r->w1, r->w2, r->w3);
    smk_line(s, "rx_clear", SMK_OK, "part=%s trials=%u landed=%" PRIu32
             " lost=%" PRIu32 " kept=%" PRIu32 " %s", part,
             (unsigned)DW1000_PROBE_SMOKE_RXCLR_TRIALS, r->landed, r->lost,
             r->kept, words);
}

/* rx_clear's `release` part: whether a buffer the host toggled off with
 * its swinging bits still set holds the interrupt line up once the host
 * comes back onto it, the pointers aligned, nothing pending and the
 * receiver off. A trial lets B land, enables again, writes the clear
 * without the swinging bits and toggles off B's buffer, lets C land in
 * the other, clears it in full with the receiver off and toggles back
 * onto B's buffer; then RXFCG alone is unmasked, and the status word and
 * the pin are read. IRQS or the pin high: B's flags outlived the toggle
 * and stand until an enable into that buffer. Both low: they went with
 * the toggle. SYS_MASK is put back from the driver's copy. */
struct smk_rxrel {
    uint32_t landed, irqs, pin;
    uint32_t after_irqs, after_pin;   /* clear_up: after the clear     */
    int      pin_read;          /* the port reads the line: 1, else 0 */
    uint32_t w, w_after;        /* the first landed trial's words     */
};

/* How a release trial runs: `release` as above; `release_rxoff` clears
 * B's buffer in full with the receiver off before the first toggle, so
 * that buffer holds no flag of its own when the host comes back (IRQS
 * then high says the chip's live record of C raises it, low that the
 * buffer's own flags did); `clear_up` is `release`, then a full clear in
 * the line-high state and IRQS and the pin read again (low says a status
 * clear is enough to let the line fall). */
enum smk_rxrel_mode { SMK_REL, SMK_REL_RXOFF, SMK_REL_CLEAR };

static void
smk_rxclr_release(dw1000_t *dw, struct smk_rxrel *r, enum smk_rxrel_mode m)
{
    r->pin_read = _dw1000_ioline_get(dw->config->irq) >= 0;
    for (uint32_t i = 0; i < DW1000_PROBE_SMOKE_RXCLR_TRIALS; i++) {
        uint32_t st0, stb, stc, w;

        dw1000_txrx_off(dw);
        st0 = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
        _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                            DW1000_FLG_SYS_CTRL_RXENAB);
        if (!smk_rxclr_landed(dw, st0, &stb))
            continue;
        if (m == SMK_REL_RXOFF) {
            /* B's buffer cleared with the receiver off, where the clear
             * takes, then the toggle, then the enable for C. */
            _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
                                DW1000_MSK_SYS_STATUS_ALL_RX_GOOD);
            _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, 3,
                               1 << (DW1000_SFT_SYS_CTRL_HRBPT - 24));
            stb = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
                                     DW1000_OFF_NONE);
            _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                                DW1000_FLG_SYS_CTRL_RXENAB);
        } else {
            _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                                DW1000_FLG_SYS_CTRL_RXENAB);
            _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
                                DW1000_MSK_SYS_STATUS_ALL_RX_GOOD &
                                ~SMK_RXCLR_SWING);
            _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, 3,
                               1 << (DW1000_SFT_SYS_CTRL_HRBPT - 24));
        }
        if (!smk_rxclr_landed(dw, stb, &stc))
            continue;
        _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
                            DW1000_MSK_SYS_STATUS_ALL_RX_GOOD);
        _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, 3,
                           1 << (DW1000_SFT_SYS_CTRL_HRBPT - 24));
        _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE,
                            DW1000_FLG_SYS_MASK_MRXFCG);
        w = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
        if (r->pin_read && smk_irq_wait(dw, 1) == 1)
            r->pin++;
        if (m == SMK_REL_CLEAR) {
            uint32_t wa;

            _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
                                DW1000_MSK_SYS_STATUS_ALL_RX_GOOD);
            wa = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
                                    DW1000_OFF_NONE);
            if (r->pin_read && smk_irq_wait(dw, 0) == 1)
                r->after_pin++;
            if (wa & DW1000_FLG_SYS_STATUS_IRQS)
                r->after_irqs++;
            if (r->landed == 0)
                r->w_after = wa;
        }
        _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE,
                            dw1000_interrupt_get_mask(dw));
        if (r->landed++ == 0)
            r->w = w;
        if (w & DW1000_FLG_SYS_STATUS_IRQS)
            r->irqs++;
    }
    /* A rise latched a wake-up: taken, so no role finds it stale. */
    (void)dw1000_wait(0);
}

/* rx_clear's `decode` part: how long after a frame's end on the air the
 * chip says it is in (RXDFR), the time a receiver is idle before any host
 * can know. A trial enables the receiver and polls SYS_STATUS until RXDFR
 * sets, reads SYS_TIME at once, then the frame's RMARKER (RX_STAMP with
 * the receive antenna delay put back) and length: the end is the RMARKER
 * and the air after it. The resolution is one status read and the
 * SYS_TIME read; a time before the end is counted in `other`. */
struct smk_rxdec {
    uint32_t landed, other;
    uint32_t us[DW1000_PROBE_SMOKE_RXCLR_TRIALS];
};

static void
smk_rxclr_decode(dw1000_t *dw, struct smk_rxdec *r)
{
    const uint64_t mask = (UINT64_C(1) << DW1000_TIME_CLOCK_BITS) - 1;

    for (uint32_t i = 0; i < DW1000_PROBE_SMOKE_RXCLR_TRIALS; i++) {
        const dw1000_time_t deadline = dw1000_now() +
                                       DW1000_PROBE_SMOKE_RXCLR_WAIT_US;
        uint32_t st;
        bool     in = false;

        dw1000_txrx_off(dw);
        _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                            DW1000_FLG_SYS_CTRL_RXENAB);
        do {
            st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
                                    DW1000_OFF_NONE);
            if (st & DW1000_FLG_SYS_STATUS_RXDFR) {
                in = true;
                break;
            }
        } while (dw1000_now() < deadline);
        if (!in)
            continue;
        const uint64_t now    = dw1000_get_system_time(dw);
        const uint64_t rx     = dw1000_rx_get_rmarker_time(dw);
        const size_t   length = dw1000_rx_get_frame_length(dw);
        const uint64_t end    = rx + dw->config->rx_antenna_delay +
                                dw1000_tx_get_frame_airtime(dw, length) -
                                dw1000_tx_get_preamble_airtime(dw);
        const uint64_t ticks  = (now - end) & mask;

        if (ticks > mask / 2) {
            r->other++;
            continue;
        }
        r->us[r->landed++] = (uint32_t)((ticks * 1000000u) /
                                        DW1000_TIME_CLOCK_HZ);
    }
}

/* rx_clear's `off` part: whether a TRXOFF and a clear of every event with
 * both buffers held release them. A trial lets B land, enables again,
 * lets C land (both buffers held), writes the off (smk_rxclr_raw_off()),
 * enables again and waits for a frame D: an overrun (RXOVRR) says both
 * are still held, a frame landed (ICRBP moved, no RXOVRR) that the off
 * released them. A measurement of the chip, not of the driver, whose
 * dw1000_txrx_off() gives both buffers back there. */
struct smk_rxoff {
    uint32_t landed, overrun, free, none;
    uint32_t w1, w2;            /* the first landed trial's: after the
                                   off, and after D                     */
};

static bool
smk_rxclr_next(dw1000_t *dw, uint32_t from, uint32_t *st)
{
    const dw1000_time_t deadline = dw1000_now() +
                                   DW1000_PROBE_SMOKE_RXCLR_WAIT_US;

    do {
        *st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
        if ((*st & DW1000_FLG_SYS_STATUS_RXOVRR) ||
            ((*st ^ from) & DW1000_FLG_SYS_STATUS_ICRBP))
            return true;
    } while (dw1000_now() < deadline);
    return false;
}

/* The register writes of the off the part measures: SYS_MASK 0, TRXOFF,
 * a clear of every transmit and receive event, the buffer pointers
 * aligned unless a frame shows (one status read, HRBPT if they are
 * apart with no RXFCG nor RXDFR), SYS_MASK back without the swinging
 * group. No HRBPT with the pointers on one buffer: what is measured is
 * whether the off alone releases both buffers. The driver's own state
 * is not touched. */
static void
smk_rxclr_raw_off(dw1000_t *dw)
{
    const uint32_t swing = DW1000_FLG_SYS_MASK_MRXDFR |
                           DW1000_FLG_SYS_MASK_MRXFCG |
                           DW1000_FLG_SYS_MASK_MRXFCE |
                           DW1000_FLG_SYS_MASK_MLDEDONE;
    uint32_t st;

    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE, 0);
    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                       DW1000_FLG_SYS_CTRL_TRXOFF);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
                        DW1000_MSK_SYS_STATUS_ALL_TX     |
                        DW1000_MSK_SYS_STATUS_ALL_RX_ERR |
                        DW1000_MSK_SYS_STATUS_ALL_RX_TO  |
                        DW1000_MSK_SYS_STATUS_ALL_RX_GOOD);
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if ((((st & DW1000_FLG_SYS_STATUS_ICRBP) != 0) !=
         ((st & DW1000_FLG_SYS_STATUS_HSRBP) != 0)) &&
        !(st & (DW1000_FLG_SYS_STATUS_RXFCG | DW1000_FLG_SYS_STATUS_RXDFR)))
        _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, 3,
                           (1 << (DW1000_SFT_SYS_CTRL_HRBPT - 24)));
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE,
                        dw->sys_mask & ~swing);
}

static void
smk_rxclr_off(dw1000_t *dw, struct smk_rxoff *r)
{
    for (uint32_t i = 0; i < DW1000_PROBE_SMOKE_RXCLR_TRIALS; i++) {
        uint32_t st0, stb, stc, off, d;

        smk_rxclr_raw_off(dw);
        st0 = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
        _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                            DW1000_FLG_SYS_CTRL_RXENAB);
        if (!smk_rxclr_landed(dw, st0, &stb))
            continue;
        _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                            DW1000_FLG_SYS_CTRL_RXENAB);
        if (!smk_rxclr_landed(dw, stb, &stc))
            continue;
        smk_rxclr_raw_off(dw);
        off = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
        _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                            DW1000_FLG_SYS_CTRL_RXENAB);
        const bool came = smk_rxclr_next(dw, off, &d);
        if (r->landed++ == 0) {
            r->w1 = off;
            r->w2 = d;
        }
        if (!came)
            r->none++;
        else if (d & DW1000_FLG_SYS_STATUS_RXOVRR)
            r->overrun++;
        else
            r->free++;
    }
}

static void
smk_rxrel_line(struct smk *s, const char *part, const struct smk_rxrel *r,
               bool after)
{
    char pin[16] = "-", apin[16] = "-", tail[96] = "";

    if (r->landed == 0) {
        smk_line(s, "rx_clear", SMK_OK, "part=%s trials=%u landed=0 irqs=-"
                 " pin=- w=-%s", part,
                 (unsigned)DW1000_PROBE_SMOKE_RXCLR_TRIALS,
                 after ? " after_irqs=- after_pin=- w_after=-" : "");
        return;
    }
    if (r->pin_read) {
        snprintf(pin, sizeof(pin), "%" PRIu32, r->pin);
        snprintf(apin, sizeof(apin), "%" PRIu32, r->after_pin);
    }
    if (after)
        snprintf(tail, sizeof(tail), " after_irqs=%" PRIu32 " after_pin=%s"
                 " w_after=0x%08" PRIx32, r->after_irqs, apin, r->w_after);
    smk_line(s, "rx_clear", SMK_OK, "part=%s trials=%u landed=%" PRIu32
             " irqs=%" PRIu32 " pin=%s w=0x%08" PRIx32 "%s", part,
             (unsigned)DW1000_PROBE_SMOKE_RXCLR_TRIALS, r->landed, r->irqs,
             pin, r->w, tail);
}

static enum smk_result
smk_rx_clear(struct smk *s)
{
    dw1000_t        *dw = s->dw;
    struct smk_rxclr full = { 0 }, narrow = { 0 };
    struct smk_rxrel release = { 0 }, rel_rxoff = { 0 }, clear_up = { 0 };
    struct smk_rxoff off = { 0 };
    struct smk_rxdec decode = { 0 };
    bool             sender;

    if (!dw->config->dblbuff || dw->config->rxauto) {
        smk_line(s, "rx_clear", SMK_SKIP, "trials=- landed=- lost=- kept=-"
                 " w1=- w2=- w3=- reason=%s",
                 !dw->config->dblbuff ? "single" : "rxauto");
        return SMK_SKIP;
    }
    sender = smk_rxclr_part(dw, DW1000_MSK_SYS_STATUS_ALL_RX_GOOD, &full);
    if (sender) {
        (void)smk_rxclr_part(dw, DW1000_MSK_SYS_STATUS_ALL_RX_GOOD &
                                 ~SMK_RXCLR_SWING, &narrow);
        smk_rxclr_release(dw, &release, SMK_REL);
        smk_rxclr_release(dw, &rel_rxoff, SMK_REL_RXOFF);
        smk_rxclr_release(dw, &clear_up, SMK_REL_CLEAR);
        smk_rxclr_decode(dw, &decode);
        smk_rxclr_off(dw, &off);
    }
    dw1000_txrx_off(dw);

    if (full.landed + narrow.landed == 0) {
        smk_line(s, "rx_clear", SMK_SKIP, "trials=%u landed=0 lost=- kept=-"
                 " w1=- w2=- w3=- reason=no-frames",
                 (unsigned)DW1000_PROBE_SMOKE_RXCLR_TRIALS);
        return SMK_SKIP;
    }
    smk_rxclr_line(s, "full", &full);
    smk_rxclr_line(s, "narrow", &narrow);
    smk_rxrel_line(s, "release", &release, false);
    smk_rxrel_line(s, "release_rxoff", &rel_rxoff, false);
    smk_rxrel_line(s, "clear_up", &clear_up, true);
    if (decode.landed > 0) {
        /* Insertion sort of at most DW1000_PROBE_SMOKE_RXCLR_TRIALS */
        for (uint32_t i = 1; i < decode.landed; i++)
            for (uint32_t j = i; j > 0 && decode.us[j - 1] > decode.us[j]; j--) {
                const uint32_t t = decode.us[j];
                decode.us[j] = decode.us[j - 1];
                decode.us[j - 1] = t;
            }
        smk_line(s, "rx_clear", SMK_OK, "part=decode trials=%u landed=%"
                 PRIu32 " other=%" PRIu32 " min_us=%" PRIu32 " median_us=%"
                 PRIu32 " max_us=%" PRIu32,
                 (unsigned)DW1000_PROBE_SMOKE_RXCLR_TRIALS, decode.landed,
                 decode.other, decode.us[0], decode.us[decode.landed / 2],
                 decode.us[decode.landed - 1]);
    } else
        smk_line(s, "rx_clear", SMK_OK, "part=decode trials=%u landed=0"
                 " other=%" PRIu32 " min_us=- median_us=- max_us=-",
                 (unsigned)DW1000_PROBE_SMOKE_RXCLR_TRIALS, decode.other);
    if (off.landed > 0)
        smk_line(s, "rx_clear", SMK_OK, "part=off trials=%u landed=%" PRIu32
                 " overrun=%" PRIu32 " free=%" PRIu32 " none=%" PRIu32
                 " w1=0x%08" PRIx32 " w2=0x%08" PRIx32,
                 (unsigned)DW1000_PROBE_SMOKE_RXCLR_TRIALS, off.landed,
                 off.overrun, off.free, off.none, off.w1, off.w2);
    else
        smk_line(s, "rx_clear", SMK_OK, "part=off trials=%u landed=0"
                 " overrun=- free=- none=- w1=- w2=-",
                 (unsigned)DW1000_PROBE_SMOKE_RXCLR_TRIALS);
    return SMK_OK;
}

static enum smk_result
smk_tempvbat(struct smk *s)
{
    int16_t  temp = 0;
    uint16_t vbat = 0;

    if (!dw1000_read_temp_vbat(s->dw, &temp, &vbat)) {
        smk_line(s, "tempvbat", SMK_FAIL, "temp_cdeg=- vbat_mv=-");
        return SMK_FAIL;
    }
    const bool in = temp >= DW1000_PROBE_SMOKE_TEMP_MIN_CDEG &&
                    temp <= DW1000_PROBE_SMOKE_TEMP_MAX_CDEG &&
                    vbat >= DW1000_PROBE_SMOKE_VBAT_MIN_MV &&
                    vbat <= DW1000_PROBE_SMOKE_VBAT_MAX_MV;
    const enum smk_result r = in ? SMK_OK : SMK_FAIL;

    smk_line(s, "tempvbat", r, "temp_cdeg=%d vbat_mv=%u", (int)temp,
             (unsigned)vbat);
    return r;
}


/*======================================================================*/
/* The run                                                              */
/*======================================================================*/

static void
smk_summary(struct smk *s)
{
    char line[DW1000_PROBE_RECORD_MAX];
    const struct dw1000_probe_smoke_result *r = s->result;

    snprintf(line, sizeof(line),
             "SMOKE result=%s checks=%" PRIu32 " ok=%" PRIu32 " failed=%"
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

struct dw1000_probe_smoke_result
dw1000_probe_smoke_run(dw1000_t *dw, const struct dw1000_probe_smoke_params *p,
                       const char *node_name,
                       void (*emit_line)(const char *line))
{
    struct dw1000_probe_smoke_result result = { 0 };
    struct smk s = {
        .dw = dw, .emit_line = emit_line, .result = &result,
        .origin = { .node = node_name, .role = DW1000_PROBE_ROLE_SMOKE,
                    .run = _dw1000_probe_run_id() },
    };

    /* Refused before the SETUP line: a refused run emits nothing. */
    if (p->count < 1 || p->count > DW1000_PROBE_SMOKE_COUNT_MAX) {
        result.refused = true;
        return result;
    }
    const uint32_t tenth = p->count / 10 > 0 ? p->count / 10 : 1;

    struct dw1000_probe_params ran;

    _dw1000_probe_params_for(&ran, dw, DW1000_PROBE_ROLE_SMOKE);
    ran.smoke = *p;
    dw1000_probe_setup_emit(dw, &ran, node_name,
                            p->tx ? DW1000_PROBE_SEND_IMMEDIATE
                                  : DW1000_PROBE_SEND_NONE, false, 0);
    dw1000_txrx_off(dw);

    smk_count(&s, smk_reset(&s));
    dw1000_txrx_off(dw);
    smk_speed(&s, true);
    smk_count(&s, smk_spi_read(&s, "spi_read speed=high", p->count));
    smk_count(&s, smk_spi_rw(&s, "spi_write speed=high", smk_short_regs,
                             SMK_NREGS(smk_short_regs)));
    smk_count(&s, smk_spi_rw(&s, "spi_long speed=high", smk_long_regs,
                             SMK_NREGS(smk_long_regs)));
    smk_count(&s, smk_speeds(&s, tenth));
    if (s.ready) {
        smk_count(&s, smk_spi_rx(&s, p->count));
        smk_count(&s, smk_spi_tx(&s, p->count, p->tx));
        smk_count(&s, smk_rx_clear(&s));
        smk_count(&s, smk_irq(&s));
        smk_count(&s, smk_clock(&s));
        smk_count(&s, smk_tempvbat(&s));
    } else {
        /* A chip not identified after reset runs the bus checks above,
         * which need nothing of it but the bus; the ones below drive the
         * radio, the event mask or the SAR of an initialised chip, and
         * would only restate reset's failure. */
        smk_count(&s, smk_no_init(&s, "spi_rx", "count=- bad=- ones=-"
                                  " zeros=- other=- rearms=- frames=-"));
        smk_count(&s, smk_no_init(&s, "spi_tx", "count=- bad=- ones=-"
                                  " zeros=- other=- frames=- lost=-"));
        smk_count(&s, smk_no_init(&s, "rx_clear", "trials=- landed=-"
                                  " lost=- kept=- w1=- w2=- w3=-"));
        smk_count(&s, smk_no_init(&s, "irq", "pin=- cplock=- high=-"
                                  " low=-"));
        smk_count(&s, smk_no_init(&s, "clock", "host_us=- chip_us=-"
                                  " ppm=- limit_ppm=- bracket_us=-"));
        smk_count(&s, smk_no_init(&s, "tempvbat", "temp_cdeg=-"
                                  " vbat_mv=-"));
    }
    smk_summary(&s);
    return result;
}
