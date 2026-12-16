/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The rxclear role: what a status clear does to a frame that completed
 * after its receiver enable, both buffers held, one RXCLEAR line per
 * part. See <dw1000/probe/rxclear.h> for the contract and
 * probe/DESIGN.md, "The rxclear role", for what each part measures.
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
#include <dw1000/probe/rxclear.h>
#include <dw1000/probe/run.h>

#include "fmt.h"
#include "run_impl.h"

/* How long the interrupt line is given to follow, and how often it is
 * read meanwhile. */
#define RXC_IRQ_WAIT_US  10000u
#define RXC_IRQ_POLL_US  100u

struct rxc {
    dw1000_t                   *dw;
    struct dw1000_probe_origin  origin;
    void                      (*emit_line)(const char *line);
};

/* One line: `RXCLEAR <body> result=ok` and the origin; @p skip for a
 * run that measured nothing. */
__attribute__((format(printf, 3, 4))) static void
rxc_say(struct rxc *s, bool skip, const char *fmt, ...)
{
    char    body[DW1000_PROBE_RECORD_MAX / 2];
    char    line[DW1000_PROBE_RECORD_MAX];
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(body, sizeof(body), fmt, ap);
    va_end(ap);
    snprintf(line, sizeof(line),
             "RXCLEAR %s result=%s node=%s role=" DW1000_PROBE_ROLE_FMT
             " run=%s", body, skip ? "skip" : "ok", fmt_str(s->origin.node),
             DW1000_PROBE_ROLE_ARGS(s->origin.role), fmt_str(s->origin.run));
    s->emit_line(line);
}

#define rxc_line(s, ...) rxc_say((s), false, __VA_ARGS__)

/* The line's level once it reads @p want, or as it last read after
 * RXC_IRQ_WAIT_US. */
static int
rxc_irq_wait(dw1000_t *dw, int want)
{
    const dw1000_time_t deadline = dw1000_now() + RXC_IRQ_WAIT_US;
    int level;

    while ((level = _dw1000_ioline_get(dw->config->irq)) != want &&
           dw1000_now() < deadline)
        dw1000_sleep(RXC_IRQ_POLL_US);
    return level;
}

/* `full` and `narrow`: what the event pass's status clear does to a frame that
 * completed after its receiver enable. Double buffered with RXAUTR
 * clear, a trial lets frame B land, enables the receiver again without
 * reading B (the pass's in-pass RXENAB), lets frame C land, which leaves
 * both buffers held and the chip idle, then writes a clear and toggles
 * the host pointer onto C. W1 is the status word before the clear, W2
 * after it, W3 after the toggle: C is lost when W3 shows no RXFCG, the
 * bench's stalled receiver (pointers apart, nothing to report), and kept
 * when it does. Two parts of the same trials: `full` writes the pass's
 * clear of every good-frame bit, `narrow` leaves out the four that swing
 * with the buffer (RXDFR, RXFCG, LDEDONE, RXFCE). Measured, not judged;
 * with no sender the run measures nothing. Driven on the registers, the
 * driver's state untouched, and left as dw1000_txrx_off() leaves it. */
static bool
rxc_landed(dw1000_t *dw, uint32_t from, uint32_t *st)
{
    const dw1000_time_t deadline = dw1000_now() +
                                   DW1000_PROBE_RXCLEAR_WAIT_US;

    do {
        *st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
        if ((*st ^ from) & DW1000_FLG_SYS_STATUS_ICRBP)
            return true;
    } while (dw1000_now() < deadline);
    return false;
}

#define RXC_SWING (DW1000_FLG_SYS_STATUS_RXDFR   | \
                   DW1000_FLG_SYS_STATUS_RXFCG   | \
                   DW1000_FLG_SYS_STATUS_LDEDONE | \
                   DW1000_FLG_SYS_STATUS_RXFCE)

struct rxc_clr {
    uint32_t landed, lost, kept;
    uint32_t w1, w2, w3;        /* the first landed trial's */
};

/* One part's trials, @p clear the bits its clear writes. False when the
 * first trial's first frame never came: no sender. */
static bool
rxc_part(dw1000_t *dw, uint32_t clear, struct rxc_clr *r)
{
    for (uint32_t i = 0; i < DW1000_PROBE_RXCLEAR_TRIALS; i++) {
        uint32_t st0, stb, a, b, c;

        dw1000_txrx_off(dw);
        st0 = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
        _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                            DW1000_FLG_SYS_CTRL_RXENAB);
        if (!rxc_landed(dw, st0, &stb)) {
            if (i == 0)
                return false;
            continue;
        }
        _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                            DW1000_FLG_SYS_CTRL_RXENAB);
        if (!rxc_landed(dw, stb, &a))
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
rxc_line_clr(struct rxc *s, const char *part, const struct rxc_clr *r)
{
    char words[64] = "w1=- w2=- w3=-";

    if (r->landed > 0)
        snprintf(words, sizeof(words), "w1=0x%08" PRIx32 " w2=0x%08" PRIx32
                 " w3=0x%08" PRIx32, r->w1, r->w2, r->w3);
    rxc_line(s, "part=%s trials=%u landed=%" PRIu32
             " lost=%" PRIu32 " kept=%" PRIu32 " %s", part,
             (unsigned)DW1000_PROBE_RXCLEAR_TRIALS, r->landed, r->lost,
             r->kept, words);
}

/* The `release` part: whether a buffer the host toggled off with
 * its swinging bits still set holds the interrupt line up once the host
 * comes back onto it, the pointers aligned, nothing pending and the
 * receiver off. A trial lets B land, enables again, writes the clear
 * without the swinging bits and toggles off B's buffer, lets C land in
 * the other, clears it in full with the receiver off and toggles back
 * onto B's buffer; then RXFCG alone is unmasked, and the status word and
 * the pin are read. IRQS or the pin high: B's flags outlived the toggle
 * and stand until an enable into that buffer. Both low: they went with
 * the toggle. SYS_MASK is put back from the driver's copy. */
struct rxc_rel {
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
enum rxc_rel_mode { RXC_REL, RXC_REL_RXOFF, RXC_REL_CLEAR };

static void
rxc_release(dw1000_t *dw, struct rxc_rel *r, enum rxc_rel_mode m)
{
    r->pin_read = _dw1000_ioline_get(dw->config->irq) >= 0;
    for (uint32_t i = 0; i < DW1000_PROBE_RXCLEAR_TRIALS; i++) {
        uint32_t st0, stb, stc, w;

        dw1000_txrx_off(dw);
        st0 = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
        _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                            DW1000_FLG_SYS_CTRL_RXENAB);
        if (!rxc_landed(dw, st0, &stb))
            continue;
        if (m == RXC_REL_RXOFF) {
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
                                ~RXC_SWING);
            _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, 3,
                               1 << (DW1000_SFT_SYS_CTRL_HRBPT - 24));
        }
        if (!rxc_landed(dw, stb, &stc))
            continue;
        _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
                            DW1000_MSK_SYS_STATUS_ALL_RX_GOOD);
        _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, 3,
                           1 << (DW1000_SFT_SYS_CTRL_HRBPT - 24));
        _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE,
                            DW1000_FLG_SYS_MASK_MRXFCG);
        w = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
        if (r->pin_read && rxc_irq_wait(dw, 1) == 1)
            r->pin++;
        if (m == RXC_REL_CLEAR) {
            uint32_t wa;

            _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
                                DW1000_MSK_SYS_STATUS_ALL_RX_GOOD);
            wa = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
                                    DW1000_OFF_NONE);
            if (r->pin_read && rxc_irq_wait(dw, 0) == 1)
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

/* The `decode` part: how long after a frame's end on the air the
 * chip says it is in (RXDFR), the time a receiver is idle before any host
 * can know. A trial enables the receiver and polls SYS_STATUS until RXDFR
 * sets, reads SYS_TIME at once, then the frame's RMARKER (RX_STAMP with
 * the receive antenna delay put back) and length: the end is the RMARKER
 * and the air after it. The resolution is one status read and the
 * SYS_TIME read; a time before the end is counted in `other`. */
struct rxc_dec {
    uint32_t landed, other;
    uint32_t us[DW1000_PROBE_RXCLEAR_TRIALS];
};

static void
rxc_decode(dw1000_t *dw, struct rxc_dec *r)
{
    const uint64_t mask = (UINT64_C(1) << DW1000_TIME_CLOCK_BITS) - 1;

    for (uint32_t i = 0; i < DW1000_PROBE_RXCLEAR_TRIALS; i++) {
        const dw1000_time_t deadline = dw1000_now() +
                                       DW1000_PROBE_RXCLEAR_WAIT_US;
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

/* The `off` part: whether a TRXOFF and a clear of every event with
 * both buffers held release them. A trial lets B land, enables again,
 * lets C land (both buffers held), writes the off (rxc_raw_off()),
 * enables again and waits for a frame D: an overrun (RXOVRR) says both
 * are still held, a frame landed (ICRBP moved, no RXOVRR) that the off
 * released them. A measurement of the chip, not of the driver, whose
 * dw1000_txrx_off() gives both buffers back there. */
struct rxc_off {
    uint32_t landed, overrun, free, none;
    uint32_t w1, w2;            /* the first landed trial's: after the
                                   off, and after D                     */
};

static bool
rxc_next(dw1000_t *dw, uint32_t from, uint32_t *st)
{
    const dw1000_time_t deadline = dw1000_now() +
                                   DW1000_PROBE_RXCLEAR_WAIT_US;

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
rxc_raw_off(dw1000_t *dw)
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
rxc_off(dw1000_t *dw, struct rxc_off *r)
{
    for (uint32_t i = 0; i < DW1000_PROBE_RXCLEAR_TRIALS; i++) {
        uint32_t st0, stb, stc, off, d;

        rxc_raw_off(dw);
        st0 = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
        _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                            DW1000_FLG_SYS_CTRL_RXENAB);
        if (!rxc_landed(dw, st0, &stb))
            continue;
        _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                            DW1000_FLG_SYS_CTRL_RXENAB);
        if (!rxc_landed(dw, stb, &stc))
            continue;
        rxc_raw_off(dw);
        off = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
        _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
                            DW1000_FLG_SYS_CTRL_RXENAB);
        const bool came = rxc_next(dw, off, &d);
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
rxc_rel_line(struct rxc *s, const char *part, const struct rxc_rel *r,
               bool after)
{
    char pin[16] = "-", apin[16] = "-", tail[96] = "";

    if (r->landed == 0) {
        rxc_line(s, "part=%s trials=%u landed=0 irqs=-"
                 " pin=- w=-%s", part,
                 (unsigned)DW1000_PROBE_RXCLEAR_TRIALS,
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
    rxc_line(s, "part=%s trials=%u landed=%" PRIu32
             " irqs=%" PRIu32 " pin=%s w=0x%08" PRIx32 "%s", part,
             (unsigned)DW1000_PROBE_RXCLEAR_TRIALS, r->landed, r->irqs,
             pin, r->w, tail);
}


/* The decode part's line: its times sorted, the median the middle one. */
static void
rxc_dec_line(struct rxc *s, struct rxc_dec *d)
{
    if (d->landed == 0) {
        rxc_line(s, "part=decode trials=%u landed=0 other=%" PRIu32
                 " min_us=- median_us=- max_us=-",
                 (unsigned)DW1000_PROBE_RXCLEAR_TRIALS, d->other);
        return;
    }
    /* Insertion sort of at most DW1000_PROBE_RXCLEAR_TRIALS */
    for (uint32_t i = 1; i < d->landed; i++)
        for (uint32_t j = i; j > 0 && d->us[j - 1] > d->us[j]; j--) {
            const uint32_t t = d->us[j];
            d->us[j]     = d->us[j - 1];
            d->us[j - 1] = t;
        }
    rxc_line(s, "part=decode trials=%u landed=%" PRIu32 " other=%" PRIu32
             " min_us=%" PRIu32 " median_us=%" PRIu32 " max_us=%" PRIu32,
             (unsigned)DW1000_PROBE_RXCLEAR_TRIALS, d->landed, d->other,
             d->us[0], d->us[dw1000_probe_rank(d->landed, 50) - 1],
             d->us[d->landed - 1]);
}

static void
rxc_off_line(struct rxc *s, const struct rxc_off *o)
{
    if (o->landed > 0)
        rxc_line(s, "part=off trials=%u landed=%" PRIu32 " overrun=%" PRIu32
                 " free=%" PRIu32 " none=%" PRIu32 " w1=0x%08" PRIx32
                 " w2=0x%08" PRIx32, (unsigned)DW1000_PROBE_RXCLEAR_TRIALS,
                 o->landed, o->overrun, o->free, o->none, o->w1, o->w2);
    else
        rxc_line(s, "part=off trials=%u landed=0 overrun=- free=- none=-"
                 " w1=- w2=-", (unsigned)DW1000_PROBE_RXCLEAR_TRIALS);
}

const char *
dw1000_probe_rxclear_skip_name(enum dw1000_probe_rxclear_skip skip)
{
    switch (skip) {
    case DW1000_PROBE_RXCLEAR_SKIP_NONE:      return "-";
    case DW1000_PROBE_RXCLEAR_SKIP_SINGLE:    return "single";
    case DW1000_PROBE_RXCLEAR_SKIP_RXAUTO:    return "rxauto";
    case DW1000_PROBE_RXCLEAR_SKIP_NO_FRAMES: return "no-frames";
    }
    return "invalid";
}

/* Every part's trials, the sender sighted in the first. False, nothing
 * measured, when the first trial's first frame never came. */
static bool
rxc_measure(struct rxc *s, struct dw1000_probe_rxclear_result *r)
{
    dw1000_t      *dw = s->dw;
    struct rxc_clr full = { 0 }, narrow = { 0 };
    struct rxc_rel release = { 0 }, rel_rxoff = { 0 }, clear_up = { 0 };
    struct rxc_off off = { 0 };
    struct rxc_dec decode = { 0 };

    if (!rxc_part(dw, DW1000_MSK_SYS_STATUS_ALL_RX_GOOD, &full)) {
        dw1000_txrx_off(dw);
        return false;
    }
    (void)rxc_part(dw, DW1000_MSK_SYS_STATUS_ALL_RX_GOOD & ~RXC_SWING,
                   &narrow);
    rxc_release(dw, &release, RXC_REL);
    rxc_release(dw, &rel_rxoff, RXC_REL_RXOFF);
    rxc_release(dw, &clear_up, RXC_REL_CLEAR);
    rxc_decode(dw, &decode);
    rxc_off(dw, &off);
    dw1000_txrx_off(dw);

    /* A sender sighted is a run that measured, whatever landed: one whose
     * frames come further apart than a wait lands no clear trial, and
     * its parts' lines say so. */
    rxc_line_clr(s, "full", &full);
    rxc_line_clr(s, "narrow", &narrow);
    rxc_rel_line(s, "release", &release, false);
    rxc_rel_line(s, "release_rxoff", &rel_rxoff, false);
    rxc_rel_line(s, "clear_up", &clear_up, true);
    rxc_dec_line(s, &decode);
    rxc_off_line(s, &off);
    r->parts  = DW1000_PROBE_RXCLEAR_PARTS;
    r->landed = full.landed + narrow.landed + release.landed +
                rel_rxoff.landed + clear_up.landed + decode.landed +
                off.landed;
    return true;
}

struct dw1000_probe_rxclear_result
dw1000_probe_rxclear_run(dw1000_t *dw, const char *node_name,
                         void (*emit_line)(const char *line))
{
    struct dw1000_probe_rxclear_result result = { 0 };
    struct rxc s = {
        .dw = dw, .emit_line = emit_line,
        .origin = { .node = node_name, .role = DW1000_PROBE_ROLE_RXCLEAR,
                    .run = _dw1000_probe_run_id() },
    };
    struct dw1000_probe_params ran;

    _dw1000_probe_params_for(&ran, dw, DW1000_PROBE_ROLE_RXCLEAR);
    dw1000_probe_setup_emit(dw, &ran, node_name, DW1000_PROBE_SEND_NONE,
                            false, 0);
    dw1000_txrx_off(dw);

    if (!dw->config->dblbuff || dw->config->rxauto) {
        result.skip = !dw->config->dblbuff ? DW1000_PROBE_RXCLEAR_SKIP_SINGLE
                                           : DW1000_PROBE_RXCLEAR_SKIP_RXAUTO;
        rxc_say(&s, true, "trials=- landed=- lost=- kept=- w1=- w2=- w3=-"
                " reason=%s", dw1000_probe_rxclear_skip_name(result.skip));
    } else if (!rxc_measure(&s, &result)) {
        result.skip = DW1000_PROBE_RXCLEAR_SKIP_NO_FRAMES;
        rxc_say(&s, true, "trials=%u landed=0 lost=- kept=- w1=- w2=- w3=-"
                " reason=no-frames", (unsigned)DW1000_PROBE_RXCLEAR_TRIALS);
    }
    _dw1000_probe_end_emit(emit_line, &s.origin,
                           "result=%s reason=%s parts=%" PRIu32 " landed=%"
                           PRIu32, result.skip ? "skip" : "ok",
                           dw1000_probe_rxclear_skip_name(result.skip),
                           result.parts, result.landed);
    return result;
}
