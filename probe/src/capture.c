/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The capture every role reads, exchange.c's and solo.c's alike: the
 * event pass the roles run on their thread, the probe's four radio
 * callbacks (<dw1000/probe/callbacks.h>), the ring they fill and the
 * counts they keep (see capture.h).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <dw1000/dw1000.h>
#include <dw1000/probe/callbacks.h>
#include <dw1000/probe/osal.h>

#include "capture.h"


/*======================================================================*/
/* The event pass, on the role's thread                                 */
/*======================================================================*/

/* The interrupts the chip holds enabled, read back when a role starts. */
static uint32_t events_mask;

void
_dw1000_probe_events_start(dw1000_t *dw)
{
    events_mask = dw1000_interrupt_get_mask(dw);
}

/* The interrupt line is edge-triggered on the hosts the probe runs on
 * (a GPIO edge, the emulation's low-to-high transition), and the chip
 * holds it high while an unmasked status bit is set: an event landing
 * during the pass would keep it high and raise no edge. Masked for the
 * pass, the line drops; unmasked after, it rises again, a fresh edge,
 * if anything is still pending. */
void
_dw1000_probe_events_pass(dw1000_t *dw)
{
    dw1000_interrupt(dw, events_mask, false);
    dw1000_process_events(dw);
    dw1000_interrupt(dw, events_mask, true);
}

/* The pass runs on a timeout too: it costs a few SPI transactions, and
 * it covers an interrupt whose edge was missed. A wait with a send due
 * at its end cannot afford those transactions on every timeout: it runs
 * the pass while a send is still pending, a completion's edge being the
 * one a send cannot do without, and otherwise once a tick has gone by
 * (solo.c, sampler_wait_until()). */
bool
_dw1000_probe_latch_wait(dw1000_time_t deadline)
{
    const dw1000_time_t now  = dw1000_now();
    const uint64_t      left = deadline > now ? deadline - now : 0;

    return dw1000_wait(left < UINT32_MAX ? (uint32_t)left : UINT32_MAX);
}

bool
_dw1000_probe_events_wait(dw1000_t *dw, dw1000_time_t deadline)
{
    const bool woke = _dw1000_probe_latch_wait(deadline);

    _dw1000_probe_events_pass(dw);
    return woke;
}

void
_dw1000_probe_events_poll(dw1000_t *dw)
{
    if (dw1000_wait(0))
        _dw1000_probe_events_pass(dw);
}

void
_dw1000_probe_events_sleep(dw1000_t *dw, dw1000_time_t until)
{
    while (dw1000_now() < until)
        _dw1000_probe_events_wait(dw, until);
}


/*======================================================================*/
/* Capture: filled by the radio event callbacks                         */
/*======================================================================*/

/* The counters are plain, not atomic: the only writer is the
 * probe's radio callback, called from inside
 * dw1000_process_events(), which only the role's own thread calls, and
 * every reader below is that thread. */

/* Frames are held in a ring, not in a single slot.
 *
 * The exchange is a sequence of waits with gaps between them, and a peer
 * that answers during a gap used to be lost: one slot held only the
 * newest frame, and frame_wait() wrote off everything from the gap
 * without looking at it. That cost an entire pairing: a Unix initiator
 * against a board responder resolved 0 of 20, every run, because its
 * REPORT arrived about 110 us after its FINAL while the responder took
 * some 240 us to get back into a wait. The frame had been received
 * perfectly and was sitting in the slot when it was discarded.
 *
 * Four entries is not a tuned number. It is "more than the one frame a
 * two-node exchange can produce in a gap", with room for a burst, at
 * ~170 bytes each. */
#define RX_RING 4u

static struct rx_capture rx_ring[RX_RING];
static uint32_t          rx_frame_seq;   /* frames captured, monotonic */
static uint32_t          tx_done_seq;
static uint32_t          rx_error_seq;   /* frames the chip rejected     */
static uint32_t          rx_ovrr_seq;    /* receiver overruns (RXOVRR)   */

/* Called from rx_ok, before the receiver is re-armed: single buffered,
 * a restart is free to disturb the frame data, its RMARKER time and its
 * power estimate, all three read here. */
static void
capture_rx_frame(dw1000_t *dw, size_t length)
{
    struct rx_capture *slot = &rx_ring[rx_frame_seq % RX_RING];
    size_t copy_len = length < sizeof(slot->data) ? length : sizeof(slot->data);

    dw1000_rx_read_frame_data(dw, slot->data, copy_len, 0);
    slot->length  = length;
    slot->rx_time = dw1000_rx_get_rmarker_time(dw);
    dw1000_rx_get_power_estimate(dw, &slot->power_signal_dbm,
                                 &slot->power_firstpath_dbm);
    /* Both clock offset estimates here, inside rx_ok, for the reason the
     * driver gives: double buffered, the carrier integrator is not in
     * the swinging set, and only the driver's sample of it is this
     * frame's by the time a wait looks at the ring. */
    dw1000_rx_get_time_tracking(dw, &slot->ttck_offset, &slot->ttck_interval);
    slot->carrier_drift = dw1000_rx_get_carrier_drift(dw);
    /* Here for the same reason: DRX_RXPACC_NOSAT is the driver's
     * sample of this frame only until rx_ok returns. */
    dw1000_rx_get_diagnostics(dw, &slot->diag);
    /* Published last: a consumer reads the entry only once the count
     * that indexes it has advanced past it. */
    rx_frame_seq++;
}

/*======================================================================*/
/* Radio event callbacks                                                */
/*======================================================================*/

/* Capture (for the roles) then re-arm, never the other way round: a
 * restart is free to disturb the very registers the capture reads. They
 * run inside the role's own event pass, on its thread. */

/* tx --lead --io=rearm: the receiver re-armed from here, as the radio
 * stacks' own callbacks do, in place of the driver's keep-on. Set by
 * the tx role for its run alone; every other run leaves it false. */
static bool rearm_after_send;

void
_dw1000_probe_rearm_set(bool on)
{
    rearm_after_send = on;
}

void
dw1000_probe_cb_tx_done(dw1000_t *dw, uint32_t status)
{
    tx_done_seq++;

    /* A completion that came with a frame is re-armed by rx_ok. */
    if (rearm_after_send && !(status & DW1000_FLG_SYS_STATUS_RXFCG))
        dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
}

void
dw1000_probe_cb_rx_ok(dw1000_t *dw, uint32_t status, size_t length,
                      bool ranging)
{
    (void)status;
    (void)ranging;

    capture_rx_frame(dw, length);

    /* Double buffered, the driver has the receiver up again already. */
    if (rearm_after_send && !dw->config->dblbuff)
        dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
}

void
dw1000_probe_cb_rx_timeout(dw1000_t *dw, uint32_t status)
{
    (void)status;

    dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
}

void
dw1000_probe_cb_rx_error(dw1000_t *dw, uint32_t status)
{
    /* An overrun lost frames the chip had received well, while both
     * buffers were held: counted apart, or it would read as frames
     * rejected for a bad CRC, PHR or SFD. The rest is counted for the
     * rx role's account of what the chip rejected. */
    if (status & DW1000_FLG_SYS_STATUS_RXOVRR)
        rx_ovrr_seq++;
    else
        rx_error_seq++;
    dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
}

/* For probe/src/solo.c, whose roles count what the callbacks count; see
 * capture.h. Same rule as every reader in this file: the role's thread. */
uint32_t
_dw1000_probe_rx_count(void)
{
    return rx_frame_seq;
}

uint32_t
_dw1000_probe_tx_count(void)
{
    return tx_done_seq;
}

uint32_t
_dw1000_probe_rx_error_count(void)
{
    return rx_error_seq;
}

uint32_t
_dw1000_probe_rx_ovrr_count(void)
{
    return rx_ovrr_seq;
}

/* For frame_wait()'s walk of the ring; see capture.h. */
uint32_t
_dw1000_probe_rx_overrun(uint32_t upto)
{
    /* Compared as a difference, so the counters wrapping past
     * 2^32 does not read as a consumer ahead of the producer. */
    const uint32_t behind = rx_frame_seq - upto;

    return behind > RX_RING ? behind - RX_RING : 0;
}

void
_dw1000_probe_rx_frame_at(uint32_t seq, struct rx_capture *out)
{
    *out = rx_ring[seq % RX_RING];
}
