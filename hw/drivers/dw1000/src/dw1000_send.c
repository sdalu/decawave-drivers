/*
 * Copyright (c) 2018-2024
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <stdarg.h>
#include <string.h>

#include "dw1000/osal.h"
#include "dw1000/dw1000.h"
#include "dw1000/dw1000_send.h"


/*===========================================================================*/
/* Local functions                                                           */
/*===========================================================================*/

/* Whether the transmitter is free for another frame.
 *
 * Errata 1.4 §3.3 (TX-2): writing the TX buffer while a transmission is
 * in progress corrupts what is being transmitted, and the write happens
 * before anything here could refuse it. So the question is asked first,
 * before a single byte goes to the chip.
 *
 * The send functions document "the DW1000 is in IDLE state" as a
 * precondition, and the caller's word for it is not enough: a caller
 * that sends faster than the air allows would be accepted every time
 * and lose nearly every frame. Measured on the bench at 6.8 Mbps, a 27
 * byte frame sent every 0.15 ms against 0.17 ms of airtime delivers 1
 * frame out of 20000, silently, with every call returning success.
 *
 * The state (TX or TX_W4R, _dw1000_tx_pending()) is the driver's own
 * record of a send it started and has not seen reported done, so a free
 * transmitter costs no SPI at all. It leaves that state wherever a
 * transmission ends: a TXFRS seen by dw1000_process_events(),
 * dw1000_tx_clear_status_done() for a host that
 * polls instead, _dw1000_txrx_off() which stops the transmitter outright,
 * the late path of dw1000_tx_start(), and the soft reset. A host that
 * uses none of those never learns its frames went out either, and is the
 * host this refusal exists to tell.
 */
/* Whether the TRXOFF of the send's idle can wait for its TXSTRT
 * (_dw1000_tx_start_off()), the frame written with the receiver still
 * running, which UM 2.12 §3.5.2 (p. 30) allows: "if DW1000 is actively
 * receiving, data may be written to the TX_BUFFER while the receiver is
 * active". A transmitter off and settled, and nothing that has to be
 * written between the TRXOFF and the TXSTRT. Not:
 *
 * - a delayed send: its start is DX_TIME, not the TXSTRT write
 * - AUTOACK: the receiver may be sending an acknowledgement, and
 *   TX_BUFFER written during a transmission corrupts it (Errata TX-2)
 * - a frame past index 127, double buffered: Errata RX-1 is decided
 *   by a status read after the TRXOFF, before anything past index 127
 *   is written (_dw1000_tx_rx1_after_idle())
 * - the TX clock forced or a transmit wake standing: their release is
 *   the TRXOFF tail's, written after the TRXOFF
 */
static inline bool
_dw1000_tx_idle_deferrable(dw1000_t *dw, size_t length, int tx_mode)
{
    return ! (tx_mode & DW1000_TX_DELAYED_START)                &&
	   ! (dw->reg.sys_cfg & DW1000_FLG_SYS_CFG_AUTOACK)       &&
	   ! (dw->config->dblbuff && (length > 128))              &&
	   ! dw->tx_clk_forced && ! dw->tx_wake;
}

/* @p late, when not NULL: set when the idle is due and deferred to the
 * start (_dw1000_tx_idle_deferrable()), for a send of @p length octets
 * and @p tx_mode; the caller then starts with _dw1000_tx_start_off(). */
static inline bool
_dw1000_tx_idle(dw1000_t *dw, bool *idled, bool *late,
		size_t length, int tx_mode)
{
    *idled = false;
    if (late != NULL)
	*late = false;
    /* Pending: over, dropped, or on the air. The chip says which. A
     * completion standing unreported is consumed by this send, the
     * host having chosen to send again rather than process it (every
     * host here waits for or polls its completion first, so none
     * loses one); dw1000_tx_start() clears its flags. A send with no
     * flag may never have begun (_dw1000_tx_dropped()). Only a frame
     * on the air refuses, Errata TX-2 being the reason. */
    if (_dw1000_tx_on_air(dw))
	return false;
    /* IDLE, keeping the receiver's pending events, as dw1000_txrx_idle()
     * does, and only when the receiver may be up: after an RXENAB, after
     * WAIT4RESP, or with RXAUTR, which re-enables it behind the driver's
     * back. A host that idled already pays nothing more. */
    if (_dw1000_rx_up(dw) || dw->config->rxauto) {
	/* Took down only a receiver the state had up: with RXAUTR the
	 * idle is paid whatever the state says, but a receiver a frame
	 * left down is the pass's to put back, not the refusal's. */
	*idled = _dw1000_rx_up(dw);
	if ((late != NULL) &&
	    _dw1000_tx_idle_deferrable(dw, length, tx_mode))
	    *late = true;
	else
	    dw1000_txrx_idle(dw);
    }
    return true;
}

/* The start of an immediate send whose idle was deferred to it, or the
 * plain start */
static inline int
_dw1000_tx_start_late(dw1000_t *dw, int tx_mode, bool late)
{
    return late ? _dw1000_tx_start_off(dw, tx_mode)
		: _dw1000_tx_start(dw, tx_mode, NULL);
}

/* A refused send puts nothing on the air, so no completion follows to
 * put back a receiver the host wants: the policy's standing KEEP
 * (rx_keep_on), or a start recorded over an earlier send whose
 * completion this send took over (_dw1000_tx_idle()). Outside a pass
 * nothing else would, so it is put back here, whoever took it down:
 * this send, the host's own dw1000_txrx_idle(), or the send before.
 * Inside a pass only a receiver this send took down itself (@p idled),
 * under rx_keep_on and double buffered with a buffer free, is: any
 * other the pass holds down until its end, after every callback
 * (_dw1000_rx_restore()). Nothing on a refusal for
 * being busy, which never gets here, nor when the host has asked for no
 * receiver, nor single buffered over an unread frame, whose pass is
 * due. Returns @p rc. */
static int
_dw1000_tx_refused(dw1000_t *dw, bool idled, int rc)
{
    if (rc < 0)
	_dw1000_rx_restore(dw, idled);
    return rc;
}

/* Whether the chip holds a received frame the host has not read out.
 *
 * Double buffered only. An RXFCG or RXDFR standing is a frame completed
 * and not yet processed; the two pointers apart (ICRBP != HSRBP) is the
 * host's buffer holding one the chip has moved on from, and with both
 * buffers full they agree again but RXFCG stands. One SPI read, paid
 * only by a send long enough for Errata RX-1 to matter.
 */
static inline bool
_dw1000_rx_unread(dw1000_t *dw)
{
    const uint32_t status =
	_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    const bool ic   = status & DW1000_FLG_SYS_STATUS_ICRBP;
    const bool host = status & DW1000_FLG_SYS_STATUS_HSRBP;

    return (status & (DW1000_FLG_SYS_STATUS_RXFCG |
		      DW1000_FLG_SYS_STATUS_RXDFR)) || (ic != host);
}

/* The frame's length, or one past what the frame can carry at the first
 * segment that does not fit, that segment and the rest left unwritten:
 * summed unchecked, segments whose lengths wrap a size_t would add up to
 * a short frame and be sent. */
static inline size_t
_dw1000_tx_prepare_data_sendv(
	dw1000_t *dw, struct iovec *iovec, int iovcnt)
{
    const size_t capacity = dw1000_tx_get_frame_maxsize(dw);
    size_t       length   = 0;

    for ( ; iovcnt > 0 ; iovec++, iovcnt--) {
	if (iovec->iov_len > capacity - length)
	    return capacity + 1;
	dw1000_tx_write_frame_data(dw, iovec->iov_base, iovec->iov_len, length);
	length += iovec->iov_len;
    }

    return length;
}


/* The frame's length as _dw1000_tx_prepare_data_sendv() would write it,
 * one past what the frame can carry at the first segment that does not
 * fit, and nothing written: the checks run before any octet reaches
 * TX_BUFFER (Errata RX-1 is a write past index 127, whatever follows). */
static inline size_t
_dw1000_tx_iovec_length(dw1000_t *dw, const struct iovec *iovec, int iovcnt)
{
    const size_t capacity = dw1000_tx_get_frame_maxsize(dw);
    size_t       length   = 0;

    for ( ; iovcnt > 0 ; iovec++, iovcnt--) {
	if (iovec->iov_len > capacity - length)
	    return capacity + 1;
	length += iovec->iov_len;
    }
    return length;
}

static inline size_t
_dw1000_tx_prepare_data_send(
	dw1000_t *dw, uint8_t *data, size_t length)
{
    dw1000_tx_write_frame_data(dw, data, length, 0);

    return length;
}

/* Whether the chip can be handed this frame at all: the refusals a
 * send makes from the frame's length, with nothing written. */
static inline int
_dw1000_tx_frame_check(dw1000_t *dw, size_t length, int tx_mode)
{
    // Refuse a frame the chip cannot carry, first: a permanent refusal,
    // whatever buffer is held, and one that costs no SPI access.
    // dw1000_tx_fctrl() refuses one too; checked here as well because
    // the length it is handed has the CRC added, and an add that wraps
    // would hand it a short frame it accepts.
    // The frame the chip appends the CRC to is the one that must fit, so
    // the payload is held to the maximum less the CRC, and is compared
    // before the CRC is added: a length within the CRC of SIZE_MAX would
    // wrap to a short frame and be accepted.
    const size_t crc = (tx_mode & DW1000_TX_NO_AUTO_CRC)
	             ? 0 : DW1000_CRC_LENGTH;
    if (length > dw1000_tx_get_frame_maxsize(dw) - crc)
	return DW1000_TX_ERR_FRAME_SIZE;

    /* Errata 1.4 §3.2 (RX-1). "The 129th octet (i.e. buffer offset
     * index[128]) of the second RX buffer (i.e. the one accessed when
     * HSRBP = 1) gets corrupted when the user writes TX data at offsets
     * greater than index 127, and issues a TX send command, before
     * reading the received frame."
     *
     * A payload of more than 128 bytes written from offset 0 reaches
     * index 128, so this is the send the erratum names, and the three
     * workarounds it offers are all "do not do that" (do not answer a
     * long message with one beyond 127 octets; keep messages short in
     * double buffered mode; use single buffering for long messages).
     * Refuse rather than corrupt a frame the host has not read yet.
     *
     * Reachable only with proprietary long frames. Without them
     * dw1000_tx_get_frame_maxsize() is 127, so the largest payload is
     * 125 and a host cannot write past index 124 whatever it does. That
     * is why no ordinary build reaches it, and why the test for it
     * needs its own build.
     *
     * Conservative in one direction, deliberately: the erratum names the
     * second buffer, HSRBP = 1, and this does not test which buffer the
     * host is on, to halve the refusals of a case the erratum tells you
     * not to build. "Before reading the received frame" is two windows,
     * and either refuses: dw->rx_held, a frame reported and not yet
     * released, and _dw1000_rx_unread(), a frame landed that no pass has
     * reported yet, which rx_held cannot see.
     */
    if (dw->config->dblbuff && (length > 128) &&
	(dw->rx_held || _dw1000_rx_unread(dw)))
	return DW1000_TX_ERR_BUFFER_HELD;
    return 0;
}

/* Errata 1.4 §3.2 (RX-1) again, once _dw1000_tx_idle() has taken the
 * receiver down: a frame landing between _dw1000_tx_frame_check()'s
 * status read and that TRXOFF passed the first test. With the receiver
 * off nothing more lands, so this read is the last word. The first test
 * stays where it is, before the idle: a frame already standing is
 * refused with the receiver left up. Only where the idle wrote a TRXOFF
 * (a receiver the state had up, or RXAUTR): otherwise nothing could
 * land. One status read, paid by a long send, double buffered, whose
 * idle is therefore never deferred to its start
 * (_dw1000_tx_idle_deferrable()). */
static inline int
_dw1000_tx_rx1_after_idle(dw1000_t *dw, size_t length, bool idled)
{
    if (dw->config->dblbuff && (length > 128) &&
	(idled || dw->config->rxauto) && _dw1000_rx_unread(dw))
	return DW1000_TX_ERR_BUFFER_HELD;
    return 0;
}

/* TX_FCTRL for a frame _dw1000_tx_frame_check() has accepted */
static inline int
_dw1000_tx_write_fctrl(dw1000_t *dw, size_t length, int tx_mode)
{
    // Adjust data length if CRC is automatically appended
    if (! (tx_mode & DW1000_TX_NO_AUTO_CRC))
	length += DW1000_CRC_LENGTH;

    // Set frame control parameters
    return dw1000_tx_fctrl(dw, length, 0, tx_mode);
}

#if DW1000_WITH_EXTENDED_SEND
/* The two helpers below serve dw1000_tx_extended_vsendv() alone, and use
 * the DW1000_TX_DELAYED_EMBED_TIMESTAMP_* constants that dw1000_send.h
 * only defines for the extended send, so they are guarded with it. */

/* Copy `size` bytes of `data` into the caller's scattered buffer at
 * frame offset `offset`, spanning segments if need be, so the caller's
 * copy of the frame carries the same timestamp as the one in the chip.
 * Bytes falling past the end of the buffer are not written (the caller
 * gave an offset beyond its own data: the chip still got them). */
static inline void
_dw1000_iovec_write(struct iovec *iovec, int iovcnt,
		    size_t offset, const uint8_t *data, size_t size)
{
    for ( ; (iovcnt > 0) && (size > 0) ; iovec++, iovcnt--) {
	if (offset >= iovec->iov_len) {
	    offset -= iovec->iov_len;
	    continue;
	}
	size_t n = iovec->iov_len - offset;
	if (n > size)
	    n = size;
	memcpy((uint8_t *)iovec->iov_base + offset, data, n);
	data   += n;
	size   -= n;
	offset  = 0;
    }
}

#if DW1000_WITH_PROFILING
// Put @p ticks in @p l; not once its samples has reached UINT32_MAX.
static void
_dw1000_tx_latency_add(dw1000_tx_latency_t *l, uint64_t ticks)
{
    if (l->samples == UINT32_MAX)
	return;

    const uint32_t s = (ticks > UINT32_MAX) ? UINT32_MAX : (uint32_t)ticks;
    const uint64_t b = ticks >> DW1000_TX_LATENCY_SHIFT;

    l->samples++;
    if (s < l->min) l->min = s;
    if (s > l->max) l->max = s;
    if (b < DW1000_TX_LATENCY_BUCKETS)
	l->bucket[b]++;
    else
	l->overflow++;
}

// One sample of dw1000_tx_latency_t: the read that ends the attempt,
// less @p dated, the read that dated the send, before DX_TIME's
// rounding. For an accepted send it is made
// here, once the transmit has been started, so the frame waits for
// nothing; for one the chip found too late it is the read
// _dw1000_tx_start() made right after the TRXOFF that cancels it, left
// in tx_latency_end, so that the sample holds that one write more than
// an accepted one's and not the rest of the cancelling. Not once
// samples has reached UINT32_MAX: the histogram stops as a unit, since
// a count wrapped to zero would rank against buckets still holding
// every earlier sample.
static void
_dw1000_tx_latency_sample(dw1000_t *dw, bool refused, uint64_t dated)
{
    if (dw->tx_latency.samples == UINT32_MAX)
	return;

    const uint64_t mask  = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    const uint64_t end   = refused ? dw->tx_latency_end
				   : dw1000_get_system_time(dw);
    const uint64_t ticks = (end - dated) & mask;

    _dw1000_tx_latency_add(&dw->tx_latency, ticks);
#if DW1000_WITH_PROFILING_TXSTRT
    // The same sample, ended at the read taken after the TXSTRT write
    _dw1000_tx_latency_add(&dw->tx_latency_to_txstrt,
			   (dw->tx_latency_txstrt - dated) & mask);
#endif
}
#endif

/* What an embedded timestamp asks of the mode and of the frame, for
 * the extended send to settle before it writes anything to the chip.
 * Returns the timestamp's size in octets, or the refusal. */
static inline int
_dw1000_tx_embed_check(int tx_mode, size_t offset, size_t length)
{
    /* The mode is the caller's, so both fields are validated with a
     * return: an assertion would abort the host on a port where
     * DW1000_ASSERT is assert(), and be compiled out on the others,
     * leaving the size at 0 or the timestamp unfilled and the frame
     * sent without it, silently, since the caller's copy would be left
     * unfilled too.
     */
    size_t size;
    switch(tx_mode & DW1000_TX_DELAYED_EMBED_TIMESTAMP_SIZE_MASK) {
    case DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT: size = 5; break;
    case DW1000_TX_DELAYED_EMBED_TIMESTAMP_64BIT: size = 8; break;
    default: return DW1000_TX_ERR_MODE;
    }
    switch(tx_mode & DW1000_TX_DELAYED_EMBED_TIMESTAMP_ENDIAN_MASK) {
    case DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN:
    case DW1000_TX_DELAYED_EMBED_TIMESTAMP_BIG_ENDIAN:
	break;
    default: return DW1000_TX_ERR_MODE;
    }

    // With DW1000_TX_NO_AUTO_CRC the FCS is the caller's, computed over
    // the frame it wrote: the timestamp would rewrite bytes that FCS
    // covers, and the frame would go out with an FCS no receiver
    // accepts.
    if (tx_mode & DW1000_TX_NO_AUTO_CRC)
	return DW1000_TX_ERR_MODE;

    /* The timestamp has to fit inside the frame the caller described.
     * Neither write of it says otherwise if it does not:
     * dw1000_tx_write_frame_data() clamps to the 1024 byte transmit
     * buffer, not to the frame length TX_FCTRL holds, so bytes
     * past the end are written where nothing transmits them, and
     * _dw1000_iovec_write() drops the same bytes from the caller's copy
     * by design. The frame would go out carrying a truncated timestamp,
     * the caller's copy would be truncated identically, so comparing
     * it against TX_STAMP would agree, and the send would report
     * success. Refuse instead, the way an unusable tx_mode above is
     * refused, and before anything is written to the chip.
     * Computed without overflow: offset alone can exceed the frame.
     */
    if ((offset > length) || ((length - offset) < size))
	return DW1000_TX_ERR_TIMESTAMP;
    return (int)size;
}

/* @p size is the one _dw1000_tx_embed_check() answered for this mode,
 * offset and length. */
static inline int
_dw1000_tx_prepare_delayed_embed_timestamp(
	dw1000_t *dw, struct iovec *iovec, int iovcnt,
	size_t offset, size_t size, uint32_t delay, int tx_mode,
	dw1000_tx_dated_t *dated)
{
    uint8_t  data[8] = { 0 };
    uint64_t time;

    // Compute delayed send, the host clock read beside the read that
    // dates it
    time = dw1000_get_system_time(dw);
#if DW1000_HOST_CLOCK
    dated->host = dw1000_now();
#endif
    dated->time = time;
    time = DW1000_CLOCK_ROUNDUP(time + delay);
    dated->dx   = time;
    
    // Set delayed time
    dw1000_txrx_set_time(dw, time);
    
    // Adjust time to take into account antenna delay
    // when embedding timestamp
    time += dw->config->tx_antenna_delay;

    // Keep the value within the 40-bit device clock: the DX_TIME
    // register write truncates naturally, but the 64-bit embed below
    // would otherwise leak the wrap carry into byte 5
    time &= (1ull << DW1000_TIME_CLOCK_BITS) - 1;

    // Build timestamp data
    switch(tx_mode & DW1000_TX_DELAYED_EMBED_TIMESTAMP_ENDIAN_MASK) {
    case DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN:
	for (size_t i = 0 ; i < size ; i++)
	    data[i] = (time >> (i     * 8)) & 0xff;
	break;
    case DW1000_TX_DELAYED_EMBED_TIMESTAMP_BIG_ENDIAN:
	for (size_t i = 0 ; i < size ; i++)
	    data[i] = (time >> ((size - 1 - i) * 8)) & 0xff;
	break;
    default: return DW1000_TX_ERR_MODE; // unreachable, validated above
    }
    
    // Embed timestamp, in the chip's transmit buffer and in the caller's
    // copy of the frame alike: the caller then knows the exact time the
    // frame goes out (TX_STAMP will report the same value on completion,
    // a self-check for the host), without waiting for that completion.
    dw1000_tx_write_frame_data(dw, data, size, offset);
    _dw1000_iovec_write(iovec, iovcnt, offset, data, size);

    return 0;
}
#endif



// The PSDU of a send as the chip sends it: the segments, and the CRC it
// adds (DW1000_WITH_PROFILING_SPI; unused, and compiled away, without)
static inline size_t
_dw1000_spi_profile_psdu(const struct iovec *iovec, int iovcnt, int tx_mode)
{
    size_t psdu = (tx_mode & DW1000_TX_NO_AUTO_CRC) ? 0 : DW1000_CRC_LENGTH;

    for (int i = 0 ; i < iovcnt ; i++)
	psdu += iovec[i].iov_len;
    return psdu;
}



/*===========================================================================*/
/* Exported functions                                                        */
/*===========================================================================*/

static int
_dw1000_tx_sendv(
	dw1000_t *dw, struct iovec *iovec, int iovcnt, int tx_mode);
static int
_dw1000_tx_send(
	dw1000_t *dw, uint8_t *data, size_t length, int tx_mode);

// The two plain sends below, each call one tx sample of the SPI profile
// (DW1000_WITH_PROFILING_SPI), as dw1000_tx_extended_vsendv() is. Neither
// calls the other, nor the extended send: no transfer counts twice.
// Without the profile the open and the close are no-ops (dw1000.h).
int
dw1000_tx_sendv(
	dw1000_t *dw, struct iovec *iovec, int iovcnt, int tx_mode)
{
    const uint8_t outer = _dw1000_spi_profile_open(dw, DW1000_SPI_AT_SEND);
    const int     rc    = _dw1000_tx_sendv(dw, iovec, iovcnt, tx_mode);

    _dw1000_spi_profile_close_send(dw, outer, rc == 0,
		_dw1000_spi_profile_psdu(iovec, iovcnt, tx_mode));
    return rc;
}

int
dw1000_tx_send(
	dw1000_t *dw, uint8_t *data, size_t length, int tx_mode)
{
    const uint8_t      outer = _dw1000_spi_profile_open(dw, DW1000_SPI_AT_SEND);
    const int          rc    = _dw1000_tx_send(dw, data, length, tx_mode);
    const struct iovec iov   = { .iov_base = data, .iov_len = length };

    _dw1000_spi_profile_close_send(dw, outer, rc == 0,
		_dw1000_spi_profile_psdu(&iov, 1, tx_mode));
    return rc;
}

static int
_dw1000_tx_sendv(
	dw1000_t *dw, struct iovec *iovec, int iovcnt, int tx_mode)
{
    // A frame too long, or one Errata RX-1 forbids, is refused first,
    // the chip left as it was (_dw1000_tx_frame_check())
    size_t length = _dw1000_tx_iovec_length(dw, iovec, iovcnt);
    int    rc     = _dw1000_tx_frame_check(dw, length, tx_mode);
    if (rc < 0)
	return _dw1000_tx_refused(dw, false, rc);

    // Nothing is written until the transmitter is known free (TX-2).
    // The receiver, up, listens while the frame is written: the idle's
    // TRXOFF goes with the TXSTRT when it can (late).
    bool idled, late;
    if (! _dw1000_tx_idle(dw, &idled, &late, length, tx_mode))
	return DW1000_TX_ERR_BUSY;
    rc = _dw1000_tx_rx1_after_idle(dw, length, idled);
    if (rc < 0)
	return _dw1000_tx_refused(dw, idled, rc);

    // Frame control, then data
    rc = _dw1000_tx_write_fctrl(dw, length, tx_mode);
    if (rc < 0)
	return _dw1000_tx_refused(dw, idled, rc);
    (void)_dw1000_tx_prepare_data_sendv(dw, iovec, iovcnt);
    // Start trasmit
    return _dw1000_tx_refused(dw, idled,
			      _dw1000_tx_start_late(dw, tx_mode, late));
}

static int
_dw1000_tx_send(
	dw1000_t *dw, uint8_t *data, size_t length, int tx_mode)
{
    // A frame too long, or one Errata RX-1 forbids, is refused first,
    // the chip left as it was (_dw1000_tx_frame_check())
    int rc = _dw1000_tx_frame_check(dw, length, tx_mode);
    if (rc < 0)
	return _dw1000_tx_refused(dw, false, rc);

    // Nothing is written until the transmitter is known free (TX-2).
    // The receiver, up, listens while the frame is written: the idle's
    // TRXOFF goes with the TXSTRT when it can (late).
    bool idled, late;
    if (! _dw1000_tx_idle(dw, &idled, &late, length, tx_mode))
	return DW1000_TX_ERR_BUSY;
    rc = _dw1000_tx_rx1_after_idle(dw, length, idled);
    if (rc < 0)
	return _dw1000_tx_refused(dw, idled, rc);

    // Frame control, then data
    rc = _dw1000_tx_write_fctrl(dw, length, tx_mode);
    if (rc < 0)
	return _dw1000_tx_refused(dw, idled, rc);
    _dw1000_tx_prepare_data_send(dw, data, length);
    // Start trasmit
    return _dw1000_tx_refused(dw, idled,
			      _dw1000_tx_start_late(dw, tx_mode, late));
}



#if DW1000_WITH_EXTENDED_SEND

static int
_dw1000_tx_extended_vsendv(
	dw1000_t *dw, struct iovec *iovec, int iovcnt, int tx_mode,
	va_list ap);

// The send below, its transfers one tx sample of the SPI profile
// (DW1000_WITH_PROFILING_SPI): from the idle check to the TXSTRT, the
// retry included, whatever path was open around it paused meanwhile.
int
dw1000_tx_extended_vsendv(
	dw1000_t *dw, struct iovec *iovec, int iovcnt, int tx_mode,
	va_list ap)
{
    const uint8_t outer = _dw1000_spi_profile_open(dw, DW1000_SPI_AT_SEND);
    const int     rc    = _dw1000_tx_extended_vsendv(dw, iovec, iovcnt,
							 tx_mode, ap);

    _dw1000_spi_profile_close_send(dw, outer, rc == 0,
		_dw1000_spi_profile_psdu(iovec, iovcnt, tx_mode));
    return rc;
}

static int
_dw1000_tx_extended_vsendv(
	dw1000_t *dw, struct iovec *iovec, int iovcnt, int tx_mode,
	va_list ap)
{
    // Every refusal the arguments alone decide comes before the idle and
    // before any octet is written, the chip left as it was: a frame too
    // long, one Errata RX-1 forbids and, for an embedded timestamp, both
    // attempts' leads, the mode and the offset. Frame control, then
    // data, follow them.
    size_t length = _dw1000_tx_iovec_length(dw, iovec, iovcnt);
    int    prep   = _dw1000_tx_frame_check(dw, length, tx_mode);
    if (prep < 0)
	return _dw1000_tx_refused(dw, false, prep);

    // If not embedding timestamp, send it now
    bool idled;
    if (! (tx_mode & DW1000_TX_DELAYED_EMBED_TIMESTAMP)) {
	// Nothing is written until the transmitter is known free (TX-2),
	// the idle deferred to the start when it can be, as above
	bool late;
	if (! _dw1000_tx_idle(dw, &idled, &late, length, tx_mode))
	    return DW1000_TX_ERR_BUSY;
	prep = _dw1000_tx_rx1_after_idle(dw, length, idled);
	if (prep < 0)
	    return _dw1000_tx_refused(dw, idled, prep);
	prep = _dw1000_tx_write_fctrl(dw, length, tx_mode);
	if (prep < 0)
	    return _dw1000_tx_refused(dw, idled, prep);
	(void)_dw1000_tx_prepare_data_sendv(dw, iovec, iovcnt);
	return _dw1000_tx_refused(dw, idled,
				  _dw1000_tx_start_late(dw, tx_mode, late));
    }

    // Embedding a timestamp only makes sense for a delayed send: the
    // value embedded below is DX_TIME plus the antenna delay, and
    // dw1000_tx_start() arms DX_TIME (TXDLYS alongside TXSTRT, UM §3.3
    // p. 26) only when DW1000_TX_DELAYED_START is set. Without it the
    // frame would leave immediately carrying a timestamp a delay into
    // the future, and the late-send check would be skipped. The header
    // states the pairing as a @pre; enforce it rather than trust it.
    tx_mode |= DW1000_TX_DELAYED_START;

    // Default parameters
    //
    // A lead is the lead to the programmed RMARKER, whoever supplies it
    // and whichever way: the pair dw1000_tx_set_default_delay() holds is
    // used exactly as a caller-supplied DW1000_TX_DELAYED_DELAY is,
    // nothing added. Both therefore have to cover the preamble and SFD
    // airtime themselves, which dw1000_tx_get_preamble_airtime()
    // reports, as well as the host's own latency.
    //
    // 0 means the host never set one: the send then has to carry its own
    // delay, or be refused below.
    int      rc          = 0;
    bool     last_try    = false;
    size_t   offset      = 0;
    uint32_t delay       = dw->tx_delay;
    uint32_t retry_delay = dw->tx_retry_delay;
    dw1000_tx_dated_t dated = { 0 };
    
    // Retrieve variadic arguments
    offset = va_arg(ap, size_t);
    if (tx_mode & DW1000_TX_DELAYED_DELAY) {
	delay       = va_arg(ap, uint32_t);
	// The retry follows an attempt the chip reported as too late
	// (HPDWARN), so it must not be given *less* lead time than that
	// attempt had. dw1000_tx_set_default_delay() checks that for the
	// pair it holds; a caller raising the delay here would otherwise
	// keep a retry sized for that pair: a 600us retry for a 10ms
	// delay, which cannot help precisely on the slow hosts
	// that raised it. Give the retry one and a half times the delay
	// (a first attempt refused by a scheduling blip does not need the
	// lead time doubled, and every extra microsecond of lead time is
	// clock drift the frame carries), saturating rather than wrapping,
	// and keep a configured retry of 0 meaning "retries disabled".
	if (dw->tx_retry_delay != 0)
	    retry_delay = dw1000_tx_retry_lead(delay);
    }
    // An explicit retry delay is the caller's own choice and is honoured
    // as given.
    if (tx_mode & DW1000_TX_DELAYED_RETRY_DELAY) {
	retry_delay = va_arg(ap, uint32_t);
    }

    // Both attempts' leads (the check is the one below, which says why),
    // the mode and the offset: refused here, the chip untouched. A
    // retry lead of 0 is a retry disabled, not a lead.
    if ((delay == 0) || (delay <= dw->tx_ton) ||
	((retry_delay != 0) && (retry_delay <= dw->tx_ton)))
	return _dw1000_tx_refused(dw, false, DW1000_TX_ERR_LEAD);
    const int size = _dw1000_tx_embed_check(tx_mode, offset, length);
    if (size < 0)
	return _dw1000_tx_refused(dw, false, size);

    // Nothing is written until the transmitter is known free (TX-2)
    if (! _dw1000_tx_idle(dw, &idled, NULL, length, tx_mode))
	return DW1000_TX_ERR_BUSY;

    // Frame control, then data
    prep = _dw1000_tx_write_fctrl(dw, length, tx_mode);
    if (prep < 0)
	return _dw1000_tx_refused(dw, idled, prep);
    (void)_dw1000_tx_prepare_data_sendv(dw, iovec, iovcnt);

 retry:
    // Check the lead time is one the chip can honour.
    //
    // Zero means "no delay configured". A lead shorter than the preamble
    // and SFD airtime cannot be met either: the RMARKER the caller is
    // programming marks the *end* of the SFD, so the chip has to be
    // transmitting dw->tx_ton earlier than that (APS022 §5.4, figure 5).
    // Refuse here rather than leave it to the chip, which would report it
    // as HPDWARN one layer down; diagnosable, but only after the
    // timestamp has been written for nothing.
    //
    // Every lead reaches this the same way, so the test guards them all:
    // the pair set by dw1000_tx_set_default_delay() as much as one the
    // caller passed. A host that reconfigured the radio to a longer
    // preamble without revisiting its default finds out here.
    if ((delay == 0) || (delay <= dw->tx_ton))
	return _dw1000_tx_refused(dw, idled, DW1000_TX_ERR_LEAD);

    // Prepare embedded timestamp and start transmit
    prep = _dw1000_tx_prepare_delayed_embed_timestamp(dw, iovec, iovcnt,
						      offset, (size_t)size,
						      delay, tx_mode, &dated);
    if (prep < 0)
	return _dw1000_tx_refused(dw, idled, prep);
    // The dating read stands for the arming, and DX_TIME is the one
    // just set: no read of either after the command. The same read
    // dates the latency sample below.
    rc = _dw1000_tx_start(dw, tx_mode, &dated);

    // Counted once a refusal can no longer come from the arguments: a
    // send is a first attempt the chip was asked to make, and a too-late
    // refusal is the chip's, first attempt or retry. Neither while
    // dw1000_tx_measure_lead() runs its trials, which are not sends.
    if (!dw->tx_trials && ((rc == 0) || (rc == DW1000_TX_ERR_TOO_LATE))) {
	if (! last_try) {
	    dw->tx_late.sends++;
#if DW1000_WITH_PROFILING
	    _dw1000_tx_latency_sample(dw, rc == DW1000_TX_ERR_TOO_LATE,
				      dated.time);
#endif
	}
	if (rc == DW1000_TX_ERR_TOO_LATE) {
	    if (last_try)
		dw->tx_late.late_retry++;
	    else
		dw->tx_late.late_first++;
	}
    }

    // Only a refusal more lead time can cure is worth another attempt:
    // the chip having found the time already past is exactly that, and
    // nothing else dw1000_tx_start() reports is. A retry of 0 is a
    // retry disabled: the refusal is then returned as it is, where
    // going round with a lead of 0 would report it as a lead to fix.
    if ((rc == DW1000_TX_ERR_TOO_LATE) && !last_try && (retry_delay != 0)) {
	delay    = retry_delay;
	last_try = true;
	goto retry;
    }
    return _dw1000_tx_refused(dw, idled, rc);
}

// Microseconds to ticks, rounded up, so that the way back
// (dw1000_format.c, truncated) gives the microseconds given: at
// 63897.6 ticks a microsecond, truncating here would read back one
// microsecond short for four values in five. Exact in integers: up to
// DW1000_TX_LEAD_MAX_US, the only values callers pass, the product
// stays inside 64 bits and the result fits 32 bits.
static uint32_t
_dw1000_tx_lead_usec_to_ticks(uint32_t us)
{
    return (uint32_t)(((uint64_t)us * DW1000_TIME_CLOCK_HZ + 999999) /
		      1000000);
}

int
dw1000_tx_lead_fixed(dw1000_t *dw, uint32_t lead_us, int32_t retry_us,
		     dw1000_tx_lead_t *lead)
{
    // A lead that does not fit 32 bits of ticks would wrap into a short
    // one, and a retry below -1 means nothing
    if ((lead_us  > DW1000_TX_LEAD_MAX_US)          ||
	(retry_us < DW1000_TX_LEAD_RETRY_DEFAULT)   ||
	((retry_us > 0) && ((uint32_t)retry_us > DW1000_TX_LEAD_MAX_US)))
	return DW1000_TX_ERR_LEAD;

    *lead = (dw1000_tx_lead_t){
	.source  = DW1000_TX_LEAD_FIXED,
	.airtime = dw1000_tx_get_preamble_airtime(dw),
	.lead    = _dw1000_tx_lead_usec_to_ticks(lead_us),
    };
    lead->retry = (retry_us == DW1000_TX_LEAD_RETRY_DEFAULT)
	? dw1000_tx_retry_lead(lead->lead)
	: _dw1000_tx_lead_usec_to_ticks((uint32_t)retry_us);

    return dw1000_tx_lead_check(dw, lead);
}

int
dw1000_tx_lead_check(dw1000_t *dw, const dw1000_tx_lead_t *lead)
{
    const uint32_t airtime = dw1000_tx_get_preamble_airtime(dw);

    // A retry not below the lead is also above the airtime
    if ((lead->lead <= airtime) ||
	((lead->retry != 0) && (lead->retry < lead->lead)))
	return DW1000_TX_ERR_LEAD;
    return 0;
}

int
dw1000_tx_lead_set_default(dw1000_t *dw, const dw1000_tx_lead_t *lead)
{
    const int rc = dw1000_tx_lead_check(dw, lead);
    if (rc < 0)
	return rc;
    // The setter refuses only a retry below a non-zero lead, which the
    // check has refused already
    (void)dw1000_tx_set_default_delay(dw, lead->lead, lead->retry);
    return 0;
}

#endif
