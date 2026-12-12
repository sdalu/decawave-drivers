/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * A send refused for its arguments touches nothing: no SPI transfer, and
 * dw1000_t byte for byte as it was.
 *
 * Every refusal the arguments decide comes before the send's idle and
 * before any octet is written (dw1000_send.c): DW1000_TX_ERR_FRAME_SIZE,
 * DW1000_TX_ERR_LEAD, DW1000_TX_ERR_MODE, DW1000_TX_ERR_TIMESTAMP, and in
 * the long frame build DW1000_TX_ERR_BUFFER_HELD on a frame held. Each
 * is made through every send that can make it:
 *
 *   dw1000_tx_send()           frame size
 *   dw1000_tx_sendv()          frame size, a segment that wraps
 *   dw1000_tx_extended_send()  frame size, lead, mode, timestamp
 *   dw1000_tx_extended_sendv() frame size
 *   dw1000_tx_fctrl()          frame size, buffer offset: the raw path,
 *                              dw1000_tx_start() having no refusal of
 *                              its arguments
 *
 * from each of these states, rx_keep_on off:
 *
 *   IDLE       after dw1000_txrx_off()
 *   RX         a host's dw1000_rx_start(), nothing on the air
 *   RX_W4R     a response-expected send's completion taken by its pass
 *   rx_ok      inside the callback, the frame held (rx_held double
 *              buffered), rx_keep_on off and on
 *
 * With rx_keep_on on outside a pass the property is a different one:
 * the policy's standing ask (KEEP) has a refusal put the receiver back
 * (_dw1000_tx_refused(), _dw1000_rx_restore(); DESIGN.md, "The receiver
 * policy"), one status read with the receiver up, an enable with it
 * down. From RX, from RX_W4R, and from IDLE after dw1000_txrx_idle(),
 * each refusal must then write nothing on the transmit side (no
 * TX_FCTRL, TX_BUFFER or DX_TIME access, no SYS_CTRL write carrying
 * TXSTRT, no send on the air), leave the receiver up (RX, or RX_W4R
 * kept; the model receiving) with KEEP standing, and change dw1000_t
 * only in the fields the restore owns (RESTORE_FIELDS). The transfers
 * are seen through the link's --wrap of the port's two transfer
 * functions. dw1000_tx_fctrl() is no send and restores nothing: from
 * the same states it must touch nothing at all, the first property.
 * Inside rx_ok the pass holds the receiver and the restore does
 * nothing, so there the first property holds with KEEP too.
 *
 * "No SPI transfer" is DW1000_WITH_SPI_COUNT's register accesses and
 * octets. "Unchanged" is memcmp() of the whole dw1000_t against a
 * memcpy() taken before the call: byte for byte, padding included,
 * which a refusal that stores nothing leaves alone; the pointers in it
 * are compared as values, which is what is meant. The two counters are
 * fields of dw1000_t, so a transfer fails both checks.
 *
 * The control: one case run through a test-local wrapper that reads
 * SYS_STATUS once before the send must fail both checks, or the checks
 * see nothing; one that writes TX_FCTRL before the send must fail the
 * transmit side check of the KEEP cases.
 *
 * Built twice (tests/tests-emulation.sh): single buffered, standard
 * frames; then, REFUSAL_LONGFRAME, double buffered with proprietary
 * long frames, where Errata 1.4 RX-1's DW1000_TX_ERR_BUFFER_HELD is
 * reachable. The whole run is under alarm(20).
 */

#include <inttypes.h>
#include <signal.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/uio.h>
#include <unistd.h>

#include "dw1000/dw1000.h"
#include "dw1000/dw1000_reg.h"
#include "dw1000/dw1000_send.h"
#include "dw1000/emulation.h"
#include "dw1000/osal.h"

#define CHECK_REASON_MAX 512
#include "../common/check.h"
#include "fixture.h"
#include "stub.h"
#include "node.h"

#if !DW1000_WITH_SPI_COUNT
#error "refusal.c is built with DW1000_WITH_SPI_COUNT=1"
#endif
#if !DW1000_WITH_EXTENDED_SEND
#error "refusal.c needs DW1000_WITH_EXTENDED_SEND"
#endif
#ifndef REFUSAL_LONGFRAME
#define REFUSAL_LONGFRAME 0
#endif
#if REFUSAL_LONGFRAME && !DW1000_WITH_PROPRIETARY_LONG_FRAME
#error "REFUSAL_LONGFRAME needs DW1000_WITH_PROPRIETARY_LONG_FRAME=1"
#endif


/*----------------------------------------------------------------------*/
/* The transmit side of the bus                                         */
/*----------------------------------------------------------------------*/

/* The port's own functions, reached through the link's --wrap. Only the
 * main thread runs the driver here, the sim's included. */
void __real__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __real__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __wrap__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __wrap__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);

/* Transfers that touched the transmit side since the last clear: any
 * access to TX_FCTRL, TX_BUFFER or DX_TIME, and a SYS_CTRL write whose
 * first octet carries TXSTRT. The header's first octet holds the
 * register in its low six bits (UM 2.2.1.2). */
static unsigned tx_side;

static void
tx_side_note(const uint8_t *hdr, size_t hdrlen, const uint8_t *data,
	     size_t datalen, bool write)
{
    const uint8_t reg    = hdr[0] & 0x3F;
    const bool    offset = (hdrlen > 1) && ((hdr[1] & 0x7F) != 0);

    if ((reg == DW1000_REG_TX_FCTRL) || (reg == DW1000_REG_TX_BUFFER) ||
	(reg == DW1000_REG_DX_TIME))
	tx_side++;
    else if (write && (reg == DW1000_REG_SYS_CTRL) && !offset &&
	     (datalen > 0) && (data[0] & DW1000_FLG_SYS_CTRL_TXSTRT))
	tx_side++;
}

void
__wrap__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			size_t hdrlen, uint8_t *data, size_t datalen)
{
    tx_side_note(hdr, hdrlen, data, datalen, true);
    __real__dw1000_spi_send(spi, hdr, hdrlen, data, datalen);
}

void
__wrap__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			size_t hdrlen, uint8_t *data, size_t datalen)
{
    tx_side_note(hdr, hdrlen, data, datalen, false);
    __real__dw1000_spi_recv(spi, hdr, hdrlen, data, datalen);
}


/*----------------------------------------------------------------------*/
/* The node                                                             */
/*----------------------------------------------------------------------*/

static struct dw1000_ioline irq_line, reset_line;
static dw1000_spi_driver_t  spi;
static dw1000_config_t      config;
static dw1000_t             dw;
static struct fx           *fx;

static uint8_t frame[2048];     /* the payload of every send, unwritten */

static bool irq;

static void
line_cb(int line, void *args)
{
    (void)args;
    if (line == DW1000_IOLINE_IRQ)
	irq = true;
}

/* Run the sim; one pass if the line came. Whether it came. */
static bool
pass(void)
{
    irq = false;
    fx_quiet(fx);
    if (!irq)
	return false;
    dw1000_process_events(&dw);
    return true;
}


/*----------------------------------------------------------------------*/
/* The cases                                                            */
/*----------------------------------------------------------------------*/

enum entry { SEND, SENDV, EXT_SEND, EXT_SENDV, FCTRL };

struct refusal {
    const char *what;
    enum entry  entry;
    int         want;
    int         kind;           /* which arguments, below */
};

enum {
    K_LONG,             /* one past the payload the CRC leaves room for */
    K_LONG_NOCRC,       /* one past the frame, the FCS the host's */
    K_LONG_SEGMENTS,    /* two segments, one past together */
    K_WRAP,             /* a second segment of SIZE_MAX */
    K_LONG_EMBED,       /* one past, a timestamp asked for */
    K_LEAD_ZERO,        /* a lead of 0 */
    K_LEAD_TON,         /* a lead of the preamble airtime, not past it */
    K_LEAD_RETRY,       /* a good lead, a retry lead of 1 tick */
    K_MODE_SIZE,        /* no timestamp size */
    K_MODE_ENDIAN,      /* no timestamp byte order */
    K_MODE_NOCRC,       /* a timestamp under the host's own FCS */
    K_TS_PAST,          /* the timestamp's offset past the frame */
    K_TS_SHORT,         /* the timestamp running past the frame's end */
    K_FCTRL_LONG,       /* TX_FCTRL: a length past the frame */
    K_FCTRL_OFFSET,     /* TX_FCTRL: an offset past TXBOFFS */
    K_HELD,             /* 129 octets, a frame held (RX-1) */
};

#define EMBED_40LE  (DW1000_TX_DELAYED_EMBED_TIMESTAMP                 | \
		     DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN   | \
		     DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT           | \
		     DW1000_TX_DELAYED_DELAY)

static const struct refusal cases[] = {
    { "tx_send, frame size",            SEND,      DW1000_TX_ERR_FRAME_SIZE, K_LONG },
    { "tx_send, frame size, no CRC",    SEND,      DW1000_TX_ERR_FRAME_SIZE, K_LONG_NOCRC },
    { "tx_sendv, frame size",           SENDV,     DW1000_TX_ERR_FRAME_SIZE, K_LONG_SEGMENTS },
    { "tx_sendv, a segment that wraps", SENDV,     DW1000_TX_ERR_FRAME_SIZE, K_WRAP },
    { "extended_send, frame size",      EXT_SEND,  DW1000_TX_ERR_FRAME_SIZE, K_LONG },
    { "extended_sendv, frame size",     EXT_SENDV, DW1000_TX_ERR_FRAME_SIZE, K_LONG_EMBED },
    { "extended_send, lead 0",          EXT_SEND,  DW1000_TX_ERR_LEAD,       K_LEAD_ZERO },
    { "extended_send, lead = Ton",      EXT_SEND,  DW1000_TX_ERR_LEAD,       K_LEAD_TON },
    { "extended_send, retry lead 1",    EXT_SEND,  DW1000_TX_ERR_LEAD,       K_LEAD_RETRY },
    { "extended_send, mode: no size",   EXT_SEND,  DW1000_TX_ERR_MODE,       K_MODE_SIZE },
    { "extended_send, mode: no order",  EXT_SEND,  DW1000_TX_ERR_MODE,       K_MODE_ENDIAN },
    { "extended_send, mode: no CRC",    EXT_SEND,  DW1000_TX_ERR_MODE,       K_MODE_NOCRC },
    { "extended_send, offset past",     EXT_SEND,  DW1000_TX_ERR_TIMESTAMP,  K_TS_PAST },
    { "extended_send, stamp too long",  EXT_SEND,  DW1000_TX_ERR_TIMESTAMP,  K_TS_SHORT },
    { "tx_fctrl, frame size",           FCTRL,     DW1000_TX_ERR_FRAME_SIZE, K_FCTRL_LONG },
    { "tx_fctrl, buffer offset",        FCTRL,     DW1000_TX_ERR_FRAME_SIZE, K_FCTRL_OFFSET },
};

#if REFUSAL_LONGFRAME
/* Only with a frame held: outside rx_ok the refusal reads SYS_STATUS
 * (_dw1000_rx_unread()), the chip and not the arguments deciding. */
static const struct refusal held_cases[] = {
    { "tx_send, buffer held",           SEND,      DW1000_TX_ERR_BUFFER_HELD, K_HELD },
    { "tx_sendv, buffer held",          SENDV,     DW1000_TX_ERR_BUFFER_HELD, K_HELD },
    { "extended_send, buffer held",     EXT_SEND,  DW1000_TX_ERR_BUFFER_HELD, K_HELD },
    { "extended_sendv, buffer held",    EXT_SENDV, DW1000_TX_ERR_BUFFER_HELD, K_HELD },
};
#endif

/* The figures every case is sized from, read before any snapshot: both
 * getters read dw1000_t alone, but the snapshot must not depend on it */
static size_t   maxsize;        /* dw1000_tx_get_frame_maxsize() */
static uint32_t ton;            /* dw1000_tx_get_preamble_airtime() */

/* The call itself */
static int
attempt(const struct refusal *c)
{
    const uint32_t good = 2 * ton;
    size_t         len  = maxsize - DW1000_CRC_LENGTH + 1;
    int            mode = DW1000_TX_IMMEDIATE;
    struct iovec   iov[2];
    int            iovcnt = 1;

    iov[0] = (struct iovec){ .iov_base = frame, .iov_len = len };
    switch (c->kind) {
    case K_LONG_NOCRC:
	len  = maxsize + 1;
	mode = DW1000_TX_NO_AUTO_CRC;
	break;
    case K_LONG_SEGMENTS:
	iov[0].iov_len = len / 2;
	iov[1] = (struct iovec){ .iov_base = frame, .iov_len = len - len / 2 };
	iovcnt = 2;
	break;
    case K_WRAP:
	iov[0].iov_len = 10;
	iov[1] = (struct iovec){ .iov_base = frame, .iov_len = SIZE_MAX };
	iovcnt = 2;
	break;
    case K_LONG_EMBED:
	mode = EMBED_40LE;
	break;
    case K_LEAD_ZERO: case K_LEAD_TON: case K_LEAD_RETRY:
    case K_MODE_SIZE: case K_MODE_ENDIAN: case K_MODE_NOCRC:
    case K_TS_PAST: case K_TS_SHORT:
	len  = 100;
	mode = EMBED_40LE;
	break;
    case K_HELD:
	len = 129;
	break;
    default:
	break;
    }
    if (iovcnt == 1)
	iov[0].iov_len = len;

    switch (c->entry) {
    case SEND:
	return dw1000_tx_send(&dw, frame, len, mode);
    case SENDV:
	return dw1000_tx_sendv(&dw, iov, iovcnt, mode);
    case EXT_SENDV:
	if (mode & DW1000_TX_DELAYED_EMBED_TIMESTAMP)
	    return dw1000_tx_extended_sendv(&dw, iov, 1, mode, (size_t)4, good);
	return dw1000_tx_extended_sendv(&dw, iov, 1, mode);
    case FCTRL:
	return (c->kind == K_FCTRL_OFFSET)
	    ? dw1000_tx_fctrl(&dw, 20, 1024, DW1000_TX_IMMEDIATE)
	    : dw1000_tx_fctrl(&dw, maxsize + 1, 0, DW1000_TX_IMMEDIATE);
    case EXT_SEND:
	break;
    }

    switch (c->kind) {
    case K_LEAD_ZERO:
	return dw1000_tx_extended_send(&dw, frame, len, mode, (size_t)4,
				       (uint32_t)0);
    case K_LEAD_TON:
	return dw1000_tx_extended_send(&dw, frame, len, mode, (size_t)4, ton);
    case K_LEAD_RETRY:
	return dw1000_tx_extended_send(&dw, frame, len,
				       mode | DW1000_TX_DELAYED_RETRY_DELAY,
				       (size_t)4, good, (uint32_t)1);
    case K_MODE_SIZE:
	return dw1000_tx_extended_send(&dw, frame, len,
		mode & ~DW1000_TX_DELAYED_EMBED_TIMESTAMP_SIZE_MASK,
		(size_t)4, good);
    case K_MODE_ENDIAN:
	return dw1000_tx_extended_send(&dw, frame, len,
		mode & ~DW1000_TX_DELAYED_EMBED_TIMESTAMP_ENDIAN_MASK,
		(size_t)4, good);
    case K_MODE_NOCRC:
	return dw1000_tx_extended_send(&dw, frame, len,
				       mode | DW1000_TX_NO_AUTO_CRC,
				       (size_t)4, good);
    case K_TS_PAST:
	return dw1000_tx_extended_send(&dw, frame, len, mode, len + 1, good);
    case K_TS_SHORT:
	return dw1000_tx_extended_send(&dw, frame, len, mode, len - 4, good);
    default:
	return dw1000_tx_extended_send(&dw, frame, len, mode);
    }
}

/* The control's wrapper: one SPI read the send itself never makes */
static int
attempt_reading(const struct refusal *c)
{
    (void)_dw1000_reg_read32(&dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    return attempt(c);
}

/* The second control's wrapper: one TX_FCTRL write the refusal never
 * makes, through the driver's own call, which accepts it */
static int
attempt_fctrl(const struct refusal *c)
{
    (void)dw1000_tx_fctrl(&dw, 20, 0, DW1000_TX_IMMEDIATE);
    return attempt(c);
}

/* One case from the state in hand: its answer, the bus, the context and
 * the air. NULL when it touched nothing. */
static dw1000_t before;         /* static: dw1000_t is large */

static const char *
refused(const char *where, const struct refusal *c,
	int (*call)(const struct refusal *))
{
    uint32_t       o0, a0, o1, a1;
    const unsigned tx0 = fx_counts(fx).tx;

    dw1000_spi_count_get(&dw, &o0, &a0);
    memcpy(&before, &dw, sizeof(dw));
    const int rc = call(c);
    dw1000_spi_count_get(&dw, &o1, &a1);

    int n = 0;

    if (rc != c->want)
	n += snprintf(reason + n, sizeof(reason) - n,
		      "answered %d, want %d; ", rc, c->want);
    if (((a1 != a0) || (o1 != o0)) && ((size_t)n < sizeof(reason)))
	n += snprintf(reason + n, sizeof(reason) - n,
		      "%" PRIu32 " SPI accesses, %" PRIu32 " octets; ",
		      a1 - a0, o1 - o0);
    if ((memcmp(&before, &dw, sizeof(dw)) != 0) &&
	((size_t)n < sizeof(reason))) {
	size_t i = 0;
	while (((const uint8_t *)&before)[i] == ((const uint8_t *)&dw)[i])
	    i++;
	n += snprintf(reason + n, sizeof(reason) - n,
		      "dw1000_t changed, first at byte %zu of %zu; ",
		      i, sizeof(dw));
    }
    if ((fx_counts(fx).tx != tx0) && ((size_t)n < sizeof(reason)))
	n += snprintf(reason + n, sizeof(reason) - n,
		      "the air saw a send; ");
    if (n == 0)
	return NULL;
    char what[CHECK_REASON_MAX];
    snprintf(what, sizeof(what), "%s", reason);
    return REASON("%s, %s: %s", where, c->what, what);
}

/* Every case from the state in hand: the first that touched something */
static const char *
all_refused(const char *where)
{
    const char *why;

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
	if ((why = refused(where, &cases[i], attempt)) != NULL)
	    return why;
    return NULL;
}


/*----------------------------------------------------------------------*/
/* The states                                                           */
/*----------------------------------------------------------------------*/

/* Back to IDLE, rx_keep_on off, nothing standing */
static void
settle(void)
{
    config.rx_keep_on = 0;
    dw1000_txrx_off(&dw);
    fx_quiet(fx);
}

static const char *
step_idle(void)
{
    settle();
    if (dw.state != DW1000_STATE_IDLE)
	return REASON("state %u, not IDLE", (unsigned)dw.state);
    return all_refused("IDLE");
}

static const char *
step_rx(void)
{
    settle();
    if (dw1000_rx_start(&dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start() did not start";
    fx_quiet(fx);
    if ((dw.state != DW1000_STATE_RX) ||
	(dw.rx_want != DW1000_RX_WANT_NONE))
	return REASON("state %u, rx_want %u: not RX with nothing asked",
		      (unsigned)dw.state, (unsigned)dw.rx_want);
    return all_refused("RX");
}

static const char *
step_rx_w4r(void)
{
    settle();
    if (dw1000_tx_send(&dw, frame, 20,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0)
	return "the response-expected send was refused";
    if (!pass())
	return "no line for the completion";
    if ((dw.state != DW1000_STATE_RX_W4R) ||
	(dw.rx_want != DW1000_RX_WANT_NONE))
	return REASON("state %u, rx_want %u: not RX_W4R with nothing asked",
		      (unsigned)dw.state, (unsigned)dw.rx_want);
    return all_refused("RX_W4R");
}

/* Inside rx_ok: the cases run from the callback, the first failure kept */
static struct {
    bool        armed;
    unsigned    frames;
    const char *why;
    char        reason[CHECK_REASON_MAX];
} in_rx_ok;

static void
cb_rx_ok(dw1000_t *d, uint32_t status, size_t length, bool ranging)
{
    const char *why;

    (void)d;
    (void)status;
    (void)length;
    (void)ranging;
    in_rx_ok.frames++;
    if (!in_rx_ok.armed)
	return;
    in_rx_ok.armed = false;
    why = all_refused("rx_ok");
#if REFUSAL_LONGFRAME
    if ((why == NULL) && !dw.rx_held)
	why = "rx_ok found no frame held";
    for (size_t i = 0;
	 (why == NULL) && (i < sizeof(held_cases) / sizeof(held_cases[0]));
	 i++)
	why = refused("rx_ok", &held_cases[i], attempt);
#endif
    if (why != NULL) {
	snprintf(in_rx_ok.reason, sizeof(in_rx_ok.reason), "%s", why);
	in_rx_ok.why = in_rx_ok.reason;
    }
}

static void
cb_tx_done(dw1000_t *d, uint32_t status)
{
    (void)d;
    (void)status;
}

static void
cb_rx_error(dw1000_t *d, uint32_t status)
{
    (void)d;
    (void)status;
}

static const char *
step_rx_ok(bool keep_on)
{
    uint8_t burst[FX_BURST_FRAME_LEN];

    settle();
    config.rx_keep_on = keep_on;
    if (dw1000_rx_start(&dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start() did not start";
    if (dw.rx_want != (keep_on ? DW1000_RX_WANT_KEEP : DW1000_RX_WANT_NONE))
	return REASON("rx_want %u after the start", (unsigned)dw.rx_want);
    in_rx_ok.armed  = true;
    in_rx_ok.frames = 0;
    in_rx_ok.why    = NULL;
    fx_burst_frame(burst, 0x52);
    fx_deliver(fx, 0, burst, sizeof(burst), false);
    if (!pass())
	return "no line for the frame";
    if (in_rx_ok.frames != 1)
	return REASON("%u frames reported, want 1", in_rx_ok.frames);
    return in_rx_ok.why;
}

/*----------------------------------------------------------------------*/
/* rx_keep_on outside a pass: the receiver put back                     */
/*----------------------------------------------------------------------*/

/* The fields of dw1000_t the restore owns: what _dw1000_rx_restore(),
 * _dw1000_rx_reconcile(), _dw1000_rx_start() and the transitions and the
 * SYS_MASK release they call write, and the SPI counts of their
 * transfers. Copied from the context into the snapshot before the
 * comparison, so that a change anywhere else still shows. */
#define RESTORE_FIELDS(X)						\
    X(state) X(rx_exposed) X(rx_w4r_taken) X(rx_irq_held) X(rx_delayed)	\
    X(rx_want) X(rx_want_mode) X(spi_octets) X(spi_accesses)
#define RESTORE_COPY(f) before.f = dw.f;

enum keep_from { FROM_RX, FROM_RX_W4R, FROM_IDLE };

static const char *const keep_name[] = { "RX", "RX_W4R", "IDLE" };

/* rx_keep_on on, its KEEP standing, the state @p k */
static const char *
keep_reach(enum keep_from k)
{
    static const uint8_t want[] = {
	DW1000_STATE_RX, DW1000_STATE_RX_W4R, DW1000_STATE_IDLE };

    settle();
    config.rx_keep_on = 1;
    if (dw1000_rx_start(&dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start() did not start";
    fx_quiet(fx);
    if (k == FROM_RX_W4R) {
	if (dw1000_tx_send(&dw, frame, 20, DW1000_TX_IMMEDIATE |
			   DW1000_TX_RESPONSE_EXPECTED) != 0)
	    return "the response-expected send was refused";
	if (!pass())
	    return "no line for the completion";
    } else if (k == FROM_IDLE) {
	dw1000_txrx_idle(&dw);
	fx_quiet(fx);
    }
    if ((dw.state != want[k]) || (dw.rx_want != DW1000_RX_WANT_KEEP))
	return REASON("state %u, rx_want %u: not %s with KEEP standing",
		      (unsigned)dw.state, (unsigned)dw.rx_want, keep_name[k]);
    return NULL;
}

/* One case from @p k. A send's refusal puts the receiver back and
 * touches nothing of the transmit side; dw1000_tx_fctrl() is no send,
 * restores nothing, and touches nothing at all. NULL when it held. */
static const char *
keep_refused(enum keep_from k, const struct refusal *c,
	     int (*call)(const struct refusal *))
{
    const char *why;

    if ((why = keep_reach(k)) != NULL)
	return why;
    if (c->entry == FCTRL)
	return refused(keep_name[k], c, call);

    const unsigned tx0 = fx_counts(fx).tx;
    tx_side = 0;
    memcpy(&before, &dw, sizeof(dw));
    const int rc = call(c);
    const int cstate = fx_emulation(fx)->core.state;

    if (rc != c->want)
	return REASON("%s, %s: answered %d, want %d", keep_name[k], c->what,
		      rc, c->want);
    if (tx_side != 0)
	return REASON("%s, %s: %u transfers on the transmit side",
		      keep_name[k], c->what, tx_side);
    if (fx_counts(fx).tx != tx0)
	return REASON("%s, %s: the air saw a send", keep_name[k], c->what);
    if ((dw.state != ((k == FROM_RX_W4R) ? DW1000_STATE_RX_W4R
					   : DW1000_STATE_RX)) ||
	(dw.rx_want != DW1000_RX_WANT_KEEP))
	return REASON("%s, %s: state %u, rx_want %u after the refusal",
		      keep_name[k], c->what, (unsigned)dw.state,
		      (unsigned)dw.rx_want);
    if ((cstate != E_STATE_RX) && (cstate != E_STATE_RX_WAIT))
	return REASON("%s, %s: the model is not receiving (state %d)",
		      keep_name[k], c->what, cstate);
    RESTORE_FIELDS(RESTORE_COPY)
    if (memcmp(&before, &dw, sizeof(dw)) != 0) {
	size_t i = 0;
	while (((const uint8_t *)&before)[i] == ((const uint8_t *)&dw)[i])
	    i++;
	return REASON("%s, %s: dw1000_t changed outside the restore's"
		      " fields, first at byte %zu of %zu", keep_name[k],
		      c->what, i, sizeof(dw));
    }
    return NULL;
}

static const char *
step_keep(enum keep_from k)
{
    const char *why;

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
	if ((why = keep_refused(k, &cases[i], attempt)) != NULL)
	    return why;
    return NULL;
}

/* The second control: a TX_FCTRL write slipped in before the send must
 * fail the transmit side check */
static const char *
step_keep_control(void)
{
    const char *why = keep_refused(FROM_RX, &cases[0], attempt_fctrl);

    if (why == NULL)
	return "a send preceded by a TX_FCTRL write passed the check:"
	       " the check sees nothing";
    printf("control: the check caught the wrapper's write: %s\n", why);
    if (strstr(why, "transmit side") == NULL)
	return REASON("not caught by the transmit side check: %s", why);
    return NULL;
}

/* The control: the same check, one SPI read slipped in before the send.
 * The count and the comparison must each call it. */
static const char *
step_control(void)
{
    const char *why;

    settle();
    why = refused("control", &cases[0], attempt_reading);
    if (why == NULL)
	return "a send preceded by one SPI read passed the check:"
	       " the check sees nothing";
    printf("control: the check caught the wrapper's read: %s\n", why);
    if (strstr(why, "SPI accesses") == NULL)
	return REASON("not caught by the SPI count: %s", why);
    if (strstr(why, "dw1000_t changed") == NULL)
	return REASON("not caught by the comparison: %s", why);
    return NULL;
}


/*----------------------------------------------------------------------*/
/* Main                                                                 */
/*----------------------------------------------------------------------*/

int
main(void)
{
    static struct dw1000_radio radio = {
	.channel  = 5,
	.prf      = DW1000_PRF_64MHZ,
	.rx_pac   = DW1000_PAC8,
	.tx_plen  = DW1000_PLEN_128,
	.tx_pcode = 10,
	.rx_pcode = 10,
	.bitrate  = DW1000_BITRATE_6800KBPS,
	.tx_power = DW1000_TX_POWER_AUTO,
	.proprietary.sfd = 0,
#if REFUSAL_LONGFRAME
	.proprietary.long_frames = 1,
#endif
    };

    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGALRM, on_alarm);
    alarm(20);

    fx = fx_create_sim(0x0000010000000ull, line_cb, NULL);
    {
	struct fx_policy *p = fx_lock(fx);
	p->deliver       = false;
	p->tx_done_delay = 0;
	fx_unlock(fx);
    }
    irq_line   = (struct dw1000_ioline){ .line = DW1000_IOLINE_IRQ,
					 .emulation = fx_emulation(fx) };
    reset_line = (struct dw1000_ioline){ .line = DW1000_IOLINE_RESET,
					 .emulation = fx_emulation(fx) };
    spi        = (dw1000_spi_driver_t){ .emulation = fx_emulation(fx) };
    config     = (dw1000_config_t){
	.spi              = &spi,
	.irq              = &irq_line,
	.reset            = &reset_line,
	.wakeup           = NULL,
	.lde_loading      = 1,
	.dblbuff          = REFUSAL_LONGFRAME,
	.rxauto           = 0,
	.tx_antenna_delay = 16436,
	.rx_antenna_delay = 16436,
	.cb.rx_ok         = cb_rx_ok,
	.cb.tx_done       = cb_tx_done,
	.cb.rx_error      = cb_rx_error,
	.cb.rx_timeout    = cb_rx_error,
    };

    dw1000_init(&dw, &config);
    dw1000_hardreset(&dw);
    if ((dw1000_initialise(&dw) != 0) ||
	(dw1000_configure(&dw, &radio) != 0)) {
	fprintf(stderr, "refusal: the node did not start\n");
	return 1;
    }
    dw1000_rx_set_timeout(&dw, 0);
    dw1000_rx_set_timeout_preamble(&dw, 0);
    maxsize = dw1000_tx_get_frame_maxsize(&dw);
    ton     = dw1000_tx_get_preamble_airtime(&dw);

    step("control: a wrapper's SPI read fails the check", step_control());
    step("IDLE: refused for its arguments, untouched",    step_idle());
    step("RX: refused for its arguments, untouched",      step_rx());
    step("RX_W4R: refused for its arguments, untouched",  step_rx_w4r());
    step("rx_ok, rx_keep_on off: refused, untouched",     step_rx_ok(false));
    step("rx_ok, rx_keep_on on: refused, untouched",      step_rx_ok(true));
    step("control: a wrapper's TX_FCTRL write fails the check",
							  step_keep_control());
    step("KEEP, RX: refused, the receiver kept, no transmit side",
							  step_keep(FROM_RX));
    step("KEEP, RX_W4R: refused, the receiver kept, no transmit side",
							  step_keep(FROM_RX_W4R));
    step("KEEP, IDLE: refused, the receiver put back, no transmit side",
							  step_keep(FROM_IDLE));

    settle();
    fx_destroy(fx);
    return failures == 0 ? 0 : 1;
}

// Local Variables:
// mode: c
// c-basic-offset: 4
// End:
