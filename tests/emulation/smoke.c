/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Smoke test for port/emulation: the driver, the register model, and a
 * medium, all three in one process, with no chip and no server to
 * start.
 *
 * The port has no hardware behind it, so what is left to check is that
 * a node and its medium carry a frame between them and agree on its
 * timestamps. The medium is the fixture (fixture.h): it loops the
 * node's own transmitted frame straight back at it, which is enough to
 * drive TX, RX, and a bad FCS through the driver's four callbacks. Most
 * steps run on the air in a sim (fx_create_sim()), in no real time; the
 * ones that need a socket, malformed datagrams and a connection's
 * teardown, and the one that holds the IRQ thread of a live node
 * (dw1000_emulation_irq_hold()), run on the wire (fx_wire_start()).
 *
 * The IRQ line callback runs once per edge, with no lock held
 * (port/emulation/README.md, Threads), so it may call the driver: on the
 * sim node inside fx_quiet(), on the main thread; on the wire node on
 * the model's own IRQ thread. One step has it call the driver, as a real
 * port's IRQ thread does; the others only set a flag from it and call
 * dw1000_process_events() from the main thread, which is what lets them
 * check the callbacks between two of their own actions.
 *
 * Built a second time with DW1000_WITH_ACCUMULATOR and the model's test
 * hooks (tests/tests-emulation.sh), it reads the accumulator as well:
 * the content a receive plan gives a frame, zeros while the
 * receiver is on, and the frame's content again once a receiver that
 * heard nothing is turned off. With DW1000_WITH_TEST_FORCE beside it,
 * the forced blocks hold through the TX clock and the accumulator read.
 *
 * The whole run is under alarm(20) for the hangs that remain possible.
 */

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "dw1000/dw1000.h"
#include "dw1000/dw1000_send.h"
#include "dw1000/emulation.h"
#include "dw1000/osal.h"
#include "rsvc.h"

#include "../common/check.h"
#include "fixture.h"
#include "stub.h"


/*----------------------------------------------------------------------*/
/* The node                                                             */
/*----------------------------------------------------------------------*/

/* What the four callbacks saw. They are called by
 * dw1000_process_events() on the main thread, so only the interrupt flag
 * crosses a thread (the wire node's IRQ thread) and only it needs the
 * mutex; in step_rx_from_line_callback() from the line callback.
 */
static struct {
    pthread_mutex_t lock;
    pthread_cond_t  wake;
    bool            irq;

    bool     tx_done;
    uint32_t tx_done_status;

    bool     rx_ok;
    uint32_t rx_ok_status;
    size_t   rx_ok_length;
    bool     rx_ok_ranging;

    bool     rx_error;
    uint32_t rx_error_status;

    /* rx_bad_frame: what it was handed and what it could read there,
     * and the order the two receive-error callbacks ran in.
     */
    bool     rx_bad;
    uint32_t rx_bad_status;
    size_t   rx_bad_length;
    uint8_t  rx_bad_data[DW1000_FRAME_MAXSIZE];
    uint64_t rx_bad_stamp;
    unsigned seq;
    unsigned rx_bad_seq;
    unsigned rx_error_seq;

    bool     rx_timeout;
    uint32_t rx_timeout_status;
} evt = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .wake = PTHREAD_COND_INITIALIZER,
};

static void
cb_tx_done(dw1000_t *dw, uint32_t status)
{
    (void)dw;
    evt.tx_done        = true;
    evt.tx_done_status = status;
}

/* The driver has no lock of its own, so a node that calls it from the
 * line callback and from its own thread serialises the two: held around
 * every driver call either thread makes while the line callback runs the
 * driver (step_rx_from_line_callback()). rx_ok's re-enable runs inside
 * the line callback's pass, which already holds it. Not direct.lock,
 * which rx_ok takes from inside that pass.
 */
static pthread_mutex_t driver_lock = PTHREAD_MUTEX_INITIALIZER;

/* The line callback's second mode, for step_rx_from_line_callback(): it
 * runs the driver itself, as a real port's IRQ thread does, and rx_ok
 * re-enables the receiver once from inside that pass. Guarded by
 * direct.lock: the step's thread arms it and the line callback runs it.
 */
static struct {
    pthread_mutex_t lock;
    pthread_cond_t  done;
    dw1000_t       *dw;         /* non-null while the step runs */
    unsigned        passes;     /* dw1000_process_events() returned */
    unsigned        frames;     /* rx_ok calls in this mode */
    bool            rearmed;    /* the re-enable from rx_ok returned */
    int             rearm_rc;   /* ... with this */
} direct = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .done = PTHREAD_COND_INITIALIZER,
};

static bool
direct_on(void)
{
    pthread_mutex_lock(&direct.lock);
    bool on = direct.dw != NULL;
    pthread_mutex_unlock(&direct.lock);
    return on;
}

/* The first frame re-enables the receiver, the medium answering that
 * RX_CONFIG with the second frame; the second does nothing more, so the
 * exchange ends there.
 */
static void
direct_frame(dw1000_t *dw)
{
    pthread_mutex_lock(&direct.lock);
    unsigned n = ++direct.frames;
    pthread_mutex_unlock(&direct.lock);

    if (n == 1) {
	int rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);

	pthread_mutex_lock(&direct.lock);
	direct.rearmed  = true;
	direct.rearm_rc = rc;
	pthread_mutex_unlock(&direct.lock);
    }
    pthread_cond_broadcast(&direct.done);
}

static void
cb_rx_ok(dw1000_t *dw, uint32_t status, size_t length, bool ranging)
{
    evt.rx_ok         = true;
    evt.rx_ok_status  = status;
    evt.rx_ok_length  = length;
    evt.rx_ok_ranging = ranging;

    if (direct_on())
	direct_frame(dw);
}

static void
cb_rx_error(dw1000_t *dw, uint32_t status)
{
    (void)dw;
    evt.rx_error        = true;
    evt.rx_error_status = status;
    evt.rx_error_seq    = ++evt.seq;
}

static void
cb_rx_bad_frame(dw1000_t *dw, uint32_t status, size_t length)
{
    evt.rx_bad        = true;
    evt.rx_bad_status = status;
    evt.rx_bad_length = length;
    evt.rx_bad_seq    = ++evt.seq;
    if (length <= sizeof(evt.rx_bad_data))
	dw1000_rx_read_frame_data(dw, evt.rx_bad_data, length, 0);
    evt.rx_bad_stamp  = dw1000_rx_get_rmarker_time(dw);
}

static void
cb_rx_timeout(dw1000_t *dw, uint32_t status)
{
    (void)dw;
    evt.rx_timeout        = true;
    evt.rx_timeout_status = status;
}

/* The model calls this once per edge (on the sim inside fx_quiet(), on
 * the wire on its IRQ thread). It says that something happened, or in
 * step_rx_from_line_callback() runs the driver itself.
 */
static void
line_cb(int line, void *args)
{
    (void)args;

    if (line != DW1000_IOLINE_IRQ)
	return;

    pthread_mutex_lock(&direct.lock);
    dw1000_t *dw = direct.dw;
    pthread_mutex_unlock(&direct.lock);
    if (dw != NULL) {
	pthread_mutex_lock(&driver_lock);
	dw1000_process_events(dw);
	pthread_mutex_unlock(&driver_lock);

	pthread_mutex_lock(&direct.lock);
	direct.passes++;
	pthread_cond_broadcast(&direct.done);
	pthread_mutex_unlock(&direct.lock);
	return;
    }

    pthread_mutex_lock(&evt.lock);
    evt.irq = true;
    pthread_cond_signal(&evt.wake);
    pthread_mutex_unlock(&evt.lock);
}

static struct fx              *air;       /* the air node's fixture */
static struct dw1000_emulation *emup;      /* the air node */
static struct dw1000_emulation *wire_emup; /* the wire node */

#define DRAIN_TIMEOUT_MS 2000

static void
drain(struct dw1000_emulation *e)
{
    if ((e != NULL) && !dw1000_emulation_irq_drain(e, DRAIN_TIMEOUT_MS))
	fprintf(stderr, "smoke: the line callback did not drain in %d ms\n",
		DRAIN_TIMEOUT_MS);
}

/* Forget what the callbacks recorded, before the step that will fill it
 * in again. The interrupt flag goes too: a step waits for the interrupt
 * its own action raises. The line callback runs after the call that
 * raised the edge has returned, so the edges already raised by either
 * node are delivered first, or one the previous action raised would land
 * after the clear and pass for one of the next action's.
 */
static void
evt_reset(void)
{
    fx_quiet(air);
    drain(wire_emup);

    pthread_mutex_lock(&evt.lock);
    evt.irq = false;
    pthread_mutex_unlock(&evt.lock);

    evt.tx_done    = false;
    evt.rx_ok      = false;
    evt.rx_error   = false;
    evt.rx_bad     = false;
    evt.seq        = 0;
    evt.rx_timeout = false;
}

/* Wait for the line callback, then do what a real node would do from its
 * own thread: process the events, which is what calls the callbacks. On
 * the sim (@p f, the node's fixture) the wait is fx_quiet(), which runs
 * the line callback for every edge raised by now, and @p timeout_ms is
 * not used; on the wire (@p f NULL) it is bounded by @p timeout_ms.
 */
static bool
wait_irq(struct fx *f, dw1000_t *dw, unsigned timeout_ms)
{
    struct timespec deadline;
    bool got;

    if (f != NULL) {
	fx_quiet(f);
	pthread_mutex_lock(&evt.lock);
	got     = evt.irq;
	evt.irq = false;
	pthread_mutex_unlock(&evt.lock);
	if (got)
	    dw1000_process_events(dw);
	return got;
    }

    clock_gettime(CLOCK_REALTIME, &deadline);
    deadline.tv_sec  += timeout_ms / 1000;
    deadline.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (deadline.tv_nsec >= 1000000000L) {
	deadline.tv_sec  += 1;
	deadline.tv_nsec -= 1000000000L;
    }

    pthread_mutex_lock(&evt.lock);
    while (!evt.irq) {
	if (pthread_cond_timedwait(&evt.wake, &evt.lock, &deadline) != 0)
	    break;
    }
    got = evt.irq;
    evt.irq = false;
    pthread_mutex_unlock(&evt.lock);

    if (got)
	dw1000_process_events(dw);

    return got;
}


/*----------------------------------------------------------------------*/
/* Steps                                                                */
/*----------------------------------------------------------------------*/

#define PAYLOAD_LEN     20
#define FRAME_LEN       (PAYLOAD_LEN + DW1000_CRC_LENGTH)
#define IRQ_TIMEOUT_MS  2000

static const uint8_t payload[PAYLOAD_LEN] = {
    0x41, 0x88, 0x00, 0xcf, 0xbc, 0x01, 0x00, 0x02, 0x00, 0x2a,
    0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99,
};

/* The register macros on a 64-bit value: clearing a flag or setting a
 * field changes that flag or field and nothing above bit 31, whatever
 * the type of the flag's constant. ICRBP is 1u << 31, an unsigned int,
 * whose complement would zero-extend; SYS_STATUS has bits 32..34. */
static const char *
step_reg_macros_64(void)
{
    uint64_t s = UINT64_C(0x7FFFFFFFFF);
    uint64_t f = UINT64_C(0x5501412345);

    DW1000_CLR_FLG(s, SYS_STATUS_ICRBP);
    if (s != UINT64_C(0x7F7FFFFFFF))
	return REASON("CLR_FLG(ICRBP) on 0x7fffffffff gave 0x%010" PRIx64
		      ", want 0x7f7fffffff", s);
    DW1000_CLR_FLG(s, SYS_STATUS_HSRBP);
    if (s != UINT64_C(0x7F3FFFFFFF))
	return REASON("CLR_FLG(HSRBP) gave 0x%010" PRIx64, s);
    DW1000_SET_VAL(f, TX_FCTRL_TXBOFFS, 5u);
    if ((f >> 32) != 0x55)
	return REASON("SET_VAL(TX_FCTRL_TXBOFFS) on a 40-bit TX_FCTRL lost"
		      " its top byte: 0x%010" PRIx64, f);

    /* A value of a signed or promoted type shifted to bit 31: the macro
     * shifts at the register's width, or UBSan (smoke_asan) stops here */
    uint32_t chan  = 0;
    uint8_t  pcode = 24;
    DW1000_SET_VAL(chan, CHAN_CTRL_RX_PCODE, pcode);
    if (chan != UINT32_C(0xC0000000))
	return REASON("SET_VAL(CHAN_CTRL_RX_PCODE, 24) gave 0x%08" PRIx32
		      ", want 0xc0000000", chan);
    return NULL;
}

static const char *
step_tx(dw1000_t *dw, struct fx *f)
{
    struct fx_counts c;
    uint64_t sent, reported;
    uint16_t fcs, want;

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "dw1000_tx_send did not start the transmission";
    if (!wait_irq(f, dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the transmission";
    if (!evt.tx_done)
	return "the tx_done callback was not called";
    if (!(evt.tx_done_status & DW1000_FLG_SYS_STATUS_TXFRS))
	return REASON("TXFRS not in the tx_done status (0x%08" PRIx32 ")",
		      evt.tx_done_status);

    c    = fx_counts(f);
    sent = c.tx_done_time;

    reported = dw1000_tx_get_rmarker_time(dw);
    if (reported != sent)
	return REASON("TX_STAMP is 0x%010" PRIx64 ", the medium sent"
		      " 0x%010" PRIx64, reported, sent);

    if (c.framelen != FRAME_LEN)
	return REASON("the medium saw %zu frame bytes, want %d",
		      c.framelen, FRAME_LEN);
    if (memcmp(c.frame, payload, PAYLOAD_LEN) != 0)
	return "the frame the medium saw is not the payload";

    /* The chip appends the FCS, the driver never sees it: so it is the
     * model's work that is being checked here.
     */
    fcs  = (uint16_t)c.frame[PAYLOAD_LEN] |
	   ((uint16_t)c.frame[PAYLOAD_LEN + 1] << 8);
    want = crc16_ccitt(payload, PAYLOAD_LEN);
    if (fcs != want)
	return REASON("FCS is 0x%04" PRIx16 ", want 0x%04" PRIx16, fcs, want);

    return NULL;
}

/* The frame the medium holds, received intact and stamped as the
 * medium sent it: @p f's, or @p w's when @p f is NULL.
 */
static const char *
step_rx_good(dw1000_t *dw, struct fx *f, struct fx_wire *w)
{
    uint8_t  data[PAYLOAD_LEN];
    uint64_t sent, reported;

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!wait_irq(f, dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the reception";
    if (!evt.rx_ok)
	return "the rx_ok callback was not called";
    if (evt.rx_ok_length != FRAME_LEN)
	return REASON("rx_ok reports %zu bytes, want %d",
		      evt.rx_ok_length, FRAME_LEN);
    if (evt.rx_ok_ranging)
	return "rx_ok reports a ranging frame";

    dw1000_rx_read_frame_data(dw, data, sizeof(data), 0);
    if (memcmp(data, payload, PAYLOAD_LEN) != 0)
	return "the frame read back is not the one that was sent";

    sent = (f != NULL ? fx_counts(f) : fx_wire_counts(w)).rx_time;

    reported = dw1000_rx_get_rmarker_time(dw);
    if (reported != sent)
	return REASON("RX_STAMP is 0x%010" PRIx64 ", the medium sent"
		      " 0x%010" PRIx64, reported, sent);

    return NULL;
}

/* The second frame the medium delivers is damaged in its stored copy
 * (corrupt_nth), and stays so: the frame the medium holds is then the
 * payload, its FCS and the last FCS byte inverted, for this step and for
 * the next one, which delivers it again.
 */
static uint8_t bad_frame[FRAME_LEN];
static uint32_t bad_status;

static const char *
step_rx_bad_crc(dw1000_t *dw, struct fx *f)
{
    struct fx_counts c;

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!wait_irq(f, dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the damaged frame";
    if (evt.rx_ok)
	return "the rx_ok callback was called for a damaged frame";
    if (!evt.rx_error)
	return "the rx_error callback was not called";
    if (!(evt.rx_error_status & DW1000_FLG_SYS_STATUS_RXFCE))
	return REASON("RXFCE not in the rx_error status (0x%08" PRIx32 ")",
		      evt.rx_error_status);

    if (!evt.rx_bad)
	return "the rx_bad_frame callback was not called";
    if (evt.rx_bad_seq >= evt.rx_error_seq)
	return "rx_bad_frame did not run before rx_error";
    if (evt.rx_bad_status != evt.rx_error_status)
	return REASON("rx_bad_frame got status 0x%08" PRIx32 ", rx_error"
		      " got 0x%08" PRIx32,
		      evt.rx_bad_status, evt.rx_error_status);
    if (evt.rx_bad_length != FRAME_LEN)
	return REASON("rx_bad_frame reports %zu bytes, want %d",
		      evt.rx_bad_length, FRAME_LEN);

    c = fx_counts(f);
    memcpy(bad_frame, c.frame, FRAME_LEN);

    if (memcmp(evt.rx_bad_data, bad_frame, FRAME_LEN) != 0)
	return "the frame read in rx_bad_frame is not the one the medium"
	       " sent, FCS included";
    if (memcmp(bad_frame, payload, PAYLOAD_LEN) != 0 ||
	bad_frame[FRAME_LEN - 1] ==
	    (uint8_t)(crc16_ccitt(payload, PAYLOAD_LEN) >> 8))
	return "the medium's frame is not the payload with a damaged FCS";
    if (evt.rx_bad_stamp != c.rx_time)
	return REASON("RX_STAMP read in rx_bad_frame is 0x%010" PRIx64
		      ", the medium sent 0x%010" PRIx64,
		      evt.rx_bad_stamp, c.rx_time);

    bad_status = evt.rx_error_status;
    return NULL;
}

/* With the callback NULL the same damaged frame reaches rx_error alone,
 * with the word it had before.
 */
static const char *
step_rx_bad_crc_no_callback(dw1000_t *dw, dw1000_config_t *cfg, struct fx *f)
{
    cfg->cb.rx_bad_frame = NULL;
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!wait_irq(f, dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the damaged frame";
    if (evt.rx_ok)
	return "the rx_ok callback was called for a damaged frame";
    if (evt.rx_bad)
	return "rx_bad_frame ran with the callback NULL";
    if (!evt.rx_error)
	return "the rx_error callback was not called";
    if (evt.seq != 1)
	return REASON("%u callbacks ran, want rx_error alone", evt.seq);
    if (evt.rx_error_status != bad_status)
	return REASON("rx_error got 0x%08" PRIx32 " with the callback NULL,"
		      " 0x%08" PRIx32 " with it", evt.rx_error_status,
		      bad_status);

    return NULL;
}

/* The payload and its FCS: the frame a medium delivers intact. */
static void
good_frame(uint8_t frame[FRAME_LEN])
{
    uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);

    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]     = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);
}

/* Datagrams a medium should never send, while the receiver is on: the
 * node must survive them, raise no reception, and still take the good
 * frame that follows. On the wire, the only medium that can send them.
 */
static const char *
step_rx_malformed(dw1000_t *dw, struct fx_wire *w)
{
    uint8_t  good[FRAME_LEN];
    uint32_t st;
    const uint32_t rxflags = DW1000_FLG_SYS_STATUS_RXDFR |
			     DW1000_FLG_SYS_STATUS_RXFCG |
			     DW1000_FLG_SYS_STATUS_RXFCE;

    fx_wire_lock(w)->malformed = true;
    fx_wire_unlock(w);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";

    /* The datagrams are all delivered by the time the interrupt wait
     * gives up; none of them may have raised one.
     */
    if (wait_irq(NULL, dw, 300))
	return "a malformed datagram raised an interrupt";
    if (evt.rx_ok || evt.rx_error)
	return "a malformed datagram was reported as a reception";
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (st & rxflags)
	return REASON("a malformed datagram set reception flags"
		      " (SYS_STATUS 0x%08" PRIx32 ")", st);

    fx_wire_lock(w)->malformed = false;
    fx_wire_unlock(w);

    /* Back to a good frame on the same node */
    good_frame(good);
    fx_wire_queue_rx(w, good, sizeof(good));
    dw1000_txrx_off(dw);
    return step_rx_good(dw, NULL, w);
}

static const char *
step_tx_ranging(dw1000_t *dw, struct fx *f)
{

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RANGING) != 0)
	return "dw1000_tx_send did not start the transmission";
    if (!wait_irq(f, dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the transmission";
    if (!evt.tx_done)
	return "the tx_done callback was not called";

    if (!fx_counts(f).ranging)
	return "the medium was not told the frame was a ranging one";

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!wait_irq(f, dw, IRQ_TIMEOUT_MS))
	return "no interrupt for the reception";
    if (!evt.rx_ok)
	return "the rx_ok callback was not called";
    if (!evt.rx_ok_ranging)
	return "rx_ok does not report a ranging frame";

    return NULL;
}

/* Wait on direct.done, with direct.lock held, until *count reaches want
 * or the absolute CLOCK_REALTIME deadline passes. Whether it did.
 */
static bool
direct_wait(const unsigned *count, unsigned want,
	    const struct timespec *deadline)
{
    while (*count < want) {
	if (pthread_cond_timedwait(&direct.done, &direct.lock,
				   deadline) != 0)
	    break;
    }
    return *count >= want;
}

static void
deadline_in(struct timespec *ts, unsigned ms)
{
    clock_gettime(CLOCK_REALTIME, ts);
    ts->tv_sec  += ms / 1000;
    ts->tv_nsec += (long)(ms % 1000) * 1000000L;
    if (ts->tv_nsec >= 1000000000L) {
	ts->tv_sec  += 1;
	ts->tv_nsec -= 1000000000L;
    }
}

/* The line callback runs the driver itself, and rx_ok re-enables the
 * receiver from inside that pass: a driver call that reaches the medium
 * (RX_CONFIG), made from inside the line callback, the air delivering
 * the second frame there. On the sim both passes run inside fx_quiet().
 * Both frames must reach rx_ok within the bound. When they do not, the
 * step waits for a stuck pass to come back before it reports, so that
 * nothing runs the driver beside the steps that follow.
 */
#define DIRECT_TIMEOUT_MS       3000
#define DIRECT_SETTLE_MS        8000

static const char *
step_rx_from_line_callback(dw1000_t *dw, struct fx *f)
{
    struct timespec deadline;
    const char     *why = NULL;

    evt_reset();
    pthread_mutex_lock(&direct.lock);
    direct.dw       = dw;
    direct.passes   = 0;
    direct.frames   = 0;
    direct.rearmed  = false;
    direct.rearm_rc = 0;
    pthread_mutex_unlock(&direct.lock);

    pthread_mutex_lock(&driver_lock);
    int rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    pthread_mutex_unlock(&driver_lock);
    if (rc != 0) {
	pthread_mutex_lock(&direct.lock);
	direct.dw = NULL;
	pthread_mutex_unlock(&direct.lock);
	return "dw1000_rx_start did not start the reception";
    }
    fx_quiet(f);

    deadline_in(&deadline, DIRECT_TIMEOUT_MS);
    pthread_mutex_lock(&direct.lock);
    if (!direct_wait(&direct.frames, 2, &deadline) ||
	!direct_wait(&direct.passes, 2, &deadline)) {
	why = REASON("within %d ms of a driver call made from the line"
		     " callback: %u rx_ok, %u pass(es) returned, the"
		     " re-enable from rx_ok %s; want 2, 2, returned 0",
		     DIRECT_TIMEOUT_MS, direct.frames, direct.passes,
		     direct.rearmed ? "returned" : "still blocked");
	deadline_in(&deadline, DIRECT_SETTLE_MS);
	(void)direct_wait(&direct.passes, direct.frames, &deadline);
    } else if (direct.rearm_rc != 0) {
	why = REASON("dw1000_rx_start from rx_ok returned %d",
		     direct.rearm_rc);
    }
    direct.dw = NULL;
    pthread_mutex_unlock(&direct.lock);

    return why;
}

/* Whether the driver's eight values are @p want, field by field. */
static bool
rxdiag_is(const dw1000_rxdiag_t *got,
	  const struct dw1000_emulation_rx_diagnostics *want)
{
    return got->rxpacc       == want->rxpacc       &&
	   got->rxpacc_nosat == want->rxpacc_nosat &&
	   got->fp_index     == want->fp_index     &&
	   got->fp_ampl1     == want->fp_ampl1     &&
	   got->fp_ampl2     == want->fp_ampl2     &&
	   got->fp_ampl3     == want->fp_ampl3     &&
	   got->std_noise    == want->std_noise    &&
	   got->cir_pwr      == want->cir_pwr;
}

/* One reception of the frame the medium holds, which must reach rx_ok
 * with @p want as its diagnostics. */
static const char *
rx_plan_frame(dw1000_t *dw, struct fx *f, const char *which,
	      const struct dw1000_emulation_rx_diagnostics *want)
{
    dw1000_rxdiag_t got;

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return REASON("dw1000_rx_start refused the %s frame", which);
    if (!wait_irq(f, dw, IRQ_TIMEOUT_MS) || !evt.rx_ok || evt.rx_error)
	return REASON("the %s frame did not reach rx_ok alone", which);
    dw1000_rx_get_diagnostics(dw, &got);
    if (!rxdiag_is(&got, want))
	return REASON("the %s frame reports rxpacc %u fp_index %u cir_pwr"
		      " %u, want %u %u %u", which, (unsigned)got.rxpacc,
		      (unsigned)got.fp_index, (unsigned)got.cir_pwr,
		      (unsigned)want->rxpacc, (unsigned)want->fp_index,
		      (unsigned)want->cir_pwr);
    return NULL;
}

/* Receive plans, one per frame: two queued, a PHY header failure then a
 * set of diagnostics, and a default with other diagnostics. Three
 * frames: the first fails in its PHY header, the second reports the
 * queued diagnostics, the third the default's. Every field differs
 * between the two sets, so a frame given the wrong plan cannot pass. */
#if defined(DW1000_EMULATION_TEST_HOOKS)
/* An edge held back: the frame completes, RXFCG stands in SYS_STATUS, and
 * no interrupt reaches the node until the hold is cleared; then exactly
 * the held edge arrives and rx_ok runs. On the wire: the hold is the
 * live runtime's, on its IRQ thread, as exchange.c uses it.
 */
static const char *
step_irq_hold(dw1000_t *dw, struct fx_wire *w)
{
    const char *why = NULL;
    uint32_t    st  = 0;
    uint8_t     good[FRAME_LEN];

    good_frame(good);
    fx_wire_queue_rx(w, good, sizeof(good));
    evt_reset();
    dw1000_emulation_irq_hold(wire_emup, true);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto out;
    }
    for (int i = 0; i < 2000; i++) {
	st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
	if (st & DW1000_FLG_SYS_STATUS_RXFCG)
	    break;
	usleep(1000);
    }
    if (!(st & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("the frame did not complete (SYS_STATUS 0x%08" PRIx32 ")",
		     st);
	goto out;
    }
    if (wait_irq(NULL, dw, 100)) {
	why = "an interrupt arrived while the line was held";
	goto out;
    }
    dw1000_emulation_irq_hold(wire_emup, false);
    if (!wait_irq(NULL, dw, IRQ_TIMEOUT_MS)) {
	why = "no interrupt once the hold was cleared";
	goto out;
    }
    if (!evt.rx_ok)
	why = "the held edge did not lead to rx_ok";
 out:
    dw1000_emulation_irq_hold(wire_emup, false);
    return why;
}
#endif

static const char *
step_rx_plans_per_frame(dw1000_t *dw, struct fx *f)
{
    static const struct dw1000_emulation_rx_diagnostics queued = {
	.rxpacc   = 0x301, .rxpacc_nosat = 0x302,
	.fp_index = 0x3303, .fp_ampl1 = 0x3304, .fp_ampl2 = 0x3305,
	.fp_ampl3 = 0x3306, .std_noise = 0x3307, .cir_pwr = 0x3308,
    };
    static const struct dw1000_emulation_rx_diagnostics standing = {
	.rxpacc   = 0x401, .rxpacc_nosat = 0x402,
	.fp_index = 0x4403, .fp_ampl1 = 0x4404, .fp_ampl2 = 0x4405,
	.fp_ampl3 = 0x4406, .std_noise = 0x4407, .cir_pwr = 0x4408,
    };
    const char *why = NULL;

    /* A good frame for the medium to deliver on every receive. */
    fx_lock(f)->silent = false;
    fx_unlock(f);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "dw1000_tx_send did not start the transmission";
    if (!wait_irq(f, dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "the frame to receive was not sent";

    dw1000_emulation_rx_default(emup,
	&(struct dw1000_emulation_rx_plan){ .diag = standing });
    dw1000_emulation_rx_next(emup,
	&(struct dw1000_emulation_rx_plan){ .phy_fail = true });
    dw1000_emulation_rx_next(emup,
	&(struct dw1000_emulation_rx_plan){ .diag = queued });

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start refused the first frame";
	goto done;
    }
    if (!wait_irq(f, dw, IRQ_TIMEOUT_MS) || evt.rx_ok || !evt.rx_error ||
	!(evt.rx_error_status & DW1000_FLG_SYS_STATUS_RXPHE)) {
	why = REASON("the first frame did not fail in its PHY header"
		     " (rx_ok %d, rx_error %d, status 0x%08" PRIx32 ")",
		     evt.rx_ok ? 1 : 0, evt.rx_error ? 1 : 0,
		     evt.rx_error_status);
	goto done;
    }
    if ((why = rx_plan_frame(dw, f, "second", &queued)) != NULL)
	goto done;
    why = rx_plan_frame(dw, f, "third", &standing);

done:
    dw1000_emulation_rx_default(emup, NULL);
    return why;
}


#if DW1000_WITH_TEST_FORCE
/*----------------------------------------------------------------------*/
/* The forced blocks                                                    */
/*----------------------------------------------------------------------*/

#define FORCE_PMSC_FIELDS  (DW1000_MSK_PMSC_CTRL0_SYSCLKS | \
			    DW1000_MSK_PMSC_CTRL0_RXCLKS)
#define FORCE_RF_FIELDS    (DW1000_MSK_RF_CONF_PLLFEN | \
			    DW1000_MSK_RF_CONF_LDOFEN)

/* The two registers against @p force, and every other bit against the
 * reading before the first force. */
static const char *
force_check(dw1000_t *dw, uint8_t force, uint8_t pm_before,
	    uint32_t rf_before, const char *when)
{
    uint8_t  pm, want_pm = 0;
    uint32_t rf, want_rf = 0;

    if (force & DW1000_TEST_FORCE_SYS)
	want_pm |= DW1000_VAL_PMSC_CTRL0_SYSCLKS_125M
		       << DW1000_OFF_PMSC_CTRL0_SYSCLKS;
    if (force & DW1000_TEST_FORCE_RX)
	want_pm |= DW1000_VAL_PMSC_CTRL0_RXCLKS_125M
		       << DW1000_OFF_PMSC_CTRL0_RXCLKS;
    if (force & DW1000_TEST_FORCE_PLL)
	want_rf |= DW1000_MSK_RF_CONF_PLLFEN;
    if (force & DW1000_TEST_FORCE_LDO)
	want_rf |= DW1000_MSK_RF_CONF_LDOFEN;

    dw1000_test_force_read(dw, &pm, &rf);
    if ((pm & FORCE_PMSC_FIELDS) != want_pm ||
	(rf & FORCE_RF_FIELDS) != want_rf)
	return REASON("%s: PMSC_CTRL0 0x%02x, RF_CONF 0x%08" PRIx32
		      ", want fields 0x%02x and 0x%08" PRIx32, when, pm, rf,
		      want_pm, want_rf);
    if ((pm & ~FORCE_PMSC_FIELDS & ~DW1000_MSK_PMSC_CTRL0_TXCLKS) !=
	    (pm_before & ~FORCE_PMSC_FIELDS & ~DW1000_MSK_PMSC_CTRL0_TXCLKS) ||
	(rf & ~FORCE_RF_FIELDS) != (rf_before & ~FORCE_RF_FIELDS))
	return REASON("%s: other bits moved, PMSC_CTRL0 0x%02x from 0x%02x,"
		      " RF_CONF 0x%08" PRIx32 " from 0x%08" PRIx32, when, pm,
		      pm_before, rf, rf_before);
    return NULL;
}

/* Every block forced, then through the two driver paths that write
 * PMSC_CTRL0 on their own (the delayed send's TX clock, the
 * accumulator read), then a smaller set, then none. */
static const char *
step_test_force(dw1000_t *dw)
{
    uint8_t     pm0;
    uint32_t    rf0;
    const char *why;

    dw1000_test_force_read(dw, &pm0, &rf0);

    if (!dw1000_test_force(dw, DW1000_TEST_FORCE_ALL))
	return "forcing every block was refused";
    if ((why = force_check(dw, DW1000_TEST_FORCE_ALL, pm0, rf0,
			   "all")) != NULL)
	return why;

    if (dw1000_test_force(dw, 0x10))
	return "a flag outside DW1000_TEST_FORCE_ALL was taken";
    if ((why = force_check(dw, DW1000_TEST_FORCE_ALL, pm0, rf0,
			   "after a refusal")) != NULL)
	return why;

    /* The TX clock forced and released, as a delayed send does
     * (Errata TX-1): SYSCLKS and RXCLKS stay. */
    _dw1000_tx_clock_force(dw, true);
    _dw1000_tx_clock_force(dw, false);
    if ((why = force_check(dw, DW1000_TEST_FORCE_ALL, pm0, rf0,
			   "after the TX clock")) != NULL)
	return why;

#if DW1000_WITH_ACCUMULATOR
    /* The accumulator read gives the receive clock back to the
     * sequencer, unless it is forced. */
    uint8_t buf[9];
    (void)dw1000_rx_read_accumulator(dw, 0, buf, sizeof(buf));
    if ((why = force_check(dw, DW1000_TEST_FORCE_ALL, pm0, rf0,
			   "after an accumulator read")) != NULL)
	return why;
#endif

    if (!dw1000_test_force(dw, DW1000_TEST_FORCE_SYS |
			       DW1000_TEST_FORCE_LDO))
	return "forcing two blocks was refused";
    if ((why = force_check(dw, DW1000_TEST_FORCE_SYS |
			       DW1000_TEST_FORCE_LDO, pm0, rf0,
			   "two")) != NULL)
	return why;

    if (!dw1000_test_force(dw, 0))
	return "giving every block back was refused";
    return force_check(dw, 0, pm0, rf0, "none");
}
#endif


#if DW1000_WITH_ACCUMULATOR
/*----------------------------------------------------------------------*/
/* The accumulator                                                      */
/*----------------------------------------------------------------------*/

/* What the bench measured of the accumulator, and the model follows: it
 * reads as zeros while the receiver is on, as the last frame's CIR once
 * it is off, and a receiver enabled and turned off again with nothing
 * received leaves that CIR in place. The content is the default receive
 * plan's (dw1000_emulation_rx_default()), which only a frame copies in,
 * so a plan changed with no frame since does not show.
 *
 * Read through the driver, so that the dummy octet the chip puts at the
 * head of every accumulator read is the model's to add and the driver's
 * to drop: data[0] is the octet at the index asked for.
 */
static uint8_t acc_frame[DW1000_LEN_ACC_MEM];   /* the frame's CIR     */
static uint8_t acc_later[DW1000_LEN_ACC_MEM];   /* given with no frame */

/* Every octet different from its neighbours and the first ones not
 * zero, so that a read shifted by one, or one that returned zeros,
 * cannot pass. */
static void
acc_pattern(uint8_t *cir, unsigned salt)
{
    for (size_t i = 0; i < DW1000_LEN_ACC_MEM; i++)
	cir[i] = (uint8_t)(i * 7u + salt);
}

/* The whole accumulator, compared with @p want, or with zeros when
 * @p want is NULL. */
static const char *
acc_read_whole(dw1000_t *dw, const uint8_t *want)
{
    static uint8_t buf[DW1000_LEN_ACC_MEM + 1];
    size_t n;

    memset(buf, 0xee, sizeof(buf));
    n = dw1000_rx_read_accumulator(dw, 0, buf, sizeof(buf));
    if (n != DW1000_LEN_ACC_MEM)
	return REASON("read %zu octets, want %d", n, DW1000_LEN_ACC_MEM);
    for (size_t i = 0; i < DW1000_LEN_ACC_MEM; i++) {
	uint8_t w = want != NULL ? want[i] : 0;

	if (buf[i] != w)
	    return REASON("octet %zu is 0x%02x, want 0x%02x", i, buf[i], w);
    }
    return NULL;
}

/* A frame sent, so that the medium holds a good one, then received:
 * with the receiver off again (single buffered), the accumulator is the
 * plan's content, whole and through a window. */
static const char *
step_acc_after_frame(dw1000_t *dw, struct fx *f)
{
    uint8_t     win[9];
    const char *why;

    acc_pattern(acc_frame, 3);
    dw1000_emulation_rx_default(emup, &(struct dw1000_emulation_rx_plan){
	.accumulator = acc_frame, .accumulator_len = sizeof(acc_frame) });

    fx_lock(f)->silent = false;
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "dw1000_tx_send did not start the transmission";
    if (!wait_irq(f, dw, IRQ_TIMEOUT_MS) || !evt.tx_done)
	return "the frame to receive was not sent";

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!wait_irq(f, dw, IRQ_TIMEOUT_MS) || !evt.rx_ok)
	return "the frame was not received";

    if ((why = acc_read_whole(dw, acc_frame)) != NULL)
	return why;

    /* A window in the middle: the dummy octet dropped there too. */
    memset(win, 0xee, sizeof(win));
    if (dw1000_rx_read_accumulator(dw, 1000, win, sizeof(win)) != 8)
	return "a window of 8 octets did not read 8";
    if (memcmp(win, &acc_frame[1000], 8) != 0)
	return REASON("the window at 1000 reads 0x%02x..., want 0x%02x...",
		      win[0], acc_frame[1000]);
    return NULL;
}

/* The receiver on, nothing heard: the accumulator reads as zeros. */
static const char *
step_acc_receiver_on(dw1000_t *dw, struct fx *f)
{
    fx_lock(f)->silent = true;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    return acc_read_whole(dw, NULL);
}

/* The same receiver turned off with nothing received, the plan changed
 * meanwhile: the accumulator is the frame's CIR still. */
static const char *
step_acc_enable_then_off(dw1000_t *dw, struct fx *f)
{
    const char *why;

    acc_pattern(acc_later, 91);
    dw1000_emulation_rx_default(emup, &(struct dw1000_emulation_rx_plan){
	.accumulator = acc_later, .accumulator_len = sizeof(acc_later) });
    dw1000_txrx_off(dw);
    why = acc_read_whole(dw, acc_frame);

    fx_lock(f)->silent = false;
    fx_unlock(f);
    dw1000_emulation_rx_default(emup, NULL);
    return why;
}
#endif

/* RSTn is released, never set: only dw1000_hardreset() resets the model.
 * TX_FCTRL is non-zero after a reset. */
static const char *
step_hardreset(dw1000_t *dw)
{
    _dw1000_reg_write32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE, 0);
    _dw1000_ioline_set(dw->config->reset);
    if (_dw1000_reg_read32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE) != 0)
	return "a plain set of the reset line reset the model";

    dw1000_hardreset(dw);
    if (_dw1000_reg_read32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE) == 0)
	return "dw1000_hardreset did not reset the model";
    return NULL;
}


/* While RSTn is held low the chip does not answer: DEV_ID reads all
 * ones and a write is lost. Release resets the model, so TX_FCTRL is
 * back to its reset value whatever was written while held.
 */
static const char *
step_reset_held(dw1000_t *dw)
{
    _dw1000_reg_write32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE, 0);
    _dw1000_ioline_pull_low(dw->config->reset);
    uint32_t held = _dw1000_reg_read32(dw, DW1000_REG_DEV_ID,
				       DW1000_OFF_NONE);
    _dw1000_reg_write32(dw, DW1000_REG_PANADR, DW1000_OFF_NONE,
			0x12345678);
    _dw1000_ioline_release(dw->config->reset);

    if (held != 0xffffffff)
	return "DEV_ID answered while the reset line was held";
    if (_dw1000_reg_read32(dw, DW1000_REG_DEV_ID, DW1000_OFF_NONE)
	    != 0xdeca0130)
	return "DEV_ID is not the chip's after the release";
    if (_dw1000_reg_read32(dw, DW1000_REG_PANADR, DW1000_OFF_NONE)
	    == 0x12345678)
	return "a write made while held reached the model";
    if (_dw1000_reg_read32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE) == 0)
	return "the release did not reset the model";
    return NULL;
}

#if defined(DW1000_EMULATION_TEST_HOOKS)
/* dw1000_emulation_reset_ignore_hold(): the model answers while held,
 * as a chip whose reset line is not wired would. */
static const char *
step_reset_hold_ignored(dw1000_t *dw)
{
    dw1000_emulation_reset_ignore_hold(emup, true);
    _dw1000_ioline_pull_low(dw->config->reset);
    uint32_t held = _dw1000_reg_read32(dw, DW1000_REG_DEV_ID,
				       DW1000_OFF_NONE);
    _dw1000_ioline_release(dw->config->reset);
    dw1000_emulation_reset_ignore_hold(emup, false);

    if (held != 0xdeca0130)
	return "DEV_ID did not answer with the hold ignored";
    return NULL;
}
#endif


/*----------------------------------------------------------------------*/
/* Plumbing                                                             */
/*----------------------------------------------------------------------*/

/* The interrupt mask is the driver's copy, never a read of the chip: a
 * SYS_MASK holding every bit, as a read the bus corrupts to all ones
 * would show it, must not leak into what dw1000_interrupt() writes, and
 * dw1000_txrx_off() must put the driver's mask back over it. Read back
 * from the chip, a widened mask unmasks events nothing clears (CPLOCK)
 * and holds the IRQ line up for good.
 */
static const char *
step_mask_from_copy(dw1000_t *dw)
{
    const uint32_t want = dw1000_interrupt_get_mask(dw);
    const uint32_t bit  = DW1000_FLG_SYS_MASK_MTXFRS;
    const char    *why  = NULL;
    uint32_t       got;

    evt_reset();
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE,
			0xffffffff);
    dw1000_interrupt(dw, bit, false);
    got = _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE);
    if (got != (want & ~bit))
	why = REASON("dw1000_interrupt() over an all-ones SYS_MASK wrote"
		     " 0x%08" PRIx32 ", want 0x%08" PRIx32,
		     got, want & ~bit);
    dw1000_interrupt(dw, bit, (want & bit) != 0);

    if (why == NULL) {
	_dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE,
			    0xffffffff);
	dw1000_txrx_off(dw);
	got = _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE);
	if (got != want)
	    why = REASON("dw1000_txrx_off() over an all-ones SYS_MASK left"
			 " 0x%08" PRIx32 ", want 0x%08" PRIx32, got, want);
    }

    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE, want);
    evt_reset();
    return why;
}

/* AUTOACK set through dw1000_rx_set_autoack() is in the driver's SYS_CFG
 * copy: a later writer of that copy (dw1000_rx_set_timeout()) keeps it,
 * and a clear takes it out of both.
 */
static const char *
step_autoack_in_step(dw1000_t *dw)
{
    const char *why = NULL;
    uint32_t    got;

    dw1000_rx_set_autoack(dw, true);
    dw1000_rx_set_timeout(dw, 100);
    got = _dw1000_reg_read32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE);
    if (! (got & DW1000_FLG_SYS_CFG_AUTOACK) ||
	! (dw->reg.sys_cfg & DW1000_FLG_SYS_CFG_AUTOACK))
	why = REASON("AUTOACK set, then dw1000_rx_set_timeout(): SYS_CFG"
		     " 0x%08" PRIx32 ", the driver's copy 0x%08" PRIx32,
		     got, dw->reg.sys_cfg);

    dw1000_rx_set_autoack(dw, false);
    dw1000_rx_set_timeout(dw, 0);
    got = _dw1000_reg_read32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE);
    if ((why == NULL) &&
	((got & DW1000_FLG_SYS_CFG_AUTOACK) ||
	 (dw->reg.sys_cfg & DW1000_FLG_SYS_CFG_AUTOACK)))
	why = REASON("AUTOACK cleared: SYS_CFG 0x%08" PRIx32 ", the driver's"
		     " copy 0x%08" PRIx32, got, dw->reg.sys_cfg);
    return why;
}

/* Registers the model stores and drives nothing from: a host access must
 * neither abort the model nor lose the value. The event counters are
 * reached through the raw DIG_DIAG bank, the way the driver does, because
 * no emulation build sets DW1000_WITH_EVENT_COUNTERS.
 */
static const char *
step_placeholder_registers(dw1000_t *dw)
{
    dw1000_tx_set_rx_activation_delay(dw, 0);
    if (_dw1000_reg_read32(dw, DW1000_REG_ACK_RESP_T, DW1000_OFF_NONE) &
	DW1000_MSK_ACK_RESP_T_W4R_TIM)
	return "ACK_RESP_T W4R_TIM is not 0 after being set to 0";

    _dw1000_reg_write32(dw, DW1000_REG_PANADR, DW1000_OFF_NONE, 0x12345678u);
    if (_dw1000_reg_read32(dw, DW1000_REG_PANADR, DW1000_OFF_NONE) !=
	0x12345678u)
	return "PANADR did not read back what was written";

    _dw1000_reg_write16(dw, DW1000_REG_DIG_DIAG, DW1000_OFF_EVC_CTRL,
			DW1000_FLG_EVC_CTRL_EVC_CLR);
    _dw1000_reg_write16(dw, DW1000_REG_DIG_DIAG, DW1000_OFF_EVC_CTRL,
			DW1000_FLG_EVC_CTRL_EVC_EN);
    if (_dw1000_reg_read16(dw, DW1000_REG_DIG_DIAG, DW1000_OFF_EVC_PHE) != 0)
	return "an event counter is not 0: the model counts nothing";
    return NULL;
}

/*----------------------------------------------------------------------*/
/* Tearing a connection down                                            */
/*----------------------------------------------------------------------*/

/* Descriptors open in this process: every number the table holds. */
static int
open_fds(void)
{
    int n = 0;

    for (int fd = 0; fd < getdtablesize(); fd++)
	if (fcntl(fd, F_GETFD) != -1)
	    n++;
    return n;
}

/* rsvc_close() gives back the descriptor rsvc_open() took, and a second
 * rsvc_close() on the same context is harmless: rsvc_free() after them
 * closes nothing more.
 */
static const char *
step_close_releases_fd(void)
{
    const int rounds = 8;
    int before = open_fds();

    for (int i = 0; i < rounds; i++) {
	struct fx_wire *w = fx_wire_start("teardown");
	rsvc_t         *rs;

	if (w == NULL)
	    return REASON("no medium on round %d", i);
	rs = rsvc_open((char *)fx_wire_path(w), (char *)"teardown", NULL);
	if (rs == NULL) {
	    fx_wire_stop(w);
	    return REASON("rsvc_open failed on round %d", i);
	}
	rsvc_close(rs);
	rsvc_close(rs);
	rsvc_free(rs);
	fx_wire_stop(w);
    }

    int after = open_fds();
    if (after != before)
	return REASON("%d descriptors open before %d open and close"
		      " rounds, %d after", before, rounds, after);
    return NULL;
}

struct flood {
    struct fx_wire *wire;
    atomic_bool     stop;
};

/* RX interrupt datagrams to the node without pause: a frame as short as
 * the model accepts (a payload byte and its FCS).
 */
static void *
flooder(void *arg)
{
    struct flood *f = arg;
    uint8_t       frame[3] = { 0x42 };
    uint16_t      fcs      = crc16_ccitt(frame, 1);

    frame[1] = (uint8_t)(fcs & 0xff);
    frame[2] = (uint8_t)(fcs >> 8);
    while (!atomic_load(&f->stop)) {
	fx_wire_send_rx(f->wire, frame, sizeof(frame));
	usleep(50);
    }
    return NULL;
}

/* The model is stopped and destroyed while the medium keeps delivering
 * frames, and only then is the connection closed. The reader must not
 * call into the freed model; built with -fsanitize=address (the
 * smoke_asan build) a call that does is reported and the run fails.
 */
static const char *
step_destroy_before_close(void)
{
    struct flood  flood = { .wire = fx_wire_start("teardown") };
    pthread_t     flood_thread;
    rsvc_t       *rs;
    struct dw1000_emulation *em;

    if (flood.wire == NULL)
	return "no medium";
    rs = rsvc_open((char *)fx_wire_path(flood.wire), (char *)"teardown",
		   NULL);
    if (rs == NULL)
	return "rsvc_open failed";
    em = dw1000_emulation_create(rs, NULL, NULL);
    if (em == NULL)
	return "dw1000_emulation_create failed";

    atomic_init(&flood.stop, false);
    if (pthread_create(&flood_thread, NULL, flooder, &flood) != 0) {
	dw1000_emulation_stop(em);
	dw1000_emulation_destroy(em);
	rsvc_free(rs);
	fx_wire_stop(flood.wire);
	return "cannot start the flooding thread";
    }
    usleep(20000);

    dw1000_emulation_stop(em);
    dw1000_emulation_destroy(em);
    usleep(20000);	/* frames keep arriving with no model */

    atomic_store(&flood.stop, true);
    pthread_join(flood_thread, NULL);
    rsvc_free(rs);
    fx_wire_stop(flood.wire);
    return NULL;
}

#if defined(SMOKE_COUNT_CONTEXTS)
/* rsvc_open() and free(), reached through the link's --wrap
 * (tests/tests-emulation.sh, the smoke build only). While ctx_counting
 * is set, each context rsvc_open() returns takes a slot, and the free()
 * of that pointer empties it. Any thread may call free(), so the slots
 * are atomic.
 */
#define CTX_ROUNDS 4

rsvc_t *__real_rsvc_open(char *socket_path, char *nickname, int *error);
rsvc_t *__wrap_rsvc_open(char *socket_path, char *nickname, int *error);
void    __real_free(void *p);
void    __wrap_free(void *p);

static atomic_bool     ctx_counting;
static atomic_int      ctx_opened;
static _Atomic(void *) ctx_slot[CTX_ROUNDS];

rsvc_t *
__wrap_rsvc_open(char *socket_path, char *nickname, int *error)
{
    rsvc_t *rs = __real_rsvc_open(socket_path, nickname, error);

    if (rs != NULL && atomic_load(&ctx_counting)) {
	int i = atomic_fetch_add(&ctx_opened, 1);
	if (i < CTX_ROUNDS)
	    atomic_store(&ctx_slot[i], (void *)rs);
    }
    return rs;
}

void
__wrap_free(void *p)
{
    if (p != NULL) {
	for (size_t i = 0; i < CTX_ROUNDS; i++) {
	    void *expected = p;
	    if (atomic_compare_exchange_strong(&ctx_slot[i], &expected, NULL))
		break;
	}
    }
    __real_free(p);
}

/* rsvc_free() gives back to the allocator the context rsvc_open()
 * returned, with an emulation created and destroyed on it or with none.
 */
static const char *
step_free_releases_context(void)
{
    atomic_store(&ctx_counting, true);
    for (int i = 0; i < CTX_ROUNDS; i++) {
	struct fx_wire *w = fx_wire_start("release");
	rsvc_t         *rs;

	if (w == NULL) {
	    atomic_store(&ctx_counting, false);
	    return REASON("no medium on round %d", i);
	}
	rs = rsvc_open((char *)fx_wire_path(w), (char *)"release", NULL);
	if (rs == NULL) {
	    atomic_store(&ctx_counting, false);
	    fx_wire_stop(w);
	    return REASON("rsvc_open failed on round %d", i);
	}
	if (i % 2 == 1) {
	    struct dw1000_emulation *em = dw1000_emulation_create(rs, NULL,
								  NULL);
	    dw1000_emulation_stop(em);
	    dw1000_emulation_destroy(em);
	}
	rsvc_free(rs);
	fx_wire_stop(w);
    }
    atomic_store(&ctx_counting, false);

    int opened = atomic_load(&ctx_opened);
    if (opened != CTX_ROUNDS)
	return REASON("%d contexts counted for %d rsvc_open() calls",
		      opened, CTX_ROUNDS);
    int kept = 0;
    for (size_t i = 0; i < CTX_ROUNDS; i++)
	if (atomic_load(&ctx_slot[i]) != NULL)
	    kept++;
    if (kept != 0)
	return REASON("%d of %d contexts never reached free()",
		      kept, CTX_ROUNDS);
    return NULL;
}
#endif


/*----------------------------------------------------------------------*/
/* Main                                                                 */
/*----------------------------------------------------------------------*/

/* A driver on a model: its lines and SPI name the model, its config
 * the four callbacks.
 */
struct node {
    struct dw1000_ioline irq;
    struct dw1000_ioline reset;
    dw1000_spi_driver_t  spi;
    dw1000_config_t      config;
    dw1000_t             dw;
};

/* Any legal radio will do here: channel 5 at 64 MHz PRF, 6.8 Mbps. Its
 * 128-symbol preamble is a proprietary length and .proprietary.sfd a
 * proprietary field, so it builds with the driver's defaults
 * (DW1000_WITH_PROPRIETARY_PREAMBLE_LENGTH and _SFD on), as every test
 * here does.
 */
static struct dw1000_radio radio = {   /* dw1000_configure() takes no const */
    .channel  = 5,
    .prf      = DW1000_PRF_64MHZ,
    .rx_pac   = DW1000_PAC8,
    .tx_plen  = DW1000_PLEN_128,
    .tx_pcode = 10,
    .rx_pcode = 10,
    .bitrate  = DW1000_BITRATE_6800KBPS,
    .tx_power = DW1000_TX_POWER_AUTO,
    .proprietary.sfd = 0,
};

/* @p n driven on @p e, reset, initialised and configured. */
static bool
node_start(struct node *n, struct dw1000_emulation *e, const char *name)
{
    /* The wakeup line is left unset: driving it aborts the process
     * (osal.c says so itself), and NULL is DW1000_IOLINE_NONE.
     */
    n->irq   = (struct dw1000_ioline){ .line = DW1000_IOLINE_IRQ,
				       .emulation = e };
    n->reset = (struct dw1000_ioline){ .line = DW1000_IOLINE_RESET,
				       .emulation = e };
    n->spi   = (dw1000_spi_driver_t){ .emulation = e };
    n->config = (dw1000_config_t){
	.spi              = &n->spi,
	.irq              = &n->irq,
	.reset            = &n->reset,
	.wakeup           = NULL,
	.leds             = 0,
	.lde_loading      = 1,
	.dblbuff          = 0,   /* single buffered, no automatic */
	.rxauto           = 0,   /* re-enable: dblbuff.c covers both */
	.tx_antenna_delay = 16436,
	.rx_antenna_delay = 16436,
	.cb.tx_done       = cb_tx_done,
	.cb.rx_ok         = cb_rx_ok,
	.cb.rx_error      = cb_rx_error,
	.cb.rx_bad_frame  = cb_rx_bad_frame,
	.cb.rx_timeout    = cb_rx_timeout,
    };

    dw1000_init(&n->dw, &n->config);
    dw1000_hardreset(&n->dw);
    if (dw1000_initialise(&n->dw) != 0) {
	fprintf(stderr, "smoke: dw1000_initialise failed on the %s\n", name);
	return false;
    }
    if (dw1000_configure(&n->dw, &radio) != 0) {
	fprintf(stderr, "smoke: dw1000_configure failed on the %s\n", name);
	return false;
    }
    return true;
}

int
main(void)
{
    static struct node live, wired;
    struct fx      *f;
    struct fx_wire *wire;
    rsvc_t         *rsvc;
    char            dir[sizeof(((struct sockaddr_un *)0)->sun_path)];
    char           *slash;
    uint32_t        seed;
    size_t          seedlen = sizeof(seed);
    struct stat     st;

    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGALRM, on_alarm);
    alarm(20);

    /* The air: the second frame it delivers is damaged (step_rx_bad_crc) */
    f    = fx_create_sim(0x0000010000000ull, line_cb, NULL);
    air  = f;
    emup = fx_emulation(f);
    fx_lock(f)->corrupt_nth = 2;
    fx_unlock(f);

    /* The wire, before rsvc_open(), which sends RSVC_OPEN and waits for
     * the reply.
     */
    if ((wire = fx_wire_start("smoke")) == NULL) {
	fprintf(stderr, "smoke: cannot start the wire: %s\n", strerror(errno));
	return 1;
    }
    snprintf(dir, sizeof(dir), "%s", fx_wire_path(wire));
    if ((slash = strrchr(dir, '/')) != NULL)
	*slash = '\0';
    if ((rsvc = rsvc_open((char *)fx_wire_path(wire), (char *)"smoke",
			  NULL)) == NULL) {
	fprintf(stderr, "smoke: rsvc_open failed\n");
	return 1;
    }
    wire_emup = dw1000_emulation_create(rsvc, line_cb, NULL);
    if (rsvc_o(rsvc, RSVC_SEED_GET, &seed, &seedlen) < 0) {
	fprintf(stderr, "smoke: RSVC_SEED_GET failed\n");
	return 1;
    }

    if (!node_start(&live, emup, "air") ||
	!node_start(&wired, wire_emup, "wire"))
	return 1;

    step("register macros keep the bits above 31", step_reg_macros_64());
    step("tx",          step_tx(&live.dw, f));
    step("rx good",     step_rx_good(&live.dw, f, NULL));
    step("rx bad crc",  step_rx_bad_crc(&live.dw, f));
    step("rx bad crc, no rx_bad_frame",
			step_rx_bad_crc_no_callback(&live.dw, &live.config, f));
    step("rx malformed", step_rx_malformed(&wired.dw, wire));
    step("tx ranging",  step_tx_ranging(&live.dw, f));
    step("rx from the line callback",
			step_rx_from_line_callback(&live.dw, f));
    step("rx plans, one per frame",
			step_rx_plans_per_frame(&live.dw, f));
#if defined(DW1000_EMULATION_TEST_HOOKS)
    step("irq hold",    step_irq_hold(&wired.dw, wire));
#endif
#if DW1000_WITH_ACCUMULATOR
    step("accumulator after a frame", step_acc_after_frame(&live.dw, f));
    step("accumulator with the receiver on",
			step_acc_receiver_on(&live.dw, f));
    step("accumulator after an enable with nothing received",
			step_acc_enable_then_off(&live.dw, f));
#endif
#if DW1000_WITH_TEST_FORCE
    step("forced blocks held through the TX clock and the accumulator",
			step_test_force(&live.dw));
#endif

    step("interrupt mask from the driver's copy",
			step_mask_from_copy(&live.dw));
    step("AUTOACK kept in the driver's SYS_CFG copy",
			step_autoack_in_step(&live.dw));

    step("hardreset releases the reset line", step_hardreset(&live.dw));
    step("reset line held: no answer, release resets",
			step_reset_held(&live.dw));
#if defined(DW1000_EMULATION_TEST_HOOKS)
    step("reset line held, hold ignored: the model answers",
			step_reset_hold_ignored(&live.dw));
#endif
    step("placeholder registers take their accesses",
			step_placeholder_registers(&live.dw));

    step("close releases its descriptor", step_close_releases_fd());
    step("destroy before close", step_destroy_before_close());
#if defined(SMOKE_COUNT_CONTEXTS)
    step("a released connection gives its context back",
			step_free_releases_context());
#endif

    dw1000_txrx_off(&live.dw);
    dw1000_txrx_off(&wired.dw);
    fx_quiet(f);
    drain(wire_emup);
    fx_destroy(f);
    dw1000_emulation_destroy(wire_emup);
    rsvc_free(rsvc);
    fx_wire_stop(wire);

    step("cleanup", (stat(dir, &st) < 0 && errno == ENOENT)
		    ? NULL
		    : REASON("the socket directory %s is still there", dir));

    return failures == 0 ? 0 : 1;
}

// Local Variables:
// mode: c
// c-basic-offset: 4
// End:
