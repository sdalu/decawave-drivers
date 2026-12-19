/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The parts of port/emulation that need a clock: SYS_TIME, the delayed
 * send of UM 3.3 with the lead measurement and the too-late counters
 * built on it, the delayed receive of UM 4.2, and the two receive
 * timeouts the model can raise (RXRFTO and RXPTO).
 *
 * The medium is the fixture (fixture.h). It stamps with fx_now(), the
 * clock the model's SYS_TIME reads (the sim's own in a sim), so
 * the two halves can be compared to the tick.
 *
 * It also holds its frames: nothing is delivered unless a step says so,
 * because a timeout is a thing that happens when no frame arrives. A
 * step that needs a frame or a completion to land after its call has
 * returned asks the fixture for a delay or a hold.
 *
 * Most steps run on the air in a sim (fx_create_sim()), whose clock
 * moves only when a step runs it on, and a driver call between two of
 * those takes no chip time. Two run on the live air (fx_create_live()),
 * because what they assert needs chip time to pass inside one driver
 * call: the lead measurement and the late send with no retry. The six
 * that test the socket transport run on the wire (fx_wire_start()): the
 * late frame fenced by a round trip, the create/destroy cycles, the
 * unanswered call, the late reply, the medium that vanishes and a send
 * kept on the thread that queued it.
 *
 * The line callback here only signals, and the steps run the driver
 * from their own thread, because what they check is what the driver
 * does between two of their own actions. On the sim the callback runs
 * on that thread too, inside fx_quiet() and the sim's run_until.
 *
 * The whole run is under alarm(60): the steps here deliberately wait for
 * timeouts, so it needs more room than the smoke test's alarm(20).
 */

#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <signal.h>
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
#include "dw1000/dw1000_lead.h"
#include "dw1000/emulation.h"
#include "dw1000/osal.h"
#include "rsvc.h"

#include "../common/check.h"
#include "fixture.h"
#include "stub.h"
#include "invariant.h"

#if defined(__FreeBSD__)
#include <sys/sysctl.h>
#include <sys/user.h>
#endif


/*----------------------------------------------------------------------*/
/* How many threads this process has                                    */
/*----------------------------------------------------------------------*/

/* Used by one step, to tell a model that was joined from one that was
 * merely abandoned. Where the answer cannot be had, the step says so and
 * checks what it still can.
 */
static int
thread_count(void)
{
#if defined(__FreeBSD__)
    int mib[4] = { CTL_KERN, KERN_PROC,
		   KERN_PROC_PID | KERN_PROC_INC_THREAD, (int)getpid() };
    size_t len = 0;
    if (sysctl(mib, 4, NULL, &len, NULL, 0) != 0)
	return -1;
    return (int)(len / sizeof(struct kinfo_proc));
#elif defined(__linux__)
    FILE *f = fopen("/proc/self/status", "r");
    char  line[256];
    int   n = -1;
    if (f == NULL)
	return -1;
    while (fgets(line, sizeof(line), f))
	if (sscanf(line, "Threads: %d", &n) == 1)
	    break;
    fclose(f);
    return n;
#else
    return -1;
#endif
}


/*----------------------------------------------------------------------*/
/* The node                                                             */
/*----------------------------------------------------------------------*/

static struct {
    pthread_mutex_t lock;
    pthread_cond_t  wake;
    bool            irq;
    uint64_t        irq_at;     /* the model's clock when the line rose */

    bool     tx_done;
    bool     rx_ok;
    bool     rx_error;
    uint32_t rx_error_status;
    bool     rx_timeout;
    uint32_t rx_timeout_status;
    int      rx_start_rc;               /* from a callback, when rearm */
    bool     tx_dropped;
} evt = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
};

/* The line's condition variable times out on the monotonic clock, as
 * wait_line() computes its deadline on it: a step's wait does not
 * stretch or shrink with a wall-clock adjustment. Called once, before
 * any thread signals it. */
static void
evt_init(void)
{
    pthread_condattr_t attr;

    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&evt.wake, &attr);
    pthread_condattr_destroy(&attr);
}

static void cb_tx_done(dw1000_t *dw, uint32_t status)
{ (void)dw; (void)status; evt.tx_done = true; }

/* Set by a step: the rx_ok and rx_error callbacks re-arm the receiver,
 * the way a single buffered host's do, and record what the call said. */
static bool rearm;

static void cb_rx_ok(dw1000_t *dw, uint32_t status, size_t length, bool rng)
{
    (void)status; (void)length; (void)rng;
    evt.rx_ok = true;
    if (rearm)
	evt.rx_start_rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
}

static void cb_rx_error(dw1000_t *dw, uint32_t status)
{
    evt.rx_error = true;
    evt.rx_error_status = status;
    if (rearm)
	evt.rx_start_rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
}

static void cb_rx_timeout(dw1000_t *dw, uint32_t status)
{ (void)dw; evt.rx_timeout = true; evt.rx_timeout_status = status; }

static void cb_tx_dropped(dw1000_t *dw)
{ (void)dw; evt.tx_dropped = true; }

/* Called by the model once per edge: a live node's on its IRQ thread,
 * the sim node's inside its run_until. Signals, and nothing else: the
 * steps run the driver from their own thread. @p args is NULL for a
 * live node, whose clock is dw1000_emulation_clock(); for the sim node
 * it points at the sim's fixture, whose clock is the sim's.
 */
static void
line_cb(int line, void *args)
{
    struct fx *const *sim = args;

    if (line != DW1000_IOLINE_IRQ)
	return;

    pthread_mutex_lock(&evt.lock);
    evt.irq    = true;
    evt.irq_at = (sim != NULL) ? fx_now(*sim) : dw1000_emulation_clock();
    pthread_cond_signal(&evt.wake);
    pthread_mutex_unlock(&evt.lock);
}

static struct dw1000_emulation *emup;      /* the model, for its knobs */
static struct dw1000_emulation *wire_emup; /* the wire steps' model */
static struct fx               *sim_fx;    /* the sim node's fixture */

/* The line callback runs on a live model's IRQ thread, after the call
 * that raised the edge has returned, and on the sim at its next
 * run_until: the edges already raised are delivered before the flag is
 * cleared, or one the step's previous action raised would land after
 * the clear and pass for one of the next action's.
 */
#define DRAIN_TIMEOUT_MS 2000

static void
evt_drain(struct dw1000_emulation *e)
{
    if ((e != NULL) && !dw1000_emulation_irq_drain(e, DRAIN_TIMEOUT_MS))
	fprintf(stderr, "timing: the line callback did not drain in %d ms\n",
		DRAIN_TIMEOUT_MS);
}

static void
evt_reset(void)
{
    evt_drain(emup);
    evt_drain(wire_emup);
    if (sim_fx != NULL)
	fx_quiet(sim_fx);

    pthread_mutex_lock(&evt.lock);
    evt.irq = false;
    pthread_mutex_unlock(&evt.lock);

    evt.tx_done    = false;
    evt.rx_ok      = false;
    evt.rx_error   = false;
    evt.rx_error_status = 0;
    evt.rx_timeout = false;
    evt.rx_timeout_status = 0;
    evt.rx_start_rc = 0;
    evt.tx_dropped = false;
}

/* Whether the line has risen since it was last waited for, and in *at,
 * when given, the model's clock as it last rose: line_cb() writes both
 * under evt.lock from another thread, so they are read under it. */
static bool
line_state(uint64_t *at)
{
    bool raised;

    pthread_mutex_lock(&evt.lock);
    raised = evt.irq;
    if (at != NULL)
	*at = evt.irq_at;
    pthread_mutex_unlock(&evt.lock);

    return raised;
}

/* Wait for the interrupt line, and leave whatever raised it unprocessed. */
static bool
wait_line(unsigned timeout_ms)
{
    struct timespec deadline;
    bool got;

    clock_gettime(CLOCK_MONOTONIC, &deadline);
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

    return got;
}

static bool
wait_irq(dw1000_t *dw, unsigned timeout_ms)
{
    bool got = wait_line(timeout_ms);

    if (got)
	dw1000_process_events(dw);

    return got;
}

/* The monotonic clock, in milliseconds. */
static uint64_t
monotonic_ms(void)
{
    struct timespec now;

    clock_gettime(CLOCK_MONOTONIC, &now);
    return (uint64_t)now.tv_sec * 1000 + (uint64_t)now.tv_nsec / 1000000;
}

/* Process every interrupt for up to timeout_ms, and stop early only once
 * *flag is set: an edge of something else, a frame of the receiver's
 * re-enable or a completion, is processed and the wait goes on. Whether
 * *flag was set. */
static bool
wait_for(dw1000_t *dw, const bool *flag, unsigned timeout_ms)
{
    const uint64_t end = monotonic_ms() + timeout_ms;
    uint64_t       now;

    while (!*flag && ((now = monotonic_ms()) < end))
	wait_irq(dw, (unsigned)(end - now));

    return *flag;
}

/* wait_line() on the sim node of @p f: the edges due now are delivered
 * (fx_quiet()), and the line has risen or not. Nothing raises it later
 * unless the step runs the sim on, so there is nothing to wait for. */
static bool
sim_wait_line(struct fx *f)
{
    bool got;

    fx_quiet(f);
    pthread_mutex_lock(&evt.lock);
    got     = evt.irq;
    evt.irq = false;
    pthread_mutex_unlock(&evt.lock);

    return got;
}

/* wait_irq() on the sim node of @p f. */
static bool
sim_wait_irq(dw1000_t *dw, struct fx *f)
{
    bool got = sim_wait_line(f);

    if (got)
	dw1000_process_events(dw);

    return got;
}

/* wait_for() on the sim node of @p f: every edge due now is processed,
 * those its processing raises included, until *flag is set or no edge
 * is left. Whether *flag was set. */
static bool
sim_wait_for(dw1000_t *dw, struct fx *f, const bool *flag)
{
    while (!*flag && sim_wait_irq(dw, f))
	;

    return *flag;
}


/*----------------------------------------------------------------------*/
/* Steps on the frozen clock                                            */
/*----------------------------------------------------------------------*/

/* A step on the frozen clock runs on the sim node. Its clock moves only
 * inside the sim's run_until, so it is frozen between two of them by
 * construction, and every run_until returns with nothing left due up to
 * its end: what a step asserts is an exact tick count, no wait of a step
 * can be outrun by the model, and none needs a timeout.
 */

/* Moves the sim's clock on by @p ticks, to the tick, running everything
 * that comes due on the way. */
static void
advance(struct fx *f, uint64_t ticks)
{
    struct dw1000_emulation_sim *sim = fx_sim(f);

    dw1000_emulation_sim_run_until(sim,
				   dw1000_emulation_sim_now(sim) + ticks);
}

/* Runs @p fn on the sim node @p dw of @p f. */
static const char *
frozen(const char *(*fn)(dw1000_t *, struct fx *),
       dw1000_t *dw, struct fx *f)
{
    return fn(dw, f);
}

/* Whether the medium holds the completion a step asked it to hold
 * (hold_for_step): it takes the hold inside the send that reaches it,
 * and clears the flag as it does. A delayed send reaches it at its
 * RMARKER, so a frozen step asks once it has advanced past that. */
static bool
hold_taken(struct fx *f)
{
    const bool pending = fx_lock(f)->hold_for_step;

    fx_unlock(f);
    return !pending;
}

/* Runs everything due now, the clock not moving: a start the model drops
 * or a send it refuses has then left nothing on its way to the medium.
 * An immediate send reaches the medium before its start returns. */
static void
settle(struct fx *f)
{
    fx_quiet(f);
}

/* dw1000_now(), through the link's --wrap (tests/tests-emulation.sh):
 * the port's clock, or a reading a step froze. Only the main thread
 * calls the driver, so only it reads the frozen value. */
dw1000_time_t __real_dw1000_now(void);
dw1000_time_t __wrap_dw1000_now(void);

static dw1000_time_t now_frozen;        /* 0: the clock runs */
static dw1000_time_t now_stride;        /* added at each reading */
static dw1000_time_t now_offset;        /* the strides added so far */

dw1000_time_t
__wrap_dw1000_now(void)
{
    if (now_frozen != 0)
	return now_frozen;
    now_offset += now_stride;
    return __real_dw1000_now() + now_offset;
}

/* The SPI transfers of one node, recorded between spi_rec_start() and
 * spi_rec_stop() through the link's --wrap of the port's two transfer
 * functions (tests/tests-emulation.sh): the register, the direction,
 * and a write's first data octet. Only the main thread runs the driver,
 * the sim's included; the other nodes' transfers are not recorded. */
void __real__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __real__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __wrap__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __wrap__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);

#define SPI_REC_MAX	64

struct spi_op {
    uint8_t reg;
    bool    write;
    uint8_t first;              /* a write's first data octet, else 0 */
};

static const dw1000_spi_driver_t *spi_rec_on;   /* NULL: not recording */
static struct spi_op               spi_rec[SPI_REC_MAX];
static unsigned                    spi_rec_n;  /* may pass SPI_REC_MAX */

static void
spi_rec_note(const dw1000_spi_driver_t *spi, const uint8_t *hdr,
	     const uint8_t *data, size_t datalen, bool write)
{
    if ((spi_rec_on == NULL) || (spi != spi_rec_on))
	return;
    if (spi_rec_n < SPI_REC_MAX)
	spi_rec[spi_rec_n] = (struct spi_op){
	    .reg   = hdr[0] & 0x3F,     /* UM 2.2.1.2 */
	    .write = write,
	    .first = (write && (datalen > 0)) ? data[0] : 0,
	};
    spi_rec_n++;
}

void
__wrap__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			size_t hdrlen, uint8_t *data, size_t datalen)
{
    spi_rec_note(spi, hdr, data, datalen, true);
    __real__dw1000_spi_send(spi, hdr, hdrlen, data, datalen);
}

void
__wrap__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			size_t hdrlen, uint8_t *data, size_t datalen)
{
    spi_rec_note(spi, hdr, NULL, 0, false);
    __real__dw1000_spi_recv(spi, hdr, hdrlen, data, datalen);
}

static void
spi_rec_start(const dw1000_t *dw)
{
    spi_rec_n  = 0;
    spi_rec_on = dw->config->spi;
}

static void
spi_rec_stop(void)
{
    spi_rec_on = NULL;
}

/* The transfers recorded, one "W0d:02" or "R0f" per transfer (register,
 * and a write's first octet), into @p buf. */
static const char *
spi_rec_format(char *buf, size_t len)
{
    size_t n = 0;

    buf[0] = '\0';
    for (unsigned i = 0 ; (i < spi_rec_n) && (i < SPI_REC_MAX) ; i++) {
	const struct spi_op *op = &spi_rec[i];
	int k = op->write
	    ? snprintf(buf + n, len - n, "%sW%02x:%02x", i ? " " : "",
		       op->reg, op->first)
	    : snprintf(buf + n, len - n, "%sR%02x", i ? " " : "", op->reg);
	if ((k < 0) || ((size_t)k >= len - n))
	    break;
	n += (size_t)k;
    }
    return buf;
}

/* The index of the first recorded SYS_CTRL write whose first octet
 * carries @p flag, or -1 */
static int
spi_rec_sys_ctrl(uint8_t flag)
{
    for (unsigned i = 0 ; (i < spi_rec_n) && (i < SPI_REC_MAX) ; i++)
	if (spi_rec[i].write && (spi_rec[i].reg == DW1000_REG_SYS_CTRL) &&
	    (spi_rec[i].first & flag))
	    return (int)i;
    return -1;
}

/* The index of the first recorded write to @p reg, or -1 */
static int
spi_rec_write(uint8_t reg)
{
    for (unsigned i = 0 ; (i < spi_rec_n) && (i < SPI_REC_MAX) ; i++)
	if (spi_rec[i].write && (spi_rec[i].reg == reg))
	    return (int)i;
    return -1;
}

/* The driver's dropped-send check dates its sightings on the host clock
 * with DW1000_HOST_CLOCK and on the chip's without. A step that judges
 * it runs with both frozen (frozen_sighted()) and moves both by the same
 * span (sightings_advance()), so the span between two sightings is
 * exact whichever clock the build dates them on. */
static void
sightings_advance(struct fx *f, unsigned usec)
{
#if DW1000_HOST_CLOCK
    now_frozen += usec;
#endif
    advance(f, DW1000_USEC_TO_CLOCK(usec));
}

/* Runs @p fn on the sim node @p dw of @p f, the host clock frozen. */
static const char *
frozen_sighted(const char *(*fn)(dw1000_t *, struct fx *),
	       dw1000_t *dw, struct fx *f)
{
    const char *why;

    now_frozen = __real_dw1000_now();
    why        = frozen(fn, dw, f);
    now_frozen = 0;
    return why;
}


/*----------------------------------------------------------------------*/
/* Steps                                                                */
/*----------------------------------------------------------------------*/

/* The receive mode this build runs the suite in: tests/tests-emulation.sh
 * builds it twice, single and double buffered, since the driver's paths
 * differ by mode and every step has to hold in both. */
#ifndef TIMING_DBLBUFF
#define TIMING_DBLBUFF  0
#endif

#define PAYLOAD_LEN     20
#define FRAME_LEN       (PAYLOAD_LEN + DW1000_CRC_LENGTH)
#define IRQ_TIMEOUT_MS  2000

/* The radio this test configures, the main model and the throwaway ones
 * alike: channel 5, 64 MHz PRF, 6.8 Mbps, PAC 8, a 128-symbol preamble.
 * One preamble symbol is then 508 * 128 ticks and Ton is 136 of them:
 * 8 843 264 ticks, about 138.4 us. Every lead below is chosen against
 * that, and the steps are sized against these numbers. Not const:
 * dw1000_configure() takes it as it is and copies it.
 */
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
};

#define USEC(x)         ((uint64_t)DW1000_USEC_TO_CLOCK(x))
#define MSEC(x)         USEC((x) * 1000)

static rsvc_t *g_rsvc;          /* the wire's connection, tuned by its steps */

/* The sim node's rx_keep_on/manual policy is flipped per step through
 * this: main() points it at its config before dw1000_initialise(), and a
 * keep-on step sets rx_keep_on at its start and clears it before every
 * return. No step left on the air node flips its policy.
 */
static dw1000_config_t *sim_cfgp;

static const uint8_t payload[PAYLOAD_LEN] = {
    0x41, 0x88, 0x00, 0xcf, 0xbc, 0x01, 0x00, 0x02, 0x00, 0x2a,
    0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99,
};

/* TX_TIME.TX_RAWST, which has no public accessor: the driver exposes the
 * RMARKER (TX_STAMP) and nothing else, and it is exactly the difference
 * between the two that a delayed send is being checked on here.
 */
static uint64_t
tx_get_rawst(dw1000_t *dw)
{
    uint64_t raw = 0;
    _dw1000_reg_read(dw, DW1000_REG_TX_TIME, DW1000_OFF_TX_TIME_TX_RAWST,
		     (uint8_t *)&raw, 5);
    return dw1000_le64_to_cpu(raw);
}

/* Signed distance on the 40-bit clock, as the model computes it. */
static int64_t
delta(uint64_t a, uint64_t b)
{
    uint64_t d = (b - a) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    return (d & (1ull << (DW1000_TIME_CLOCK_BITS - 1)))
	 ? (int64_t)d - (int64_t)(1ull << DW1000_TIME_CLOCK_BITS)
	 : (int64_t)d;
}

/* SYS_TIME reads the clock the medium stamps with, and moves with it.
 * On the frozen clock it reads that clock to the tick, and 20 ms of it
 * later reads exactly 20 ms more.
 */
static const char *
sys_time_frozen(dw1000_t *dw, struct fx *f)
{
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    uint64_t       clock, reg, later;

    clock = fx_now(f);
    reg   = dw1000_get_system_time(dw);

    if (reg == 0)
	return "SYS_TIME reads zero";
    if (reg != clock)
	return REASON("SYS_TIME reads 0x%010" PRIx64 ", the clock 0x%010"
		      PRIx64, reg, clock);

    advance(f, MSEC(20));
    later = dw1000_get_system_time(dw);
    if (later != ((reg + MSEC(20)) & mask))
	return REASON("SYS_TIME advanced %" PRId64 " ticks over 20 ms of"
		      " clock, want %" PRIu64, delta(reg, later), MSEC(20));

    return NULL;
}

static const char *
step_sys_time(dw1000_t *dw, struct fx *f)
{
    return frozen(sys_time_frozen, dw, f);
}

/* A delayed send, on the frozen clock. The frame must leave at the
 * programmed time to the tick, and TX_RAWST must be that time exactly:
 * UM 3.3 makes the RMARKER the programmed value by construction, so
 * there is nothing to round. One tick short of it nothing has gone out
 * and the line is low; at it, the medium has seen the request, stamped
 * with that very tick.
 */
static const char *
tx_delayed_frozen(dw1000_t *dw, struct fx *f)
{
    uint64_t    now, dx, want_raw, raw, stamp, seen;
    int64_t     ahead;
    unsigned    before, count;
    uint16_t    antd = 16436;

    evt_reset();
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    before = fx_counts(f).tx;

    /* 5 ms ahead: neither HPDWARN (the start time behind us) nor TXPUTE
     * (within a few microseconds) applies, and the clock does not move
     * until the step moves it.
     */
    now = dw1000_get_system_time(dw);
    dx  = (now + MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    want_raw = dx & ~0x1FFull;
    ahead    = delta(now, want_raw);

    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);

    if (dw1000_tx_start(dw, DW1000_TX_DELAYED_START) != 0)
	return "dw1000_tx_start refused a send programmed 5 ms ahead";

    advance(f, (uint64_t)ahead - 1);
    count = fx_counts(f).tx;
    if (count != before)
	return "the frame went out a tick before its programmed time";
    if (line_state(NULL))
	return "the line rose a tick before the programmed time";

    advance(f, 1);
    count = fx_counts(f).tx;
    seen  = fx_counts(f).tx_seen_at;
    if (count != before + 1)
	return REASON("the medium saw %u sends at the programmed time,"
		      " want 1", count - before);
    if (seen != want_raw)
	return REASON("the medium saw the frame at 0x%010" PRIx64 ", want"
		      " the programmed 0x%010" PRIx64, seen, want_raw);

    /* The completion is a datagram the medium sent after its reply. */
    if (!sim_wait_for(dw, f, &evt.tx_done))
	return "the tx_done callback was not called";

    raw   = tx_get_rawst(dw);
    stamp = dw1000_tx_get_rmarker_time(dw);

    if (raw != want_raw)
	return REASON("TX_RAWST is 0x%010" PRIx64 ", programmed 0x%010"
		      PRIx64, raw, want_raw);
    if (stamp != ((want_raw + antd) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1)))
	return REASON("TX_STAMP is 0x%010" PRIx64 ", want raw + antenna"
		      " delay 0x%010" PRIx64, stamp, want_raw + antd);

    return NULL;
}

static const char *
step_tx_delayed(dw1000_t *dw, struct fx *f)
{
    return frozen(tx_delayed_frozen, dw, f);
}

/* TX_ANTD rewritten between a send and its completion: the send keeps
 * the antenna delay it was built with, the one the medium was told, so
 * TX_STAMP and TX_RAWST are those of the old value. Delayed, TX_STAMP is
 * DX_TIME plus the old delay; immediate, TX_RAWST is the medium's stamp
 * less it. The new value is 512 ticks on, so that a model taking it would
 * still find the raw stamp on its 512-tick boundary and report wrong
 * stamps rather than stop.
 */
static const char *
tx_antd_kept_frozen(dw1000_t *dw, struct fx *f)
{
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    uint16_t       antd = _dw1000_reg_read16(dw, DW1000_REG_TX_ANTD,
					     DW1000_OFF_NONE);
    uint64_t       now, dx, want_raw, raw, stamp, medium;
    int64_t        ahead;
    const char    *why = NULL;

    evt_reset();
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    // Delayed: the stamps are worked out from DX_TIME at the completion
    now      = dw1000_get_system_time(dw);
    dx       = (now + MSEC(5)) & mask;
    want_raw = dx & ~0x1FFull;
    ahead    = delta(now, want_raw);
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);
    if (dw1000_tx_start(dw, DW1000_TX_DELAYED_START) != 0) {
	why = "dw1000_tx_start refused a send programmed 5 ms ahead";
	goto done;
    }
    _dw1000_reg_write16(dw, DW1000_REG_TX_ANTD, DW1000_OFF_NONE,
			(uint16_t)(antd + 512));
    advance(f, (uint64_t)ahead);
    if (!sim_wait_for(dw, f, &evt.tx_done)) {
	why = "no completion for the delayed send";
	goto done;
    }
    stamp = dw1000_tx_get_rmarker_time(dw);
    if (stamp != ((want_raw + antd) & mask)) {
	why = REASON("delayed: TX_STAMP is 0x%010" PRIx64 ", want DX_TIME"
		     " plus the antenna delay the send carried, 0x%010"
		     PRIx64, stamp, (want_raw + antd) & mask);
	goto done;
    }

    // Immediate: the medium's stamp, held until TX_ANTD has changed
    _dw1000_reg_write16(dw, DW1000_REG_TX_ANTD, DW1000_OFF_NONE, antd);
    evt_reset();
    fx_lock(f)->hold_for_step = true;
    fx_unlock(f);
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    if (dw1000_tx_start(dw, DW1000_TX_IMMEDIATE) != 0) {
	why = "dw1000_tx_start refused an immediate send";
	goto done;
    }
    if (!hold_taken(f)) {
	why = "the medium holds no completion for the immediate send";
	goto done;
    }
    _dw1000_reg_write16(dw, DW1000_REG_TX_ANTD, DW1000_OFF_NONE,
			(uint16_t)(antd + 512));
    medium = fx_counts(f).tx_done_time;
    fx_release_held(f);
    if (!sim_wait_for(dw, f, &evt.tx_done)) {
	why = "no completion for the immediate send";
	goto done;
    }
    raw   = tx_get_rawst(dw);
    stamp = dw1000_tx_get_rmarker_time(dw);
    if (raw != ((medium - antd) & mask))
	why = REASON("immediate: TX_RAWST is 0x%010" PRIx64 ", want the"
		     " medium's stamp less the antenna delay the send"
		     " carried, 0x%010" PRIx64, raw, (medium - antd) & mask);
    else if (stamp != medium)
	why = REASON("immediate: TX_STAMP is 0x%010" PRIx64 ", want the"
		     " medium's 0x%010" PRIx64, stamp, medium);

done:
    fx_release_held(f);
    _dw1000_reg_write16(dw, DW1000_REG_TX_ANTD, DW1000_OFF_NONE, antd);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_tx_antd_kept(dw1000_t *dw, struct fx *f)
{
    return frozen(tx_antd_kept_frozen, dw, f);
}

/* A delayed send programmed for a time already gone by. UM 3.3 raises
 * HPDWARN and leaves the decision to the host; the driver's decision is
 * to cancel and report -1.
 *
 * On the frozen clock the programmed time is 5 ms behind the clock to
 * the tick, and 50 ms of clock after the refusal nothing has gone out.
 */
static const char *
tx_delayed_late_frozen(dw1000_t *dw, struct fx *f)
{
    unsigned    before, after;
    uint64_t    dx;

    evt_reset();
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    before = fx_counts(f).tx;

    dx = (dw1000_get_system_time(dw) - MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);

    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);

    if (dw1000_tx_start(dw, DW1000_TX_DELAYED_START) == 0)
	return "dw1000_tx_start accepted a send programmed in the past";

    /* The driver answered TRXOFF, so the held frame must have been
     * dropped rather than going out a lap later.
     */
    advance(f, MSEC(50));
    after = fx_counts(f).tx;
    if (after != before)
	return "the cancelled frame was transmitted anyway";

    /* UM 7.2.17: HPDWARN "is READ ONLY. It will clear when the delayed
     * TX/RX is cancelled". The driver's answer to the warning was a
     * TRXOFF, which is that cancellation, so the bit must now be gone,
     * without the host writing anything, because writing it does
     * nothing. A model that latched it would leave it set here.
     */
    if ((_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE) &
	 DW1000_FLG_SYS_STATUS_HPDWARN) != 0)
	return "HPDWARN survived the TRXOFF that cancelled the send";

    /* And the bit being read only is not a detail: try writing 1 to it,
     * the way a host would clear an ordinary status bit, and check that
     * nothing happens, here by confirming the next delayed send still
     * works. This is the consequence that matters. A model that latched
     * HPDWARN would refuse every delayed operation from here on, which
     * is a node that has silently lost delayed send for the rest of the
     * run after one late response.
     */
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			DW1000_FLG_SYS_STATUS_HPDWARN);

    return NULL;
}

static const char *
step_tx_delayed_late(dw1000_t *dw, struct fx *f)
{
    return frozen(tx_delayed_late_frozen, dw, f);
}

/* The step above left a node that has seen one late send. A good delayed
 * send must still work: this is what fails when HPDWARN is latched.
 */
static const char *
step_tx_delayed_after_late(dw1000_t *dw, struct fx *f)
{
    return step_tx_delayed(dw, f);
}

/* A send issued while the previous one is still in flight is refused.
 *
 * The send functions have always documented "the DW1000 is in IDLE
 * state" as a precondition and never checked it. Errata 1.4 3.3 (TX-2)
 * is what that costs: "the new data written is written erroneously at
 * offset 0, thus corrupting the data currently being transmitted". So a
 * caller sending faster than the air allows was accepted every time and
 * lost nearly every frame. Measured on the bench at 6.8 Mbps, a 27 byte
 * frame every 0.15 ms against 0.17 ms of airtime: 1 frame of 20000
 * arrived, every call having returned success.
 *
 * The refusal is on dw->tx_pending, the driver's own record, so it costs
 * no SPI. What this step pins down is the release as much as the
 * refusal: a flag that were never cleared would pass the middle check
 * here and fail the last one.
 *
 * Runs after the receive steps on purpose. With the guard removed the
 * sends here go out on top of one another and leave the transmitter
 * busy, which fails whatever follows; put earlier, a regression reports
 * as four receive failures with the real one buried first.
 */
static const char *
step_tx_while_busy(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;

    p = fx_lock(f);
    p->deliver       = false;
    /* The medium completes at once: hold it, so that the second send
     * finds the first on the air. */
    p->tx_done_delay = MSEC(100);
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "the first send was refused with an idle transmitter";

    /* Straight away, before anything has processed the completion. */
    int busy = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			      DW1000_TX_IMMEDIATE);
    if (busy != DW1000_TX_ERR_BUSY)
	return REASON("a second send while the first was in flight"
		      " answered %d, not DW1000_TX_ERR_BUSY (%d): its"
		      " buffer write would have corrupted the frame on air",
		      busy, DW1000_TX_ERR_BUSY);

    /* The completion, at the end of the medium's hold, releases the
     * transmitter. */
    advance(f, MSEC(100));
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	return "no completion for the first send";

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "the transmitter was still held after its completion was"
	       " reported: the flag is set somewhere and cleared nowhere";
    advance(f, MSEC(100));
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	return "no completion for the send after the release";

    /* And dw1000_txrx_idle() releases it too, for a caller that abandons
     * a transmission rather than waiting for it.
     */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "the third send was refused";
    dw1000_txrx_idle(dw);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "dw1000_txrx_idle() did not release the transmitter";
    advance(f, MSEC(100));
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	return "no completion for the send after the idle";

    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    return NULL;
}

/* A receive error latched before a send does not abort the send.
 *
 * dw1000_txrx_idle() keeps the pending events, by design, so the event
 * pass that follows a send can find an error the receiver raised just
 * before it, while the frame is on the air. Answering that error with
 * TRXOFF, as the error path does with the transmitter idle, cuts the
 * frame: the chip raises no TXFRS for a transmission it never finished,
 * and the host waits for a completion that cannot come. ruby-dw1000 met
 * it on a two-node bench as one send in a thousand timing out while the
 * peer was transmitting too.
 *
 * The bad frame comes from the medium: a frame sent without the automatic
 * CRC carries payload where its FCS should be, and the model rejects it
 * on receive with RXFCE. The medium holds the completion of the send under
 * test back for a while, so that the event pass runs with the frame
 * still on the air, which is the ordering the race produces.
 */
static const char *
step_tx_over_stale_rx_error(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    uint32_t status;

    /* Leave the bad frame in the medium. */
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_NO_AUTO_CRC) != 0)
	return "the uncrc'd frame was refused";
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	return "the uncrc'd frame did not complete";

    /* Get it back, and leave the error it raises unprocessed. */
    fx_lock(f)->deliver = true;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!sim_wait_line(f))
	return "no interrupt for the bad frame";
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCE))
	return REASON("RXFCE not in the status (0x%08" PRIx32 ") after"
		      " the bad frame", status);

    /* Send over it, the way a host does: IDLE, keeping the events. */
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = MSEC(100);
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "the send over the stale error was refused";

    /* The event pass a host runs next, with the frame on the air. The
     * re-arm its rx_error does is refused, nothing written: the model
     * would otherwise abort on a receiver enabled during a send. */
    rearm = true;
    dw1000_process_events(dw);
    rearm = false;
    if (!evt.rx_error)
	return "the stale receive error was not reported";
    if (evt.rx_start_rc != 0)
	return REASON("dw1000_rx_start() from rx_error over the send answered"
		      " %d, not 0: a start over a send is recorded, not"
		      " refused", evt.rx_start_rc);
    if (evt.tx_done)
	return "the completion was reported before the frame was out";

    advance(f, MSEC(100));
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	return "no completion for the send over the stale error: the"
	       " error path cut the frame on the air";

    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    return NULL;
}

/* A receive start from a callback whose pass already carries the
 * completion is honoured. The send is over, TXFRS on the chip says so,
 * and a host that leaves the re-arm to rx_ok on seeing RXFCG beside its
 * completion (the SPANK firmwares do) would otherwise be left deaf, the
 * refusal above being keyed on tx_pending, which the TXFRS branch clears
 * only after the good-frame one has run.
 *
 * On the frozen clock nothing here is timed: the frames and the
 * completion are datagrams, waited for by their effect on the chip, and
 * no receive timeout can come due between them.
 */
static const char *
rx_start_beside_completion_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    uint32_t status;

    /* A good frame, latched and left unprocessed: the medium holds the
     * good frame the steps before sent last on this node. */
    p = fx_lock(f);
    p->deliver       = true;
    p->tx_done_delay = 0;
    fx_unlock(f);

    /* From the receiver off: the medium hands its frame over at an
     * enable, and a start over a receiver left listening writes none. */
    dw1000_txrx_off(dw);
    (void)sim_wait_line(f);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!sim_wait_line(f))
	return "no interrupt for the good frame";
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG))
	return REASON("RXFCG not in the status (0x%08" PRIx32 ") after"
		      " the good frame", status);

    /* Send over it, and let the send complete before the pass. */
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "the send over the pending frame was refused";
    if (!dw1000_tx_is_status_done(dw))
	return "the send over the pending frame did not complete";

    /* One pass carrying both. rx_ok re-arms, as a single buffered
     * host's does, and the medium answers that start with a frame, which
     * is what says the receiver really is on. */
    fx_lock(f)->deliver = true;
    fx_unlock(f);

    rearm = true;
    dw1000_process_events(dw);
    rearm = false;
    if (!evt.rx_ok)
	return "the pending frame was not reported";
    if (!evt.tx_done)
	return "the completion was not reported in the same pass";
    if (evt.rx_start_rc != 0)
	return REASON("dw1000_rx_start() from rx_ok beside the completion"
		      " answered %d: refused, and a host trusting it is deaf",
		      evt.rx_start_rc);

    /* No edge to wait for: the line may not have dropped between the
     * completion and the new frame. The frame lands in this instant:
     * let the model settle, and the pass below reads it. */
    evt.rx_ok = false;
    settle(f);
    /* Delivery off before the last pass, the receiver off after it: a
     * frame arriving later would be left latched for the next step. */
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_process_events(dw);
    if (!evt.rx_ok)
	return "the receiver started from rx_ok beside the completion"
	       " received nothing";

    dw1000_txrx_off(dw);
    return NULL;
}

static const char *
step_rx_start_beside_completion(dw1000_t *dw, struct fx *f)
{
    return frozen(rx_start_beside_completion_frozen, dw, f);
}

/* The receiver reset owed from an error handled over a send is applied
 * before WAIT4RESP's automatic receive, which does not go through
 * dw1000_rx_start(); and the send's WAIT4RESP survives the pass.
 */
static const char *
step_owed_reset_before_auto_rx(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    uint32_t status;
    int      i;

    /* A bad frame in the medium, then latched and left unprocessed. */
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_NO_AUTO_CRC) != 0)
	return "the uncrc'd frame was refused";
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	return "the uncrc'd frame did not complete";

    fx_lock(f)->deliver = true;
    fx_unlock(f);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!sim_wait_line(f))
	return "no interrupt for the bad frame";
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCE))
	return REASON("RXFCE not in the status (0x%08" PRIx32 ")", status);

    /* A send expecting a response, the pass over it, the completion. */
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = MSEC(100);
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0)
	return "the send expecting a response was refused";
    dw1000_process_events(dw);
    if (!evt.rx_error)
	return "the stale receive error was not reported";
    if (!dw->rx_reset_due)
	return "the receiver reset was not put off over the send";
    if (!dw1000_tx_is_expecting_response(dw))
	return "the pass over the send forgot its WAIT4RESP";

    advance(f, MSEC(100));
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	return "no completion for the send expecting a response";
    if (dw->rx_reset_due)
	return "the owed receiver reset was not applied at the completion:"
	       " WAIT4RESP brought the receiver up unreset";
    if (!dw1000_tx_is_expecting_response(dw))
	return "the completion's re-enable dropped WAIT4RESP";

    (void)i;
    dw1000_txrx_off(dw);
    return NULL;
}

/* A good frame processed over a send expecting a response does not
 * take the send's WAIT4RESP with it: that frame predates the send.
 */
static const char *
step_wait4resp_survives_stale_frame(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    uint32_t          status;

    /* A good frame, latched and left unprocessed: the medium holds the
     * good frame the previous step sent last. */
    p = fx_lock(f);
    p->deliver       = true;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!sim_wait_line(f))
	return "no interrupt for the good frame";
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG))
	return REASON("RXFCG not in the status (0x%08" PRIx32 ")", status);

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = MSEC(100);
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0)
	return "the send expecting a response was refused";
    dw1000_process_events(dw);
    if (!evt.rx_ok)
	return "the stale frame was not reported";
    if (!dw1000_tx_is_expecting_response(dw))
	return "the stale frame took the send's WAIT4RESP with it";
    advance(f, MSEC(100));
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	return "no completion for the send expecting a response";

    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    return NULL;
}

/* PMSC_STATE, SYS_STATE bits 16..20 (UM 7.2.35): 1 IDLE, 2 TX_WAIT,
 * 3 RX_WAIT, 4 TX, 5 RX.
 */
static unsigned
sys_state_pmsc(dw1000_t *dw)
{
    uint32_t v = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATE, DW1000_OFF_NONE);
    return (v >> 16) & 0x1F;
}

/* A delayed send clears the transmit flags at the transmitter's start,
 * not at the TXSTRT write nor at DX_TIME. UM 7.2.17 has TXFRB, TXPRS,
 * TXPHS and TXFRS "automatically cleared at the next transmitter
 * enable"; measured (DW1000.md, a delayed send clears its transmit
 * flags at the transmitter's start), TXPRS, TXPHS and TXFRS read clear
 * together from one preamble and SFD (Ton) ahead of the RMARKER, the
 * PMSC in TX, and TXFRB reads set from that edge on. The frame itself
 * reaches the medium at the RMARKER, the DX_TIME instant.
 *
 * The start is written to SYS_CTRL by hand: dw1000_tx_start() clears
 * the four itself before a delayed start, so through it the model's
 * own timing would never show. A send left unprocessed provides the
 * four set; TXFRB is then cleared by hand, so that the start moves
 * all four, TXFRB one way and the completion's three the other.
 *
 * On the frozen clock: read at the command, halfway to the start, and
 * one tick short of it, TXFRB clear and the three standing in TX_WAIT;
 * at the start, TXFRB set and the three clear in TX; at the RMARKER,
 * one send. The medium holds the delayed frame's completion until the
 * step releases it, so once sent the frame is on the air and nothing
 * else has moved.
 */
#define TX_FLAGS_LEAD_MS	20	/* the wait the flags are read in */
#define TX_FLAGS_HOLD_MS	100	/* the medium's hold of the completion */
#define TX_TON			(136ull * 508 * 128) /* radio's Ton, ticks */

/* The flags and the state, one read each, against what @p when wants. */
static const char *
flags_are(dw1000_t *dw, uint32_t want, unsigned want_pmsc, const char *when)
{
    const uint32_t tx_flags = DW1000_FLG_SYS_STATUS_TXFRB |
			      DW1000_FLG_SYS_STATUS_TXPRS |
			      DW1000_FLG_SYS_STATUS_TXPHS |
			      DW1000_FLG_SYS_STATUS_TXFRS;
    uint32_t st   = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
				       DW1000_OFF_NONE);
    unsigned pmsc = sys_state_pmsc(dw);

    if (pmsc != want_pmsc)
	return REASON("PMSC reads %u %s, not %u", pmsc, when, want_pmsc);
    if ((st & tx_flags) != want)
	return REASON("SYS_STATUS 0x%08" PRIx32 " %s: want the transmit"
		      " flags 0x%08" PRIx32, st, when, want);
    return NULL;
}

static const char *
flags_at_instant_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const uint32_t txfrb    = DW1000_FLG_SYS_STATUS_TXFRB;
    const uint32_t done     = DW1000_FLG_SYS_STATUS_TXPRS |
			      DW1000_FLG_SYS_STATUS_TXPHS |
			      DW1000_FLG_SYS_STATUS_TXFRS;
    const uint32_t tx_flags = txfrb | done;
    const char    *why      = NULL;
    uint32_t       st;
    unsigned       before, count;
    uint64_t       now, dx, wait;
    int64_t        ahead;

    sim_cfgp->rx_keep_on = 0;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the first send was refused";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the first send's completion";
	goto done;
    }
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if ((st & tx_flags) != tx_flags) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " after the first send: want"
		     " the four transmit flags set", st);
	goto done;
    }
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE, txfrb);

    fx_lock(f)->hold_for_step = true;
    fx_unlock(f);
    before = fx_counts(f).tx;

    now   = dw1000_get_system_time(dw);
    dx    = (now + MSEC(TX_FLAGS_LEAD_MS))
	  & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    ahead = delta(now, dx & ~0x1FFull);
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);
    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_SYS_CTRL,
		       DW1000_FLG_SYS_CTRL_TXSTRT | DW1000_FLG_SYS_CTRL_TXDLYS);

    wait = (uint64_t)ahead - TX_TON;

    if ((why = flags_are(dw, done, 2, "at the command")) != NULL)
	goto done;
    advance(f, wait / 2);
    if ((why = flags_are(dw, done, 2, "halfway to the start")) != NULL)
	goto done;
    advance(f, wait - wait / 2 - 1);
    if ((why = flags_are(dw, done, 2, "a tick before the start")) != NULL)
	goto done;
    advance(f, 1);
    if ((why = flags_are(dw, txfrb, 4, "at the start")) != NULL)
	goto done;

    advance(f, TX_TON);
    count = fx_counts(f).tx;
    if (count != before + 1) {
	why = REASON("the medium saw %u sends at the RMARKER, want 1",
		     count - before);
	goto done;
    }

    /* The completion, released, is a rising edge of its own. */
    if (!hold_taken(f)) {
	why = "the medium holds no completion for the delayed send";
	goto done;
    }
    fx_release_held(f);
    if (!sim_wait_for(dw, f, &evt.tx_done))
	why = "no completion for the delayed send";

done:
    /* A completion still held is let go: landing before the TRXOFF it
     * completes the send, after it the model drops it. */
    fx_release_held(f);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_tx_delayed_flags_at_instant(dw1000_t *dw, struct fx *f)
{
    return frozen(flags_at_instant_frozen, dw, f);
}

/* The medium's count of sends, compared with @p want at @p when. */
static const char *
sends_are(struct fx *f, unsigned before, unsigned want, const char *when)
{
    unsigned count;

    count = fx_counts(f).tx;
    if (count - before != want)
	return REASON("the medium saw %u sends %s, want %u",
		      count - before, when, want);
    return NULL;
}

/* A delayed send in two phases (DW1000.md, a delayed send clears its
 * transmit flags at the transmitter's start): at the transmitter's
 * start, Ton ahead of the RMARKER, the state goes to TX and TXPRS, TXPHS
 * and TXFRS clear, with nothing yet on the medium; the frame reaches the
 * medium at the RMARKER, once. A send left unprocessed provides the
 * four flags standing; the start is written by hand, as above.
 */
static const char *
two_phases_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const uint32_t txfrb    = DW1000_FLG_SYS_STATUS_TXFRB;
    const uint32_t tx_flags = txfrb |
			      DW1000_FLG_SYS_STATUS_TXPRS |
			      DW1000_FLG_SYS_STATUS_TXPHS |
			      DW1000_FLG_SYS_STATUS_TXFRS;
    const char    *why      = NULL;
    unsigned       before;
    uint64_t       now, dx, wait;

    sim_cfgp->rx_keep_on = 0;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the first send was refused";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the first send's completion";
	goto done;
    }

    fx_lock(f)->hold_for_step = true;
    fx_unlock(f);
    before = fx_counts(f).tx;

    now  = dw1000_get_system_time(dw);
    dx   = (now + MSEC(TX_FLAGS_LEAD_MS))
	 & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    wait = (uint64_t)delta(now, dx & ~0x1FFull) - TX_TON;
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);
    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_SYS_CTRL,
		       DW1000_FLG_SYS_CTRL_TXSTRT | DW1000_FLG_SYS_CTRL_TXDLYS);

    advance(f, wait - 1);
    if ((why = flags_are(dw, tx_flags, 2, "a tick before the start")) != NULL)
	goto done;
    advance(f, 1);
    if ((why = flags_are(dw, txfrb, 4, "at the start")) != NULL)
	goto done;
    if ((why = sends_are(f, before, 0, "at the start")) != NULL)
	goto done;
    advance(f, TX_TON - 1);
    if ((why = sends_are(f, before, 0, "a tick before the RMARKER")) != NULL)
	goto done;
    advance(f, 1);
    if ((why = sends_are(f, before, 1, "at the RMARKER")) != NULL)
	goto done;

    if (!hold_taken(f)) {
	why = "the medium holds no completion for the delayed send";
	goto done;
    }
    fx_release_held(f);
    if (!sim_wait_for(dw, f, &evt.tx_done))
	why = "no completion for the delayed send";

done:
    fx_release_held(f);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_tx_delayed_two_phases(dw1000_t *dw, struct fx *f)
{
    return frozen(two_phases_frozen, dw, f);
}

/* A TRXOFF between the two phases cancels the send: past the
 * transmitter's start the model is in TX with TXFRB alone, and the
 * TRXOFF there leaves nothing to go out at the RMARKER. It disarms the
 * slot the first phase re-armed for the RMARKER, and a second phase
 * already taken from that slot finds the state no longer TX. The TRXOFF is
 * written to SYS_CTRL by hand, so that no driver clear of the status
 * can be what keeps TXFRS down; the transmit flags are cleared first,
 * so that a TXFRS read after is this send's.
 */
static const char *
trxoff_between_phases_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const uint32_t txfrb    = DW1000_FLG_SYS_STATUS_TXFRB;
    const uint32_t tx_flags = txfrb |
			      DW1000_FLG_SYS_STATUS_TXPRS |
			      DW1000_FLG_SYS_STATUS_TXPHS |
			      DW1000_FLG_SYS_STATUS_TXFRS;
    const char    *why      = NULL;
    unsigned       before;
    uint64_t       now, dx, wait;
    uint32_t       st;

    sim_cfgp->rx_keep_on = 0;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    p->hold_for_step = true;
    fx_unlock(f);
    before = fx_counts(f).tx;

    dw1000_txrx_idle(dw);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE, tx_flags);

    now  = dw1000_get_system_time(dw);
    dx   = (now + MSEC(TX_FLAGS_LEAD_MS))
	 & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    wait = (uint64_t)delta(now, dx & ~0x1FFull) - TX_TON;
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);
    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_SYS_CTRL,
		       DW1000_FLG_SYS_CTRL_TXSTRT | DW1000_FLG_SYS_CTRL_TXDLYS);

    advance(f, wait + 1);
    if ((why = flags_are(dw, txfrb, 4, "past the start")) != NULL)
	goto done;

    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_SYS_CTRL,
		       DW1000_FLG_SYS_CTRL_TRXOFF);

    advance(f, TX_TON);
    if ((why = sends_are(f, before, 0, "past the RMARKER")) != NULL)
	goto done;
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (st & DW1000_FLG_SYS_STATUS_TXFRS) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " past the RMARKER: TXFRS"
		     " set for a cancelled send", st);
	goto done;
    }
    if (sys_state_pmsc(dw) != 1)
	why = REASON("PMSC reads %u past the RMARKER, not 1 (IDLE)",
		     sys_state_pmsc(dw));

done:
    fx_release_held(f);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_tx_delayed_trxoff_between_phases(dw1000_t *dw, struct fx *f)
{
    return frozen(trxoff_between_phases_frozen, dw, f);
}

/* TXFRB raises the line for a host that has unmasked it. UM 7.2.16 gives
 * TXFRB its own mask bit, MTXFRB, so a delayed send's frame beginning,
 * set at the transmitter's start, is an interrupt of its own. Only MTXFRB
 * is unmasked here, so nothing else can be what raised the line, and the
 * completion that follows (TXFRS, masked) cannot either.
 *
 * Before the send, the mask is cleared and the four transmit flags with
 * it, so the line is low and TXFRB starts clear. After, the driver's
 * mask comes back through a zero, which makes a standing TXFRS a rising
 * edge again for the completion to be processed on.
 *
 * The medium holds the completion for TX_FLAGS_HOLD_MS, so that at the
 * interrupt the frame is on the air with TXFRB set and TXFRS clear: a
 * model that raised TXFRB together with the completion shows TXFRS
 * there. The interrupt is read at the RMARKER, the tick the medium has
 * the frame, the completion a whole hold away.
 */
static const char *
step_tx_delayed_txfrb_interrupt(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const uint32_t tx_flags = DW1000_FLG_SYS_STATUS_TXFRB |
			      DW1000_FLG_SYS_STATUS_TXPRS |
			      DW1000_FLG_SYS_STATUS_TXPHS |
			      DW1000_FLG_SYS_STATUS_TXFRS;
    const char    *why      = NULL;
    uint32_t       sys_mask;
    uint32_t       st;
    uint64_t       now, dx;
    int64_t        ahead;
    unsigned       before;

    sim_cfgp->rx_keep_on = 0;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = MSEC(TX_FLAGS_HOLD_MS);
    fx_unlock(f);
    before = fx_counts(f).tx;

    dw1000_txrx_idle(dw);
    sys_mask = _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE, 0);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			tx_flags);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE,
			DW1000_FLG_SYS_MASK_MTXFRB);
    evt_reset();

    now   = dw1000_get_system_time(dw);
    dx    = (now + MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    ahead = delta(now, dx & ~0x1FFull);
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);
    if (dw1000_tx_start(dw, DW1000_TX_DELAYED_START) != 0) {
	why = "dw1000_tx_start refused a send programmed 5 ms ahead";
	goto done;
    }

    advance(f, (uint64_t)ahead);
    if (!sim_wait_line(f)) {
	why = "no interrupt for TXFRB with MTXFRB alone unmasked";
	goto done;
    }
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (fx_counts(f).tx != before + 1) {
	why = "the medium does not have the frame at its RMARKER";
	goto done;
    }
    if ((st & tx_flags) != DW1000_FLG_SYS_STATUS_TXFRB) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " at the interrupt:"
		     " want TXFRB set and TXPRS, TXPHS and TXFRS clear",
		     st);
	goto done;
    }

done:
    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE, 0);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE, sys_mask);
    if (why == NULL) {
	advance(f, MSEC(TX_FLAGS_HOLD_MS));
	if (!sim_wait_irq(dw, f) || !evt.tx_done)
	    why = "no completion for the delayed send";
    }
    dw1000_txrx_off(dw);
    return why;
}

/* The frame wait timeout the steps arm: RX_FWTO counts units of 512 * 128
 * ticks, so 19500 of them is 1 277 952 000 ticks, about 20 ms. */
#define FWTO_UNITS      19500
#define FWTO_TICKS      ((uint64_t)FWTO_UNITS * 512 * 128)

/* rx_keep_on: the pass that reports a frame wait timeout re-enables the
 * receiver by itself, with no rx_start from the test or the callbacks.
 * On the frozen clock the timeout comes due at its tick, the receiver
 * the pass brings back cannot time out again before PMSC is read, and
 * nothing one tick short of the period has stopped the first one.
 */
static const char *
rx_keep_on_after_timeout_frozen(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    uint32_t    st;
    unsigned    pmsc;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;

    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    dw1000_rx_set_timeout_preamble(dw, 0);      /* RXPTO out of the way */
    dw1000_rx_set_timeout(dw, FWTO_UNITS);

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    advance(f, FWTO_TICKS - 1);
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5) {
	why = REASON("PMSC reads %u a tick before the frame wait timeout,"
		     " not 5 (RX)", pmsc);
	goto done;
    }
    if (line_state(NULL)) {
	why = "the line rose a tick before the frame wait timeout";
	goto done;
    }

    advance(f, 1);
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(st & DW1000_FLG_SYS_STATUS_RXRFTO)) {
	why = REASON("RXRFTO not set %" PRIu64 " ticks after the start"
		     " (SYS_STATUS 0x%08" PRIx32 ")", FWTO_TICKS, st);
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 1) {
	why = REASON("PMSC reads %u at the frame wait timeout, before the"
		     " pass, not 1 (IDLE)", pmsc);
	goto done;
    }

    if (!sim_wait_irq(dw, f)) {
	why = "no interrupt for the frame wait timeout";
	goto done;
    }
    if (!evt.rx_timeout) {
	why = "the rx_timeout callback was not called";
	goto done;
    }

    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u after the timeout, not 5 (RX): the pass"
		     " did not re-enable the receiver under rx_keep_on",
		     pmsc);

done:
    dw1000_rx_set_timeout(dw, 0);
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_rx_keep_on_after_timeout(dw1000_t *dw, struct fx *f)
{
    return frozen(rx_keep_on_after_timeout_frozen, dw, f);
}

/* rx_keep_on: the pass that reports a receive error re-enables the
 * receiver by itself. On the previous driver PMSC is left at 1 (IDLE).
 */
static const char *
step_rx_keep_on_after_error(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t    status;
    unsigned    pmsc;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;

    /* Leave a bad frame in the medium. */
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_NO_AUTO_CRC) != 0) {
	why = "the uncrc'd frame was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the uncrc'd frame did not complete";
	goto done;
    }

    /* Get it back, and leave the error it raises unprocessed. */
    fx_lock(f)->deliver = true;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the bad frame";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCE)) {
	why = REASON("RXFCE not in the status (0x%08" PRIx32 ") after the"
		      " bad frame", status);
	goto done;
    }

    /* So the re-enable's RX_CONFIG delivers nothing. */
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    dw1000_process_events(dw);
    if (!evt.rx_error) {
	why = "the rx_error callback was not called";
	goto done;
    }

    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u after the error, not 5 (RX): the pass"
		      " did not re-enable the receiver under rx_keep_on",
		      pmsc);

done:
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* rx_keep_on: the pass that reports a single buffered good frame
 * re-enables the receiver by itself. On the previous driver PMSC is
 * left at 1 (IDLE).
 */
static const char *
step_rx_keep_on_after_good_frame(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t    status;
    unsigned    pmsc;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the frame did not complete";
	goto done;
    }

    /* Get it back, and leave it unprocessed. */
    fx_lock(f)->deliver = true;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the good frame";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("RXFCG not in the status (0x%08" PRIx32 ") after the"
		      " good frame", status);
	goto done;
    }

    /* So the re-enable's RX_CONFIG delivers nothing. */
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    dw1000_process_events(dw);
    if (!evt.rx_ok) {
	why = "the rx_ok callback was not called";
	goto done;
    }

    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u after the single buffered frame, not 5"
		      " (RX): the pass did not re-enable the receiver under"
		      " rx_keep_on", pmsc);

done:
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* rx_keep_on: a completion whose send did not ask for a response brings
 * the receiver back by itself, and so does one that did, WAIT4RESP
 * having already brought it up on the chip. The first half fails on the
 * previous driver.
 */
static const char *
step_rx_keep_on_after_completion(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    unsigned    pmsc;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    /* Nothing asked after the send. */
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    dw1000_txrx_idle(dw);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "no completion for the send";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5) {
	why = REASON("PMSC reads %u after the completion, not 5 (RX): the"
		      " pass did not re-enable the receiver under"
		      " rx_keep_on", pmsc);
	goto done;
    }

    /* A response asked for: WAIT4RESP already brings the receiver up on
     * the chip, and the policy must still find it there.
     */
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception (wait4resp)";
	goto done;
    }
    dw1000_txrx_idle(dw);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the send expecting a response was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "no completion for the send expecting a response";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u after the wait4resp completion, not 5"
		      " (RX)", pmsc);

done:
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* What one immediate send from a listening receiver wrote, recorded by
 * the caller around it: TX_FCTRL and TX_BUFFER before the TRXOFF, and
 * the TRXOFF and the TXSTRT as two consecutive transfers, nothing
 * between. NULL when so, else why. */
static const char *
send_off_at_start(const char *what)
{
    char      ops[SPI_REC_MAX * 7 + 1];
    const int off   = spi_rec_sys_ctrl(DW1000_FLG_SYS_CTRL_TRXOFF);
    const int strt  = spi_rec_sys_ctrl(DW1000_FLG_SYS_CTRL_TXSTRT);
    const int fctrl = spi_rec_write(DW1000_REG_TX_FCTRL);
    const int buf   = spi_rec_write(DW1000_REG_TX_BUFFER);

    if (spi_rec_n > SPI_REC_MAX)
	return REASON("%s: %u transfers, more than recorded", what,
		      spi_rec_n);
    if ((off < 0) || (strt < 0) || (fctrl < 0) || (buf < 0))
	return REASON("%s: TRXOFF %d, TXSTRT %d, TX_FCTRL %d, TX_BUFFER %d"
		      " (-1: not written): %s", what, off, strt, fctrl, buf,
		      spi_rec_format(ops, sizeof(ops)));
    if ((strt != off + 1) || (fctrl > off) || (buf > off))
	return REASON("%s: TRXOFF at %d, TXSTRT at %d, TX_FCTRL at %d,"
		      " TX_BUFFER at %d; want the frame written first and"
		      " TXSTRT right after TRXOFF: %s", what, off, strt,
		      fctrl, buf, spi_rec_format(ops, sizeof(ops)));
    return NULL;
}

/* An immediate send from a listening receiver, under rx_keep_on as the
 * nodes run (double buffered in the TIMING_DBLBUFF build): the
 * receiver listens while the frame is written, and its TRXOFF and the
 * TXSTRT are consecutive transfers, so the radio is off for no more
 * than one transfer before the transmitter starts (DW1000.md, "A long
 * frame sent more than about 100 µs after a TRXOFF"). Once from a host's
 * dw1000_rx_start(), then after Spank's prepare (dw1000_txrx_idle(),
 * dw1000_tx_clear_status_done(), which under rx_keep_on puts the
 * receiver back), the receiver up on the chip before the send. On the
 * driver before, the idle's TRXOFF came first, then a status read and
 * a SYS_MASK write, then TX_FCTRL and TX_BUFFER: four transfers or more
 * between the two. */
static const char *
step_send_off_at_start(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    unsigned    pmsc;
    int         rc;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if ((pmsc = sys_state_pmsc(dw)) != 5) {
	why = REASON("PMSC reads %u before the send, not 5 (RX)", pmsc);
	goto done;
    }
    spi_rec_start(dw);
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    spi_rec_stop();
    if (rc != 0) {
	why = REASON("the send from the receiver was refused (%d)", rc);
	goto done;
    }
    if ((why = send_off_at_start("from dw1000_rx_start()")) != NULL)
	goto done;
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "no completion for the send from the receiver";
	goto done;
    }

    /* Spank's prepare, the receiver back up after the completion */
    if ((pmsc = sys_state_pmsc(dw)) != 5) {
	why = REASON("PMSC reads %u after the completion, not 5 (RX)", pmsc);
	goto done;
    }
    evt_reset();
    dw1000_txrx_idle(dw);
    dw1000_tx_clear_status_done(dw);
    if (((pmsc = sys_state_pmsc(dw)) != 5) ||
	(dw->state != DW1000_STATE_RX)) {
	why = REASON("after Spank's prepare PMSC reads %u, state %u: the"
		      " receiver is not up for the send", pmsc, dw->state);
	goto done;
    }
    spi_rec_start(dw);
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    spi_rec_stop();
    if (rc != 0) {
	why = REASON("the send after Spank's prepare was refused (%d)", rc);
	goto done;
    }
    if ((why = send_off_at_start("after Spank's prepare")) != NULL)
	goto done;
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	why = "no completion for the send after Spank's prepare";

done:
    spi_rec_stop();
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* dw1000_configure()'s SFD hotfix (UM §5.3.1.2) writes TXSTRT and
 * TRXOFF together and runs the TRXOFF tail with nothing cleared. A
 * transmit flag left by it would be read by the next send's checks: a
 * TXFRB, TXPRS or TXPHS as that send on the air whatever became of it,
 * a TXFRS as its completion. Configured with the standard SFD, then the
 * proprietary one, then back: no transmit flag stands, and a send after
 * each goes out with one tx_done, no tx_dropped. The manual does not say
 * which flags the chip raises for the paired write; the model raises
 * none, so this pins the driver against the model only.
 */
static const char *
step_sfd_hotfix_leaves_no_tx_flag(dw1000_t *dw, struct fx *f)
{
    const uint32_t tx = DW1000_FLG_SYS_STATUS_TXFRB |
			DW1000_FLG_SYS_STATUS_TXPRS |
			DW1000_FLG_SYS_STATUS_TXPHS |
			DW1000_FLG_SYS_STATUS_TXFRS;
    struct dw1000_radio r = radio;
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t    status;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    for (unsigned i = 0; (why == NULL) && (i < 3); i++) {
	r.proprietary.sfd = (i == 1);
	if (dw1000_configure(dw, (i == 2) ? &radio : &r) != 0) {
	    why = REASON("configuration %u refused", i + 1);
	    break;
	}
	status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
				    DW1000_OFF_NONE);
	if (status & tx) {
	    why = REASON("configuration %u left status 0x%08" PRIx32 ","
			 " a transmit flag standing", i + 1, status);
	    break;
	}
	evt_reset();
	int rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
				DW1000_TX_IMMEDIATE);
	if (rc != 0) {
	    why = REASON("the send after configuration %u answered %d",
			 i + 1, rc);
	    break;
	}
	if (!sim_wait_irq(dw, f) || !evt.tx_done || evt.tx_dropped)
	    why = REASON("the send after configuration %u: tx_done %d,"
			 " tx_dropped %d", i + 1, (int)evt.tx_done,
			 (int)evt.tx_dropped);
    }

    dw1000_txrx_off(dw);
    dw1000_process_events(dw);
    if ((dw1000_configure(dw, &radio) != 0) && (why == NULL))
	why = "the radio could not be configured back";
    return why;
}

/* rx_keep_on: a dw1000_rx_start() issued over a send on the air is
 * recorded rather than refused, nothing written to the chip until the
 * send completes. On the previous driver the rx_start below answers
 * DW1000_RX_ERR_BUSY.
 */
static const char *
step_rx_keep_on_deferred_receive_start(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    unsigned    pmsc;
    int         rc;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = MSEC(100);
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }

    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("dw1000_rx_start() over a send on the air answered %d,"
		      " not 0: it should be recorded under rx_keep_on, not"
		      " refused", rc);
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 4) {
	why = REASON("PMSC reads %u right after the deferred rx_start, not"
		      " 4 (TX): something was written to the chip", pmsc);
	goto done;
    }

    advance(f, MSEC(100));
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "no completion for the send";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u after the deferred rx_start's"
		      " completion, not 5 (RX)", pmsc);

done:
    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* rx_keep_on stops asking once the host has: after dw1000_txrx_off() an
 * event pass with nothing pending must not bring the receiver back. On
 * the frozen clock no receive timeout can come due between the start
 * and the TRXOFF and leave the pass something to act on.
 */
static const char *
rx_keep_on_stops_frozen(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    unsigned    pmsc;

    (void)f;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    dw1000_txrx_off(dw);
    dw1000_process_events(dw);

    pmsc = sys_state_pmsc(dw);
    if (pmsc != 1)
	why = REASON("PMSC reads %u after dw1000_txrx_off(), not 1 (IDLE):"
		      " rx_keep_on re-enabled the receiver", pmsc);

done:
    sim_cfgp->rx_keep_on = 0;
    return why;
}

static const char *
step_rx_keep_on_stops_at_txrx_off(dw1000_t *dw, struct fx *f)
{
    return frozen(rx_keep_on_stops_frozen, dw, f);
}

/* A delayed send armed 5 ms ahead, which the chip drops, a plain one or,
 * with @p embed, one embedding its timestamp, whose arming is the read
 * that computed DX_TIME, made before it; @p age then
 * stands for the time gone by before the host sights it again, by
 * moving the record the dropped-send check compares with the clock:
 * the host deadline with a host clock, DX_TIME and the arming without.
 * Then two sends 3 ms apart: the first sighting only suspects the send
 * and must answer busy, which costs one send by design; the second must
 * find the send dropped and go out, and complete.
 *
 * Run with both clocks frozen (frozen_sighted()): the arming reads the
 * clock the test read, and every span here is moved to the tick.
 */
static const char *
dropped_delayed_then_send(dw1000_t *dw, struct fx *f,
			  void (*age)(dw1000_t *dw, struct fx *f,
				      uint64_t dx),
			  bool embed)
{
    struct fx_policy *p;
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    const int   mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP             |
		       DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT       |
		       DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
		       DW1000_TX_DELAYED_DELAY;
    uint8_t     frame[PAYLOAD_LEN];
    const char *why = NULL;
    uint64_t    dx;
    int         rc1, rc2;
#if DW1000_HOST_CLOCK
    dw1000_time_t t0, t1;
#endif

    sim_cfgp->rx_keep_on = 0;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    dw1000_emulation_drop_next_start(fx_emulation(f));
    if (embed) {
	dx = 0;
	memcpy(frame, payload, PAYLOAD_LEN);
#if DW1000_HOST_CLOCK
	t0 = dw1000_now();
#endif
	if (dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode,
				    (size_t)0, (uint32_t)MSEC(5)) != 0) {
	    why = "the embedding send to be dropped was refused";
	    goto done;
	}
#if DW1000_HOST_CLOCK
	t1 = dw1000_now();
#endif
	for (unsigned i = 0; i < 5; i++)
	    dx |= (uint64_t)frame[i] << (8 * i);
	dx = (dx - dw->config->tx_antenna_delay) & mask;
#if DW1000_HOST_CLOCK
	/* The deadline is the host time of that read, taken within the
	 * call, plus the 5 ms asked for, rounded up to DX_TIME's 512 ticks
	 * and then to a microsecond: no less, and no more. */
	if ((dw->tx_due < t0 + 5000) || (dw->tx_due > t1 + 5001)) {
	    why = REASON("the host deadline %lld us after the send began,"
			 " %lld us after it returned: not the dating read"
			 " plus its 5 ms lead",
			 (long long)(dw->tx_due - t0),
			 (long long)(dw->tx_due - t1));
	    goto done;
	}
#else
	/* The lead from that read to DX_TIME is the 5 ms asked for, rounded
	 * up to DX_TIME's 512 ticks: no less, and no more. */
	if ((((dx - dw->tx_armed) & mask) < MSEC(5)) ||
	    (((dx - dw->tx_armed) & mask) >= MSEC(5) + 512)) {
	    why = REASON("the arming read %llu ticks before DX_TIME, not"
			 " the 5 ms lead rounded up: not the read DX_TIME"
			 " was computed from",
			 (unsigned long long)((dx - dw->tx_armed) & mask));
	    goto done;
	}
#endif
    } else {
#if DW1000_HOST_CLOCK
	t0 = dw1000_now();
#endif
	dx = (dw1000_get_system_time(dw) + MSEC(5)) & mask;
	dw1000_txrx_set_time(dw, dx);
	if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			   DW1000_TX_DELAYED_START) != 0) {
	    why = "the delayed send to be dropped was refused";
	    goto done;
	}
#if DW1000_HOST_CLOCK
	t1 = dw1000_now();
	/* A plain delayed send dates its wait with a read after the
	 * command, and DX_TIME read back for its lead: the deadline is
	 * then 5 ms after this test's own read. Both clocks stand still
	 * across the call (the sim's, and dw1000_now() under
	 * frozen_sighted()), so the millisecond the bound leaves below
	 * 5 ms is unused; it is not slack for the lead. */
	if ((dw->tx_due < t0 + 4000) || (dw->tx_due > t1 + 5001)) {
	    why = REASON("the host deadline %lld us after the test's read,"
			 " %lld us after the send returned: not 5 ms from"
			 " the test's read",
			 (long long)(dw->tx_due - t0),
			 (long long)(dw->tx_due - t1));
	    goto done;
	}
#else
	/* A plain delayed send dates its wait with a read after the
	 * command: after this test's own read, and before DX_TIME. */
	if ((((dx - dw->tx_armed) & mask) == 0) ||
	    (((dx - dw->tx_armed) & mask) > MSEC(5))) {
	    why = REASON("the arming read %llu ticks before DX_TIME, not"
			 " inside the 5 ms the send was given",
			 (unsigned long long)((dx - dw->tx_armed) & mask));
	    goto done;
	}
	/* DX_TIME is stored at arming, not read again at each look. */
	if (dw->tx_due != dx) {
	    why = REASON("the stored DX_TIME %llu is not the one set, %llu",
			 (unsigned long long)dw->tx_due,
			 (unsigned long long)dx);
	    goto done;
	}
#endif
    }

    age(dw, f, dx);

    rc1 = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			 DW1000_TX_IMMEDIATE);
    if ((rc1 != DW1000_TX_ERR_BUSY) || evt.tx_dropped) {
	why = REASON("the first sighting answered %d (dropped: %d), not"
		     " DW1000_TX_ERR_BUSY: it should only suspect the send",
		     rc1, (int)evt.tx_dropped);
	goto done;
    }
    sightings_advance(f, 3000);
    rc2 = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			 DW1000_TX_IMMEDIATE);
    if (rc2 != 0 || !evt.tx_dropped) {
	why = REASON("the second sighting, 3 ms on, answered %d (dropped:"
		     " %d): it should have found the send dropped and gone"
		     " out", rc2, (int)evt.tx_dropped);
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	why = "no completion for the send after the dropped one";

done:
    dw1000_txrx_off(dw);
    dw1000_process_events(dw);
    return why;
}

/* Ten seconds on: with a host clock, the deadline ten seconds behind
 * it; without, DX_TIME and the arming both ten seconds behind the chip's
 * clock. Either is what waiting ten seconds would give the check. */
static void
age_ten_seconds(dw1000_t *dw, struct fx *f, uint64_t dx)
{
    (void)f;
    (void)dx;
#if DW1000_HOST_CLOCK
    dw->tx_due = dw1000_now() - 10000000u;
#else
    const uint64_t back = (dw1000_get_system_time(dw) - MSEC(10000))
			  & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);

    dw->tx_due   = back;
    dw->tx_armed = (back - MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
#endif
}

/* The arming dated a millisecond past DX_TIME, then ten milliseconds on.
 * With a host clock the arming has already judged such a send due at
 * once, its deadline the host time of that dating read: a millisecond
 * past the deadline DX_TIME gave. */
static void
age_armed_late(dw1000_t *dw, struct fx *f, uint64_t dx)
{
#if DW1000_HOST_CLOCK
    (void)dx;
    dw->tx_due += 1000u;
#else
    dw->tx_armed = (dx + MSEC(1)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
#endif
    sightings_advance(f, 10000);
}

/* A dropped delayed send sighted again only ten seconds on, as a host
 * sending every ten seconds sights it. Ten seconds is past half a period
 * of the 40-bit clock, where how far ahead DX_TIME reads would call the
 * send still waiting.
 */
static const char *
dropped_delayed_found_out_late_frozen(dw1000_t *dw, struct fx *f)
{
    return dropped_delayed_then_send(dw, f, age_ten_seconds, false);
}

static const char *
step_dropped_delayed_found_out_late(dw1000_t *dw, struct fx *f)
{
    return frozen_sighted(dropped_delayed_found_out_late_frozen, dw, f);
}

/* A delayed send found too late on TXPUTE (UM 7.2.17): the transmitter
 * was coming up, and "it will clear as soon as the DW1000 begins to send
 * preamble". The read hook below moves the clock on between the status
 * read that saw it and the driver's TRXOFF, so the preamble has begun
 * and TXFRB stands when the send is cancelled. An immediate send the
 * chip then drops (TX-1, or a start into a listening receiver) raises
 * no flag of its own, and a standing TXFRB would be taken for it on the
 * air: every later send BUSY. Each sighting moves both clocks 3 ms on;
 * within ten the send must be found dropped and the next one go out.
 */
static struct {
    struct fx *f;
    bool       armed;
    bool       began;
} late_began;

static void
late_began_hook(void *arg, uint8_t reg)
{
    (void)arg;
    if ((reg != DW1000_REG_SYS_STATUS) || !late_began.armed)
	return;
    struct dw1000_emulation *e = fx_emulation(late_began.f);
    if (!E_IS_STATE(&e->core, TX_WAIT))
	return;
    late_began.armed = false;
    advance(late_began.f, DW1000_USEC_TO_CLOCK(10));
    late_began.began = E_IS_STATE(&e->core, TX);
}

static const char *
late_send_began_then_dropped_frozen(dw1000_t *dw, struct fx *f)
{
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    struct dw1000_emulation *e = fx_emulation(f);
    struct fx_policy *p;
    const char *why = NULL;
    uint64_t    ton, now, dx;
    uint32_t    status;
    int         rc = 0;

    sim_cfgp->rx_keep_on = 0;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_idle(dw);
    evt_reset();

    /* Ton, as the model takes it for this frame: a send 5 ms ahead,
     * cancelled */
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) + MSEC(5)) & mask);
    if (dw1000_tx_start(dw, DW1000_TX_DELAYED_START) != 0) {
	why = "a delayed send 5 ms ahead was refused";
	goto done;
    }
    ton = e->core.tx_rmarker - e->core.tx_start;
    dw1000_txrx_off(dw);

    /* The transmitter's start 2 us ahead: inside the power-up window */
    now = dw1000_get_system_time(dw);
    dx  = (now + ton + DW1000_USEC_TO_CLOCK(2) + 0x200) & mask;
    dw1000_txrx_set_time(dw, dx);
    late_began.f     = f;
    late_began.armed = true;
    late_began.began = false;
    dw1000_emulation_read_hook(e, late_began_hook, NULL);
    rc = dw1000_tx_start(dw, DW1000_TX_DELAYED_START);
    dw1000_emulation_read_hook(e, NULL, NULL);
    late_began.armed = false;
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    printf("    late send: rc %d, preamble begun %d, status 0x%08" PRIx32
	   "\n", rc, (int)late_began.began, status);
    if ((rc != DW1000_TX_ERR_TOO_LATE) || !late_began.began) {
	why = REASON("the send answered %d, the preamble begun %d: not a"
		     " TXPUTE refusal over a begun preamble, the case under"
		     " test never arose", rc, (int)late_began.began);
	goto done;
    }

    dw1000_emulation_drop_next_start(e);
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("the send to be dropped answered %d", rc);
	goto done;
    }
    for (unsigned i = 0; i < 10; i++) {
	sightings_advance(f, 3000);
	rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			    DW1000_TX_IMMEDIATE);
	if (rc != DW1000_TX_ERR_BUSY)
	    break;
    }
    printf("    after the dropped send: rc %d, dropped %d\n", rc,
	   (int)evt.tx_dropped);
    if ((rc != 0) || !evt.tx_dropped)
	why = REASON("30 ms after a dropped start the send answers %d"
		     " (dropped: %d): the TXFRB the late send left is taken"
		     " for the dropped one on the air", rc,
		     (int)evt.tx_dropped);
    else if (!sim_wait_irq(dw, f) || !evt.tx_done)
	why = "no completion for the send after the dropped one";

done:
    dw1000_emulation_read_hook(e, NULL, NULL);
    dw1000_txrx_off(dw);
    dw1000_process_events(dw);
    return why;
}

static const char *
step_late_send_began_then_dropped(dw1000_t *dw, struct fx *f)
{
    return frozen_sighted(late_send_began_then_dropped_frozen, dw, f);
}

/* The same, the send embedding its timestamp: the read that computed
 * DX_TIME dates its arming, and the dropped send is found out as well.
 */
static const char *
dropped_embed_found_out_late_frozen(dw1000_t *dw, struct fx *f)
{
    return dropped_delayed_then_send(dw, f, age_ten_seconds, true);
}

static const char *
step_dropped_embed_found_out_late(dw1000_t *dw, struct fx *f)
{
    return frozen_sighted(dropped_embed_found_out_late_frozen, dw, f);
}

/* A dropped delayed send armed past its own time: the host was held up
 * between the command and the read that dates the arming, past DX_TIME.
 * The send came due at once and is not waiting; a lead taken from the
 * arming to DX_TIME, the wrong way round, would be almost a whole period
 * of the clock, 17 s of busy sends.
 */
static const char *
dropped_delayed_armed_late_frozen(dw1000_t *dw, struct fx *f)
{
    return dropped_delayed_then_send(dw, f, age_armed_late, false);
}

static const char *
step_dropped_delayed_armed_late(dw1000_t *dw, struct fx *f)
{
    return frozen_sighted(dropped_delayed_armed_late_frozen, dw, f);
}

#if DW1000_HOST_CLOCK
/* A delayed send dated by a read a millisecond past the DX_TIME it
 * gives, armed through _dw1000_tx_start() with that dating: the lead
 * from the read to DX_TIME is then almost a whole period of the 40-bit
 * clock, over half of it, and the arming takes the send as due at once,
 * its host deadline the host time of the read. Taken as it reads, the
 * lead would put the deadline 17 s on, 17 s of busy sends. The chip
 * drops the send, and two sends 3 ms apart then find it out: the first
 * only suspects it, the second sends and completes.
 */
static const char *
arm_due_at_once_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const uint64_t    mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    const char       *why  = NULL;
    dw1000_tx_dated_t dated;
    int               rc;

    sim_cfgp->rx_keep_on = 0;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    dw1000_emulation_drop_next_start(fx_emulation(f));
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, PAYLOAD_LEN + DW1000_CRC_LENGTH, 0,
		    DW1000_TX_DELAYED_START);
    dated.dx   = (dw1000_get_system_time(dw) + MSEC(5)) & mask;
    dated.time = (dated.dx + MSEC(1)) & mask;
    dated.host = dw1000_now();
    dw1000_txrx_set_time(dw, dated.dx);
    if (_dw1000_tx_start(dw, DW1000_TX_DELAYED_START, &dated) != 0) {
	why = "the delayed send to be dropped was refused";
	goto done;
    }
    if (dw->tx_due != dated.host) {
	why = REASON("the host deadline is %lld us after the dating read,"
		     " not at it: a lead over half the period was taken"
		     " as a wait", (long long)(dw->tx_due - dated.host));
	goto done;
    }

    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if ((rc != DW1000_TX_ERR_BUSY) || evt.tx_dropped) {
	why = REASON("the first sighting answered %d (dropped: %d), not"
		     " DW1000_TX_ERR_BUSY: it should only suspect the send",
		     rc, (int)evt.tx_dropped);
	goto done;
    }
    sightings_advance(f, 3000);
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0 || !evt.tx_dropped) {
	why = REASON("the second sighting, 3 ms on, answered %d (dropped:"
		     " %d): it should have found the send dropped and gone"
		     " out", rc, (int)evt.tx_dropped);
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	why = "no completion for the send after the dropped one";

done:
    dw1000_txrx_off(dw);
    dw1000_process_events(dw);
    return why;
}

static const char *
step_arm_due_at_once(dw1000_t *dw, struct fx *f)
{
    return frozen_sighted(arm_due_at_once_frozen, dw, f);
}
#endif

/* The temperature read reports whether it read: with a delayed send
 * pending it answers false, leaves both outputs as they were and writes
 * none of the registers the read writes; idle, true, both set.
 */
static const char *
step_temp_read_reports(dw1000_t *dw, struct fx *f)
{
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    int16_t  temp = INT16_MIN;
    uint16_t vbat = 0;
    unsigned before;

    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_txrx_idle(dw);
    dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) + MSEC(20)) & mask);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_DELAYED_START) != 0)
	return "the delayed send to read beside was refused";
    if (! dw1000_tx_is_pending(dw))
	return "the delayed send is not pending";
    before = dw1000_emulation_rf_writes_in_send(fx_emulation(f));
    if (dw1000_read_temp_vbat(dw, &temp, &vbat))
	return "a read with a send pending answered true";
    if (dw1000_emulation_rf_writes_in_send(fx_emulation(f)) != before)
	return REASON("a refused read wrote RF_CONF or TC_SARC %u times"
		      " during the send",
		      dw1000_emulation_rf_writes_in_send(fx_emulation(f)) - before);
    if ((temp != INT16_MIN) || (vbat != 0))
	return REASON("a refused read wrote its outputs: temp %d vbat %u",
		      (int)temp, (unsigned)vbat);

    dw1000_txrx_idle(dw);
    if (dw1000_tx_is_pending(dw))
	return "a send is still pending after dw1000_txrx_idle()";
    if (! dw1000_read_temp_vbat(dw, &temp, &vbat))
	return "an idle read answered false";
    if ((temp == INT16_MIN) || (vbat == 0))
	return REASON("an idle read left its outputs: temp %d vbat %u",
		      (int)temp, (unsigned)vbat);
    return NULL;
}

/* The temperature read refuses while the receiver is up (PMSC_STATE RX
 * or RX WAIT): false, both outputs as they were; with the receiver
 * down, true, both set.
 */
static const char *
step_temp_read_refuses_rx(dw1000_t *dw, struct fx *f)
{
    int16_t  temp = INT16_MIN;
    uint16_t vbat = 0;

    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_txrx_idle(dw);
    dw1000_rx_set_timeout(dw, 0);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "the receiver did not start";
    if (dw1000_read_temp_vbat(dw, &temp, &vbat)) {
	dw1000_txrx_off(dw);
	return "a read with the receiver up answered true";
    }
    if ((temp != INT16_MIN) || (vbat != 0)) {
	dw1000_txrx_off(dw);
	return REASON("a refused read wrote its outputs: temp %d vbat %u",
		      (int)temp, (unsigned)vbat);
    }
    dw1000_txrx_off(dw);
    dw1000_process_events(dw);
    if (! dw1000_read_temp_vbat(dw, &temp, &vbat))
	return "a read with the receiver down answered false";
    if ((temp == INT16_MIN) || (vbat == 0))
	return REASON("a read left its outputs: temp %d vbat %u",
		      (int)temp, (unsigned)vbat);
    return NULL;
}

/* A SAR read the bus fails (UM 7.2.43.2, TC_SARL): both octets 0x00,
 * the port's failed read, or 0xFF, a bus returning all ones, read as an
 * ordinary temperature and voltage. The read answers false and leaves
 * both outputs as they were; with the fault cleared it answers true
 * again.
 */
static const char *
step_temp_read_failed_sar(dw1000_t *dw, struct fx *f)
{
    static const uint8_t fill[2] = { 0x00, 0xff };
    struct dw1000_emulation *e = fx_emulation(f);
    const char *why = NULL;

    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_txrx_idle(dw);
    for (unsigned i = 0; (why == NULL) && (i < 2); i++) {
	const struct dw1000_emulation_spi_fault fault = {
	    .reg   = DW1000_REG_TX_CAL,
	    .set   = fill[i],
	    .clear = (uint8_t)~fill[i],
	};
	int16_t  temp = INT16_MIN;
	uint16_t vbat = 0;
	dw1000_emulation_spi_fault(e, &fault);
	bool ok = dw1000_read_temp_vbat(dw, &temp, &vbat);
	dw1000_emulation_spi_fault(e, NULL);
	printf("    TC_SARL 0x%02x 0x%02x: %s, temp %d vbat %u\n",
	       fill[i], fill[i], ok ? "true" : "false", (int)temp,
	       (unsigned)vbat);
	if (ok || (temp != INT16_MIN) || (vbat != 0))
	    why = REASON("a SAR read of 0x%02x 0x%02x answered %s, temp %d"
			 " vbat %u: not a refusal with the outputs left",
			 fill[i], fill[i], ok ? "true" : "false", (int)temp,
			 (unsigned)vbat);
    }
    if ((why == NULL) && !dw1000_read_temp_vbat(dw, NULL, NULL))
	why = "with the fault cleared the read answered false";
    return why;
}

/* A transfer the bus failed inside the read, reported by the port's SPI
 * error hook (dw1000.h): the read answers false and leaves both outputs
 * as they were, whichever transfer failed, a write before the SAR read
 * included, whose reading looks sound. An error standing from before the
 * call is cleared at its start: the next read answers true.
 */
static const char *
step_temp_read_spi_error(dw1000_t *dw, struct fx *f)
{
    dw1000_spi_driver_t *spi = dw->config->spi;
    const char *why = NULL;

    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_txrx_idle(dw);
    for (unsigned k = 1; (why == NULL) && (k <= 3); k++) {
	int16_t  temp = INT16_MIN;
	uint16_t vbat = 0;
	spi->fail = k;
	bool ok = dw1000_read_temp_vbat(dw, &temp, &vbat);
	spi->fail = 0;
	if (ok || (temp != INT16_MIN) || (vbat != 0))
	    why = REASON("transfer %u failed: the read answered %s, temp %d"
			 " vbat %u", k, ok ? "true" : "false", (int)temp,
			 (unsigned)vbat);
    }
    if ((why == NULL) && !dw1000_read_temp_vbat(dw, NULL, NULL))
	why = "the next read, no transfer failing, answered false";
    return why;
}

#if DW1000_WITH_TEMP_COMPENSATION
/* Both pulse generator calibrations leave the chip as they found it:
 * TC_PGDELAY and TC_PG_CTRL, which every trial writes, read the same
 * after each call as before it. A delay left at the last trial is a
 * transmit bandwidth nobody configured, and a CALSTART left set starts
 * a measurement on the next write to the register.
 */
static const char *
step_pg_calibration_restores(dw1000_t *dw, struct fx *f)
{
    static const char *const name[] = { "dw1000_tx_get_pg_count()",
					"dw1000_tx_calibrate_pg_delay()" };
    (void)f;

    dw1000_txrx_idle(dw);
    for (int i = 0 ; i < 2 ; i++) {
	const uint8_t delay = _dw1000_reg_read8(dw, DW1000_REG_TX_CAL,
						DW1000_OFF_TC_PGDELAY);
	const uint8_t ctrl  = _dw1000_reg_read8(dw, DW1000_REG_TX_CAL,
						DW1000_OFF_TC_PG_CTRL);

	if (i == 0)
	    (void)dw1000_tx_get_pg_count(dw, 0x80);
	else
	    (void)dw1000_tx_calibrate_pg_delay(dw, 1000);

	const uint8_t delay_after = _dw1000_reg_read8(dw, DW1000_REG_TX_CAL,
						      DW1000_OFF_TC_PGDELAY);
	const uint8_t ctrl_after  = _dw1000_reg_read8(dw, DW1000_REG_TX_CAL,
						      DW1000_OFF_TC_PG_CTRL);
	if ((delay_after != delay) || (ctrl_after != ctrl))
	    return REASON("%s left TC_PGDELAY 0x%02x (was 0x%02x) and"
			  " TC_PG_CTRL 0x%02x (was 0x%02x)", name[i],
			  (unsigned)delay_after, (unsigned)delay,
			  (unsigned)ctrl_after, (unsigned)ctrl);
    }
    return NULL;
}
#endif

/* The transmit power octets at the two ends of the coarse field. A
 * coarse field of 000 is the 15 dB setting and 0x00 a level like any
 * other; a coarse field of 111 is the output turned off (UM §7.2.31.1),
 * which a temperature correction must leave off rather than read as a
 * gain and turn on.
 */
static const char *
step_tx_power_octets(dw1000_t *dw, struct fx *f)
{
    (void)f;

    if (dw1000_tx_power_to_05db(0x00000000) != 30)
	return REASON("0x00 decodes to %u half-dB, want 30 (15 dB)",
		      (unsigned)dw1000_tx_power_to_05db(0x00000000));

#if DW1000_WITH_TEMP_COMPENSATION
    /* Channel 5, 20 °C warmer: 13 x 2000 / 10000 rounds to +3 half-dB. */
    static const struct { uint32_t in, want; } c[] = {
	{ 0xE0E0E0E0, 0xE0E0E0E0 },  /* off stays off                */
	{ 0x00000000, 0x03030303 },  /* 15 dB + 1.5 dB, coarse first  */
	{ 0xE000E000, 0xE003E003 },  /* each octet on its own         */
    };
    for (size_t i = 0 ; i < sizeof(c) / sizeof(c[0]) ; i++) {
	uint32_t got = dw1000_tx_power_temp_correction(dw, c[i].in, 2000);
	if (got != c[i].want)
	    return REASON("a +20 C correction of 0x%08" PRIx32 " gave 0x%08"
			  PRIx32 ", want 0x%08" PRIx32,
			  c[i].in, got, c[i].want);
    }
#else
    (void)dw;
#endif
    return NULL;
}

/* A send the chip drops (Errata TX-1, or a start written into an active
 * receiver): the model does it on request, no transmit flag is ever
 * raised, and the chip stays exactly as it was. The driver has to find
 * that out for itself, past the send's airtime, and free the transmitter
 * again.
 */
static const char *
dropped_send_found_out_frozen(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    uint32_t    status;
    unsigned    pmsc;
    int         rc;

    sim_cfgp->rx_keep_on = 0;                       /* manual policy */

    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    /* The model drops the next start, as the chip does under TX-1. */
    dw1000_emulation_drop_next_start(fx_emulation(f));
    evt_reset();
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("the dropped send answered %d, not 0: the chip drops"
		      " such a send silently, it does not refuse it", rc);
	goto done;
    }

    pmsc   = sys_state_pmsc(dw);
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (pmsc == 4) {
	why = "PMSC reads 4 (TX) right after the dropped send: it was not"
	      " dropped";
	goto done;
    }
    if (status & (DW1000_FLG_SYS_STATUS_TXFRB | DW1000_FLG_SYS_STATUS_TXPRS |
		  DW1000_FLG_SYS_STATUS_TXPHS | DW1000_FLG_SYS_STATUS_TXFRS)) {
	why = REASON("the dropped send's status (0x%08" PRIx32 ") carries a"
		      " transmit flag: it was not really dropped", status);
	goto done;
    }

    /* First sighting: suspected, not yet dropped. */
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0 || evt.tx_dropped) {
	why = REASON("the first rx_start over the suspected send answered"
		      " %d (dropped: %d): a first sighting records the start"
		      " and drops nothing", rc, (int)evt.tx_dropped);
	goto done;
    }

    /* Second sighting, 3 ms on, past the airtime and the one millisecond
     * margin: dropped, reported, and the receiver enabled.
     */
    sightings_advance(f, 3000);
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("the second rx_start past the dropped send's bound"
		      " answered %d, not 0", rc);
	goto done;
    }
    if (!evt.tx_dropped) {
	why = "the tx_dropped callback was not called";
	goto done;
    }

    /* And the transmitter really is free again. */
    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send after the dropped one was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "no completion for the send after the dropped one";
	goto done;
    }

    /* A start recorded and already honoured (the two rx_start() calls
     * above, over the dropped send) must not fire again at a later
     * completion under the manual policy: one more idle/send/wait, and
     * the receiver must not have come back up on its own.
     */
    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the closing send was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "no completion for the closing send";
	goto done;
    }
    if (sys_state_pmsc(dw) != 1)
	why = REASON("PMSC reads %u after the closing completion, not 1"
		      " (IDLE): a start recorded and already honoured fired"
		      " again", sys_state_pmsc(dw));

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_dropped_send_found_out(dw1000_t *dw, struct fx *f)
{
    return frozen_sighted(dropped_send_found_out_frozen, dw, f);
}

/* A second look at a dropped send within the same microsecond of the
 * host clock: no time has passed since the first look suspected it, so
 * the send is still busy, not dropped. The frozen reading is even, the
 * case a stamp that sets its low bit would read as an elapsed time
 * below zero. Without a host clock the dropped-send check dates on the
 * chip's clock and the freeze has no effect; the sim's clock does not
 * move between the looks, so they are well within the bound.
 */
static const char *
step_second_sighting_same_usec(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    int         rc;

    sim_cfgp->rx_keep_on = 0;                       /* manual policy */
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    dw1000_emulation_drop_next_start(fx_emulation(f));
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("the send to be dropped answered %d, not 0", rc);
	goto done;
    }

    now_frozen = (__real_dw1000_now() & ~(dw1000_time_t)1) + 2;
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if ((rc != DW1000_TX_ERR_BUSY) || evt.tx_dropped) {
	why = REASON("the first look answered %d (dropped: %d), not"
		     " DW1000_TX_ERR_BUSY: it should only suspect the send",
		     rc, (int)evt.tx_dropped);
	goto done;
    }
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if ((rc != DW1000_TX_ERR_BUSY) || evt.tx_dropped)
	why = REASON("the second look, in the same microsecond, answered"
		     " %d (dropped: %d), not DW1000_TX_ERR_BUSY: no time has"
		     " passed since the suspicion", rc, (int)evt.tx_dropped);

done:
    now_frozen = 0;
    dw1000_txrx_off(dw);
    dw1000_process_events(dw);
    return why;
}

/* A real send held on the air by the medium must not be mistaken for a
 * dropped one, however long the diagnosis is given to keep looking. On
 * the frozen clocks the medium holds the completion until the step
 * releases it, and the second look is 3 ms after the first, to the tick.
 */
static const char *
real_send_not_dropped_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    unsigned    pmsc;
    int         rc;

    sim_cfgp->rx_keep_on = 0;                       /* manual policy */

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    p->hold_for_step = true;
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }

    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("rx_start over a real send in flight answered %d, not"
		      " 0: it is recorded, not refused", rc);
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 4) {
	why = REASON("PMSC reads %u while the real send is in flight, not"
		      " 4 (TX): no suspicion should have been raised", pmsc);
	goto done;
    }

    sightings_advance(f, 3000);
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0 || evt.tx_dropped) {
	why = REASON("rx_start 3 ms into a real send answered %d (dropped:"
		      " %d): a real send must not be called dropped", rc,
		      (int)evt.tx_dropped);
	goto done;
    }

    if (!hold_taken(f)) {
	why = "the medium holds no completion for the real send";
	goto done;
    }
    fx_release_held(f);
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "no completion for the real send";
	goto done;
    }
    /* Recorded twice, executed once: the receiver is up at the
     * completion, under the manual policy too. */
    if (sys_state_pmsc(dw) != 5) {
	why = REASON("PMSC reads %u after the completion, not 5 (RX): the"
		      " starts recorded over the send were not honoured",
		      sys_state_pmsc(dw));
	goto done;
    }

done:
    /* A completion still held is let go, and a hold not yet taken is
     * cleared: the next step's send must not be held. */
    fx_release_held(f);
    return why;
}

static const char *
step_real_send_not_dropped(dw1000_t *dw, struct fx *f)
{
    return frozen_sighted(real_send_not_dropped_frozen, dw, f);
}

/* The transmit flags of a completion that is consumed rather than
 * reported are cleared where the send stops being this send's, so that
 * a start the chip drops inherits nothing from it. UM 7.2.17 has the
 * four "automatically cleared at the next transmitter enable", and a
 * start the chip drops is never one.
 *
 * Half A: a completion left standing is consumed by the next send,
 * whose start the model drops. The pass that follows must not book the
 * stale TXFRS as that send's completion: a tx_done for a frame that
 * never left.
 *
 * Half B: a polling host acknowledges with dw1000_tx_clear_status_done(),
 * which must leave none of TXFRB, TXPRS and TXPHS standing either.
 * _dw1000_tx_dropped() takes any of the four as proof the send is on
 * the air, so with one of them there the drop is never found out and
 * every later send is refused DW1000_TX_ERR_BUSY for ever.
 *
 * On the frozen clocks the dropped start of half B is looked at twice,
 * 3 ms apart to the tick: suspected at the first look, found out at the
 * second.
 */
static const char *
dropped_start_after_consumed_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    unsigned    tx_before, tx_after;
    uint32_t    status;
    int         rc;

    sim_cfgp->rx_keep_on = 0;                       /* manual policy */

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    /*-- Half A: the completion consumed by the next send -------------*/
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "A: the first send was refused";
	goto done;
    }
    if (!dw1000_tx_is_status_done(dw)) {
	why = "A: the first send did not complete";
	goto done;
    }
    /* Deliberately not processed: the completion stands on the chip. */

    dw1000_emulation_drop_next_start(fx_emulation(f));
    tx_before = fx_counts(f).tx;

    evt_reset();
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("A: the send over the standing completion answered %d,"
		      " not 0", rc);
	goto done;
    }
    settle(f);
    tx_after = fx_counts(f).tx;
    if (tx_after != tx_before) {
	why = "A: the send meant to be dropped reached the medium";
	goto done;
    }

    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    dw1000_process_events(dw);
    if (evt.tx_done) {
	why = REASON("A: tx_done for a start the chip dropped (status"
		      " 0x%08" PRIx32 "): the consumed completion's flags"
		      " were still there", status);
	goto done;
    }

    /*-- Half B: the polling host's acknowledgement -------------------*/
    dw1000_txrx_off(dw);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "B: the first send was refused";
	goto done;
    }
    if (!dw1000_tx_is_status_done(dw)) {
	why = "B: the first send did not complete";
	goto done;
    }
    dw1000_tx_clear_status_done(dw);            /* the polling host's ack */

    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (status & (DW1000_FLG_SYS_STATUS_TXFRB | DW1000_FLG_SYS_STATUS_TXPRS |
		  DW1000_FLG_SYS_STATUS_TXPHS | DW1000_FLG_SYS_STATUS_TXFRS)) {
	why = REASON("B: dw1000_tx_clear_status_done() left 0x%08" PRIx32
		      ": a transmit flag of the acknowledged send stands",
		      status);
	goto done;
    }

    dw1000_emulation_drop_next_start(fx_emulation(f));
    evt_reset();
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("B: the send meant to be dropped answered %d, not 0",
		      rc);
	goto done;
    }

    /* The two sightings _dw1000_tx_dropped() asks for, the second past
     * the frame's airtime and the detector's millisecond. */
    dw1000_process_events(dw);
    if (evt.tx_dropped) {
	why = "B: the dropped start was called dropped at its first sighting";
	goto done;
    }
    sightings_advance(f, 3000);
    dw1000_process_events(dw);
    if (!evt.tx_dropped) {
	why = "B: the dropped start was not found out at its second"
	      " sighting, 3 ms on";
	goto done;
    }

    /* And the transmitter really is free again, not refused for ever. */
    dw1000_txrx_idle(dw);
    evt_reset();
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("B: the send after the dropped one answered %d"
		      " (DW1000_TX_ERR_BUSY is %d)", rc, DW1000_TX_ERR_BUSY);
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	why = "B: no completion for the send after the dropped one";

done:
    dw1000_txrx_off(dw);
    dw1000_process_events(dw);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_dropped_start_after_a_consumed_completion(dw1000_t *dw, struct fx *f)
{
    return frozen_sighted(dropped_start_after_consumed_frozen, dw, f);
}

/* A send needs no idle from the host: the receiver is listening, and
 * dw1000_tx_send() takes the transceiver to IDLE itself, keeping the
 * receiver's events. Before, the start went into the active receiver
 * and the chip dropped it.
 */
static const char *
step_send_needs_no_idle(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;

    sim_cfgp->rx_keep_on = 0;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (sys_state_pmsc(dw) != 5) {
	why = "the receiver is not listening before the send";
	goto done;
    }
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send from a listening receiver was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "no completion for the send from a listening receiver: the"
	      " start went into the receiver and was dropped";
	goto done;
    }
 done:
    dw1000_txrx_off(dw);
    return why;
}

/* A completion left standing is consumed by the next send: the host
 * that sends again rather than process it has said what it wants, and
 * the transmitter is free. Before, the second send was refused busy.
 */
static const char *
step_standing_completion_is_consumed(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why      = NULL;
    uint32_t    consumed = dw1000_tx_get_consumed(dw);
    int         rc;

    sim_cfgp->rx_keep_on = 0;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "send A was refused";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for send A's completion";
	goto done;
    }
    /* A's completion stands, unprocessed. */
    evt_reset();
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("send B over A's standing completion answered %d,"
		      " not 0", rc);
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "no completion for send B";
	goto done;
    }
    if (_dw1000_tx_pending(dw)) {
	why = "the transmitter is still held after send B's completion";
	goto done;
    }
    /* A's completion is counted as taken over; B's, reported, is not. */
    if (dw1000_tx_get_consumed(dw) - consumed != 1) {
	why = REASON("%" PRIu32 " completions counted as taken over, not 1:"
		     " A's only", dw1000_tx_get_consumed(dw) - consumed);
	goto done;
    }
 done:
    dw1000_txrx_off(dw);
    return why;
}


/* State follows a re-arm from rx_ok: single buffered only. The pass
 * that reports a good frame sets dw->state to IDLE before the callback
 * runs (see dw1000_process_events()), so that a dw1000_rx_start() the
 * callback makes is what stands afterwards. On the old driver that
 * state was overwritten to IDLE again after the callback had already
 * put the receiver back up, so a send right after found IDLE, went
 * into the listening receiver, and never completed.
 *
 * Double buffered's rx_ok must not re-enable the receiver itself (the
 * swinging buffer rule), so there is nothing for a re-arm to pin down
 * there.
 */
static const char *
step_state_follows_rearm(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    sim_cfgp->rx_keep_on = 0;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame to echo back was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the frame to echo back did not complete";
	goto done;
    }

    fx_lock(f)->deliver = true;
    fx_unlock(f);

    evt_reset();
    rearm = true;
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the good frame";
	goto done;
    }

    /* Delivery off before the pass runs: the callback's own re-arm
     * below must not have the medium echo the very same frame straight
     * back. RXAUTR is off, so a second good frame arriving that fast
     * would idle the chip again on the model's own side (UM 5.3.2)
     * before this step gets to look, racing the very state being
     * pinned down here rather than exercising it.
     */
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_process_events(dw);

    if (!evt.rx_ok) {
	why = "the rx_ok callback was not called";
	goto done;
    }
    if (evt.rx_start_rc != 0) {
	why = REASON("dw1000_rx_start() from rx_ok answered %d, not 0",
		      evt.rx_start_rc);
	goto done;
    }
    if (dw->state != DW1000_STATE_RX) {
	why = REASON("dw->state is %u after the re-arm, not"
		      " DW1000_STATE_RX (%d)", dw->state, DW1000_STATE_RX);
	goto done;
    }
    if (sys_state_pmsc(dw) != 5) {
	why = REASON("PMSC reads %u after the re-arm, not 5 (RX)",
		      sys_state_pmsc(dw));
	goto done;
    }

    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send after the re-arm was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	why = "no completion for the send after the re-arm: dw->state read"
	      " IDLE and the start went into the listening receiver";

done:
    rearm = false;
    dw1000_txrx_off(dw);
    return why;
}

/* A frame beside the send's own completion, in one status word, leaves
 * the state up: double buffered only. On the old driver the pass ended
 * at IDLE with the receiver still up on the chip, and a response
 * expected send lost its RX_W4R.
 *
 * On the frozen clock nothing here is timed: the frames and the
 * completions are datagrams, waited for by their effect on the chip.
 */
static const char *
state_beside_completion_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t    status;

    if (!TIMING_DBLBUFF)
	return NULL;                 /* double buffered only */

    sim_cfgp->rx_keep_on = 0;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    /* First half: a send with no response expected. */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame to hold was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the frame to hold did not complete";
	goto done;
    }

    fx_lock(f)->deliver = true;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the held frame";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("RXFCG not in the status (0x%08" PRIx32 ")", status);
	goto done;
    }

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send beside the held frame was refused";
	goto done;
    }
    if (!dw1000_tx_is_status_done(dw)) {
	why = "the send beside the held frame did not complete";
	goto done;
    }
    dw1000_process_events(dw);
    if (!evt.rx_ok || !evt.tx_done) {
	why = REASON("rx_ok=%d tx_done=%d after the pass beside the"
		      " completion", (int)evt.rx_ok, (int)evt.tx_done);
	goto done;
    }
    if (dw->state != DW1000_STATE_RX) {
	why = REASON("dw->state is %u, not DW1000_STATE_RX (%d)",
		      dw->state, DW1000_STATE_RX);
	goto done;
    }
    if (sys_state_pmsc(dw) != 5) {
	why = REASON("PMSC reads %u, not 5 (RX)", sys_state_pmsc(dw));
	goto done;
    }

    /* Second half: repeat, this time expecting a response. */
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the second frame to hold was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the second frame to hold did not complete";
	goto done;
    }

    fx_lock(f)->deliver = true;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the second reception";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the second held frame";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("RXFCG not in the status (0x%08" PRIx32 ") the second"
		      " time", status);
	goto done;
    }

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send beside the held frame was refused";
	goto done;
    }
    if (!dw1000_tx_is_status_done(dw)) {
	why = "the response-expected send did not complete";
	goto done;
    }
    dw1000_process_events(dw);
    /* The frame beside the completion is taken for the response the
     * send expected, the two being indistinguishable here: RX, and no
     * response expected any more. */
    if (dw->state != DW1000_STATE_RX) {
	why = REASON("dw->state is %u, not DW1000_STATE_RX (%d): a frame"
		      " beside the completion stands for the response",
		      dw->state, DW1000_STATE_RX);
	goto done;
    }
    if (dw1000_tx_is_expecting_response(dw))
	why = "dw1000_tx_is_expecting_response is true after the"
	      " response-expected send beside the held frame";

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_state_beside_completion(dw1000_t *dw, struct fx *f)
{
    return frozen(state_beside_completion_frozen, dw, f);
}

static int send_now_rc;

/* An rx_ok that sends at once, as a responder answering from rx_ok. */
static void
cb_rx_ok_send_now(dw1000_t *dw, uint32_t status, size_t length, bool rng)
{
    (void)status; (void)length; (void)rng;
    evt.rx_ok  = true;
    send_now_rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
				 DW1000_TX_IMMEDIATE);
}

/* Double buffered, a frame held from before a response-expected send is
 * reported beside that send's completion, the chip's own WAIT4RESP
 * receiver up. A send made from that frame's rx_ok must reach the
 * medium: the transceiver taken to IDLE first, not its start written
 * into the listening receiver, where the chip drops it (the model does,
 * tx.c). The single buffered twin is
 * step_state_beside_completion_single, from outside the pass.
 *
 * On the frozen clock nothing here is timed: the frames and the
 * completions are datagrams, waited for by their effect on the chip.
 */
static const char *
send_from_rx_ok_beside_w4r_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const uint32_t both = DW1000_FLG_SYS_STATUS_RXFCG |
			  DW1000_FLG_SYS_STATUS_TXFRS;
    const char *why = NULL;
    uint32_t    status;
    unsigned    tx_before;

    if (!TIMING_DBLBUFF)
	return NULL;                 /* double buffered only */

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    /* A frame for the receiver to hold, sent now and looped back. */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame to hold was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the frame to hold did not complete";
	goto done;
    }
    fx_lock(f)->deliver = true;
    fx_unlock(f);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the held frame";
	goto done;
    }

    /* The response-expected send, beside that standing frame. */
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send beside the held frame was refused";
	goto done;
    }
    if (!dw1000_tx_is_status_done(dw)) {
	why = "the response-expected send did not complete";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if ((status & both) != both) {
	why = REASON("the status word does not carry both RXFCG and TXFRS"
		      " (0x%08" PRIx32 "): the case under test never arose",
		      status);
	goto done;
    }
    if (sys_state_pmsc(dw) != 5) {
	why = REASON("PMSC reads %u, not 5: the WAIT4RESP receiver is not"
		      " up, the case under test never arose",
		      sys_state_pmsc(dw));
	goto done;
    }

    /* The pass, rx_ok answering at once. */
    tx_before   = fx_counts(f).tx;
    send_now_rc = -1000;
    sim_cfgp->cb.rx_ok = cb_rx_ok_send_now;
    dw1000_process_events(dw);
    sim_cfgp->cb.rx_ok = cb_rx_ok;
    if (!evt.rx_ok || (send_now_rc != 0)) {
	why = REASON("rx_ok=%d, and the send from it answered %d",
		      (int)evt.rx_ok, send_now_rc);
	goto done;
    }
    evt.tx_done = false;
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "no completion for the send from rx_ok: its start went into"
	      " the listening WAIT4RESP receiver";
	goto done;
    }
    if (fx_counts(f).tx == tx_before)
	why = "the send from rx_ok never reached the medium";

done:
    sim_cfgp->cb.rx_ok = cb_rx_ok;
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_send_from_rx_ok_beside_w4r(dw1000_t *dw, struct fx *f)
{
    return frozen(send_from_rx_ok_beside_w4r_frozen, dw, f);
}

/* rx_keep_on: a send refused after it has taken the receiver down must
 * not leave it down. The send idles the transceiver before its checks;
 * refused (here a payload past the frame ceiling), it puts nothing on
 * the air, and no completion or pass follows to restart the receiver:
 * README, "rx_keep_on": the receiver stays off only while a send is on
 * the air.
 */
static const char *
keep_on_after_refused_send_frozen(dw1000_t *dw, struct fx *f)
{
    static uint8_t big[200];
    const char *why = NULL;
    int         rc;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (sys_state_pmsc(dw) != 5 && sys_state_pmsc(dw) != 3) {
	why = REASON("PMSC reads %u before the send, not RX",
		      sys_state_pmsc(dw));
	goto done;
    }
    memset(big, 0x5a, sizeof(big));
    rc = dw1000_tx_send(dw, big, sizeof(big), DW1000_TX_IMMEDIATE);
    if (rc != DW1000_TX_ERR_FRAME_SIZE) {
	why = REASON("a %zu-octet payload answered %d, not"
		      " DW1000_TX_ERR_FRAME_SIZE (%d): the case under test"
		      " never arose", sizeof(big), rc, DW1000_TX_ERR_FRAME_SIZE);
	goto done;
    }
    if (sys_state_pmsc(dw) != 5 && sys_state_pmsc(dw) != 3)
	why = REASON("PMSC reads %u after the refused send, state %u: the"
		     " receiver kept on is down, and nothing restarts it",
		     sys_state_pmsc(dw), dw->state);

done:
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_keep_on_after_refused_send(dw1000_t *dw, struct fx *f)
{
    return frozen(keep_on_after_refused_send_frozen, dw, f);
}

static int      refused_in_cb_rc;
static unsigned refused_in_cb_pmsc_before;
static unsigned refused_in_cb_pmsc;

/* An rx_ok that makes a send the driver refuses (a payload past the
 * frame ceiling), then reads the chip's state. */
static void
cb_rx_ok_send_refused(dw1000_t *dw, uint32_t status, size_t length,
		      bool rng)
{
    static uint8_t big[200];

    (void)status; (void)length; (void)rng;
    evt.rx_ok = true;
    memset(big, 0x5a, sizeof(big));
    refused_in_cb_pmsc_before = sys_state_pmsc(dw);
    refused_in_cb_rc   = dw1000_tx_send(dw, big, sizeof(big),
					DW1000_TX_IMMEDIATE);
    refused_in_cb_pmsc = sys_state_pmsc(dw);
}

/* The same refusal made from rx_ok, single buffered: the receiver the
 * frame left down is the pass's to put back, after every callback, so
 * the refused send must not start it from inside the callback, over the
 * buffer the host is reading; the end of the pass then does.
 */
static const char *
keep_on_refused_in_rx_ok_frozen(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    /* A frame for the receiver to take, sent now and looped back. */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame to receive was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the frame to receive did not complete";
	goto done;
    }
    fx_lock(f)->deliver = true;
    fx_unlock(f);

    sim_cfgp->rx_keep_on = 1;
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the frame";
	goto done;
    }

    /* No frame after this one, so the state after the pass is the
     * pass's own restart and not a frame landed in it. */
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    refused_in_cb_rc   = -1000;
    refused_in_cb_pmsc = 0;
    sim_cfgp->cb.rx_ok = cb_rx_ok_send_refused;
    dw1000_process_events(dw);
    sim_cfgp->cb.rx_ok = cb_rx_ok;
    if (!evt.rx_ok || (refused_in_cb_rc != DW1000_TX_ERR_FRAME_SIZE)) {
	why = REASON("rx_ok=%d, and the send from it answered %d, not"
		     " DW1000_TX_ERR_FRAME_SIZE: the case under test never"
		     " arose", (int)evt.rx_ok, refused_in_cb_rc);
	goto done;
    }
    if (refused_in_cb_pmsc == 5 || refused_in_cb_pmsc == 3) {
	why = REASON("PMSC read %u inside rx_ok after the refused send: the"
		     " refusal started the receiver over the buffer being"
		     " read", refused_in_cb_pmsc);
	goto done;
    }
    if (sys_state_pmsc(dw) != 5 && sys_state_pmsc(dw) != 3)
	why = REASON("PMSC reads %u after the pass: rx_keep_on did not put"
		     " the receiver back", sys_state_pmsc(dw));

done:
    sim_cfgp->cb.rx_ok = cb_rx_ok;
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_keep_on_refused_in_rx_ok(dw1000_t *dw, struct fx *f)
{
    return frozen(keep_on_refused_in_rx_ok_frozen, dw, f);
}

/* The same refusal from rx_ok with RXAUTR set: the chip re-enables the
 * receiver itself, so the send idles it whatever it finds, but a
 * receiver the frame left down (single buffered, RXAUTR does not
 * re-enable after a good frame) is still the pass's to put back, after
 * every callback: the refusal must not start it inside rx_ok. */
static unsigned rxauto_pmsc_before, rxauto_pmsc_after;
static int      rxauto_rc;

static void
cb_rx_ok_send_refused_rxauto(dw1000_t *dw, uint32_t status, size_t length,
			     bool rng)
{
    static uint8_t big[200];

    (void)status; (void)length; (void)rng;
    evt.rx_ok = true;
    memset(big, 0x5a, sizeof(big));
    rxauto_pmsc_before = sys_state_pmsc(dw);
    rxauto_rc          = dw1000_tx_send(dw, big, sizeof(big),
					DW1000_TX_IMMEDIATE);
    rxauto_pmsc_after  = sys_state_pmsc(dw);
}

static const char *
keep_on_refused_in_rx_ok_rxauto_frozen(dw1000_t *dw, struct fx *f)
{
    const uint32_t sys_cfg = dw->reg.sys_cfg;
    const char    *why     = NULL;
    unsigned       end;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    /* A frame for the receiver to take, sent now and looped back. */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame to receive was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the frame to receive did not complete";
	goto done;
    }
    fx_lock(f)->deliver = true;
    fx_unlock(f);

    /* RXAUTR on the chip, as dw1000_initialise() sets it for cfg rxauto */
    sim_cfgp->rxauto = 1;
    dw->reg.sys_cfg |= DW1000_FLG_SYS_CFG_RXAUTR;
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE,
			dw->reg.sys_cfg);
    sim_cfgp->rx_keep_on = 1;
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the frame";
	goto done;
    }
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    rxauto_rc = -1000;
    rxauto_pmsc_before = rxauto_pmsc_after = 0;
    sim_cfgp->cb.rx_ok = cb_rx_ok_send_refused_rxauto;
    dw1000_process_events(dw);
    sim_cfgp->cb.rx_ok = cb_rx_ok;
    end = sys_state_pmsc(dw);
    if (!evt.rx_ok || (rxauto_rc != DW1000_TX_ERR_FRAME_SIZE) ||
	(rxauto_pmsc_before != 1)) {
	why = REASON("rx_ok=%d, the send answered %d, PMSC %u at the start"
		     " of rx_ok: the case under test never arose",
		     (int)evt.rx_ok, rxauto_rc, rxauto_pmsc_before);
	goto done;
    }
    if ((rxauto_pmsc_after == 5) || (rxauto_pmsc_after == 3)) {
	why = REASON("PMSC read %u after the refused send inside rx_ok:"
		     " the refusal started the receiver over the buffer being"
		     " read", rxauto_pmsc_after);
	goto done;
    }
    if ((end != 5) && (end != 3))
	why = REASON("PMSC reads %u after the pass: the receiver kept on was"
		     " not put back", end);

done:
    sim_cfgp->cb.rx_ok   = cb_rx_ok;
    sim_cfgp->rx_keep_on = 0;
    sim_cfgp->rxauto     = 0;
    dw->reg.sys_cfg      = sys_cfg;
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE, sys_cfg);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_keep_on_refused_in_rx_ok_rxauto(dw1000_t *dw, struct fx *f)
{
    return frozen(keep_on_refused_in_rx_ok_rxauto_frozen, dw, f);
}

/* Single buffered under rx_keep_on, a frame landed and not yet reported
 * leaves the state at RX, the chip idle with the frame in its one
 * buffer. A send refused then must not restart the receiver over that
 * frame: the pass due for it must still report it.
 */
static const char *
keep_on_refused_over_unread_frame_frozen(dw1000_t *dw, struct fx *f)
{
    static uint8_t big[200];
    const char *why = NULL;
    uint32_t    status;
    int         rc;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    /* A frame for the receiver to take, sent now and looped back. */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame to receive was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the frame to receive did not complete";
	goto done;
    }
    fx_lock(f)->deliver = true;
    fx_unlock(f);

    sim_cfgp->rx_keep_on = 1;
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the frame";
	goto done;
    }
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG) ||
	(dw->state != DW1000_STATE_RX)) {
	why = REASON("no unread frame with the state at RX (status 0x%08"
		     PRIx32 ", state %u): the case under test never arose",
		     status, dw->state);
	goto done;
    }

    /* The refused send, before the pass. */
    memset(big, 0x5a, sizeof(big));
    rc = dw1000_tx_send(dw, big, sizeof(big), DW1000_TX_IMMEDIATE);
    if (rc != DW1000_TX_ERR_FRAME_SIZE) {
	why = REASON("the %zu-octet send answered %d, not"
		     " DW1000_TX_ERR_FRAME_SIZE (%d)", sizeof(big), rc,
		     DW1000_TX_ERR_FRAME_SIZE);
	goto done;
    }

    dw1000_process_events(dw);
    if (!evt.rx_ok)
	why = REASON("the pass after the refused send reported no frame"
		     " (status 0x%08" PRIx32 "): the frame landed before it"
		     " was lost", _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
						     DW1000_OFF_NONE));

done:
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_keep_on_refused_over_unread_frame(dw1000_t *dw, struct fx *f)
{
    return frozen(keep_on_refused_over_unread_frame_frozen, dw, f);
}

/* Whether the chip's receiver is up: PMSC at RX (5), or at 3, the
 * receiver on its way up. */
static bool
receiver_is_up(dw1000_t *dw)
{
    const unsigned pmsc = sys_state_pmsc(dw);

    return (pmsc == 5) || (pmsc == 3);
}

/* rx_keep_on: send A goes out of a listening receiver, and send B is
 * made before A's completion is processed. B is refused for its size (a
 * payload past the frame ceiling) before it touches anything, so A's
 * completion stands, unconsumed, and its pass puts the receiver back:
 * README, "rx_keep_on": the receiver stays off only while a send is on
 * the air.
 */
static const char *
keep_on_refused_over_completion_frozen(dw1000_t *dw, struct fx *f)
{
    static uint8_t    big[200];
    struct fx_policy *p;
    const char       *why = NULL;
    uint32_t          status;
    int               rc;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!receiver_is_up(dw)) {
	why = REASON("PMSC reads %u before send A, not RX",
		     sys_state_pmsc(dw));
	goto done;
    }
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "send A was refused";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for send A's completion";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_TXFRS) || !_dw1000_tx_pending(dw)) {
	why = REASON("send A's completion does not stand unprocessed (status"
		     " 0x%08" PRIx32 ", state %u): the case under test never"
		     " arose", status, (unsigned)dw->state);
	goto done;
    }

    memset(big, 0x5a, sizeof(big));
    rc = dw1000_tx_send(dw, big, sizeof(big), DW1000_TX_IMMEDIATE);
    if (rc != DW1000_TX_ERR_FRAME_SIZE) {
	why = REASON("send B answered %d, not DW1000_TX_ERR_FRAME_SIZE (%d):"
		     " the case under test never arose", rc,
		     DW1000_TX_ERR_FRAME_SIZE);
	goto done;
    }
    if (!_dw1000_tx_pending(dw) || !dw1000_tx_is_status_done(dw)) {
	why = REASON("state %u after send B refused for its size: send A's"
		     " completion was taken over by a send that changes"
		     " nothing", (unsigned)dw->state);
	goto done;
    }
    dw1000_process_events(dw);        /* the pass for the line seen */
    if (!evt.tx_done || !receiver_is_up(dw))
	why = REASON("tx_done %d, PMSC %u after send A's completion pass"
		     " (state %u, rx_want %u): the receiver kept on is down,"
		     " and nothing restarts it", (int)evt.tx_done,
		     sys_state_pmsc(dw), (unsigned)dw->state,
		     (unsigned)dw->rx_want);

done:
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_keep_on_refused_over_completion(dw1000_t *dw, struct fx *f)
{
    return frozen(keep_on_refused_over_completion_frozen, dw, f);
}

/* Without the policy: a dw1000_rx_start() over send A on the air is
 * recorded and answers 0, to be honoured at A's completion. Send B,
 * made before that completion is processed, is refused for its size
 * before it touches anything: A's completion stands, and its pass makes
 * the recorded start.
 */
static const char *
recorded_start_refused_over_completion_frozen(dw1000_t *dw, struct fx *f)
{
    static uint8_t    big[200];
    struct fx_policy *p;
    const char       *why = NULL;
    int               rc;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = MSEC(1);
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "send A was refused";
	goto done;
    }
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if ((rc != 0) || (dw->rx_want != DW1000_RX_WANT_ONCE)) {
	why = REASON("dw1000_rx_start over send A answered %d, rx_want %u:"
		     " not recorded, the case under test never arose", rc,
		     (unsigned)dw->rx_want);
	goto done;
    }
    advance(f, MSEC(2));
    if (!sim_wait_line(f)) {
	why = "no interrupt for send A's completion";
	goto done;
    }

    memset(big, 0x5a, sizeof(big));
    rc = dw1000_tx_send(dw, big, sizeof(big), DW1000_TX_IMMEDIATE);
    if (rc != DW1000_TX_ERR_FRAME_SIZE) {
	why = REASON("send B answered %d, not DW1000_TX_ERR_FRAME_SIZE (%d):"
		     " the case under test never arose", rc,
		     DW1000_TX_ERR_FRAME_SIZE);
	goto done;
    }
    if (!_dw1000_tx_pending(dw) || !dw1000_tx_is_status_done(dw)) {
	why = REASON("state %u after send B refused for its size: send A's"
		     " completion was taken over by a send that changes"
		     " nothing", (unsigned)dw->state);
	goto done;
    }
    dw1000_process_events(dw);        /* the pass for the line seen */
    if (!evt.tx_done || !receiver_is_up(dw))
	why = REASON("tx_done %d, PMSC %u after send A's completion pass"
		     " (state %u, rx_want %u): the start recorded over send A"
		     " was never made", (int)evt.tx_done, sys_state_pmsc(dw),
		     (unsigned)dw->state, (unsigned)dw->rx_want);

done:
    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_recorded_start_refused_over_completion(dw1000_t *dw, struct fx *f)
{
    return frozen(recorded_start_refused_over_completion_frozen, dw, f);
}

/* rx_keep_on: the host idles the transceiver itself, then makes a send
 * the driver refuses (a payload past the frame ceiling). The host's
 * idle does not end the policy, the refusal puts nothing on the air and
 * no pass follows, so the receiver must be up when the send returns.
 */
static const char *
keep_on_refused_after_host_idle_frozen(dw1000_t *dw, struct fx *f)
{
    static uint8_t big[200];
    const char *why = NULL;
    int         rc;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    dw1000_txrx_idle(dw);
    if ((sys_state_pmsc(dw) != 1) || (dw->rx_want != DW1000_RX_WANT_KEEP)) {
	why = REASON("PMSC reads %u and rx_want %u after the host's idle,"
		     " not IDLE with the policy standing: the case under"
		     " test never arose", sys_state_pmsc(dw),
		     (unsigned)dw->rx_want);
	goto done;
    }
    memset(big, 0x5a, sizeof(big));
    rc = dw1000_tx_send(dw, big, sizeof(big), DW1000_TX_IMMEDIATE);
    if (rc != DW1000_TX_ERR_FRAME_SIZE) {
	why = REASON("the send answered %d, not DW1000_TX_ERR_FRAME_SIZE"
		     " (%d): the case under test never arose", rc,
		     DW1000_TX_ERR_FRAME_SIZE);
	goto done;
    }
    if (!receiver_is_up(dw))
	why = REASON("PMSC reads %u after the send refused behind the"
		     " host's own idle: the receiver kept on is down, and"
		     " nothing restarts it", sys_state_pmsc(dw));

done:
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_keep_on_refused_after_host_idle(dw1000_t *dw, struct fx *f)
{
    return frozen(keep_on_refused_after_host_idle_frozen, dw, f);
}

/* rx_keep_on: the host drives the transmitter by hand. It idles the
 * transceiver, writes a frame, and starts a delayed send with
 * dw1000_tx_start() for a time 5 ms behind the clock. The chip finds it
 * too late and the driver cancels it: nothing is on the air and no pass
 * follows, so the receiver must be up when dw1000_tx_start() returns.
 */
static const char *
keep_on_raw_start_too_late_frozen(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    uint64_t    dx;
    int         rc;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    dw1000_txrx_idle(dw);
    if ((sys_state_pmsc(dw) != 1) || (dw->rx_want != DW1000_RX_WANT_KEEP)) {
	why = REASON("PMSC reads %u and rx_want %u after the host's idle,"
		     " not IDLE with the policy standing: the case under"
		     " test never arose", sys_state_pmsc(dw),
		     (unsigned)dw->rx_want);
	goto done;
    }

    dx = (dw1000_get_system_time(dw) - MSEC(5)) &
	 ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);
    rc = dw1000_tx_start(dw, DW1000_TX_DELAYED_START);
    if (rc != DW1000_TX_ERR_TOO_LATE) {
	why = REASON("dw1000_tx_start answered %d for a time gone by, not"
		     " DW1000_TX_ERR_TOO_LATE (%d): the case under test"
		     " never arose", rc, DW1000_TX_ERR_TOO_LATE);
	goto done;
    }
    if (!receiver_is_up(dw))
	why = REASON("PMSC reads %u after dw1000_tx_start() found the send"
		     " too late: the receiver kept on is down, and nothing"
		     " restarts it", sys_state_pmsc(dw));

done:
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_keep_on_raw_start_too_late(dw1000_t *dw, struct fx *f)
{
    return frozen(keep_on_raw_start_too_late_frozen, dw, f);
}

/* The single buffered twin of the step above: a good frame beside a
 * response-expected send's own completion must not cost the send its
 * TX_W4R. Single buffered, the good-frame branch takes the transceiver
 * to IDLE once the transmitter is off the air, and it used to do so over
 * TX_W4R, leaving _dw1000_state_tx_done() nothing to turn into RX_W4R:
 * the state read IDLE with the chip's own WAIT4RESP receiver up, and the
 * send that followed went into it and was dropped.
 *
 * On the frozen clock nothing here is timed: the frames and the
 * completions are datagrams, waited for by their effect on the chip.
 */
static const char *
state_beside_completion_single_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t    status;
    unsigned    tx_before, tx_after;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    sim_cfgp->rx_keep_on = 0;

    /* A frame for the receiver to hold, sent now and looped back below. */
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame to hold was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the frame to hold did not complete";
	goto done;
    }

    fx_lock(f)->deliver = true;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the held frame";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("RXFCG not in the status (0x%08" PRIx32 ")", status);
	goto done;
    }

    /* The response-expected send, beside that standing frame. */
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send beside the held frame was refused";
	goto done;
    }
    if (!dw1000_tx_is_status_done(dw)) {
	why = "the response-expected send did not complete";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if ((status & (DW1000_FLG_SYS_STATUS_RXFCG | DW1000_FLG_SYS_STATUS_TXFRS))
	!= (DW1000_FLG_SYS_STATUS_RXFCG | DW1000_FLG_SYS_STATUS_TXFRS)) {
	why = REASON("the status word does not carry both RXFCG and TXFRS"
		      " (0x%08" PRIx32 "): the case under test never arose",
		      status);
	goto done;
    }

    dw1000_process_events(dw);
    if (!evt.rx_ok || !evt.tx_done) {
	why = REASON("rx_ok=%d tx_done=%d after the pass beside the"
		      " completion", (int)evt.rx_ok, (int)evt.tx_done);
	goto done;
    }

    /* The chip put its own WAIT4RESP receiver up at the end of the
     * frame, and the state has to say so: RX_W4R, or RX if the frame
     * beside the completion stood for the response. Never IDLE. */
    if ((dw->state != DW1000_STATE_RX_W4R) &&
	(dw->state != DW1000_STATE_RX)) {
	why = REASON("dw->state is %u, neither DW1000_STATE_RX_W4R (%d) nor"
		      " DW1000_STATE_RX (%d): the WAIT4RESP send lost its"
		      " state to the good frame beside its completion",
		      dw->state, DW1000_STATE_RX_W4R, DW1000_STATE_RX);
	goto done;
    }
    if (sys_state_pmsc(dw) != 5) {
	why = REASON("PMSC reads %u, not 5 (RX): the chip's own WAIT4RESP"
		      " receiver is not up", sys_state_pmsc(dw));
	goto done;
    }

    /* And the send that follows is taken to IDLE first, so it reaches
     * the medium instead of being dropped into a listening receiver. */
    tx_before = fx_counts(f).tx;

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send after the WAIT4RESP one was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "no completion for the send after the WAIT4RESP one: its start"
	      " went into a listening receiver";
	goto done;
    }
    tx_after = fx_counts(f).tx;
    if (tx_after == tx_before)
	why = "the send after the WAIT4RESP one never reached the medium";

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_state_beside_completion_single(dw1000_t *dw, struct fx *f)
{
    return frozen(state_beside_completion_single_frozen, dw, f);
}

/* rx_keep_on, single buffered, a frame reported beside the completion of
 * a response-expected send: rx_ok runs with the chip idle and the frame
 * in its one buffer, while the state still says RX_W4R. A send refused
 * from that rx_ok must not start the receiver over the buffer the host
 * is reading; the end of the pass does.
 */
static const char *
keep_on_refused_beside_completion_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t    status;
    unsigned    pmsc;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    sim_cfgp->rx_keep_on = 0;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    /* A frame for the receiver to hold, sent now and looped back. */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame to hold was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the frame to hold did not complete";
	goto done;
    }
    fx_lock(f)->deliver = true;
    fx_unlock(f);
    sim_cfgp->rx_keep_on = 1;
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the held frame";
	goto done;
    }

    /* The response-expected send, beside that standing frame. */
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    if (!dw1000_tx_is_status_done(dw)) {
	why = "the response-expected send did not complete";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if ((status & (DW1000_FLG_SYS_STATUS_RXFCG | DW1000_FLG_SYS_STATUS_TXFRS))
	!= (DW1000_FLG_SYS_STATUS_RXFCG | DW1000_FLG_SYS_STATUS_TXFRS)) {
	why = REASON("the status word does not carry both RXFCG and TXFRS"
		      " (0x%08" PRIx32 "): the case under test never arose",
		      status);
	goto done;
    }

    refused_in_cb_rc   = -1000;
    refused_in_cb_pmsc = 0;
    sim_cfgp->cb.rx_ok = cb_rx_ok_send_refused;
    dw1000_process_events(dw);
    sim_cfgp->cb.rx_ok = cb_rx_ok;

    if (!evt.rx_ok || (refused_in_cb_rc == -1000)) {
	why = "rx_ok never ran, or made no send";
	goto done;
    }
    if (refused_in_cb_rc == 0) {
	why = "the 200 octet send from rx_ok was accepted";
	goto done;
    }
    if (((refused_in_cb_pmsc == 5) || (refused_in_cb_pmsc == 3)) &&
	(refused_in_cb_pmsc_before != refused_in_cb_pmsc)) {
	why = REASON("PMSC read %u after the refused send inside rx_ok, %u"
		     " before it: the receiver was started over the buffer"
		     " being read", refused_in_cb_pmsc,
		     refused_in_cb_pmsc_before);
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if ((pmsc != 5) && (pmsc != 3))
	why = REASON("PMSC reads %u after the pass (state %u, rx_want %u):"
		     " the receiver kept on is down", pmsc, dw->state,
		     dw->rx_want);

done:
    sim_cfgp->cb.rx_ok   = cb_rx_ok;
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_keep_on_refused_beside_completion(dw1000_t *dw, struct fx *f)
{
    return frozen(keep_on_refused_beside_completion_frozen, dw, f);
}

/* The delayed-receive fallback keeps the state: a receive turn-on time
 * already gone by, without DW1000_RX_IDLE_ON_DELAY_ERROR, falls back to
 * an immediate start (dw1000_rx_start() returning 1); dw->state must
 * say so too. On the old driver it read IDLE with the receiver
 * actually up.
 */
static const char *
step_delayed_rx_fallback_keeps_state(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    uint64_t    dx;
    int         rc;

    sim_cfgp->rx_keep_on = 0;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);

    dx = (dw1000_get_system_time(dw) - MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    dw1000_txrx_set_time(dw, dx);

    rc = dw1000_rx_start(dw, DW1000_RX_DELAYED_START);
    if (rc != 1) {
	why = REASON("a late delayed receive without"
		      " DW1000_RX_IDLE_ON_DELAY_ERROR answered %d, not 1",
		      rc);
	goto done;
    }
    if (dw->state != DW1000_STATE_RX) {
	why = REASON("dw->state is %u, not DW1000_STATE_RX (%d)", dw->state,
		      DW1000_STATE_RX);
	goto done;
    }
    if (sys_state_pmsc(dw) != 5)
	why = REASON("PMSC reads %u, not 5 (RX)", sys_state_pmsc(dw));

done:
    dw1000_txrx_off(dw);
    return why;
}

/* A refused delayed start is not wanted: rx_keep_on, and a delayed
 * receive programmed in the past, refused with DW1000_RX_ERR_TOO_LATE
 * under DW1000_RX_IDLE_ON_DELAY_ERROR. On the old driver PMSC read 5
 * (RX) after the next pass, dw->rx_want having been set by the
 * refused call.
 */
static const char *
step_refused_delayed_start_not_wanted(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    uint64_t    dx;
    int         rc;

    sim_cfgp->rx_keep_on = 1;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);

    dx = (dw1000_get_system_time(dw) - MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    dw1000_txrx_set_time(dw, dx);

    rc = dw1000_rx_start(dw, DW1000_RX_DELAYED_START |
			      DW1000_RX_IDLE_ON_DELAY_ERROR);
    if (rc != DW1000_RX_ERR_TOO_LATE) {
	why = REASON("a late delayed receive with"
		      " DW1000_RX_IDLE_ON_DELAY_ERROR answered %d, not"
		      " DW1000_RX_ERR_TOO_LATE (%d)", rc,
		      DW1000_RX_ERR_TOO_LATE);
	goto done;
    }
    if (sys_state_pmsc(dw) != 1) {
	why = REASON("PMSC reads %u right after the refusal, not 1 (IDLE)",
		      sys_state_pmsc(dw));
	goto done;
    }

    dw1000_process_events(dw);
    if (sys_state_pmsc(dw) != 1) {
	why = REASON("PMSC reads %u after a pass with nothing pending, not"
		      " 1 (IDLE): the refused start was still wanted",
		      sys_state_pmsc(dw));
	goto done;
    }
    if (dw->rx_want != DW1000_RX_WANT_NONE)
	why = "dw->rx_want is set after a start refused with"
	      " DW1000_RX_ERR_TOO_LATE";

done:
    dw1000_txrx_off(dw);
    sim_cfgp->rx_keep_on = 0;
    return why;
}

/* dw1000_txrx_stop(dw, 0) stops the rx_keep_on policy along with the
 * receiver: a start it made must not come back at the next pass. On
 * the old driver PMSC read 5 (RX) there, dw->rx_want having survived
 * the stop.
 */
static const char *
step_stop_no_flags_stops_policy(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;

    sim_cfgp->rx_keep_on = 1;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    dw1000_txrx_stop(dw, 0);
    dw1000_process_events(dw);

    if (sys_state_pmsc(dw) != 1) {
	why = REASON("PMSC reads %u after dw1000_txrx_stop(dw, 0), not 1"
		      " (IDLE)", sys_state_pmsc(dw));
	goto done;
    }
    if (dw->rx_want != DW1000_RX_WANT_NONE)
	why = "dw->rx_want is set after dw1000_txrx_stop(dw, 0)";

done:
    sim_cfgp->rx_keep_on = 0;
    return why;
}

/* A raw start into a listening receiver is dropped and found out: the
 * model's rule (a TXSTRT written while the receiver is up is dropped
 * silently) is never reached through dw1000_tx_send(), which idles
 * first, so it is exercised here through the raw path
 * (dw1000_tx_write_frame_data() / dw1000_tx_fctrl() / dw1000_tx_start())
 * with no idle in between.
 *
 * On the frozen clocks the start is looked at 3 ms after it was made and
 * again 3 ms after that, to the tick: suspected, then found out.
 */
static const char *
raw_start_into_listening_frozen(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    int         rc;

    sim_cfgp->rx_keep_on = 0;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (sys_state_pmsc(dw) != 5) {
	why = "the receiver is not listening before the raw start";
	goto done;
    }

    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    rc = dw1000_tx_start(dw, DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("the raw start into a listening receiver answered %d,"
		      " not 0", rc);
	goto done;
    }
    if (sys_state_pmsc(dw) != 5) {
	why = REASON("PMSC reads %u right after the raw start, not 5 (RX):"
		      " the chip did not drop it", sys_state_pmsc(dw));
	goto done;
    }
    if (dw->state != DW1000_STATE_TX) {
	why = REASON("dw->state is %u, not DW1000_STATE_TX (%d): the"
		      " driver does not believe it sent", dw->state,
		      DW1000_STATE_TX);
	goto done;
    }

    sightings_advance(f, 3000);
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0 || evt.tx_dropped) {
	why = REASON("the first rx_start over the suspected raw start"
		      " answered %d (dropped: %d): a first sighting records"
		      " the start and drops nothing", rc,
		      (int)evt.tx_dropped);
	goto done;
    }

    sightings_advance(f, 3000);
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("the second rx_start past the raw start's bound"
		      " answered %d, not 0", rc);
	goto done;
    }
    if (!evt.tx_dropped) {
	why = "the tx_dropped callback was not called for the raw start"
	      " into the listening receiver";
	goto done;
    }
    if (dw->state != DW1000_STATE_RX)
	why = REASON("dw->state is %u, not DW1000_STATE_RX (%d) after the"
		      " raw start was found dropped", dw->state,
		      DW1000_STATE_RX);

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_raw_start_into_listening_dropped(dw1000_t *dw, struct fx *f)
{
    return frozen_sighted(raw_start_into_listening_frozen, dw, f);
}

/* A raw start whose TXBOFFS + TFLEN runs past the 1024 octets of
 * TX_BUFFER: the model does not read past the buffer to build a frame,
 * it drops the start, and nothing reaches the medium: on the frozen
 * clock, once the model has settled.
 */
static const char *
raw_start_past_tx_buffer_frozen(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    unsigned    before;

    fx_lock(f)->deliver = false;
    fx_unlock(f);
    before = fx_counts(f).tx;

    evt_reset();
    dw1000_txrx_off(dw);
    if (dw1000_tx_fctrl(dw, FRAME_LEN, 1010, DW1000_TX_IMMEDIATE) != 0) {
	why = "the driver refused a TXBOFFS the field can hold";
	goto done;
    }
    (void)dw1000_tx_start(dw, DW1000_TX_IMMEDIATE);
    settle(f);

    if (fx_counts(f).tx != before)
	why = REASON("%u frame(s) reached the medium from a send running"
		     " past TX_BUFFER", fx_counts(f).tx - before);

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_raw_start_past_tx_buffer_dropped(dw1000_t *dw, struct fx *f)
{
    return frozen(raw_start_past_tx_buffer_frozen, dw, f);
}

#if !DW1000_WITH_PROPRIETARY_LONG_FRAME
/* A raw start whose TFLEN is above DW1000_FRAME_MAXSIZE yet within
 * TX_BUFFER: the frame does not fit the wire packet's, so the model
 * drops the start: nothing reaches the medium, the chip stays IDLE with
 * no transmit flag, and no completion comes. dw1000_tx_fctrl() refuses
 * the length, so TX_FCTRL is written directly.
 */
static const char *
raw_start_over_frame_maxsize_frozen(dw1000_t *dw, struct fx *f)
{
    const size_t   len      = DW1000_FRAME_MAXSIZE + 73;
    const uint32_t tx_flags = DW1000_FLG_SYS_STATUS_TXFRB |
			      DW1000_FLG_SYS_STATUS_TXPRS |
			      DW1000_FLG_SYS_STATUS_TXPHS |
			      DW1000_FLG_SYS_STATUS_TXFRS;
    const char    *why      = NULL;
    unsigned       before;
    uint32_t       tx_fctrl;

    fx_lock(f)->deliver = false;
    fx_unlock(f);
    before = fx_counts(f).tx;

    evt_reset();
    dw1000_txrx_off(dw);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			tx_flags);
    if (dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE) != 0) {
	why = "the driver refused a frame length it can carry";
	goto done;
    }
    tx_fctrl  = _dw1000_reg_read32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE);
    tx_fctrl &= ~(uint32_t)DW1000_MSK_TX_FCTRL_TFLE_TFLEN;
    tx_fctrl |= (uint32_t)len << DW1000_SFT_TX_FCTRL_TFLE_TFLEN;
    _dw1000_reg_write32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE, tx_fctrl);
    (void)dw1000_tx_start(dw, DW1000_TX_IMMEDIATE);
    settle(f);

    if (fx_counts(f).tx != before) {
	why = REASON("%u frame(s) reached the medium from a send of %zu"
		     " octets, above DW1000_FRAME_MAXSIZE",
		     fx_counts(f).tx - before, len);
	goto done;
    }
    if ((why = flags_are(dw, 0, 1, "after the dropped start")) != NULL)
	goto done;
    advance(f, DW1000_USEC_TO_CLOCK(2000));
    if (line_state(NULL) || evt.tx_done)
	why = REASON("a completion came for the dropped start (line %d,"
		     " tx_done %d)", (int)line_state(NULL), (int)evt.tx_done);

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_raw_start_over_frame_maxsize_dropped(dw1000_t *dw, struct fx *f)
{
    return frozen(raw_start_over_frame_maxsize_frozen, dw, f);
}
#endif

/* CALSTART starts a pulse generator measurement and the chip clears it
 * when the measurement is done, which _dw1000_pg_measure() relies on:
 * it reads back clear after the start, TMEAS and DIR_CONV as written.
 */
static const char *
step_pg_calstart_self_clears(dw1000_t *dw, struct fx *f)
{
    const uint8_t ctrl = DW1000_FLG_TC_PG_CTRL_DIR_CONV |
			 DW1000_MSK_TC_PG_CTRL_TMEAS;
    uint8_t       got;

    (void)f;
    _dw1000_reg_write8(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_PG_CTRL, ctrl);
    _dw1000_reg_write8(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_PG_CTRL,
		       ctrl | DW1000_FLG_TC_PG_CTRL_CALSTART);
    got = _dw1000_reg_read8(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_PG_CTRL);
    _dw1000_reg_write8(dw, DW1000_REG_TX_CAL, DW1000_OFF_TC_PG_CTRL, 0);

    if (got != ctrl)
	return REASON("TC_PG_CTRL reads 0x%02x after the start, want 0x%02x"
		      " (CALSTART self-cleared)", got, ctrl);
    return NULL;
}

/* A host read that starts inside one access segment of a register and
 * runs on into the next, EXT_SYNC (EC_CTRL read-write, then EC_RXTC and
 * EC_GOLP read-only): the two EC_CTRL octets it covers, then EC_RXTC
 * (still zero), and nothing past the six octets asked for.
 */
static const char *
step_reg_read_crosses_segment(dw1000_t *dw, struct fx *f)
{
    static const uint8_t ctrl[4] = { 0xA1, 0xB2, 0xC3, 0xD4 };
    static const uint8_t want[6] = { 0xC3, 0xD4, 0, 0, 0, 0 };
    uint8_t              buf[10];
    uint8_t              guard[4];

    (void)f;
    memset(buf, 0xEE, sizeof buf);
    memset(guard, 0xEE, sizeof guard);
    _dw1000_reg_write(dw, DW1000_REG_EXT_SYNC, DW1000_OFF_EC_CTRL,
		      (uint8_t *)(uintptr_t)ctrl, sizeof ctrl);
    _dw1000_reg_read(dw, DW1000_REG_EXT_SYNC, 2, buf, sizeof want);
    _dw1000_reg_write(dw, DW1000_REG_EXT_SYNC, DW1000_OFF_EC_CTRL,
		      (uint8_t[4]){ 0 }, 4);

    if (memcmp(buf, want, sizeof want) != 0)
	return REASON("a read of EXT_SYNC at 2 for 6 gives %02x %02x %02x"
		      " %02x %02x %02x", buf[0], buf[1], buf[2], buf[3],
		      buf[4], buf[5]);
    if (memcmp(buf + sizeof want, guard, sizeof guard) != 0)
	return REASON("a read of EXT_SYNC at 2 for 6 wrote past the six"
		      " octets");
    return NULL;
}

/* An extended send the driver refuses on its tx_mode alone: answered
 * with want, the caller's frame left as it was, and nothing handed to
 * the chip to send. NULL when all three hold.
 */
static const char *
embed_refused(dw1000_t *dw, struct fx *f, int mode, int want,
	      const char *what)
{
    uint8_t  frame[PAYLOAD_LEN], untouched[PAYLOAD_LEN];
    unsigned before, after;
    int      rc;

    memcpy(frame,     payload, PAYLOAD_LEN);
    memcpy(untouched, payload, PAYLOAD_LEN);

    fx_lock(f)->deliver = false;
    fx_unlock(f);
    before = fx_counts(f).tx;

    evt_reset();
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode,
				 (size_t)4, (uint32_t)MSEC(5));
    if (rc != want) {
	/* An accepted send is let complete, so the next step starts
	 * with the transmitter free: it goes out at its 5 ms lead,
	 * rounded up to DX_TIME's 512 ticks.
	 */
	if (rc == 0) {
	    advance(f, MSEC(5) + 512);
	    (void)sim_wait_irq(dw, f);
	}
	return REASON("%s answered %d, not %d", what, rc, want);
    }
    if (memcmp(frame, untouched, PAYLOAD_LEN) != 0)
	return REASON("%s was refused but wrote into the caller's frame",
		      what);

    /* A start issued under the refusal has not gone out yet, its time
     * being ahead, so the count below cannot see it: the driver's own
     * record of a send in flight can. It is cancelled before the step
     * reports, so the next step starts with the transmitter free.
     */
    if (dw1000_tx_is_pending(dw)) {
	dw1000_txrx_off(dw);
	dw1000_process_events(dw);
	return REASON("%s was refused but left a send pending", what);
    }

    after = fx_counts(f).tx;
    if (after != before)
	return REASON("%s was refused but %u frame(s) went out", what,
		      after - before);
    return NULL;
}

/* Embedding over DW1000_TX_NO_AUTO_CRC is refused.
 *
 * With NO_AUTO_CRC the caller supplies the FCS, computed over the frame
 * it wrote; the embedded timestamp then rewrites bytes that FCS covers,
 * and the frame goes out with an FCS no receiver accepts.
 */
static const char *
step_embed_no_auto_crc_refused(dw1000_t *dw, struct fx *f)
{
    const int mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP               |
		     DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT         |
		     DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
		     DW1000_TX_DELAYED_DELAY | DW1000_TX_NO_AUTO_CRC;

    return embed_refused(dw, f, mode, DW1000_TX_ERR_MODE,
			 "an embedded timestamp with NO_AUTO_CRC");
}

/* An embedded send with no byte order is refused, not asserted.
 *
 * The mode comes from the caller, so it is validated with a return:
 * on a port where DW1000_ASSERT is assert() an assertion on it aborts
 * the host instead of answering DW1000_TX_ERR_MODE.
 */
static const char *
step_embed_no_byte_order_refused(dw1000_t *dw, struct fx *f)
{
    const int mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP       |
		     DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT |
		     DW1000_TX_DELAYED_DELAY;

    return embed_refused(dw, f, mode, DW1000_TX_ERR_MODE,
			 "an embedded timestamp with no byte order");
}

/* A frame the chip cannot carry is refused, not truncated.
 *
 * Underneath the send functions the length comes from the caller's own
 * payload, and the automatic CRC is added to it before the ceiling
 * applies: a payload one byte past the limit less the CRC is a frame
 * one byte over the limit, and the send answers DW1000_TX_ERR_FRAME_SIZE with
 * nothing transmitted. dw1000_tx_fctrl() refuses such a length on its
 * own (step_tx_fctrl_refuses_too_long); the send checks the payload
 * before the CRC is added as well, so that an add that wraps cannot
 * hand it a short frame.
 */
static const char *
step_tx_frame_too_long(dw1000_t *dw, struct fx *f)
{
    const size_t max = dw1000_tx_get_frame_maxsize(dw);
    uint8_t      big[DW1000_FRAME_MAXSIZE];
    unsigned     before, after;

    memset(big, 0x5A, sizeof(big));

    fx_lock(f)->deliver = false;
    fx_unlock(f);
    before = fx_counts(f).tx;

    /* One byte of payload too many: with the CRC it is one over the
     * ceiling. This is the case that used to go out truncated.
     */
    int rc = dw1000_tx_send(dw, big, max - DW1000_CRC_LENGTH + 1,
			    DW1000_TX_IMMEDIATE);
    if (rc != DW1000_TX_ERR_FRAME_SIZE)
	return REASON("a %zu byte payload, one over the %zu byte ceiling"
		      " once the CRC is added, answered %d and not"
		      " DW1000_TX_ERR_FRAME_SIZE (%d)",
		      max - DW1000_CRC_LENGTH + 1, max, rc,
		      DW1000_TX_ERR_FRAME_SIZE);

    /* And refused means nothing was sent. */
    after = fx_counts(f).tx;
    if (after != before)
	return "the refused frame went out anyway";

    /* Exactly the ceiling, CRC included, is still accepted: the check
     * must not cost a byte of the usable frame.
     */
    evt_reset();
    if (dw1000_tx_send(dw, big, max - DW1000_CRC_LENGTH,
		       DW1000_TX_IMMEDIATE) != 0)
	return REASON("a %zu byte payload, exactly the ceiling once the"
		      " CRC is added, was refused",
		      max - DW1000_CRC_LENGTH);
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	return "the largest legal frame did not complete";

    /* Without the automatic CRC the whole frame is the caller's, so the
     * same payload that was refused above is legal here.
     */
    evt_reset();
    if (dw1000_tx_send(dw, big, max,
		       DW1000_TX_IMMEDIATE | DW1000_TX_NO_AUTO_CRC) != 0)
	return REASON("a %zu byte payload with DW1000_TX_NO_AUTO_CRC was"
		      " refused, though nothing is added to it", max);
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	return "the largest legal uncrc'd frame did not complete";

    /* Leave a frame the medium can replay. The medium holds the last one
     * transmitted, and step_rx_frame_beats_timeout() turns delivery on
     * to get it back; the DW1000_TX_NO_AUTO_CRC frame just sent carries
     * filler where its FCS should be, so the model would reject it on
     * receive and that step would wait for a frame that never comes.
     * Send the ordinary payload last, as the other transmit steps
     * happen to leave behind.
     */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "the closing frame was refused";
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	return "the closing frame did not complete";

    return NULL;
}

/* Payload lengths that wrap a size_t: one whose CRC would bring it to 0,
 * and two segments whose sum is a short frame. Both are refused, and
 * nothing reaches the medium. With double buffering the first may be
 * refused for Errata RX-1 instead, a frame standing unread: either is a
 * refusal. On the frozen clock nothing has reached the medium once the
 * model has settled. */
static const char *
tx_frame_length_wraps_frozen(dw1000_t *dw, struct fx *f)
{
    static uint8_t big[1024];   /* what the chip's buffer write reads */
    struct iovec   iov[2]  = {
	{ .iov_base = big, .iov_len = 200 },
	{ .iov_base = big, .iov_len = SIZE_MAX - 150 },
    };
    unsigned       before, after;
    int            rc;

    fx_lock(f)->deliver = false;
    fx_unlock(f);
    before = fx_counts(f).tx;

    rc = dw1000_tx_send(dw, big, SIZE_MAX - 1, DW1000_TX_IMMEDIATE);
    if ((rc != DW1000_TX_ERR_FRAME_SIZE) && (rc != DW1000_TX_ERR_BUFFER_HELD))
	return REASON("a SIZE_MAX - 1 byte payload answered %d, not"
		      " DW1000_TX_ERR_FRAME_SIZE", rc);
    rc = dw1000_tx_sendv(dw, iov, 2, DW1000_TX_IMMEDIATE);
    if (rc != DW1000_TX_ERR_FRAME_SIZE)
	return REASON("segments of 200 and SIZE_MAX - 150 bytes answered"
		      " %d, not DW1000_TX_ERR_FRAME_SIZE", rc);

    settle(f);
    after = fx_counts(f).tx;
    if (after != before)
	return REASON("%u refused frame(s) went out anyway", after - before);
    return NULL;
}

static const char *
step_tx_frame_length_wraps(dw1000_t *dw, struct fx *f)
{
    return frozen(tx_frame_length_wraps_frozen, dw, f);
}

/* The driver's macros at the edges of their arguments: a field set over
 * one already there, a 32-bit time rounded up past 2^32, and spans, in
 * microseconds and in milliseconds, whose product with the clock passes
 * 2^64. */
static const char *
step_macro_edges(void)
{
    uint32_t       v = UINT32_MAX;
    const uint32_t t = 0xffffff01u;

    DW1000_SET_VAL(v, RX_FINFO_RXFLE_RXFLEN, 5u);
    if ((DW1000_GET_VAL(v, RX_FINFO_RXFLE_RXFLEN) != 5u) ||
	((v | DW1000_MSK_RX_FINFO_RXFLE_RXFLEN) != UINT32_MAX))
	return REASON("a field of all ones set to 5 reads %#" PRIx32, v);
    if (DW1000_CLOCK_ROUNDUP(t) != UINT64_C(0x100000000))
	return REASON("0xffffff01 rounds up to %#" PRIx64 ", not 0x100000000",
		      (uint64_t)DW1000_CLOCK_ROUNDUP(t));
    if ((DW1000_USEC_TO_CLOCK(UINT64_C(300000000)) !=
	 UINT64_C(19169280000000)) ||
	(DW1000_USEC_TO_CLOCK(UINT64_C(300000001)) !=
	 UINT64_C(19169280063898)) ||
	(DW1000_USEC_TO_CLOCK(1) != 63898u))
	return REASON("300 s, 300 s and 1 us, and 1 us are %" PRIu64 ", %"
		      PRIu64 " and %" PRIu64 " ticks, not 19169280000000,"
		      " 19169280063898 and 63898",
		      (uint64_t)DW1000_USEC_TO_CLOCK(UINT64_C(300000000)),
		      (uint64_t)DW1000_USEC_TO_CLOCK(UINT64_C(300000001)),
		      (uint64_t)DW1000_USEC_TO_CLOCK(1));
    if ((DW1000_MSEC_TO_CLOCK(UINT64_C(300000000)) !=
	 UINT64_C(19169280000000000)) ||
	(DW1000_MSEC_TO_CLOCK(UINT64_C(300000001)) !=
	 UINT64_C(19169280063897600)) ||
	(DW1000_MSEC_TO_CLOCK(1) != 63897600u))
	return REASON("3e8 ms, 3e8 ms and 1 ms, and 1 ms are %" PRIu64 ", %"
		      PRIu64 " and %" PRIu64 " ticks, not 19169280000000000,"
		      " 19169280063897600 and 63897600",
		      (uint64_t)DW1000_MSEC_TO_CLOCK(UINT64_C(300000000)),
		      (uint64_t)DW1000_MSEC_TO_CLOCK(UINT64_C(300000001)),
		      (uint64_t)DW1000_MSEC_TO_CLOCK(1));
    return NULL;
}

/* The embedded transmit timestamp, and the frame it has to fit in.
 *
 * DW1000_TX_DELAYED_EMBED_TIMESTAMP writes the programmed send time into
 * the frame at the caller's offset, into the chip's transmit buffer and
 * into the caller's own copy alike, so that the host knows when the
 * frame leaves without waiting for the completion. Two halves are
 * asserted here: the value really is the one TX_STAMP reports
 * afterwards, and an offset leaving no room for it is refused instead of
 * written past the end of the frame.
 *
 * The refusal is the half that was missing.
 * dw1000_tx_write_frame_data() clamps to the 1024 byte transmit buffer,
 * not to the frame length already in TX_FCTRL, so bytes past the end
 * were written where nothing transmits them; _dw1000_iovec_write()
 * dropped the very same bytes from the caller's copy, so a host checking
 * its copy against TX_STAMP agreed with the truncation; and the send
 * returned 0. A frame went out carrying a partial timestamp and nothing
 * anywhere said so.
 */
static const char *
step_tx_embed_timestamp(dw1000_t *dw, struct fx *f)
{
    const uint32_t lead = MSEC(5);
    const int      mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP             |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT       |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
			  DW1000_TX_DELAYED_DELAY;
    uint8_t   frame[PAYLOAD_LEN], untouched[PAYLOAD_LEN];
    unsigned  before, after;
    uint64_t  embedded = 0, stamp;
    int       rc;

    memcpy(frame,     payload, PAYLOAD_LEN);
    memcpy(untouched, payload, PAYLOAD_LEN);

    fx_lock(f)->deliver = false;
    fx_unlock(f);
    before = fx_counts(f).tx;

    /* Five bytes asked for two bytes from the end: three of them have
     * nowhere to go.
     */
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode,
				 (size_t)(PAYLOAD_LEN - 2), lead);
    if (rc != DW1000_TX_ERR_TIMESTAMP)
	return REASON("a 5 byte timestamp 2 bytes from the end of the"
		      " frame answered %d, not DW1000_TX_ERR_TIMESTAMP (%d)",
		      rc, DW1000_TX_ERR_TIMESTAMP);
    if (memcmp(frame, untouched, PAYLOAD_LEN) != 0)
	return "the refused send wrote into the caller's frame anyway";

    /* And one that starts past the end entirely. */
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode,
				 (size_t)(PAYLOAD_LEN + 4), lead);
    if (rc == 0)
	return "a timestamp offset past the end of the frame was accepted";
    if (memcmp(frame, untouched, PAYLOAD_LEN) != 0)
	return "the refused send wrote into the caller's frame anyway";

    /* Refused means refused: nothing was handed to the chip to send. */
    after = fx_counts(f).tx;
    if (after != before)
	return REASON("%u frame(s) went out for the two refused sends",
		      after - before);

    /* An offset that fits. DW1000_TX_DELAYED_START is deliberately not
     * passed: the extended send sets it itself for an embedded
     * timestamp, since the value embedded is a programmed time.
     */
    evt_reset();
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode,
				 (size_t)4, lead);
    if (rc != 0)
	return REASON("a 5 byte timestamp at offset 4 of a %d byte frame"
		      " was refused (%d)", PAYLOAD_LEN, rc);

    /* Past the RMARKER, the lead and its rounding on. */
    advance(f, (uint64_t)lead + MSEC(1));
    if (!sim_wait_irq(dw, f))
	return "no interrupt for the embedded-timestamp send";
    if (!evt.tx_done)
	return "the tx_done callback was not called";

    /* It landed in its five bytes and nowhere else... */
    if ((memcmp(frame, untouched, 4) != 0) ||
	(memcmp(frame + 9, untouched + 9, PAYLOAD_LEN - 9) != 0))
	return "the embedded timestamp landed outside its five bytes";

    for (int i = 4 ; i >= 0 ; i--)
	embedded = (embedded << 8) | frame[4 + i];

    /* ...and it is the time the frame actually left, antenna delay
     * included, which is what the caller is promised it can rely on
     * without waiting for the completion.
     */
    stamp = dw1000_tx_get_rmarker_time(dw);
    if (embedded != stamp)
	return REASON("the frame carries 0x%010" PRIx64 " but TX_STAMP"
		      " reports 0x%010" PRIx64, embedded, stamp);

    return NULL;
}

/* The lead statistics on samples chosen so that every figure is known:
 * 1..100 out of order, nearest-rank percentiles. Then the edges: one
 * sample, and none, which reports no trial and zeroes.
 */
static const char *
step_tx_lead_stats(dw1000_t *dw, struct fx *f)
{
    uint32_t         samples[256];
    dw1000_tx_lead_t lead;

    (void)dw;
    (void)f;

    /* 1..100, scattered: 37 is coprime with 100, so i * 37 mod 100
     * visits every residue once. */
    for (uint32_t i = 0 ; i < 100 ; i++)
	samples[i] = ((i * 37) % 100) + 1;

    memset(&lead, 0, sizeof(lead));
    lead.airtime = 4242;
    dw1000_tx_lead_stats(samples, 100, &lead);
    if ((lead.trials != 100) || (lead.host_min != 1) ||
	(lead.host_p50 != 50) || (lead.host_p99 != 99) ||
	(lead.host_max != 100))
	return REASON("1..100 gave n %zu min %" PRIu32 " p50 %" PRIu32
		      " p99 %" PRIu32 " max %" PRIu32 ", want 100 1 50 99"
		      " 100", lead.trials, lead.host_min, lead.host_p50,
		      lead.host_p99, lead.host_max);
    if (lead.airtime != 4242)
	return "the summary wrote the airtime, which is not its to write";
    for (size_t i = 1 ; i < 100 ; i++)
	if (samples[i - 1] > samples[i])
	    return REASON("samples not left sorted at index %zu", i);

    /* At 256 the 99th percentile is rank 254, not the maximum. */
    for (uint32_t i = 0 ; i < 256 ; i++)
	samples[i] = 256 - i;
    dw1000_tx_lead_stats(samples, 256, &lead);
    if ((lead.host_p50 != 128) || (lead.host_p99 != 254) ||
	(lead.host_max != 256))
	return REASON("1..256 gave p50 %" PRIu32 " p99 %" PRIu32 " max %"
		      PRIu32 ", want 128 254 256", lead.host_p50,
		      lead.host_p99, lead.host_max);

    samples[0] = 4242;
    dw1000_tx_lead_stats(samples, 1, &lead);
    if ((lead.trials != 1) || (lead.host_min != 4242) ||
	(lead.host_p50 != 4242) || (lead.host_p99 != 4242) ||
	(lead.host_max != 4242))
	return "one sample is not every figure";

    memset(&lead, 0x5a, sizeof(lead));
    dw1000_tx_lead_stats(samples, 0, &lead);
    if ((lead.trials != 0) || (lead.host_min != 0) ||
	(lead.host_p50 != 0) || (lead.host_p99 != 0) ||
	(lead.host_max != 0))
	return "no sample is not no trial and four zeroes";

    return NULL;
}

#if DW1000_WITH_PROFILING
/* The latency histogram against the late counters: one sample per
 * first attempt, the buckets and the overflow adding up to the samples,
 * the extremes in order and each in a bucket that holds a sample; with
 * no sample, min UINT32_MAX and max 0. NULL when all of that holds.
 */
static const char *
latency_agrees(dw1000_t *dw)
{
    dw1000_tx_late_counters_t c;
    dw1000_tx_latency_t       l;
    uint64_t                  sum;

    dw1000_tx_get_late_counters(dw, &c);
    dw1000_tx_get_latency(dw, &l);
    if (l.samples != c.sends)
	return REASON("latency: %" PRIu32 " samples for %" PRIu32 " sends",
		      l.samples, c.sends);
    sum = l.overflow;
    for (size_t i = 0 ; i < DW1000_TX_LATENCY_BUCKETS ; i++)
	sum += l.bucket[i];
    if (sum != l.samples)
	return REASON("latency: buckets and overflow hold %" PRIu64
		      ", %" PRIu32 " samples", sum, l.samples);
    if (l.samples == 0)
	return ((l.min == UINT32_MAX) && (l.max == 0)) ? NULL
	    : REASON("latency: no sample, yet min %" PRIu32 " max %" PRIu32,
		     l.min, l.max);
    if (l.min > l.max)
	return REASON("latency: min %" PRIu32 " above max %" PRIu32,
		      l.min, l.max);
    const uint32_t ends[2] = { l.min, l.max };
    for (size_t k = 0 ; k < 2 ; k++) {
	const uint32_t b = ends[k] >> DW1000_TX_LATENCY_SHIFT;
	if ((b < DW1000_TX_LATENCY_BUCKETS) ? (l.bucket[b] == 0)
					    : (l.overflow == 0))
	    return REASON("latency: %" PRIu32 " ticks falls in an empty"
			  " bucket", ends[k]);
    }

#if DW1000_WITH_PROFILING_TXSTRT
    /* The histogram to the read after the TXSTRT write: one sample for
     * each of the full one's, each no larger than its own. */
    dw1000_tx_latency_t t;

    dw1000_tx_get_latency_to_txstrt(dw, &t);
    if (t.samples != l.samples)
	return REASON("to TXSTRT: %" PRIu32 " samples for %" PRIu32,
		      t.samples, l.samples);
    if ((t.min > l.min) || (t.max > l.max))
	return REASON("to TXSTRT: min %" PRIu32 " max %" PRIu32 " above"
		      " the full sample's %" PRIu32 " %" PRIu32,
		      t.min, t.max, l.min, l.max);
    uint64_t cum_t = 0, cum_l = 0;
    for (size_t i = 0 ; i < DW1000_TX_LATENCY_BUCKETS ; i++) {
	cum_t += t.bucket[i];
	cum_l += l.bucket[i];
	if (cum_t < cum_l)
	    return REASON("to TXSTRT: %" PRIu64 " samples up to bucket %zu,"
			  " the full sample's %" PRIu64, cum_t, i, cum_l);
    }
    if (t.overflow > l.overflow)
	return "to TXSTRT: more samples past the last bucket than the full"
	       " sample's";
#endif
    return NULL;
}
#endif

/* After a measurement refused as too late: a trial held up past its
 * RMARKER may have reached the medium before its TRXOFF, so the run is
 * let settle past it, the transmit flags it may have left are cleared,
 * and *before, the medium's count the trials are judged against, is
 * taken again. */
static void
lead_run_settle(dw1000_t *dw, struct fx *f, unsigned *before)
{
    const uint64_t past = USEC(DW1000_TX_LEAD_TRIAL_GUARD_US + 20000) +
			  dw1000_tx_get_preamble_airtime(dw);

    /* The sim's clock moves only when run on; the live one, in real time. */
    if (fx_sim(f) != NULL)
	advance(f, past);
    else
	usleep((useconds_t)DW1000_CLOCK_TO_USEC(past));
    dw1000_txrx_off(dw);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			DW1000_FLG_SYS_STATUS_TXFRB |
			DW1000_FLG_SYS_STATUS_TXPRS |
			DW1000_FLG_SYS_STATUS_TXPHS |
			DW1000_FLG_SYS_STATUS_TXFRS);
    evt_reset();
    *before = fx_counts(f).tx;
}

/* A trial's SYS_TIME read the bus failed: t1, the read right after the
 * send returns, as all zeros (the port's failed read), all ones, or with
 * one low bit set in its first octet, and t2, the read after the
 * TRXOFF, as all ones or with that one low bit set. A low bit set
 * cannot be a counter value (UM 7.2.8: the nine low-order bits read 0),
 * and a zero t1 lies outside the dating read and t2. A t1 with the low
 * bit set is also refused by the order check, t2 reading the same unit
 * of 512 ticks on the sim's clock; t2 with it is refused by the low-bit
 * check alone. The measurement answers
 * DW1000_TX_ERR_SPI rather than take the read for a sample, an all-ones
 * t2 included, which the late test would otherwise call late. A t1 is
 * damaged from the first read made with the transmitter waiting (after
 * TXSTRT): the next SYS_TIME read is t1. A t2 from the gap after the
 * TRXOFF write: the next read is t2. Either is disarmed once read.
 */
static struct {
    struct fx *f;
    uint8_t    fill;
    uint32_t   octets;          /* the octets damaged; 0: every one     */
    bool       t2;              /* damage t2, not t1                    */
    bool       waited;          /* the transmitter was seen waiting     */
    bool       armed;
    bool       done;
} lead_rd;

static void
lead_rd_arm(void)
{
    const struct dw1000_emulation_spi_fault fault = {
	.reg    = DW1000_REG_SYS_TIME,
	.set    = lead_rd.fill,
	.clear  = (uint8_t)~lead_rd.fill,
	.octets = lead_rd.octets,
	.every  = 1000,
    };
    dw1000_emulation_spi_fault(fx_emulation(lead_rd.f), &fault);
    lead_rd.armed = true;
}

static void
lead_rd_read_hook(void *arg, uint8_t reg)
{
    (void)arg;
    struct dw1000_emulation *e = fx_emulation(lead_rd.f);
    if (lead_rd.done)
	return;
    if (lead_rd.armed) {
	if (reg == DW1000_REG_SYS_TIME) {
	    dw1000_emulation_spi_fault(e, NULL);
	    lead_rd.done = true;
	}
	return;
    }
    if (!lead_rd.t2 && E_IS_STATE(&e->core, TX_WAIT))
	lead_rd_arm();
}

static void
lead_rd_gap_hook(void *arg, bool frame)
{
    (void)arg; (void)frame;
    struct dw1000_emulation *e = fx_emulation(lead_rd.f);
    if (!lead_rd.t2 || lead_rd.armed || lead_rd.done)
	return;
    if (E_IS_STATE(&e->core, TX_WAIT))
	lead_rd.waited = true;
    else if (lead_rd.waited && E_IS_STATE(&e->core, IDLE))
	lead_rd_arm();
}

static const char *
step_tx_lead_measure_failed_read(dw1000_t *dw, struct fx *f)
{
    static const struct {
	uint8_t fill; uint32_t octets; bool t2;
    } cases[5] = {
	{ 0x00, 0, false }, { 0xff, 0, false }, { 0xff, 0, true },
	{ 0x01, 0x01, false }, { 0x01, 0x01, true },
    };
    const int        mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT |
			    DW1000_TX_DELAYED_EMBED_TIMESTAMP_BIG_ENDIAN;
    struct dw1000_emulation *e = fx_emulation(f);
    uint32_t         samples[4];
    dw1000_tx_lead_t lead;
    unsigned         before;
    const char      *why = NULL;

    for (unsigned i = 0; (why == NULL) && (i < 5); i++) {
	const char *which = cases[i].t2 ? "t2" : "t1";
	memset(&lead_rd, 0, sizeof(lead_rd));
	lead_rd.f      = f;
	lead_rd.fill   = cases[i].fill;
	lead_rd.octets = cases[i].octets;
	lead_rd.t2     = cases[i].t2;
	dw1000_emulation_read_hook(e, lead_rd_read_hook, NULL);
	dw1000_emulation_gap_hook(e, lead_rd_gap_hook, NULL);
	int rc = dw1000_tx_measure_lead(dw, samples, 4, mode, &lead);
	dw1000_emulation_read_hook(e, NULL, NULL);
	dw1000_emulation_gap_hook(e, NULL, NULL);
	dw1000_emulation_spi_fault(e, NULL);
	lead_run_settle(dw, f, &before);
	printf("    %s read as 0x%02x octets (mask 0x%02" PRIx32 "): rc %d\n",
	       which, cases[i].fill, cases[i].octets, rc);
	if (!lead_rd.done)
	    why = REASON("no SYS_TIME read was damaged (%s, 0x%02x, mask"
			 " 0x%02" PRIx32 "): the case under test never arose",
			 which, cases[i].fill, cases[i].octets);
	else if (rc != DW1000_TX_ERR_SPI)
	    why = REASON("a trial whose %s read 0x%02x octets (mask 0x%02"
			 PRIx32 ") answered %d, not DW1000_TX_ERR_SPI", which,
			 cases[i].fill, cases[i].octets, rc);
    }
    return why;
}

/* A transfer the bus failed inside the lead measurement, reported by the
 * port's SPI error hook: DW1000_TX_ERR_SPI, whichever transfer it was. */
static const char *
step_tx_lead_measure_spi_error(dw1000_t *dw, struct fx *f)
{
    const int        mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT |
			    DW1000_TX_DELAYED_EMBED_TIMESTAMP_BIG_ENDIAN;
    dw1000_spi_driver_t *spi = dw->config->spi;
    uint32_t         samples[4];
    dw1000_tx_lead_t lead;
    unsigned         before;
    const char      *why = NULL;

    for (unsigned k = 1; (why == NULL) && (k <= 6); k++) {
	spi->fail = k;
	int rc = dw1000_tx_measure_lead(dw, samples, 4, mode, &lead);
	spi->fail = 0;
	lead_run_settle(dw, f, &before);
	if (rc != DW1000_TX_ERR_SPI)
	    why = REASON("transfer %u failed: the measurement answered %d,"
			 " not DW1000_TX_ERR_SPI", k, rc);
    }
    return why;
}

/* One measurement of 50 trials in @p mode, judged on its own outputs:
 * the samples and the summary are seeded with values no measurement
 * leaves, so a run that writes nothing cannot pass on an earlier one's.
 * Every sample inside the guard, sorted, and the summary theirs. A
 * measurement refused as too late is a host held up past a trial's
 * guard, not a reading of the driver, and is made once more. */
static const char *
lead_run_checked(dw1000_t *dw, struct fx *f, unsigned *before, int mode,
		 const char *what, dw1000_tx_lead_t *lead)
{
    const uint32_t guard = (uint32_t)USEC(DW1000_TX_LEAD_TRIAL_GUARD_US);
    uint32_t       samples[50];
    int            rc;

    for (int attempt = 0 ; ; attempt++) {
	for (size_t i = 0 ; i < 50 ; i++)
	    samples[i] = UINT32_MAX;
	memset(lead, 0xff, sizeof(*lead));
	rc = dw1000_tx_measure_lead(dw, samples, 50, mode, lead);
	if ((rc != DW1000_TX_ERR_TOO_LATE) || (attempt > 0))
	    break;
	lead_run_settle(dw, f, before);
    }
    if (rc != 0)
	return REASON("%s: 50 trials failed (%d)", what, rc);
    if (lead->trials != 50)
	return REASON("%s: %zu trials reported, not 50", what, lead->trials);
    for (size_t i = 0 ; i < 50 ; i++)
	if ((samples[i] == 0) || (samples[i] >= guard) ||
	    ((i > 0) && (samples[i - 1] > samples[i])))
	    return REASON("%s: sample %zu is %" PRIu32 ": not sorted, or not"
			  " inside the guard", what, i, samples[i]);
    if ((samples[0] != lead->host_min) || (samples[49] != lead->host_max))
	return REASON("%s: the summary is not that of the samples handed"
		      " back", what);
    return NULL;
}

/* The lead measurement: trials of the delayed embedded-timestamp send,
 * each stopped before its preamble. Nothing may reach the medium, not
 * even after the time the last trial was programmed for has gone by;
 * the chip must be back in IDLE with no send pending; the trials are
 * not counted as sends; and the samples are left in the caller's array,
 * sorted, each within the guard. Both timestamp encodings in turn, the
 * start of a sample being decoded from the stamp.
 */
static const char *
step_tx_lead_measure(dw1000_t *dw, struct fx *f)
{
    const int        mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT |
			    DW1000_TX_DELAYED_EMBED_TIMESTAMP_BIG_ENDIAN;
    const uint32_t   guard = (uint32_t)USEC(DW1000_TX_LEAD_TRIAL_GUARD_US);
    uint32_t         samples[1];
    dw1000_tx_lead_t lead;
    dw1000_tx_late_counters_t before_late, after_late;
#if DW1000_WITH_PROFILING
    dw1000_tx_latency_t before_lat, after_lat;
#endif
    unsigned         before, after;
    int              rc;

    evt_reset();
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    before = fx_counts(f).tx;
    dw1000_tx_get_late_counters(dw, &before_late);
#if DW1000_WITH_PROFILING
    dw1000_tx_get_latency(dw, &before_lat);
#endif

    /* No trial, or no room for one, is refused before the chip is
     * touched, rather than a lead of the airtime and the allowance
     * reported as measured. */
    if ((rc = dw1000_tx_measure_lead(dw, samples, 0, mode, &lead)) !=
	DW1000_TX_ERR_LEAD)
	return REASON("0 trials answered %d, not DW1000_TX_ERR_LEAD", rc);
    if ((rc = dw1000_tx_measure_lead(dw, NULL, 50, mode, &lead)) !=
	DW1000_TX_ERR_LEAD)
	return REASON("no sample buffer answered %d, not DW1000_TX_ERR_LEAD",
		      rc);

    /* The other encoding, 64 bits little endian, then the step's own;
     * each run judged on what it wrote itself. */
    {
	const char *why;

	if ((why = lead_run_checked(dw, f, &before,
			DW1000_TX_DELAYED_EMBED_TIMESTAMP_64BIT |
			DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN,
			"64 bit little endian", &lead)) != NULL)
	    return why;
	if ((why = lead_run_checked(dw, f, &before, mode,
				     "40 bit big endian", &lead)) != NULL)
	    return why;
    }

    /* The chip right after: idle, nothing armed, nothing pending. */
    if (sys_state_pmsc(dw) != 1)
	return REASON("PMSC_STATE %u after the trials, not 1 (IDLE)",
		      sys_state_pmsc(dw));
    if (_dw1000_tx_pending(dw))
	return "the driver still has a send pending after the trials";

    /* Past where the last trial's RMARKER would have been, with room. */
    usleep((DW1000_TX_LEAD_TRIAL_GUARD_US + 20000) +
	   (unsigned)(DW1000_CLOCK_TO_USEC(lead.airtime)));
    after = fx_counts(f).tx;
    if (after != before)
	return REASON("%u frame(s) reached the medium during the trials",
		      after - before);
    if (line_state(NULL) || evt.tx_done)
	return "the trials raised an interrupt or a completion";

    if (lead.airtime != dw1000_tx_get_preamble_airtime(dw))
	return REASON("airtime %" PRIu32 ", the driver says %" PRIu32,
		      lead.airtime, dw1000_tx_get_preamble_airtime(dw));
    if (lead.trials != 50)
	return REASON("%zu trials reported, 50 run", lead.trials);
    if ((lead.host_min == 0) || (lead.host_min > lead.host_p50) ||
	(lead.host_p50 > lead.host_p99) || (lead.host_p99 > lead.host_max))
	return REASON("host term out of order: min %" PRIu32 " p50 %"
		      PRIu32 " p99 %" PRIu32 " max %" PRIu32,
		      lead.host_min, lead.host_p50, lead.host_p99,
		      lead.host_max);
    if (lead.host_max >= guard)
	return REASON("host term max %" PRIu32 " not inside the guard",
		      lead.host_max);

    /* And the lead they add up to. */
    const uint32_t allowance = (uint32_t)(((uint64_t)DW1000_TX_LEAD_ALLOWANCE_US
					   * DW1000_TIME_CLOCK_HZ) / 1000000);
    if ((lead.source != DW1000_TX_LEAD_MEASURED) ||
	(lead.allowance != allowance) ||
	(lead.lead != lead.airtime + lead.host_p99 + allowance) ||
	(lead.retry != dw1000_tx_retry_lead(lead.lead)))
	return REASON("source %d, allowance %" PRIu32 " lead %" PRIu32
		      " retry %" PRIu32 ": not measured, airtime plus p99"
		      " plus %" PRIu32 ", and one and a half times that",
		      (int)lead.source, lead.allowance, lead.lead, lead.retry,
		      allowance);
    if (dw1000_tx_lead_check(dw, &lead) != 0)
	return "the measured lead is refused by the check";

    dw1000_tx_get_late_counters(dw, &after_late);
    if (memcmp(&before_late, &after_late, sizeof(after_late)) != 0)
	return "the trials were counted as sends";
#if DW1000_WITH_PROFILING
    dw1000_tx_get_latency(dw, &after_lat);
    if (memcmp(&before_lat, &after_lat, sizeof(after_lat)) != 0)
	return "the trials were sampled for latency";
#endif

    return NULL;
}

/* A whole frame's airtime, at each bit rate, against figures worked out
 * by hand from the chip counts, the preamble included: 128 ticks a
 * chip; the preamble 128 symbols of 508 chips at 64 MHz PRF (4096 at
 * 110 kbps, the length UM Table 32 covers there), and the SFD 8 more
 * (64 at 110 kbps); the header 21 bits of 512 chips (4096 at
 * 110 kbps), the data 64, 512 or 4096 chips a bit, and 48 parity bits
 * for each block of up to 330 data bits. A 10 octet frame is 80 bits,
 * one block, 128 coded; 42 octets are 336 bits, two blocks; 165 octets
 * are 1320 bits, exactly four, where a count that adds a block for a
 * full one would give five. A long frame at 110 kbps is past what 32
 * bits of ticks hold, and is reported whole: 1023 octets are 8184 bits,
 * 25 blocks, 9384 coded, more than 2^32 ticks of data alone. The radio
 * is configured at each bit rate, so the preamble airtime the driver
 * keeps from the configuration moves with it, and is put back after.
 */
#define AIR_PRE(plen, sfd) ((((plen) + (sfd)) * 508) * 128ull)

static const char *
step_tx_frame_airtime(dw1000_t *dw, struct fx *f)
{
    static const struct {
	uint8_t  bitrate;
	uint8_t  plen;
	size_t   length;
	uint64_t ticks;         /* the whole frame, preamble and SFD too */
    } cases[] = {
	{ DW1000_BITRATE_6800KBPS, DW1000_PLEN_128,    10,
	  AIR_PRE(128, 8)   + (21 *  512 +  128 *   64) * 128ull },
	{ DW1000_BITRATE_6800KBPS, DW1000_PLEN_128,    42,
	  AIR_PRE(128, 8)   + (21 *  512 +  432 *   64) * 128ull },
	{ DW1000_BITRATE_6800KBPS, DW1000_PLEN_128,   165,
	  AIR_PRE(128, 8)   + (21 *  512 + 1512 *   64) * 128ull },
	{ DW1000_BITRATE_850KBPS,  DW1000_PLEN_128,    10,
	  AIR_PRE(128, 8)   + (21 *  512 +  128 *  512) * 128ull },
	{ DW1000_BITRATE_110KBPS,  DW1000_PLEN_4096,   10,
	  AIR_PRE(4096, 64) + (21 * 4096 +  128 * 4096) * 128ull },
	{ DW1000_BITRATE_110KBPS,  DW1000_PLEN_4096, 1023,
	  AIR_PRE(4096, 64) + (21 * 4096 + 9384 * 4096) * 128ull },
    };
    struct dw1000_radio r   = radio;
    const char         *why = NULL;

    (void)f;
    for (size_t i = 0 ; i < sizeof(cases) / sizeof(cases[0]) ; i++) {
	r.bitrate = cases[i].bitrate;
	r.tx_plen = cases[i].plen;
	if (dw1000_configure(dw, &r) != 0) {
	    why = REASON("bit rate %u refused by dw1000_configure",
			 cases[i].bitrate);
	    goto out;
	}
	const uint64_t got = dw1000_tx_get_frame_airtime(dw, cases[i].length);
	if (got != cases[i].ticks) {
	    why = REASON("bit rate %u, %zu octets: %" PRIu64 " ticks, want %"
			 PRIu64, cases[i].bitrate, cases[i].length, got,
			 cases[i].ticks);
	    goto out;
	}
    }

out:
    if ((dw1000_configure(dw, &radio) != 0) && (why == NULL))
	why = "the step's radio refused by dw1000_configure on the way out";
    return why;
}

#define LEAD_US(us)  ((uint32_t)((DW1000_TIME_CLOCK_HZ * (us)) / 1000000))

/* A lead given by hand, and the two lines that report a lead, byte for
 * byte: the bytes every stack prints. The airtime is the step's to set,
 * 100 us, and is put back after; the ticks of a whole number of
 * microseconds are truncated, 63 897.6 to the microsecond. A fixed
 * lead's retry follows the driver's rule, is off, or is given, not
 * below the lead; a lead not above the airtime is refused, and so is a
 * value past what 32 bits of ticks hold. The check reads the radio as it
 * is when asked, and a refused lead leaves the default as it was.
 */
static const char *
step_tx_lead_fixed(dw1000_t *dw, struct fx *f)
{
    const uint32_t   ton = dw->tx_ton;
    const uint32_t   delay = dw->tx_delay, retry = dw->tx_retry_delay;
    dw1000_tx_lead_t l = { 0 };
    char             line[160], small[16];
    const char      *why = NULL;
    int              rc;

    (void)f;
    dw->tx_ton = LEAD_US(100);

    if ((rc = dw1000_tx_lead_fixed(dw, 400, DW1000_TX_LEAD_RETRY_DEFAULT,
				   &l)) != 0) {
	why = REASON("400 us, default retry: rc %d", rc);
	goto out;
    }
    if ((l.source != DW1000_TX_LEAD_FIXED) || (l.lead != LEAD_US(400)) ||
	(l.retry != LEAD_US(600)) || (l.airtime != LEAD_US(100)) ||
	(l.trials != 0) || (l.host_p99 != 0) || (l.allowance != 0)) {
	why = REASON("400 us, default retry: source %d lead %" PRIu32
		     " retry %" PRIu32 " airtime %" PRIu32, (int)l.source,
		     l.lead, l.retry, l.airtime);
	goto out;
    }
    dw1000_tx_lead_format_summary(line, sizeof(line), &l);
    if (strcmp(line, "Delayed send lead: fixed, initial 400 us"
	       " (25559040 ticks), retry 600 us (38338560 ticks)") != 0) {
	why = REASON("summary of a fixed lead: '%s'", line);
	goto out;
    }
    /* Every whole microsecond given reads back as given, not only the
     * multiples of 5 us that are whole ticks */
    for (uint32_t us = 101 ; us <= 1100 ; us++) {
	char want[160];

	if ((rc = dw1000_tx_lead_fixed(dw, us, DW1000_TX_LEAD_RETRY_OFF,
				       &l)) != 0) {
	    why = REASON("%" PRIu32 " us, retry off: rc %d", us, rc);
	    goto out;
	}
	dw1000_tx_lead_format_summary(line, sizeof(line), &l);
	snprintf(want, sizeof(want), "Delayed send lead: fixed, initial %lu"
		 " us (%lu ticks), retry off", (unsigned long)us,
		 (unsigned long)l.lead);
	if (strcmp(line, want) != 0) {
	    why = REASON("%" PRIu32 " us given reads back '%s'", us, line);
	    goto out;
	}
    }
    /* The 400 us lead back, for the steps below */
    if ((rc = dw1000_tx_lead_fixed(dw, 400, DW1000_TX_LEAD_RETRY_DEFAULT,
				   &l)) != 0) {
	why = REASON("400 us again: rc %d", rc);
	goto out;
    }
    if ((rc = dw1000_tx_lead_format_terms(line, sizeof(line), &l)) != 0 ||
	(line[0] != '\0')) {
	why = REASON("terms of a fixed lead: %d, '%s', wanted nothing",
		     rc, line);
	goto out;
    }
    if ((rc = dw1000_tx_lead_set_default(dw, &l)) != 0 ||
	(dw->tx_delay != LEAD_US(400)) ||
	(dw->tx_retry_delay != LEAD_US(600))) {
	why = REASON("set_default: rc %d, default %" PRIu32 "/%" PRIu32,
		     rc, dw->tx_delay, dw->tx_retry_delay);
	goto out;
    }

    if ((rc = dw1000_tx_lead_fixed(dw, 400, DW1000_TX_LEAD_RETRY_OFF,
				   &l)) != 0 || (l.retry != 0)) {
	why = REASON("400 us, retry off: rc %d retry %" PRIu32, rc, l.retry);
	goto out;
    }
    dw1000_tx_lead_format_summary(line, sizeof(line), &l);
    if (strcmp(line, "Delayed send lead: fixed, initial 400 us"
	       " (25559040 ticks), retry off") != 0) {
	why = REASON("summary, retry off: '%s'", line);
	goto out;
    }

    /* A retry equal to the lead is one, below it is not; refused by the
     * check, the lead is still filled. */
    if ((rc = dw1000_tx_lead_fixed(dw, 400, 500, &l)) != 0 ||
	(l.retry != LEAD_US(500))) {
	why = REASON("400/500: rc %d", rc);
	goto out;
    }
    if ((rc = dw1000_tx_lead_fixed(dw, 400, 400, &l)) != 0) {
	why = REASON("400/400: rc %d", rc);
	goto out;
    }
    if ((rc = dw1000_tx_lead_fixed(dw, 400, 300, &l)) != DW1000_TX_ERR_LEAD ||
	(l.lead != LEAD_US(400)) || (l.retry != LEAD_US(300))) {
	why = REASON("400/300: rc %d, lead %" PRIu32 " retry %" PRIu32
		     ", wanted refused and filled", rc, l.lead, l.retry);
	goto out;
    }

    /* The airtime: a lead must be above it. */
    if ((rc = dw1000_tx_lead_fixed(dw, 100, DW1000_TX_LEAD_RETRY_OFF,
				   &l)) != DW1000_TX_ERR_LEAD) {
	why = REASON("a lead equal to the airtime: rc %d", rc);
	goto out;
    }
    if ((rc = dw1000_tx_lead_fixed(dw, 101, DW1000_TX_LEAD_RETRY_OFF,
				   &l)) != 0) {
	why = REASON("a lead just above the airtime: rc %d", rc);
	goto out;
    }

    /* Out of range, and the largest that is not. */
    if ((rc = dw1000_tx_lead_fixed(dw, DW1000_TX_LEAD_MAX_US + 1,
			DW1000_TX_LEAD_RETRY_OFF, &l)) != DW1000_TX_ERR_LEAD ||
	(rc = dw1000_tx_lead_fixed(dw, 400, -2, &l)) != DW1000_TX_ERR_LEAD ||
	(rc = dw1000_tx_lead_fixed(dw, 400,
			(int32_t)DW1000_TX_LEAD_MAX_US + 1, &l))
	!= DW1000_TX_ERR_LEAD) {
	why = REASON("a value out of range accepted: rc %d", rc);
	goto out;
    }
    if ((rc = dw1000_tx_lead_fixed(dw, DW1000_TX_LEAD_MAX_US,
				   DW1000_TX_LEAD_RETRY_DEFAULT, &l)) != 0 ||
	(l.lead <= LEAD_US(67000)) || (l.retry != UINT32_MAX)) {
	why = REASON("the longest lead: rc %d lead %" PRIu32 " retry %"
		     PRIu32 ", wanted the retry saturated", rc, l.lead,
		     l.retry);
	goto out;
    }

    /* The radio as it is now: a longer preamble refuses the lead, and
     * the default stays as it was. */
    dw1000_tx_lead_fixed(dw, 400, DW1000_TX_LEAD_RETRY_DEFAULT, &l);
    dw->tx_ton = LEAD_US(500);
    if (dw1000_tx_lead_check(dw, &l) != DW1000_TX_ERR_LEAD) {
	why = "a lead below a longer preamble passed the check";
	goto out;
    }
    dw->tx_delay = dw->tx_retry_delay = 0;
    if ((rc = dw1000_tx_lead_set_default(dw, &l)) != DW1000_TX_ERR_LEAD ||
	(dw->tx_delay != 0)) {
	why = REASON("set_default of a refused lead: rc %d, default %" PRIu32,
		     rc, dw->tx_delay);
	goto out;
    }
    dw->tx_ton = LEAD_US(100);

    /* A measured lead, as dw1000_tx_measure_lead() fills one. */
    l = (dw1000_tx_lead_t){
	.source    = DW1000_TX_LEAD_MEASURED,
	.airtime   = LEAD_US(100),
	.host_min  = LEAD_US(40),
	.host_p50  = LEAD_US(50),
	.host_p99  = LEAD_US(120),
	.host_max  = LEAD_US(200),
	.allowance = LEAD_US(50),
	.lead      = LEAD_US(100) + LEAD_US(120) + LEAD_US(50),
	.retry     = dw1000_tx_retry_lead(LEAD_US(100) + LEAD_US(120) +
					  LEAD_US(50)),
	.trials    = 100,
    };
    if (dw1000_tx_lead_check(dw, &l) != 0) {
	why = "a measured lead refused by the check";
	goto out;
    }
    dw1000_tx_lead_format_terms(line, sizeof(line), &l);
    if (strcmp(line, "Delayed send lead: airtime 100 us, host p50/p99/max"
	       " 50/120/200 us, allowance 50 us, lead 270 us (N=100)") != 0) {
	why = REASON("terms of a measured lead: '%s'", line);
	goto out;
    }
    dw1000_tx_lead_format_summary(line, sizeof(line), &l);
    if (strcmp(line, "Delayed send lead: measured, initial 270 us"
	       " (17252352 ticks), retry 405 us (25878528 ticks)") != 0) {
	why = REASON("summary of a measured lead: '%s'", line);
	goto out;
    }

    /* Truncated as snprintf() truncates, and says how long it was. */
    rc = dw1000_tx_lead_format_summary(small, sizeof(small), &l);
    if ((rc <= (int)sizeof(small)) || (strlen(small) != sizeof(small) - 1))
	why = REASON("truncated: rc %d, %zu characters", rc, strlen(small));

out:
    dw->tx_ton         = ton;
    dw->tx_delay       = delay;
    dw->tx_retry_delay = retry;
    return why;
}

/* A measurement asked for while a send of the host's own is pending is
 * refused as DW1000_TX_ERR_BUSY, and the refusal leaves that send alone:
 * it goes out, completes, and the medium sees its bytes, the timestamp
 * the send embedded in the caller's frame included.
 */
#define BUSY_LEAD_MS    50      /* below the 67 ms 32 bits of ticks hold */

static const char *
step_tx_lead_measure_busy(dw1000_t *dw, struct fx *f)
{
    const int mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP             |
		     DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT       |
		     DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
		     DW1000_TX_DELAYED_DELAY;
    uint8_t          frame[PAYLOAD_LEN];
    uint32_t         samples[4];
    dw1000_tx_lead_t lead;
    struct fx_counts c;
    unsigned         before;
    int              rc;

    memcpy(frame, payload, PAYLOAD_LEN);
    evt_reset();
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    before = fx_counts(f).tx;

    /* Far enough ahead to be still waiting when the measurement asks,
     * whatever the host's load between the two calls. */
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode, (size_t)4,
				 (uint32_t)MSEC(BUSY_LEAD_MS));
    if (rc != 0)
	return REASON("a %d ms lead was refused (%d)", BUSY_LEAD_MS, rc);

    rc = dw1000_tx_measure_lead(dw, samples, 4,
				DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT |
				DW1000_TX_DELAYED_EMBED_TIMESTAMP_BIG_ENDIAN,
				&lead);
    if (rc != DW1000_TX_ERR_BUSY)
	return REASON("a measurement over a pending send answered %d, not"
		      " DW1000_TX_ERR_BUSY", rc);

    /* Past the pending send's RMARKER, the lead and its rounding on. */
    advance(f, MSEC(BUSY_LEAD_MS + 1));
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	return "the refused measurement cancelled the pending send";
    c = fx_counts(f);
    if (c.tx != before + 1)
	return REASON("%u frame(s) reached the medium, 1 sent",
		      c.tx - before);
    if ((c.framelen != FRAME_LEN) ||
	(memcmp(c.frame, frame, PAYLOAD_LEN) != 0))
	return REASON("the medium saw %zu bytes, not the %d of the pending"
		      " send's frame and its FCS", c.framelen, FRAME_LEN);

    return NULL;
}

#if DW1000_HOST_CLOCK
/* A host held up a whole period of the chip's 40-bit clock during a
 * trial finds the chip's clock back where it was, the trial apparently
 * stopped inside its guard: only the host clock tells it was not. Here
 * every reading of the host clock is one period past the last, and the
 * measurement is refused as too late.
 */
static const char *
step_tx_lead_measure_whole_period(dw1000_t *dw, struct fx *f)
{
    const dw1000_time_t period =
	(((uint64_t)1 << DW1000_TIME_CLOCK_BITS) * 1000000u +
	 (DW1000_TIME_CLOCK_HZ - 1)) / DW1000_TIME_CLOCK_HZ;
    uint32_t            samples[4];
    dw1000_tx_lead_t    lead;
    unsigned            before;
    int                 rc;

    evt_reset();
    now_stride = period;
    rc = dw1000_tx_measure_lead(dw, samples, 4,
				DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT |
				DW1000_TX_DELAYED_EMBED_TIMESTAMP_BIG_ENDIAN,
				&lead);
    now_stride = 0;
    now_offset = 0;
    lead_run_settle(dw, f, &before);
    if (rc != DW1000_TX_ERR_TOO_LATE)
	return REASON("trials each held up a whole %" PRIu64 " us period of"
		      " the chip's clock answered %d, not"
		      " DW1000_TX_ERR_TOO_LATE", (uint64_t)period, rc);
    return NULL;
}
#endif

/* The late counters after a send: sends, late first attempts and late
 * retries as the step expects them, and with profiling the latency
 * histogram agreeing. NULL when they do; @p after names the send. */
static const char *
late_counts_are(dw1000_t *dw, const char *after, uint32_t sends,
		uint32_t first, uint32_t retry)
{
    dw1000_tx_late_counters_t c;

    dw1000_tx_get_late_counters(dw, &c);
    if ((c.sends != sends) || (c.late_first != first) ||
	(c.late_retry != retry))
	return REASON("after %s: sends %" PRIu32 " late first %" PRIu32
		      " late retry %" PRIu32 ", want %" PRIu32 " %" PRIu32
		      " %" PRIu32, after, c.sends, c.late_first, c.late_retry,
		      sends, first, retry);
#if DW1000_WITH_PROFILING
    return latency_agrees(dw);
#else
    return NULL;
#endif
}

/* The too-late counters, read after every send. A lead of one tick past
 * the airtime is too late whatever the host, and so is its retry at the
 * same lead; a lead equal to the airtime is refused before the chip and
 * is no send; then a send with room to spare, and one on the default
 * lead. Then a late send with its lead alone, whose retry is derived
 * from that lead and not taken from the default: the airtime the driver
 * checks a lead against is set to one tick for it, so that a 40 us lead
 * and its 60 us retry both pass the check and both fall short of the
 * model's own preamble, too late whatever the host, where the default's
 * retry would have gone out. The reset zeroes the counters. The default
 * and the airtime are put back.
 *
 * The two sends with room to spare have 5 ms of it, and on the sim no
 * chip time passes inside a send call: neither is held up past its lead.
 */
static const char *
step_tx_late_counters(dw1000_t *dw, struct fx *f)
{
    const uint32_t short_lead = dw1000_tx_get_preamble_airtime(dw) + 1;
    const uint32_t ton        = dw->tx_ton;
    const uint32_t delay      = dw->tx_delay, retry = dw->tx_retry_delay;
    const uint32_t lead_5ms   = (uint32_t)MSEC(5);
    const int      mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP             |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT       |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
			  DW1000_TX_DELAYED_DELAY;
    uint8_t     frame[PAYLOAD_LEN];
    const char *why = NULL;
    int         rc;

    memcpy(frame, payload, PAYLOAD_LEN);
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    dw1000_tx_reset_late_counters(dw);
    if ((why = late_counts_are(dw, "the reset", 0, 0, 0)) != NULL)
	goto out;

    /* Sampled, and its retry not. */
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN,
				 mode | DW1000_TX_DELAYED_RETRY_DELAY,
				 (size_t)4, short_lead, short_lead);
    if (rc != DW1000_TX_ERR_TOO_LATE) {
	why = REASON("a lead one tick past the airtime answered %d, not"
		     " DW1000_TX_ERR_TOO_LATE", rc);
	goto out;
    }
    if ((why = late_counts_are(dw, "a late send and its late retry",
			       1, 1, 1)) != NULL)
	goto out;

    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode, (size_t)4,
				 dw1000_tx_get_preamble_airtime(dw));
    if (rc != DW1000_TX_ERR_LEAD) {
	why = REASON("a lead equal to the airtime answered %d, not"
		     " DW1000_TX_ERR_LEAD", rc);
	goto out;
    }
    if ((why = late_counts_are(dw, "a lead refused before the chip",
			       1, 1, 1)) != NULL)
	goto out;

    evt_reset();
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode, (size_t)4,
				 lead_5ms);
    if (rc != 0) {
	why = REASON("a 5 ms lead was refused (%d)", rc);
	goto out;
    }
    advance(f, MSEC(6));
    if (!sim_wait_for(dw, f, &evt.tx_done)) {
	why = "no completion for the 5 ms send";
	goto out;
    }
    if ((why = late_counts_are(dw, "the 5 ms send", 2, 1, 1)) != NULL)
	goto out;

    if (dw1000_tx_set_default_delay(dw, lead_5ms,
				    dw1000_tx_retry_lead(lead_5ms)) != 0) {
	why = "a default of 5 ms and its retry was refused";
	goto out;
    }
    evt_reset();
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN,
				 mode & ~DW1000_TX_DELAYED_DELAY, (size_t)4);
    if (rc != 0) {
	why = REASON("a send on the 5 ms default lead was refused (%d)", rc);
	goto out;
    }
    advance(f, MSEC(6));
    if (!sim_wait_for(dw, f, &evt.tx_done)) {
	why = "no completion for the send on the default lead";
	goto out;
    }
    if ((why = late_counts_are(dw, "the send on the default lead",
			       3, 1, 1)) != NULL)
	goto out;

    evt_reset();
    dw->tx_ton = 1;
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode, (size_t)4,
				 (uint32_t)USEC(40));
    dw->tx_ton = ton;
    if (rc == 0) {
	advance(f, MSEC(1));
	(void)sim_wait_for(dw, f, &evt.tx_done);
	why = "a 40 us lead, short of the preamble, went out: its retry"
	      " was not one derived from it";
	goto out;
    }
    if (rc != DW1000_TX_ERR_TOO_LATE) {
	why = REASON("a 40 us lead with its retry derived answered %d, not"
		     " DW1000_TX_ERR_TOO_LATE", rc);
	goto out;
    }
    if ((why = late_counts_are(dw, "a late send and its derived retry",
			       4, 2, 2)) != NULL)
	goto out;

    dw1000_tx_reset_late_counters(dw);
    why = late_counts_are(dw, "the second reset", 0, 0, 0);

out:
    dw->tx_ton         = ton;
    dw->tx_delay       = delay;
    dw->tx_retry_delay = retry;
    return why;
}

#if DW1000_WITH_PROFILING
/* The latency line, byte for byte: every stack prints it and the logs
 * are compared across them. No sample; one sample, whose percentiles
 * are clamped to the exact max; one rank in the overflow, which reads
 * the max; and a hundred samples over three buckets and the overflow,
 * ranks 95 and 99 in different buckets, so that a p95 printed in the
 * place of p99, or the other way, shows. A bucket is 2^18 ticks,
 * 4.103 us, and an edge is rounded up.
 */
static const char *
step_tx_latency_format(void)
{
    static const char *const want[4] = {
	"Delayed send latency: host p50/p95/p99/max -/-/-/- us"
	" (N=0, over 1050 us: 0), sends 0, late first 0, late retry 0",
	"Delayed send latency: host p50/p95/p99/max 1/1/1/1 us"
	" (N=1, over 1050 us: 0), sends 1, late first 0, late retry 0",
	"Delayed send latency: host p50/p95/p99/max 5/2101/2101/2101 us"
	" (N=2, over 1050 us: 1), sends 2, late first 1, late retry 0",
	"Delayed send latency: host p50/p95/p99/max 5/13/21/2101 us"
	" (N=100, over 1050 us: 1), sends 100, late first 3, late retry 1",
    };
    dw1000_tx_latency_t       l[4];
    dw1000_tx_late_counters_t c[4] = {
	{ 0, 0, 0 }, { 1, 0, 0 }, { 2, 1, 0 }, { 100, 3, 1 },
    };
    char line[160];

    memset(l, 0, sizeof(l));
    l[0].min = UINT32_MAX;
    l[1] = (dw1000_tx_latency_t){ .samples = 1, .min = 1000, .max = 1000 };
    l[1].bucket[0] = 1;
    l[2] = (dw1000_tx_latency_t){ .samples = 2, .min = 1000,
				  .max = 1u << 27, .overflow = 1 };
    l[2].bucket[0] = 1;
    l[3] = (dw1000_tx_latency_t){ .samples = 100, .min = 1000,
				  .max = 1u << 27, .overflow = 1 };
    l[3].bucket[0] = 90;
    l[3].bucket[2] = 5;
    l[3].bucket[4] = 4;

    for (size_t i = 0 ; i < 4 ; i++) {
	int n = dw1000_tx_latency_format(line, sizeof(line), &l[i], &c[i]);
	if ((n < 0) || ((size_t)n != strlen(want[i])) ||
	    (strcmp(line, want[i]) != 0))
	    return REASON("case %zu: \"%s\" (%d)", i, line, n);
    }
    /* snprintf semantics: truncated, terminated, the full length told. */
    if ((dw1000_tx_latency_format(line, 10, &l[3], &c[3])
	 != (int)strlen(want[3])) || (strlen(line) != 9))
	return "a short buffer was not truncated the snprintf way";
    return NULL;
}

#if DW1000_WITH_PROFILING_TXSTRT
/* The line to TXSTRT: the first part of the latency line, with "to
 * TXSTRT" for "host" and no late counters, from the same histograms.
 */
static const char *
step_tx_latency_to_txstrt_format(void)
{
    static const char *const want[4] = {
	"Delayed send latency: to TXSTRT p50/p95/p99/max -/-/-/- us"
	" (N=0, over 1050 us: 0)",
	"Delayed send latency: to TXSTRT p50/p95/p99/max 1/1/1/1 us"
	" (N=1, over 1050 us: 0)",
	"Delayed send latency: to TXSTRT p50/p95/p99/max 5/2101/2101/2101 us"
	" (N=2, over 1050 us: 1)",
	"Delayed send latency: to TXSTRT p50/p95/p99/max 5/13/21/2101 us"
	" (N=100, over 1050 us: 1)",
    };
    dw1000_tx_latency_t l[4];
    char                line[160];

    memset(l, 0, sizeof(l));
    l[0].min = UINT32_MAX;
    l[1] = (dw1000_tx_latency_t){ .samples = 1, .min = 1000, .max = 1000 };
    l[1].bucket[0] = 1;
    l[2] = (dw1000_tx_latency_t){ .samples = 2, .min = 1000,
				  .max = 1u << 27, .overflow = 1 };
    l[2].bucket[0] = 1;
    l[3] = (dw1000_tx_latency_t){ .samples = 100, .min = 1000,
				  .max = 1u << 27, .overflow = 1 };
    l[3].bucket[0] = 90;
    l[3].bucket[2] = 5;
    l[3].bucket[4] = 4;

    for (size_t i = 0 ; i < 4 ; i++) {
	int n = dw1000_tx_latency_to_txstrt_format(line, sizeof(line), &l[i]);
	if ((n < 0) || ((size_t)n != strlen(want[i])) ||
	    (strcmp(line, want[i]) != 0))
	    return REASON("case %zu: \"%s\" (%d)", i, line, n);
    }
    if ((dw1000_tx_latency_to_txstrt_format(line, 10, &l[3])
	 != (int)strlen(want[3])) || (strlen(line) != 9))
	return "a short buffer was not truncated the snprintf way";
    return NULL;
}
#endif
#endif

/* A retry of 0 disables the retry: a first attempt the chip found too
 * late is then reported as that, DW1000_TX_ERR_TOO_LATE, and counted as
 * one late first attempt with no retry behind it. DW1000_TX_ERR_LEAD
 * would tell the host to fix a lead that is not what failed. First the
 * default's 0, then the caller's own, under a default whose retry is
 * not 0: there the caller's zero has to win over the retry the lead
 * would otherwise derive, which a disabled default could not show. The
 * counters are read after each send, and the default is put back.
 */
static const char *
step_tx_late_no_retry(dw1000_t *dw, struct fx *f)
{
    const uint32_t short_lead = dw1000_tx_get_preamble_airtime(dw) + 1;
    const uint32_t delay      = dw->tx_delay, retry = dw->tx_retry_delay;
    const uint32_t lead_5ms   = (uint32_t)MSEC(5);
    const int      mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP             |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT       |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
			  DW1000_TX_DELAYED_DELAY;
    uint8_t     frame[PAYLOAD_LEN];
    const char *why = NULL;
    int         rc;

    memcpy(frame, payload, PAYLOAD_LEN);
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    if (dw1000_tx_set_default_delay(dw, 0, 0) != 0) {
	why = "a default with no lead and no retry was refused";
	goto out;
    }
    dw1000_tx_reset_late_counters(dw);

    /* The caller's own lead, no retry of its own: the disabled default
     * retry stands. */
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode, (size_t)4,
				 short_lead);
    if (rc != DW1000_TX_ERR_TOO_LATE) {
	why = REASON("a late first attempt with the retry disabled"
		     " answered %d, not DW1000_TX_ERR_TOO_LATE", rc);
	goto out;
    }
#if DW1000_WITH_PROFILING
    /* Its one sample ends at the read made right after the TRXOFF that
     * cancels it: not after the TX clock release, nor at a read of the
     * sampler's own. It starts at the dating read, which the embedded
     * timestamp gives back to within DX_TIME's rounding: DX_TIME is
     * that read plus the lead, rounded up to 512 ticks. */
    {
	const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
	uint64_t dx = 0;
	dw1000_tx_latency_t l;

	for (unsigned i = 0; i < 5; i++)
	    dx |= (uint64_t)frame[4 + i] << (8 * i);
	dx = (dx - dw->config->tx_antenna_delay) & mask;
	const uint64_t low = (dw->tx_latency_end - dx + short_lead) & mask;

	dw1000_tx_get_latency(dw, &l);
	if ((l.samples != 1) || (l.min != l.max) ||
	    (l.min < low) || (l.min > low + 511)) {
	    why = REASON("a refused attempt sampled n %" PRIu32 " min %"
			 PRIu32 " max %" PRIu32 ", want 1 sample of %"
			 PRIu64 " to %" PRIu64 " ticks, ending after the"
			 " TRXOFF", l.samples, l.min, l.max, low, low + 511);
	    goto out;
	}
    }
#endif
    if ((why = late_counts_are(dw, "a late send, the default's retry off",
			       1, 1, 0)) != NULL)
	goto out;

    /* The same with the retry disabled by the caller, explicitly, over a
     * default that has one. */
    if (dw1000_tx_set_default_delay(dw, lead_5ms,
				    dw1000_tx_retry_lead(lead_5ms)) != 0) {
	why = "a default of 5 ms and its retry was refused";
	goto out;
    }
    evt_reset();
    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN,
				 mode | DW1000_TX_DELAYED_RETRY_DELAY,
				 (size_t)4, short_lead, (uint32_t)0);
    if (rc == 0) {
	wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS);
	why = "a late first attempt with a retry delay of 0 went out: it"
	      " was retried";
	goto out;
    }
    if (rc != DW1000_TX_ERR_TOO_LATE) {
	why = REASON("a late first attempt with a retry delay of 0"
		     " answered %d, not DW1000_TX_ERR_TOO_LATE", rc);
	goto out;
    }
    if ((why = late_counts_are(dw, "a late send, the caller's retry off",
			       2, 2, 0)) != NULL)
	goto out;

    dw1000_tx_reset_late_counters(dw);

out:
    dw->tx_delay       = delay;
    dw->tx_retry_delay = retry;
    return why;
}

#if DW1000_WITH_PROFILING
/* The histogram saturates as a unit: with the count seeded one short
 * of UINT32_MAX, one more refused first attempt is sampled, into a
 * bucket or the overflow, and the count reaches UINT32_MAX; the next
 * is dropped whole, every field left as it was, rather than the count
 * wrapping to zero under buckets that keep their history. The reset
 * then starts the histogram again.
 */
static const char *
step_tx_latency_saturates(dw1000_t *dw, struct fx *f)
{
    const uint32_t short_lead = dw1000_tx_get_preamble_airtime(dw) + 1;
    const int      mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP             |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT       |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
			  DW1000_TX_DELAYED_DELAY                       |
			  DW1000_TX_DELAYED_RETRY_DELAY;
    uint8_t             frame[PAYLOAD_LEN];
    dw1000_tx_latency_t before, last, after;
    uint64_t            sum_before, sum_last;
    int                 rc;

    memcpy(frame, payload, PAYLOAD_LEN);
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    dw1000_tx_reset_late_counters(dw);
    dw->tx_latency.samples = UINT32_MAX - 1;
    dw1000_tx_get_latency(dw, &before);

    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode, (size_t)4,
				 short_lead, (uint32_t)0);
    if (rc != DW1000_TX_ERR_TOO_LATE)
	return REASON("the last sampled attempt answered %d, not"
		      " DW1000_TX_ERR_TOO_LATE", rc);
    dw1000_tx_get_latency(dw, &last);
    sum_before = before.overflow;
    sum_last   = last.overflow;
    for (size_t i = 0 ; i < DW1000_TX_LATENCY_BUCKETS ; i++) {
	sum_before += before.bucket[i];
	sum_last   += last.bucket[i];
    }
    if ((last.samples != UINT32_MAX) || (sum_last != sum_before + 1) ||
	(last.min > last.max))
	return REASON("the last sample left %" PRIu32 " samples and %"
		      PRIu64 " in the buckets, want UINT32_MAX and %"
		      PRIu64, last.samples, sum_last, sum_before + 1);

    rc = dw1000_tx_extended_send(dw, frame, PAYLOAD_LEN, mode, (size_t)4,
				 short_lead, (uint32_t)0);
    if (rc != DW1000_TX_ERR_TOO_LATE)
	return REASON("the attempt past saturation answered %d, not"
		      " DW1000_TX_ERR_TOO_LATE", rc);
    dw1000_tx_get_latency(dw, &after);
    if (memcmp(&last, &after, sizeof(after)) != 0)
	return "a sample past UINT32_MAX changed the histogram";

    dw1000_tx_reset_late_counters(dw);
    dw1000_tx_get_latency(dw, &after);
    if ((after.samples != 0) || (after.min != UINT32_MAX))
	return "the reset did not start the histogram again";
#if DW1000_WITH_PROFILING_TXSTRT
    dw1000_tx_get_latency_to_txstrt(dw, &after);
    if ((after.samples != 0) || (after.min != UINT32_MAX) ||
	(after.max != 0) || (after.overflow != 0))
	return "the reset did not empty the histogram to TXSTRT";
#endif

    return NULL;
}
#endif

/* The frame wait timeout: receiver on, nothing delivered, RXRFTO. */
static const char *
step_rx_frame_wait_timeout(dw1000_t *dw, struct fx *f)
{
    uint64_t started, rose;
    int64_t  elapsed;

    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    dw1000_rx_set_timeout_preamble(dw, 0);      /* RXPTO out of the way */
    dw1000_rx_set_timeout(dw, 19500);           /* ~20 ms, 1.026 us units */

    /* Timed, not just awaited. Checking only that the flag turns up
     * inside two seconds would pass a model that raised the timeout the
     * instant the receiver was enabled, which is the failure most worth
     * catching here: the arithmetic of the period is the thing being
     * tested, and 19500 units of 65536 ticks is 20 ms. Timed to the edge
     * the model raised, on its own clock, and not to when this thread
     * woke: a late wake must not stand in for a timeout raised early.
     */
    started = dw1000_get_system_time(dw);

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";

    advance(f, MSEC(25));
    if (!sim_wait_line(f))
	return "no interrupt for the frame wait timeout";
    line_state(&rose);
    dw1000_process_events(dw);

    if (!evt.rx_timeout)
	return "the rx_timeout callback was not called";
    if (!(evt.rx_timeout_status & DW1000_FLG_SYS_STATUS_RXRFTO))
	return REASON("RXRFTO not in the status (0x%08" PRIx32 ")",
		      evt.rx_timeout_status);
    if (evt.rx_ok || evt.rx_error)
	return "a frame was reported as well as the timeout";
    elapsed = delta(started, rose);
    if (elapsed < (int64_t)MSEC(18))
	return REASON("RXRFTO raised the line after %" PRId64 " ticks, and"
		      " 19500 units of 65536 ticks is %" PRIu64, elapsed,
		      (uint64_t)19500 * 65536);

    dw1000_rx_set_timeout(dw, 0);
    return NULL;
}

/* The preamble detection timeout. DRX_PRETOC counts PACs: PAC8 at 64 MHz
 * PRF is 8 * 508 * 128 ticks, about 8.14 us, and the counter adds one to
 * what is programmed (UM 7.2.40.9).
 *
 * (2456 + 1) PACs of 8 symbols at 508*128 ticks is 20.0 ms, and the
 * point of timing it is the +1 and the PAC size: a model that used the
 * programmed value raw, or took the PAC as 16 symbols, would still raise
 * RXPTO and would still pass an untimed check. On the frozen clock it is
 * timed to the tick: nothing one tick short of the period, RXPTO and the
 * line at it. The start is the sim's clock, read to the tick: SYS_TIME
 * reads it with its nine low bits clear (UM 7.2.8).
 */
#define RXPTO_PRETOC    2456
#define RXPTO_TICKS     ((uint64_t)(RXPTO_PRETOC + 1) * 8 * 508 * 128)

static const char *
rx_preamble_timeout_frozen(dw1000_t *dw, struct fx *f)
{
    uint64_t    started, rose;
    uint32_t    st;

    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);               /* RXRFTO out of the way */
    dw1000_rx_set_timeout_preamble(dw, RXPTO_PRETOC);

    started = fx_now(f);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";

    advance(f, RXPTO_TICKS - 1);
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (st & DW1000_FLG_SYS_STATUS_RXPTO)
	return REASON("RXPTO set a tick before (2456+1) PACs of 8 symbols,"
		      " %" PRIu64 " ticks", RXPTO_TICKS);
    if (line_state(NULL))
	return "the line rose a tick before the preamble detection timeout";

    advance(f, 1);
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(st & DW1000_FLG_SYS_STATUS_RXPTO))
	return REASON("RXPTO not set after (2456+1) PACs of 8 symbols,"
		      " %" PRIu64 " ticks (SYS_STATUS 0x%08" PRIx32 ")",
		      RXPTO_TICKS, st);
    if (!line_state(&rose))
	return "no interrupt for the preamble detection timeout";
    if (delta(started, rose) != (int64_t)RXPTO_TICKS)
	return REASON("RXPTO raised the line after %" PRId64 " ticks, want"
		      " %" PRIu64, delta(started, rose), RXPTO_TICKS);

    if (!sim_wait_irq(dw, f))
	return "no interrupt for the preamble detection timeout";
    if (!evt.rx_timeout)
	return "the rx_timeout callback was not called";
    if (!(evt.rx_timeout_status & DW1000_FLG_SYS_STATUS_RXPTO))
	return REASON("RXPTO not in the status (0x%08" PRIx32 ")",
		      evt.rx_timeout_status);

    dw1000_rx_set_timeout_preamble(dw, 0);
    return NULL;
}

static const char *
step_rx_preamble_timeout(dw1000_t *dw, struct fx *f)
{
    return frozen(rx_preamble_timeout_frozen, dw, f);
}

/* UM 7.2.14(b): a frame arriving stops the counter, so no RXRFTO. On the
 * frozen clock the timeout cannot race the frame: the frame lands at the
 * start's own tick, the clock is then moved to the timeout's, and
 * nothing may have been raised. The frame is processed only after, so
 * that a receiver the good-frame branch re-enables counts its own
 * timeout from there, not from the start.
 */
static const char *
rx_frame_beats_timeout_frozen(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    uint32_t    st;

    fx_lock(f)->deliver = true;     /* the frame the steps before sent last */
    fx_unlock(f);

    evt_reset();
    dw1000_rx_set_timeout_preamble(dw, 0);
    dw1000_rx_set_timeout(dw, FWTO_UNITS);      /* ~20 ms */

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    /* The frame is a datagram the medium sent after its reply: its edge
     * is the only one there can be, the clock standing still. Nothing
     * else is delivered from here, so a re-enabled receiver hears
     * nothing. */
    if (!sim_wait_line(f)) {
	why = "no interrupt for the frame";
	goto done;
    }
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    advance(f, FWTO_TICKS);
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (st & DW1000_FLG_SYS_STATUS_RXRFTO) {
	why = "the timeout fired even though a frame arrived";
	goto done;
    }
    if (line_state(NULL)) {
	why = "the line rose again by the timeout's tick";
	goto done;
    }

    dw1000_process_events(dw);
    if (!evt.rx_ok)
	why = "the rx_ok callback was not called";
    else if (evt.rx_timeout)
	why = "the timeout was reported even though a frame arrived";

done:
    dw1000_rx_set_timeout(dw, 0);
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_rx_frame_beats_timeout(dw1000_t *dw, struct fx *f)
{
    return frozen(rx_frame_beats_timeout_frozen, dw, f);
}

/* How long the wire holds back the frame of step_late_frame_round_trip:
 * long enough that the step, even on a loaded machine, has turned the
 * receiver off before the frame arrives. */
#define LATE_FRAME_MS   300

/* One pass of step_late_frame_round_trip: a reception whose frame comes
 * only after the start's reply, then the receiver turned off, with or
 * without the round trip first, then the next reception as the next
 * step would start it. *heard says whether that one was handed a frame,
 * waited for until it is reported or the wait is over, whatever else
 * raises the line meanwhile. The medium's knobs are put back on every
 * way out.
 */
static const char *
late_frame_pass(dw1000_t *dw, struct fx_wire *w, bool round_trip,
		bool *heard)
{
    struct fx_wire_policy *p;
    const char            *why = NULL;

    *heard = false;
    if (fx_wire_counts(w).tx == 0)
	return "the medium holds no frame from an earlier send";
    p = fx_wire_lock(w);
    p->deliver           = true;
    p->rx_frame_delay_ms = LATE_FRAME_MS;
    fx_wire_unlock(w);

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    /* The start has its reply and the frame is still in the medium. */
    p = fx_wire_lock(w);
    p->deliver           = false;
    p->rx_frame_delay_ms = 0;
    fx_wire_unlock(w);
    /* The round trip: an RXENAB written raw, whose RX_CONFIG the server
     * answers. dw1000_rx_start() over the listening receiver writes
     * none. */
    if (round_trip)
	_dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
			    DW1000_FLG_SYS_CTRL_RXENAB);
    dw1000_txrx_off(dw);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the next reception";
	goto done;
    }
    *heard = wait_for(dw, &evt.rx_ok, 3 * LATE_FRAME_MS);

done:
    p = fx_wire_lock(w);
    p->deliver           = false;
    p->rx_frame_delay_ms = 0;
    fx_wire_unlock(w);
    dw1000_txrx_off(dw);
    return why;
}

/* A round trip before a TRXOFF, for a frame that may still be in the
 * medium. Here the wire's server holds one back past the start's reply,
 * answering nothing meanwhile, so it is late on every run. Without the
 * round trip, the next reception must be handed that frame: this is
 * what shows it was late. With it, the start returns only once the
 * frame has landed, the medium's datagrams being handled in order, the
 * TRXOFF drops it, and the next reception must hear nothing.
 */
static const char *
step_late_frame_round_trip(dw1000_t *dw, struct fx_wire *w)
{
    const char *why;
    bool        heard;

    if ((why = late_frame_pass(dw, w, false, &heard)) != NULL)
	return why;
    if (!heard)
	return "without the round trip, the frame held past the start's"
	       " reply did not reach the next reception: it was not late";

    if ((why = late_frame_pass(dw, w, true, &heard)) != NULL)
	return why;
    if (heard)
	return "with the round trip, the late frame still reached the next"
	       " reception";

    return NULL;
}

/* A delayed receive whose turn-on time has gone by: HPDWARN, and the
 * driver falls back to an immediate start (returning 1) unless told to
 * stay idle. On the frozen clock the turn-on time is 5 ms behind the
 * clock to the tick, and told to stay idle the receiver never asks the
 * medium for anything.
 */
static const char *
rx_delayed_late_frozen(dw1000_t *dw, struct fx *f)
{
    uint64_t dx;
    unsigned before, after;

    fx_lock(f)->deliver = false;
    fx_unlock(f);
    before = fx_counts(f).rx_config;

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);

    dx = (dw1000_get_system_time(dw) - MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    dw1000_txrx_set_time(dw, dx);

    if (dw1000_rx_start(dw, DW1000_RX_DELAYED_START |
			    DW1000_RX_IDLE_ON_DELAY_ERROR) != -1) {
	dw1000_txrx_off(dw);
	return "a delayed receive programmed in the past was accepted";
    }
    dw1000_txrx_off(dw);

    after = fx_counts(f).rx_config;
    if (after != before)
	return "the refused delayed receive asked the medium to receive";

    return NULL;
}

static const char *
step_rx_delayed_late(dw1000_t *dw, struct fx *f)
{
    return frozen(rx_delayed_late_frozen, dw, f);
}

/* A delayed receive that is in time: the receiver must not turn on
 * before the programmed moment. On the frozen clock it turns on at the
 * programmed time with its low nine bits cleared, to the tick: one tick
 * short of it the medium has been asked for nothing, at it for one
 * reception. Counted from the sim's clock, read to the tick: SYS_TIME
 * reads it with its nine low bits clear (UM 7.2.8).
 */
static const char *
rx_delayed_frozen(dw1000_t *dw, struct fx *f)
{
    uint64_t    now, dx;
    int64_t     ahead;
    unsigned    before, count;
    int         rc;
    const char *why = NULL;

    fx_lock(f)->deliver = false;
    fx_unlock(f);
    before = fx_counts(f).rx_config;

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);

    now   = fx_now(f);
    dx    = (now + MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    ahead = delta(now, dx & ~0x1FFull);
    dw1000_txrx_set_time(dw, dx);

    rc = dw1000_rx_start(dw, DW1000_RX_DELAYED_START |
			     DW1000_RX_IDLE_ON_DELAY_ERROR);
    if (rc != 0) {
	why = REASON("dw1000_rx_start returned %d for a receive programmed"
		     " 5 ms ahead", rc);
	goto done;
    }

    advance(f, (uint64_t)ahead - 1);
    count = fx_counts(f).rx_config;
    if (count != before) {
	why = "the receiver turned on a tick before its programmed time";
	goto done;
    }

    advance(f, 1);
    count = fx_counts(f).rx_config;
    if (count != before + 1)
	why = REASON("the medium was asked for %u receptions at the"
		     " programmed time, want 1", count - before);

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_rx_delayed(dw1000_t *dw, struct fx *f)
{
    return frozen(rx_delayed_frozen, dw, f);
}

/* A delayed receive's preamble timeout counts from DX_TIME, the instant
 * the receiver turns on (UM 7.2.40.9), not from when the model got round
 * to turning it on. On the frozen clock one advance from the command
 * straight to a tick short of DX_TIME plus the period leaves RXPTO clear,
 * and one more tick sets it: a model counting from its own processing
 * would set it a whole period after that.
 */
static const char *
rx_delayed_timeout_frozen(dw1000_t *dw, struct fx *f)
{
    uint64_t    now, dx;
    int64_t     ahead;
    uint32_t    st;
    const char *why = NULL;

    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);               /* RXRFTO out of the way */
    dw1000_rx_set_timeout_preamble(dw, RXPTO_PRETOC);

    now   = dw1000_get_system_time(dw);
    dx    = (now + MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    ahead = delta(now, dx & ~0x1FFull);
    dw1000_txrx_set_time(dw, dx);

    if (dw1000_rx_start(dw, DW1000_RX_DELAYED_START |
			    DW1000_RX_IDLE_ON_DELAY_ERROR) != 0) {
	why = "dw1000_rx_start refused a receive programmed 5 ms ahead";
	goto done;
    }

    advance(f, (uint64_t)ahead + RXPTO_TICKS - 1);
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (st & DW1000_FLG_SYS_STATUS_RXPTO) {
	why = "RXPTO set a tick before DX_TIME plus its period";
	goto done;
    }

    advance(f, 1);
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(st & DW1000_FLG_SYS_STATUS_RXPTO))
	why = REASON("RXPTO not set at DX_TIME plus %" PRIu64 " ticks"
		     " (SYS_STATUS 0x%08" PRIx32 "): the timeout did not"
		     " count from DX_TIME", RXPTO_TICKS, st);
    else if (!sim_wait_irq(dw, f))
	why = "no interrupt for the delayed receive's preamble timeout";

done:
    dw1000_txrx_off(dw);
    dw1000_rx_set_timeout_preamble(dw, 0);
    return why;
}

static const char *
step_rx_delayed_timeout(dw1000_t *dw, struct fx *f)
{
    return frozen(rx_delayed_timeout_frozen, dw, f);
}


/* WAIT4RESP: the chip turns its own receiver on at the end of a
 * transmission, and the receive timeout counts from that moment.
 *
 * This is the path a two-way ranging exchange rests on, and the reason
 * it matters is latency: with WAIT4RESP the receiver is listening at the
 * end of the sender's own frame, with no software in between. A
 * responder that answers in under a millisecond will be missed by a host
 * that re-arms the receiver from its transmit-complete callback, and
 * heard by one that set WAIT4RESP, so a model that quietly required
 * the software path would let an exchange pass in emulation that fails
 * on a fast link, or fail one that works.
 *
 * Two claims: the receiver comes on without dw1000_rx_start() being
 * called, and the frame wait timeout starts at that turn-on (UM 7.2.14,
 * "each time the receiver is enabled").
 *
 * On the frozen clock the completion, and so the turn-on, lands at the
 * send's own tick: nothing one tick short of the timeout's period,
 * RXRFTO and the line at it.
 */
static const char *
wait4resp_frozen(dw1000_t *dw, struct fx *f)
{
    unsigned    rxcfg_before;
    uint64_t    started, rose;
    uint32_t    st;

    fx_lock(f)->deliver = false;                 /* nobody answers */
    fx_unlock(f);
    rxcfg_before = fx_counts(f).rx_config;

    evt_reset();
    dw1000_rx_set_timeout_preamble(dw, 0);
    dw1000_rx_set_timeout(dw, FWTO_UNITS);      /* ~20 ms */

    started = dw1000_get_system_time(dw);

    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_RESPONSE_EXPECTED) != 0)
	return "dw1000_tx_send refused a send with a response expected";

    if (!sim_wait_irq(dw, f))
	return "no interrupt for the transmission";
    if (!evt.tx_done)
	return "the tx_done callback was not called";

    /* The receiver is on now, and nothing asked it to be: no RX_CONFIG
     * was sent, because this turn-on happens inside the model as it
     * takes the send's completion, and asks the medium for nothing.
     */
    if (fx_counts(f).rx_config != rxcfg_before)
	return "the model asked the medium to start receiving; a WAIT4RESP"
	       " turn-on must not send RX_CONFIG";

    /* Nobody answers, so the frame wait timeout must end it, which it
     * can only do if the turn-on armed it: otherwise the host waits for
     * ever here.
     */
    evt_reset();
    advance(f, FWTO_TICKS - 1);
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (st & DW1000_FLG_SYS_STATUS_RXRFTO)
	return REASON("RXRFTO set a tick before %d units of 65536 ticks"
		      " from the turn-on, %" PRIu64 " ticks", FWTO_UNITS,
		      FWTO_TICKS);
    if (line_state(NULL))
	return "the line rose a tick before the frame wait timeout";

    advance(f, 1);
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(st & DW1000_FLG_SYS_STATUS_RXRFTO))
	return REASON("RXRFTO not set %" PRIu64 " ticks after the turn-on"
		      " (SYS_STATUS 0x%08" PRIx32 "): the turn-on did not"
		      " start the timeout", FWTO_TICKS, st);
    if (!line_state(&rose))
	return "no interrupt for the frame wait timeout after WAIT4RESP";
    if (delta(started, rose) != (int64_t)FWTO_TICKS)
	return REASON("RXRFTO raised the line %" PRId64 " ticks after the"
		      " send, want %" PRIu64, delta(started, rose),
		      FWTO_TICKS);

    if (!sim_wait_irq(dw, f))
	return "no interrupt for the frame wait timeout after WAIT4RESP";
    if (!evt.rx_timeout)
	return "the rx_timeout callback was not called";
    if (!(evt.rx_timeout_status & DW1000_FLG_SYS_STATUS_RXRFTO))
	return REASON("RXRFTO not in the status (0x%08" PRIx32 ")",
		      evt.rx_timeout_status);

    dw1000_rx_set_timeout(dw, 0);
    return NULL;
}

static const char *
step_wait4resp(dw1000_t *dw, struct fx *f)
{
    return frozen(wait4resp_frozen, dw, f);
}

/* A polling host acknowledges a delayed send with
 * dw1000_tx_clear_status_done(), and dw1000_process_events() never
 * runs. The TX clock the send forced on (Errata 1.4 3.1, TX-1) must be
 * released by that acknowledgement, as the TXFRS branch of the pass
 * releases it: PMSC_CTRL0's TXCLKS back to 0, automatic sequencing.
 * Left forced, the transmitter's clock runs on after every polled
 * delayed send.
 *
 * On the frozen clock the send is programmed 5 ms ahead and goes out
 * when the clock is moved to it; its completion is a datagram, polled
 * for as the polling host polls.
 */
static const char *
polled_delayed_ack_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    uint64_t    now, dx;
    int64_t     ahead;
    uint8_t     ctrl0;
    int         rc;

    sim_cfgp->rx_keep_on = 0;                       /* manual policy */

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    dw1000_txrx_off(dw);
    evt_reset();

    now   = dw1000_get_system_time(dw);
    dx    = (now + MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    ahead = delta(now, dx & ~0x1FFull);
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    dw1000_txrx_set_time(dw, dx);
    rc = dw1000_tx_start(dw, DW1000_TX_DELAYED_START);
    if (rc != 0) {
	why = "dw1000_tx_start refused a send programmed 5 ms ahead";
	goto done;
    }
    if (!dw->tx_clk_forced) {
	why = "the delayed send did not force the TX clock on";
	goto done;
    }

    advance(f, (uint64_t)ahead);
    if (!dw1000_tx_is_status_done(dw)) {
	why = "the delayed send did not complete";
	goto done;
    }
    dw1000_tx_clear_status_done(dw);            /* the polling host's ack */

    ctrl0 = _dw1000_reg_read8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0);
    if ((ctrl0 & DW1000_MSK_PMSC_CTRL0_TXCLKS) != 0 || dw->tx_clk_forced) {
	why = REASON("PMSC_CTRL0 is 0x%02x and tx_clk_forced %u after the"
		      " polled acknowledgement: the TX clock stays forced on",
		      (unsigned)ctrl0, (unsigned)dw->tx_clk_forced);
	goto done;
    }

done:
    dw1000_txrx_off(dw);
    return why;
}

/* rx_keep_on, a host that polls: its acknowledgement of a send's
 * completion (dw1000_tx_clear_status_done()) is where the send ends for
 * it, no pass running, and the receiver the policy keeps on must be back
 * then, as a pass would have put it back. */
static const char *
polled_ack_keeps_on_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    unsigned    pmsc;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);

    sim_cfgp->rx_keep_on = 1;
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }
    if (!dw1000_tx_is_status_done(dw)) {
	why = "the send did not complete";
	goto done;
    }
    dw1000_tx_clear_status_done(dw);            /* the polling host's ack */
    pmsc = sys_state_pmsc(dw);
    if ((pmsc != 5) && (pmsc != 3))
	why = REASON("PMSC reads %u after the polled acknowledgement (state"
		     " %u, rx_want %u): the receiver kept on is down, and no"
		     " pass is coming", pmsc, dw->state, dw->rx_want);

done:
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_polled_ack_keeps_on(dw1000_t *dw, struct fx *f)
{
    return frozen(polled_ack_keeps_on_frozen, dw, f);
}

static const char *
step_polled_delayed_ack_releases_tx_clock(dw1000_t *dw, struct fx *f)
{
    return frozen(polled_delayed_ack_frozen, dw, f);
}

/* A polling host acknowledges an RX timeout with
 * dw1000_rx_clear_status_done(), and dw1000_process_events() never
 * runs. The receiver reset UM 4.1.6 asks for after an error or a
 * timeout must be applied there, as the timeout branch of the pass
 * applies it, or the next frame received can carry a wrong timestamp.
 *
 * The model keeps PMSC's SOFTRESET byte as written and does nothing
 * with it, so the reset is seen there: the byte is set to 0xE0, the
 * receiver held in reset, before the acknowledgement, and the 0xF0 of
 * the reset's release must be read back after it.
 */
static const char *
step_polled_rx_timeout_ack_resets_receiver(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    uint32_t    status;
    uint8_t     softreset;

    sim_cfgp->rx_keep_on = 0;                       /* manual policy */

    fx_lock(f)->deliver = false;
    fx_unlock(f);

    dw1000_txrx_off(dw);
    evt_reset();
    dw1000_rx_set_timeout_preamble(dw, 0);      /* RXPTO out of the way */
    dw1000_rx_set_timeout(dw, 19500);           /* ~20 ms, 1.026 us units */

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    advance(f, MSEC(25));
    if (!sim_wait_line(f)) {
	why = "no interrupt for the frame wait timeout";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXRFTO)) {
	why = REASON("RXRFTO not in the status (0x%08" PRIx32 ")", status);
	goto done;
    }

    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xE0);
    dw1000_rx_clear_status_done(dw);            /* the polling host's ack */

    softreset = _dw1000_reg_read8(dw, DW1000_REG_PMSC,
				  DW1000_OFF_PMSC_CTRL0_SOFTRESET);
    if (softreset != 0xF0 && !dw->rx_reset_due) {
	why = REASON("SOFTRESET is 0x%02x after the polled acknowledgement"
		      " and no reset is owed: the receiver was not reset",
		      (unsigned)softreset);
	goto done;
    }

done:
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xF0);
    dw1000_rx_set_timeout(dw, 0);
    dw1000_txrx_off(dw);
    return why;
}

/* RXAUTR set and a preamble detection timeout programmed, no receiver
 * kept on. UM 7.2.6 (p. 73) excepts only the frame wait timeout from
 * RXAUTR's re-enable, and UM 4.1.5 (p. 34) lists RXPTO as a failure, so
 * after RXPTO the chip hunts for preamble again. The driver's state
 * must say so too, whoever takes the timeout: @p polled, a polling
 * host's dw1000_rx_clear_status_done(); otherwise the event pass, which
 * takes the receiver down itself and so books it down.
 */
static const char *
rxpto_rxauto_books_receiver(dw1000_t *dw, struct fx *f, bool polled)
{
    const uint32_t sys_cfg = dw->reg.sys_cfg;
    const char    *why = NULL;
    uint32_t       status;
    unsigned       pmsc;
    bool           chip_up, state_up;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_txrx_off(dw);

    /* RXAUTR on the chip, as dw1000_initialise() sets it for cfg rxauto */
    sim_cfgp->rxauto = 1;
    dw->reg.sys_cfg |= DW1000_FLG_SYS_CFG_RXAUTR;
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE,
			dw->reg.sys_cfg);
    dw1000_rx_set_timeout(dw, 0);               /* RXRFTO out of the way */
    dw1000_rx_set_timeout_preamble(dw, RXPTO_PRETOC);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    advance(f, RXPTO_TICKS);
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    pmsc   = sys_state_pmsc(dw);
    if (!(status & DW1000_FLG_SYS_STATUS_RXPTO) ||
	((pmsc != 5) && (pmsc != 3))) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " and PMSC %u at the"
		     " preamble detection timeout: the chip did not re-enable"
		     " after RXPTO, the case under test never arose",
		     status, pmsc);
	goto done;
    }

    if (polled) {
	dw1000_rx_clear_status_done(dw);        /* the polling host's ack */
    } else if (!sim_wait_irq(dw, f) || !evt.rx_timeout) {
	why = "no pass reported the preamble detection timeout";
	goto done;
    }

    pmsc     = sys_state_pmsc(dw);
    chip_up  = (pmsc == 5) || (pmsc == 3);
    state_up = dw->state != DW1000_STATE_IDLE;
    if (chip_up != state_up)
	why = REASON("dw->state %u and PMSC %u once the RXPTO is taken%s:"
		     " the state says the receiver is %s, the chip has it %s",
		     (unsigned)dw->state, pmsc,
		     polled ? " by dw1000_rx_clear_status_done()" : " by the pass",
		     state_up ? "up" : "down", chip_up ? "up" : "down");

done:
    sim_cfgp->rxauto = 0;
    dw->reg.sys_cfg  = sys_cfg;
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE, sys_cfg);
    dw1000_rx_set_timeout_preamble(dw, 0);
    dw1000_txrx_off(dw);
    evt_reset();
    return why;
}

static const char *
step_polled_rxpto_rxauto_keeps_receiver(dw1000_t *dw, struct fx *f)
{
    return rxpto_rxauto_books_receiver(dw, f, true);
}

static const char *
step_pass_rxpto_rxauto_books_receiver(dw1000_t *dw, struct fx *f)
{
    return rxpto_rxauto_books_receiver(dw, f, false);
}

/* Create and tear down a model over and over.
 *
 * Every other step here creates one model and destroys it at exit, so
 * the shutdown path runs once per process and never in the state a
 * caller that loops through configurations puts it in. That caller
 * exists (a transmit power sweep builds a model per setting), and a
 * thread left behind each time would surface as a failure to create the
 * nth one, a long way from the call that leaked the first.
 *
 * So: full cycles, each with a deadline armed and a frame on its way, so
 * that the join has something to race rather than a thread already
 * parked on its condition variable.
 *
 * The assertion is on growth, not on equality. A joined thread's entry
 * lingers briefly on FreeBSD, so the count after a cycle is not reliably
 * the count before it; what cannot happen is the count rising with the
 * iteration count, which is what a leak looks like.
 */
#define LIFECYCLE_ROUNDS        30

static const char *
step_lifecycle(dw1000_t *dw, struct fx_wire *w)
{
    int before, after;

    (void)dw;

    fx_wire_lock(w)->deliver = false;
    fx_wire_unlock(w);

    before = thread_count();

    for (int i = 0 ; i < LIFECYCLE_ROUNDS ; i++) {
	struct dw1000_emulation *em;
	rsvc_t                  *rs;
	dw1000_t                 d;
	struct dw1000_ioline     irq   = { .line = DW1000_IOLINE_IRQ   };
	struct dw1000_ioline     reset = { .line = DW1000_IOLINE_RESET };
	dw1000_spi_driver_t      sp;
	dw1000_config_t          cfg;

	if ((rs = rsvc_open((char *)fx_wire_path(w), (char *)"lifecycle",
			    NULL)) == NULL)
	    return REASON("rsvc_open failed on round %d", i);

	/* No line callback: these models are not being watched, and the
	 * one the rest of the file uses belongs to the other model.
	 */
	em = dw1000_emulation_create(rs, NULL, NULL);

	memset(&sp, 0, sizeof(sp));
	memset(&cfg, 0, sizeof(cfg));
	cfg.spi              = &sp;
	cfg.irq              = &irq;
	cfg.reset            = &reset;
	cfg.lde_loading      = 1;
	cfg.tx_antenna_delay = 16436;
	cfg.rx_antenna_delay = 16436;
	irq.emulation   = em;
	reset.emulation = em;
	sp.emulation    = em;

	dw1000_init(&d, &cfg);
	dw1000_hardreset(&d);
	if (dw1000_initialise(&d) != 0)
	    return REASON("dw1000_initialise failed on round %d", i);
	if (dw1000_configure(&d, &radio) != 0)
	    return REASON("dw1000_configure failed on round %d", i);

	/* Something for the teardown to race: a receive timeout counting
	 * down, and a delayed send whose deadline is close enough that
	 * it may well fire while we are tearing down.
	 */
	dw1000_rx_set_timeout(&d, 19500);
	dw1000_rx_start(&d, DW1000_RX_IMMEDIATE);

	dw1000_tx_write_frame_data(&d, (uint8_t *)payload, PAYLOAD_LEN, 0);
	dw1000_tx_fctrl(&d, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
	dw1000_txrx_set_time(&d,
	    (dw1000_get_system_time(&d) + USEC(800)) &
	    ((1ull << DW1000_TIME_CLOCK_BITS) - 1));
	dw1000_txrx_off(&d);
	dw1000_tx_start(&d, DW1000_TX_DELAYED_START);

	dw1000_emulation_stop(em);
	rsvc_close(rs);
	dw1000_emulation_destroy(em);
	rsvc_free(rs);
    }

    after = thread_count();

    if (before < 0 || after < 0)
	return NULL;            /* no counter on this platform */

    /* Slack for the entries of just-joined threads, which is a constant;
     * a leak would be LIFECYCLE_ROUNDS of them.
     */
    if (after > before + 4)
	return REASON("thread count went from %d to %d over %d create and"
		      " destroy cycles", before, after, LIFECYCLE_ROUNDS);

    return NULL;
}


/* A server that does not answer is an error, not a hang.
 *
 * Every call a node makes is a request with a reply, and a server that
 * has stopped, or that does not recognise a service type, which is
 * what an older server does with a newer node, leaves nothing to wake
 * the caller. That used to block the node for ever, and because a node's
 * work happens on these calls, for ever meant the run was over with no
 * indication why. The wait is bounded now.
 *
 * Two things are checked, and the second matters as much as the first: 
 * that the call comes back at all, and that it comes back no sooner than
 * the bound. A call that failed instantly would also "not hang", and
 * would be a far worse bug: it would abandon replies that were merely
 * in flight.
 */
static const char *
step_unanswered_call(dw1000_t *dw, struct fx_wire *w)
{
    struct fx_wire_policy *p;
    struct timespec        t0, t1;
    double                 waited_ms;
    uint8_t                frame[FRAME_LEN];
    const uint16_t         fcs = crc16_ccitt(payload, PAYLOAD_LEN);

    p = fx_wire_lock(w);
    p->deliver = false;
    p->swallow = true;
    fx_wire_unlock(w);

    /* 200 ms rather than the 5 s default: the bound is what is under
     * test, not its size, and a test should not take five seconds to
     * prove a timeout works.
     */
    rsvc_set_reply_timeout(g_rsvc, 200);

    clock_gettime(CLOCK_REALTIME, &t0);
    dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    clock_gettime(CLOCK_REALTIME, &t1);

    waited_ms = (double)(t1.tv_sec - t0.tv_sec) * 1000.0
	      + (double)(t1.tv_nsec - t0.tv_nsec) / 1000000.0;

    fx_wire_lock(w)->swallow = false;
    fx_wire_unlock(w);
    rsvc_set_reply_timeout(g_rsvc, 5000);

    if (waited_ms < 150.0)
	return REASON("the call came back after %.0f ms, before its 200 ms"
		      " bound: a reply still in flight would have been"
		      " abandoned", waited_ms);
    if (waited_ms > 3000.0)
	return REASON("the call took %.0f ms against a 200 ms bound",
		      waited_ms);

    /* And the model is usable again: the unanswered call left it idle,
     * and the unreachable latch cleared when the server answered the
     * next one. Without that, one stall would silence the node for the
     * rest of the run. The wire has carried no send of this node's, so
     * the frame is queued rather than looped back.
     */
    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]     = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);
    fx_wire_queue_rx(w, frame, sizeof(frame));

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "the receiver could not be restarted after a timed-out call";
    const bool got = wait_irq(dw, IRQ_TIMEOUT_MS) && evt.rx_ok;

    /* Delivery and the receiver off whether or not the frame came: left
     * on, frames keep arriving into the next steps, and a double
     * buffered receiver overruns. */
    fx_wire_lock(w)->deliver = false;
    fx_wire_unlock(w);
    dw1000_txrx_off(dw);
    if (!got)
	return "no frame after the server started answering again";
    return NULL;
}


/* A reply that arrives after its call gave up is dropped, not fatal.
 *
 * A server that stalls once and recovers answers a request its caller
 * has already abandoned. The reply matches no waiter: the node must
 * discard it, and carry on, since an assertion there takes the whole
 * node down for a delay the model itself expects.
 */
static const char *
step_late_reply(dw1000_t *dw, struct fx_wire *w)
{
    const unsigned         bound_ms = 150, late_ms = 400;
    struct fx_wire_policy *p;

    p = fx_wire_lock(w);
    p->deliver       = false;
    p->reply_late_ms = late_ms;
    fx_wire_unlock(w);

    rsvc_set_reply_timeout(g_rsvc, bound_ms);
    dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    rsvc_set_reply_timeout(g_rsvc, 5000);

    /* Long enough for the late reply to reach the node and be read. */
    usleep((late_ms + 300) * 1000);

    fx_wire_lock(w)->reply_late_ms = 0;
    fx_wire_unlock(w);

    /* Still alive, and the connection still serves calls. */
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "the receiver could not be restarted after a late reply";
    dw1000_txrx_off(dw);
    return NULL;
}


/* The rendezvous of step_send_stays_on_its_thread(), at file scope: an
 * input that read the gap hook before the step cleared it may still call
 * it after the step has returned. Guarded by its lock. */
static struct {
    pthread_mutex_t lock;
    pthread_cond_t  cond;
    pthread_t       host;
    struct fx_wire *w;
    bool            armed;       /* the host has not parked yet */
    bool            parked;      /* the host is in its gap, frame taken */
    bool            other;       /* another thread called the hook then */
    bool            other_frame; /* and was about to send a frame */
    unsigned        tx_at_park;  /* the wire's sends as the host parked */
    unsigned        tx_at_release; /* the same, as the host went on */
} gap = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .cond = PTHREAD_COND_INITIALIZER,
};

/* The gap hook. The host parks in the gap of the input that sends its
 * frame, sends the rsvc reader one datagram, and waits for the reader's
 * own call of the hook, made after the reader's hold and before its
 * send; then goes on. Any other call is recorded once, while the host is
 * parked, and returns. */
static void
gap_rendezvous(void *arg, bool frame)
{
    struct timespec until;
    const uint8_t   one[2] = { 0, 0 };

    (void)arg;
    pthread_mutex_lock(&gap.lock);
    if (!pthread_equal(pthread_self(), gap.host)) {
	if (gap.parked && !gap.other) {
	    gap.other       = true;
	    gap.other_frame = frame;
	    pthread_cond_broadcast(&gap.cond);
	}
	pthread_mutex_unlock(&gap.lock);
	return;
    }
    if (!gap.armed || !frame) {
	pthread_mutex_unlock(&gap.lock);
	return;
    }
    gap.armed      = false;
    gap.parked     = true;
    gap.tx_at_park = fx_wire_counts(gap.w).tx;
    pthread_mutex_unlock(&gap.lock);

    // Any datagram the reader takes is an input, and calls the hook.
    fx_wire_send_rx(gap.w, one, sizeof(one));

    // A bound, should the reader never call: the step then fails.
    clock_gettime(CLOCK_REALTIME, &until);
    until.tv_sec += IRQ_TIMEOUT_MS / 1000;
    pthread_mutex_lock(&gap.lock);
    while (!gap.other)
	if (pthread_cond_timedwait(&gap.cond, &gap.lock, &until) != 0)
	    break;
    gap.tx_at_release = fx_wire_counts(gap.w).tx;
    gap.parked        = false;
    pthread_mutex_unlock(&gap.lock);
}

/* The host's frame leaves on the host's thread. The rsvc reader runs an
 * input while the host's start has taken its frame and not yet sent it;
 * the reader must send nothing: rsvc_i() on the reader waits for a reply
 * only the reader reads, stalls for the reply timeout, and the node goes
 * idle with the send never completed. */
static const char *
step_send_stays_on_its_thread(dw1000_t *dw, struct fx_wire *w)
{
    const uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);
    uint8_t        frame[FRAME_LEN];
    const char    *why = NULL;
    uint32_t       st;
    unsigned       tx_after;
    int            rc;

    // A stolen frame costs this bound, not the 5 s default.
    rsvc_set_reply_timeout(g_rsvc, 200);
    fx_wire_lock(w)->deliver = false;
    fx_wire_unlock(w);
    dw1000_txrx_off(dw);
    evt_reset();

    pthread_mutex_lock(&gap.lock);
    gap.host   = pthread_self();
    gap.w      = w;
    gap.armed  = true;
    gap.parked = gap.other = gap.other_frame = false;
    pthread_mutex_unlock(&gap.lock);

    dw1000_emulation_gap_hook(wire_emup, gap_rendezvous, NULL);
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    dw1000_emulation_gap_hook(wire_emup, NULL, NULL);
    tx_after = fx_wire_counts(w).tx;

    pthread_mutex_lock(&gap.lock);
    const bool     parked     = !gap.armed;
    const bool     other      = gap.other;
    const bool     stolen     = gap.other_frame;
    const unsigned at_park    = gap.tx_at_park;
    const unsigned at_release = gap.tx_at_release;
    pthread_mutex_unlock(&gap.lock);

    if (rc != 0) {
	why = "the send was refused";
	goto done;
    }
    if (!parked) {
	why = "the host never parked: its start sent no frame";
	goto done;
    }
    if (!other) {
	why = "no other thread called the hook while the host was parked";
	goto done;
    }
    if (stolen) {
	why = "the reader's call was about to send a frame: the host's";
	goto done;
    }
    if (at_release != at_park) {
	why = "the frame reached the wire while the host was parked";
	goto done;
    }
    if (tx_after != at_park + 1) {
	why = REASON("the wire saw %u sends from the host's start, not 1",
		     tx_after - at_park);
	goto done;
    }

    // The completion, before the driver processes it.
    if (!wait_line(IRQ_TIMEOUT_MS)) {
	why = "no interrupt for the send's completion";
	goto done;
    }
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(st & DW1000_FLG_SYS_STATUS_TXFRS)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " after the completion:"
		     " TXFRS not set", st);
	goto done;
    }
    if (sys_state_pmsc(dw) != 1) {
	why = REASON("PMSC reads %u after the completion, not 1 (IDLE)",
		     sys_state_pmsc(dw));
	goto done;
    }
    dw1000_process_events(dw);

    // A second send starts, and completes.
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "a second send was refused";
	goto done;
    }
    if (!wait_for(dw, &evt.tx_done, IRQ_TIMEOUT_MS)) {
	why = "the second send did not complete";
	goto done;
    }

    // The medium is not lost: a later frame is still heard.
    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]     = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);
    fx_wire_queue_rx(w, frame, sizeof(frame));
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	why = "the receiver could not be started after the send";
    else if (!wait_for(dw, &evt.rx_ok, IRQ_TIMEOUT_MS))
	why = "no frame heard after the send: the medium was lost";

done:
    dw1000_txrx_off(dw);
    rsvc_set_reply_timeout(g_rsvc, 5000);
    return why;
}



/* The medium server disappears while the node is still running.
 *
 * This is not a corner case; it is how every simulation ends. The
 * simulator takes its socket away and its nodes carry on for a moment,
 * transmitting into a path that is no longer there. The model used to
 * abort on that (an assert on a failed writev inside rsvc, and an
 * EMU_FATAL on a failed RX_CONFIG), so an orderly shutdown produced
 * what looked like a crash, after the run's work was already done and
 * with nothing useful in it. Observed in spank's simulation, where it
 * fired for two nodes out of ten in one run and none in the next.
 *
 * What should happen instead is what a radio does when there is nothing
 * on the other end: nothing. The send fails, it is reported once, and
 * the model goes back to idle rather than sitting in TX waiting for a
 * completion that cannot arrive.
 *
 * The assertion this step makes is simply that it finishes. An abort
 * takes the whole process with it, so a model that still aborted would
 * not reach the end of this function, let alone the steps after it.
 */
// How long the deadline thread may take to finish one more pass.
#define PASS_TIMEOUT_MS 2000

static const char *
step_medium_vanishes(dw1000_t *dw, struct fx_wire *w)
{
    struct fx_wire *w2;
    rsvc_t     *rs;
    struct dw1000_emulation *em;
    dw1000_t    d;
    struct dw1000_ioline irq   = { .line = DW1000_IOLINE_IRQ   };
    struct dw1000_ioline reset = { .line = DW1000_IOLINE_RESET };
    dw1000_spi_driver_t  sp;
    dw1000_config_t      cfg;
    uint64_t             dx;
    unsigned             ran;

    (void)dw; (void)w;

    /* A medium of its own, so that taking it away does not take the
     * one the other wire steps are using with it.
     */
    if ((w2 = fx_wire_start("vanish")) == NULL)
	return REASON("cannot start the second medium: %s", strerror(errno));

    if ((rs = rsvc_open((char *)fx_wire_path(w2), (char *)"vanish",
			NULL)) == NULL)
	return "rsvc_open failed against the second medium";

    em = dw1000_emulation_create(rs, NULL, NULL);
    memset(&sp, 0, sizeof(sp));
    memset(&cfg, 0, sizeof(cfg));
    cfg.spi = &sp; cfg.irq = &irq; cfg.reset = &reset;
    cfg.lde_loading = 1;
    cfg.tx_antenna_delay = 16436;
    cfg.rx_antenna_delay = 16436;
    irq.emulation = em; reset.emulation = em; sp.emulation = em;

    dw1000_init(&d, &cfg);
    dw1000_hardreset(&d);
    if (dw1000_initialise(&d) != 0)
	return "dw1000_initialise failed against the second medium";
    if (dw1000_configure(&d, &radio) != 0)
	return "dw1000_configure failed against the second medium";

    /* The server goes away, properly, which means the socket itself
     * and not merely its name. Unlinking the path is not enough: the
     * node's socket is *connected*, so the binding outlives the name and
     * sends keep succeeding. It is the endpoint's destruction, when the
     * server process exits, that makes a send fail, so that is what is
     * reproduced here.
     */
    fx_wire_vanish(w2);

    /* Each of these reached an abort before the fix: the transmit
     * through rsvc's assert on writev, the receive through the model's
     * EMU_FATAL on a failed RX_CONFIG.
     */
    dw1000_tx_send(&d, (uint8_t *)payload, PAYLOAD_LEN, DW1000_TX_IMMEDIATE);

    dw1000_txrx_off(&d);        /* a well-behaved host, as the driver is */
    dw1000_rx_start(&d, DW1000_RX_IMMEDIATE);

    /* And again, which is the part that says the model recovered rather
     * than merely survived: after a failed send or receive it must be
     * idle, not stuck in TX or RX refusing everything that follows. The
     * model asserts on a transmit started from anything but idle, so a
     * model that did not reset its state would abort right here.
     */
    dw1000_txrx_off(&d);
    dw1000_tx_send(&d, (uint8_t *)payload, PAYLOAD_LEN, DW1000_TX_IMMEDIATE);

    /* A delayed send, which the deadline thread fires into the medium
     * that is gone: the failure is a return value on that thread too,
     * and the model is idle after it. The wait is past the start time,
     * and then until the thread has run one more pass, the one that
     * fired the send and drained it.
     */
    dw1000_txrx_off(&d);
    dx = (dw1000_get_system_time(&d) + MSEC(5)) &
	 ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    dw1000_txrx_set_time(&d, dx);
    ran = dw1000_emulation_timer_actions(em);
    /* Accepted, or the deadline thread has nothing to fire. */
    if (dw1000_tx_send(&d, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_DELAYED_START) != 0)
	return "the delayed send was refused against the vanished medium";
    usleep(10 * 1000);
    (void)dw1000_emulation_timer_wait_actions(em, ran + 1, PASS_TIMEOUT_MS);

    dw1000_txrx_off(&d);
    dw1000_tx_send(&d, (uint8_t *)payload, PAYLOAD_LEN, DW1000_TX_IMMEDIATE);

    dw1000_emulation_stop(em);
    rsvc_close(rs);
    dw1000_emulation_destroy(em);
    rsvc_free(rs);
    fx_wire_stop(w2);

    return NULL;
}

/* rx_keep_on: dw1000_configure() turns the transceiver off (the SFD
 * hotfix's TRXOFF) and raises no event, so on a host that runs a pass
 * only when the interrupt line rises no pass follows it. The receiver
 * must be up when dw1000_configure() returns, or the host is deaf from
 * then on. A driver whose state still reads RX after that TRXOFF sees a
 * receiver already up and starts nothing. The frame the medium loops
 * back at that enable is received with no pass run by hand.
 */
static const char *
step_reconfigure_while_listening(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    /* A frame for the medium to loop back later. */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the frame did not complete";
	goto done;
    }

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    /* The medium hands its frame to a receiver enabled from here on:
     * only the enable dw1000_configure() makes gets it. */
    fx_lock(f)->deliver = true;
    fx_unlock(f);
    if (dw1000_configure(dw, &radio) != 0) {
	why = "dw1000_configure refused the radio";
	goto done;
    }

    /* No dw1000_process_events() here: only the line runs a pass. */
    if (!sim_wait_for(dw, f, &evt.rx_ok))
	why = REASON("no interrupt and no frame after dw1000_configure()"
		     " under rx_keep_on (state %u, rx_want %u, PMSC %u): the"
		     " receiver was not restarted, and no pass is due to",
		     (unsigned)dw->state, (unsigned)dw->rx_want,
		     sys_state_pmsc(dw));

done:
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* Without the policy: a dw1000_rx_start() over a delayed send still
 * waiting for its DX_TIME is recorded and answers 0. dw1000_configure()
 * then cancels the send, which raises no completion, so no pass is left
 * to honour the start: the receiver must be up when dw1000_configure()
 * returns. The frame the medium loops back at that enable is received
 * with no pass run by hand.
 */
static const char *
step_recorded_start_over_reconfigure(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    int         rc;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    /* A frame for the medium to loop back later. */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the frame did not complete";
	goto done;
    }

    evt_reset();
    dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) + MSEC(300)) &
			 ((1ull << DW1000_TIME_CLOCK_BITS) - 1));
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_DELAYED_START) != 0) {
	why = "the delayed send was refused";
	goto done;
    }
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if ((rc != 0) || (dw->rx_want != DW1000_RX_WANT_ONCE)) {
	why = REASON("dw1000_rx_start over the send answered %d, rx_want %u:"
		     " not recorded, the case under test never arose", rc,
		     (unsigned)dw->rx_want);
	goto done;
    }

    /* The medium hands its frame to a receiver enabled from here on:
     * only the enable dw1000_configure() makes gets it. */
    fx_lock(f)->deliver = true;
    fx_unlock(f);
    if (dw1000_configure(dw, &radio) != 0) {
	why = "dw1000_configure refused the radio";
	goto done;
    }
    advance(f, MSEC(400));

    /* No dw1000_process_events() here: only the line runs a pass. */
    if (!sim_wait_for(dw, f, &evt.rx_ok))
	why = REASON("no frame after dw1000_configure() cancelled the send"
		     " (state %u, rx_want %u, PMSC %u, tx_done %d): the start"
		     " recorded over it was never made",
		     (unsigned)dw->state, (unsigned)dw->rx_want,
		     sys_state_pmsc(dw), evt.tx_done ? 1 : 0);

done:
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    return why;
}

/* A dw1000_rx_start() over a standing, unprocessed completion takes the
 * transmitter over as a send does: no tx_done comes for that frame, so
 * dw1000_tx_get_consumed() must count it, or a host adding the two
 * counts up misses a frame that went out. A second send follows before
 * any pass, so that the first one's completion has no pass of its own
 * to be reported by.
 *
 * On the frozen clock nothing here is timed: the completions are
 * datagrams, waited for by their effect on the chip.
 */
static const char *
completion_overtaken_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why      = NULL;
    uint32_t    consumed = dw1000_tx_get_consumed(dw);
    uint32_t    taken;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the send's completion";
	goto done;
    }
    /* The completion stands, unprocessed. */
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the second send was refused";
	goto done;
    }
    (void)sim_wait_for(dw, f, &evt.tx_done);

    taken = dw1000_tx_get_consumed(dw) - consumed;
    if (taken + (evt.tx_done ? 1u : 0u) != 2)
	why = REASON("%" PRIu32 " completions counted as taken over and"
		     " %d tx_done for the two frames that went out",
		     taken, evt.tx_done ? 1 : 0);

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_completion_overtaken_by_rx_start(dw1000_t *dw, struct fx *f)
{
    return frozen(completion_overtaken_frozen, dw, f);
}

/* The status word of the sim node @p dw of @p f, read without processing
 * once everything due now has run: nothing changes it later unless the
 * step runs the sim on. */
static uint32_t
sim_wait_status(dw1000_t *dw, struct fx *f)
{
    fx_quiet(f);
    return _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
}

/* Double buffered: dw1000_txrx_off() over a frame that landed while the
 * pass was reading the one before leaves the interrupt line down, and
 * the next receiver start hears a frame.
 *
 * The pass re-enables the receiver before its read-out and so leaves
 * RXDFR, RXFCG and LDEDONE set in the buffer it toggles off; the off
 * drops the frame in the other buffer and its pointer sync toggles the
 * host back onto the first, receiver down. There those bits hold IRQS
 * and the line up (DW1000.md, "A released buffer keeps its swinging
 * status bits past the toggle"), and a send's completion raises no edge.
 *
 * On the frozen clock nothing here is timed: a frame is a datagram the
 * medium hands over at each receiver enable while it delivers.
 */
static const char *
off_onto_released_buffer_frozen(dw1000_t *dw, struct fx *f)
{
    const uint32_t ptrs = DW1000_FLG_SYS_STATUS_HSRBP |
			  DW1000_FLG_SYS_STATUS_ICRBP;
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t    status;

    if (!TIMING_DBLBUFF)
	return NULL;                 /* double buffered only */

    sim_cfgp->rx_keep_on = 1;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    /* A frame for the medium to loop back at every enable. */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the frame did not complete";
	goto done;
    }
    dw1000_txrx_off(dw);

    /* One frame in, and a second during its pass: the pass's own enable
     * brings it, before the clear and the toggle. */
    fx_lock(f)->deliver = true;
    fx_unlock(f);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.rx_ok) {
	why = "no frame reported";
	goto done;
    }
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    sim_cfgp->rx_keep_on = 0;

    status = sim_wait_status(dw, f);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG) ||
	((status & ptrs) == 0) || ((status & ptrs) == ptrs)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " after the pass: no second"
		     " frame waiting in the other buffer", status);
	goto done;
    }

    dw1000_txrx_off(dw);
    status = sim_wait_status(dw, f);
    if (((status & ptrs) != 0) && ((status & ptrs) != ptrs)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " after dw1000_txrx_off():"
		     " the buffer pointers are apart", status);
	goto done;
    }
    if (status & DW1000_FLG_SYS_STATUS_IRQS) {
	why = REASON("IRQS is up after dw1000_txrx_off() (SYS_STATUS 0x%08"
		     PRIx32 "): the next event raises no edge", status);
	goto done;
    }

    /* The next event is a send's completion, and it raises the line. */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send after dw1000_txrx_off() was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "no interrupt for the send's completion after"
	      " dw1000_txrx_off()";
	goto done;
    }

    /* And the next receiver start reports its frame by interrupt. */
    fx_lock(f)->deliver = true;
    fx_unlock(f);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the second reception";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.rx_ok)
	why = "no interrupt for the frame after the receiver start: RXFCG"
	      " is still masked";

done:
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_off_onto_released_buffer(dw1000_t *dw, struct fx *f)
{
    return frozen(off_onto_released_buffer_frozen, dw, f);
}

/* Double buffered: the response to a send made after dw1000_txrx_off()
 * raises the line. The off leaves the swinging group out of SYS_MASK
 * (step_off_onto_released_buffer), and the receiver WAIT4RESP puts up
 * is the chip's own enable, not one the driver writes: RXFCG is unmasked
 * by the completion's pass, which the completion's interrupt runs with
 * TXFRS masked too (@p tx_done false, the mask a configuration without
 * the callback gets).
 */
static const char *
response_after_off(dw1000_t *dw, struct fx *f, bool tx_done)
{
    const uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);
    uint8_t        frame[FRAME_LEN];
    struct fx_policy *p;
    const char    *why = NULL;

    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]     = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);

    sim_cfgp->rx_keep_on = 0;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    dw1000_txrx_off(dw);
    if (!tx_done) {
	sim_cfgp->cb.tx_done = NULL;
	dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, false);
    }

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f)) {
	why = "no interrupt for the completion of the response-expected"
	      " send";
	goto done;
    }
    if (tx_done && !evt.tx_done) {
	why = "the response-expected send did not complete";
	goto done;
    }
    settle(f);
    if (sys_state_pmsc(dw) != 5) {
	why = REASON("PMSC reads %u after the send, not 5 (RX): no"
		     " WAIT4RESP receiver", sys_state_pmsc(dw));
	goto done;
    }

    /* The response, the WAIT4RESP receiver listening. */
    evt_reset();
    fx_deliver(f, 0, frame, sizeof(frame), false);
    if (!sim_wait_for(dw, f, &evt.rx_ok))
	why = "no interrupt for the response: RXFCG is still masked after"
	      " the completion's pass";

done:
    sim_cfgp->cb.tx_done = cb_tx_done;
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, true);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
response_after_off_frozen(dw1000_t *dw, struct fx *f)
{
    const char *why;

    if (!TIMING_DBLBUFF)
	return NULL;                 /* double buffered only */

    why = response_after_off(dw, f, true);
    if (why == NULL)
	why = response_after_off(dw, f, false);
    return why;
}

static const char *
step_response_after_off(dw1000_t *dw, struct fx *f)
{
    return frozen(response_after_off_frozen, dw, f);
}

/* Double buffered, no tx_done callback (TXFRS masked): the response to a
 * response-expected send raises the line when a pass ran while that send
 * was on the air.
 *
 * That pass reports what the receiver had raised before the send (@p bad:
 * a frame failing its CRC, else a good one) and leaves the swinging group
 * out of SYS_MASK, the receiver being down. The receiver WAIT4RESP puts
 * up is the chip's own enable, so the group comes back with the pass the
 * send's completion runs, and with TXFRS masked that completion has to
 * raise the line all the same. The same pass applies the receiver reset
 * a receive error owes (UM 4.1.6) before the response can arrive.
 */
static const char *
response_after_pass_over_send(dw1000_t *dw, struct fx *f, bool bad)
{
    const uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);
    uint8_t	   frame[FRAME_LEN];
    struct fx_policy *p;
    const char	  *why = NULL;
    uint32_t	   status;

    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]	   = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);

    sim_cfgp->rx_keep_on = 0;
    rearm = false;

    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    dw1000_txrx_off(dw);
    sim_cfgp->cb.tx_done = NULL;
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, false);

    /* A frame in, its interrupt raised, its pass not run yet. */
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (bad)
	frame[PAYLOAD_LEN + 1] ^= 0xFF;
    fx_deliver(f, 0, frame, sizeof(frame), false);
    if (bad)
	frame[PAYLOAD_LEN + 1] ^= 0xFF;
    if (!sim_wait_line(f)) {
	why = "no interrupt for the frame before the send";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & (bad ? DW1000_FLG_SYS_STATUS_RXFCE
			: DW1000_FLG_SYS_STATUS_RXFCG))) {
	why = REASON("the frame before the send did not raise its bit"
		     " (SYS_STATUS 0x%08" PRIx32 ")", status);
	goto done;
    }

    /* The host sends over it, a response expected, held on the air. */
    fx_lock(f)->hold_for_step = true;
    fx_unlock(f);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }

    /* The pass the frame's interrupt asked for, the send on the air: one
     * pass, which also serves any edge the send's mask writes raised. */
    (void)sim_wait_line(f);
    dw1000_process_events(dw);
    if (bad ? !evt.rx_error : !evt.rx_ok) {
	why = "the frame before the send was not reported by the pass over"
	      " the send";
	goto done;
    }
    if (!dw1000_tx_is_pending(dw)) {
	why = "the send is no longer pending after the pass over it";
	goto done;
    }
    if (bad && !dw->rx_reset_due) {
	why = "no receiver reset is owed after the error reported over the"
	      " send: the case under test never arose";
	goto done;
    }

    /* The send completes, and every interrupt it raises is served. */
    if (!hold_taken(f)) {
	why = "the medium holds no completion for the send";
	goto done;
    }
    fx_release_held(f);
    while (sim_wait_irq(dw, f))
	;
    if (sys_state_pmsc(dw) != 5) {
	why = REASON("PMSC reads %u after the send, not 5 (RX): no"
		     " WAIT4RESP receiver", sys_state_pmsc(dw));
	goto done;
    }

    /* The response, the WAIT4RESP receiver listening. */
    evt_reset();
    fx_deliver(f, 0, frame, sizeof(frame), false);
    if (!sim_wait_for(dw, f, &evt.rx_ok)) {
	status = sim_wait_status(dw, f);
	why = REASON("no interrupt for the response: SYS_STATUS 0x%08" PRIx32
		     ", SYS_MASK on the chip 0x%08" PRIx32 ", the driver's"
		     " 0x%08" PRIx32, status,
		     _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK,
					DW1000_OFF_NONE),
		     dw->sys_mask);
	goto done;
    }
    if (bad && dw->rx_reset_due)
	why = "the receiver reset the error owed is still owed after the"
	      " response: the WAIT4RESP receiver listened unreset";

done:
    fx_release_held(f);
    sim_cfgp->cb.tx_done = cb_tx_done;
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, true);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
response_after_frame_over_send_frozen(dw1000_t *dw, struct fx *f)
{
    if (!TIMING_DBLBUFF)
	return NULL;		     /* double buffered only */

    return response_after_pass_over_send(dw, f, false);
}

static const char *
step_response_after_frame_over_send(dw1000_t *dw, struct fx *f)
{
    return frozen(response_after_frame_over_send_frozen, dw, f);
}

static const char *
response_after_error_over_send_frozen(dw1000_t *dw, struct fx *f)
{
    if (!TIMING_DBLBUFF)
	return NULL;		     /* double buffered only */

    return response_after_pass_over_send(dw, f, true);
}

static const char *
step_response_after_error_over_send(dw1000_t *dw, struct fx *f)
{
    return frozen(response_after_error_over_send_frozen, dw, f);
}

/* Double buffered, no tx_done callback (TXFRS masked): a response-expected
 * send that ends with the receiver down leaves the interrupt line down.
 *
 * The host is back on a released buffer whose swinging bits stand
 * (step_off_onto_released_buffer), the receiver off. The send is refused
 * as too late, the driver cancelling it with a TRXOFF (@p dropped false),
 * or the chip drops its start and the second sighting finds it out
 * (@p dropped true). Neither puts WAIT4RESP's receiver up, so the
 * swinging group stays out of SYS_MASK: unmasked, those bits hold IRQS
 * up with nothing for a pass to report or to clear.
 */
static const char *
w4r_send_ends_receiver_down(dw1000_t *dw, struct fx *f, bool dropped)
{
    const uint32_t ptrs = DW1000_FLG_SYS_STATUS_HSRBP |
			  DW1000_FLG_SYS_STATUS_ICRBP;
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t	status;
    int		rc;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;

    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the frame did not complete";
	goto done;
    }
    dw1000_txrx_off(dw);

    /* A frame reported, the next one in before the pass was over. */
    fx_lock(f)->deliver = true;
    fx_unlock(f);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.rx_ok) {
	why = "no frame reported";
	goto done;
    }
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    sim_cfgp->rx_keep_on = 0;

    status = sim_wait_status(dw, f);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG) ||
	((status & ptrs) == 0) || ((status & ptrs) == ptrs)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " after the pass: no second"
		     " frame waiting in the other buffer", status);
	goto done;
    }

    /* The off toggles the host back onto the released buffer. */
    dw1000_txrx_off(dw);
    sim_cfgp->cb.tx_done = NULL;
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, false);
    status = sim_wait_status(dw, f);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " after dw1000_txrx_off():"
		     " the released buffer's RXFCG does not stand, the"
		     " case under test never arose", status);
	goto done;
    }
    if (status & DW1000_FLG_SYS_STATUS_IRQS) {
	why = REASON("IRQS is up before the send (SYS_STATUS 0x%08" PRIx32
		     ")", status);
	goto done;
    }

    evt_reset();
    if (dropped) {
	dw1000_emulation_drop_next_start(fx_emulation(f));
	rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			    DW1000_TX_IMMEDIATE |
			    DW1000_TX_RESPONSE_EXPECTED);
	if (rc != 0) {
	    why = REASON("the send to be dropped answered %d, not 0", rc);
	    goto done;
	}
	/* The two sightings _dw1000_tx_dropped() asks for, the second
	 * past the frame's airtime and the detector's millisecond. */
	dw1000_process_events(dw);
	if (evt.tx_dropped) {
	    why = "the dropped start was called dropped at its first"
		  " sighting";
	    goto done;
	}
	sightings_advance(f, 3000);
	dw1000_process_events(dw);
	if (!evt.tx_dropped) {
	    why = "the dropped start was not found out at its second"
		  " sighting, 3 ms on";
	    goto done;
	}
    } else {
	/* DX_TIME 5 ms in the past. */
	dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) - MSEC(5)) &
			     mask);
	rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			    DW1000_TX_DELAYED_START |
			    DW1000_TX_RESPONSE_EXPECTED);
	if (rc != DW1000_TX_ERR_TOO_LATE) {
	    why = REASON("the late send answered %d, not"
			 " DW1000_TX_ERR_TOO_LATE", rc);
	    goto done;
	}
    }
    if (sys_state_pmsc(dw) == 5) {
	why = "PMSC reads 5 (RX) after the send: the receiver is not down,"
	      " the case under test never arose";
	goto done;
    }

    status = sim_wait_status(dw, f);
    if (status & DW1000_FLG_SYS_STATUS_IRQS)
	why = REASON("IRQS is up after the %s send, the receiver down"
		     " (SYS_STATUS 0x%08" PRIx32 ", SYS_MASK on the chip"
		     " 0x%08" PRIx32 "): the swinging group is unmasked",
		     dropped ? "dropped" : "refused", status,
		     _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK,
					DW1000_OFF_NONE));

done:
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    sim_cfgp->rx_keep_on = 0;
    sim_cfgp->cb.tx_done = cb_tx_done;
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, true);
    dw1000_txrx_off(dw);
    dw1000_process_events(dw);
    return why;
}

static const char *
refused_w4r_send_line_frozen(dw1000_t *dw, struct fx *f)
{
    if (!TIMING_DBLBUFF)
	return NULL;		     /* double buffered only */

    return w4r_send_ends_receiver_down(dw, f, false);
}

static const char *
step_refused_w4r_send_line(dw1000_t *dw, struct fx *f)
{
    return frozen(refused_w4r_send_line_frozen, dw, f);
}

static const char *
dropped_w4r_send_line_frozen(dw1000_t *dw, struct fx *f)
{
    if (!TIMING_DBLBUFF)
	return NULL;		     /* double buffered only */

    return w4r_send_ends_receiver_down(dw, f, true);
}

static const char *
step_dropped_w4r_send_line(dw1000_t *dw, struct fx *f)
{
    return frozen_sighted(dropped_w4r_send_line_frozen, dw, f);
}

/* Double buffered, no tx_done callback (TXFRS masked): the response to a
 * response-expected send raises the line when the host acknowledges the
 * completion itself, with dw1000_tx_clear_status_done(), and runs no
 * pass for it. The swinging group is out of SYS_MASK since the
 * dw1000_txrx_off() before the send, and that call is then the only
 * place the driver learns WAIT4RESP's receiver is up.
 */
static const char *
response_after_polled_completion_frozen(dw1000_t *dw, struct fx *f)
{
    const uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);
    uint8_t	   frame[FRAME_LEN];
    struct fx_policy *p;
    const char	  *why = NULL;
    uint32_t	   status;

    if (!TIMING_DBLBUFF)
	return NULL;		     /* double buffered only */

    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]	   = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);

    sim_cfgp->rx_keep_on = 0;
    rearm = false;

    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    dw1000_txrx_off(dw);
    sim_cfgp->cb.tx_done = NULL;
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, false);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }

    /* The host polls the completion and acknowledges it: no pass. */
    status = sim_wait_status(dw, f);
    if (!(status & DW1000_FLG_SYS_STATUS_TXFRS)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " after the send: no TXFRS"
		     " to acknowledge", status);
	goto done;
    }
    dw1000_tx_clear_status_done(dw);
    (void)sim_wait_line(f);
    if (sys_state_pmsc(dw) != 5) {
	why = REASON("PMSC reads %u after the send, not 5 (RX): no"
		     " WAIT4RESP receiver", sys_state_pmsc(dw));
	goto done;
    }

    /* The response, the WAIT4RESP receiver listening. */
    evt_reset();
    fx_deliver(f, 0, frame, sizeof(frame), false);
    if (!sim_wait_for(dw, f, &evt.rx_ok))
	why = REASON("no interrupt for the response: SYS_MASK on the chip"
		     " 0x%08" PRIx32 ", the driver's 0x%08" PRIx32,
		     _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK,
					DW1000_OFF_NONE),
		     dw->sys_mask);

done:
    sim_cfgp->cb.tx_done = cb_tx_done;
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, true);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_response_after_polled_completion(dw1000_t *dw, struct fx *f)
{
    return frozen(response_after_polled_completion_frozen, dw, f);
}

/* rx_keep_on: a response-expected send whose response lands in the
 * same pass as its completion. The WAIT4RESP receiver is one-shot and
 * has finished with that frame, so the policy has to put the receiver
 * back as it does after any good frame; left in RX_W4R, the pass takes
 * the chip for listening, and every frame after the response is lost.
 */
static const char *
step_keep_on_response_beside_completion(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const uint32_t both = DW1000_FLG_SYS_STATUS_RXFCG |
			  DW1000_FLG_SYS_STATUS_TXFRS;
    const char    *why  = NULL;
    uint32_t       status;
    unsigned       pmsc;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    /* The frame sent is looped back as the response, into the receiver
     * WAIT4RESP puts up at the end of the send. */
    fx_lock(f)->answer_tx = true;
    fx_unlock(f);

    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    status = sim_wait_status(dw, f);

    fx_lock(f)->answer_tx = false;
    fx_unlock(f);

    if ((status & both) != both) {
	why = REASON("the status word does not carry both RXFCG and TXFRS"
		      " (0x%08" PRIx32 "): the case under test never arose",
		      status);
	goto done;
    }

    dw1000_process_events(dw);
    if (!evt.rx_ok || !evt.tx_done) {
	why = REASON("rx_ok=%d tx_done=%d after the pass carrying the"
		      " response and the completion",
		      (int)evt.rx_ok, (int)evt.tx_done);
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u and dw->state %u after the response"
		      " beside its completion, not 5 (RX): rx_keep_on"
		      " stopped listening", pmsc, dw->state);

done:
    fx_lock(f)->answer_tx = false;
    fx_unlock(f);
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static int send_from_rx_ok_rc;

/* Single buffered, no policy: a response reported beside its
 * send's completion leaves the chip idle (@p owed false, the control).
 * With a receiver reset owed from an error handled while the send was on
 * the air (@p owed true) the outcome must be the same.
 */
static const char *
owed_reset_after_response(dw1000_t *dw, struct fx *f, bool owed)
{
    const uint16_t fcs  = crc16_ccitt(payload, PAYLOAD_LEN);
    const uint32_t both = DW1000_FLG_SYS_STATUS_RXFCG |
			  DW1000_FLG_SYS_STATUS_TXFRS;
    uint8_t        frame[FRAME_LEN];
    struct fx_policy *p;
    const char    *why = NULL;
    uint32_t       status;
    unsigned       pmsc;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]     = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)((fcs >> 8) ^ 0xFF);  /* bad FCS */

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);

    evt_reset();
    if (owed) {
	/* A bad frame in, its error left unprocessed. */
	if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	    why = "dw1000_rx_start did not start the reception";
	    goto done;
	}
	fx_deliver(f, 0, frame, sizeof(frame), false);
	if (!sim_wait_line(f)) {
	    why = "no interrupt for the bad frame";
	    goto done;
	}
	status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
				    DW1000_OFF_NONE);
	if (!(status & DW1000_FLG_SYS_STATUS_RXFCE)) {
	    why = REASON("RXFCE not in the status (0x%08" PRIx32 ")", status);
	    goto done;
	}
    }

    /* The send, a response expected, held on the air, its own frame the
     * response once it is released. */
    p = fx_lock(f);
    p->hold_for_step = true;
    p->answer_tx     = true;
    fx_unlock(f);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    if (owed) {
	dw1000_process_events(dw);
	if (!evt.rx_error) {
	    why = "the stale receive error was not reported";
	    goto done;
	}
	if (!dw->rx_reset_due) {
	    why = "the receiver reset was not put off over the send";
	    goto done;
	}
    }
    if (!hold_taken(f)) {
	why = "the medium holds no completion for the send";
	goto done;
    }
    fx_release_held(f);
    status = sim_wait_status(dw, f);
    fx_lock(f)->answer_tx = false;
    fx_unlock(f);
    if ((status & both) != both) {
	why = REASON("the status word does not carry both RXFCG and TXFRS"
		     " (0x%08" PRIx32 "): the case under test never arose",
		     status);
	goto done;
    }

    dw1000_process_events(dw);
    if (!evt.rx_ok || !evt.tx_done) {
	why = REASON("rx_ok=%d tx_done=%d after the pass carrying the"
		     " response and the completion",
		     (int)evt.rx_ok, (int)evt.tx_done);
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 1)
	why = REASON("PMSC reads %u (dw->state %u, rx_reset_due %u) after"
		     " the response was reported beside its completion, not"
		     " 1 (IDLE): the receiver is listening again", pmsc,
		     dw->state, dw->rx_reset_due);

done:
    fx_release_held(f);
    fx_lock(f)->answer_tx = false;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    return why;
}


static const char *
step_owed_reset_after_response(dw1000_t *dw, struct fx *f)
{
    const char *why = owed_reset_after_response(dw, f, false);

    if (why != NULL)
	return REASON("control, no reset owed: %s", why);
    return owed_reset_after_response(dw, f, true);
}

/* An rx_ok that answers with a delayed send, 20 ms ahead. */
static void
cb_rx_ok_send_delayed(dw1000_t *dw, uint32_t status, size_t length, bool rng)
{
    (void)status; (void)length; (void)rng;
    evt.rx_ok = true;
    dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) + MSEC(20)) &
			 ((1ull << DW1000_TIME_CLOCK_BITS) - 1));
    send_from_rx_ok_rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
					DW1000_TX_DELAYED_START);
}

/* A delayed send made from rx_ok, in a pass that carries the previous
 * send's completion beside the frame, keeps the TX clock it forced on
 * (Errata 1.4 3.1, TX-1): the completion of the earlier send must not
 * release it, or the workaround is off for the send it was meant for.
 */
static const char *
step_send_from_rx_ok_keeps_tx_clock(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const uint32_t both = DW1000_FLG_SYS_STATUS_RXFCG |
			  DW1000_FLG_SYS_STATUS_TXFRS;
    const char    *why  = NULL;
    uint32_t       status;
    uint8_t        ctrl0;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->answer_tx     = true;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    send_from_rx_ok_rc = -1000;
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    status = sim_wait_status(dw, f);

    fx_lock(f)->answer_tx = false;
    fx_unlock(f);

    if ((status & both) != both) {
	why = REASON("the status word does not carry both RXFCG and TXFRS"
		      " (0x%08" PRIx32 "): the case under test never arose",
		      status);
	goto done;
    }

    sim_cfgp->cb.rx_ok = cb_rx_ok_send_delayed;
    dw1000_process_events(dw);
    sim_cfgp->cb.rx_ok = cb_rx_ok;

    if (!evt.rx_ok || (send_from_rx_ok_rc != 0)) {
	why = REASON("rx_ok=%d, and the delayed send from it answered %d",
		      (int)evt.rx_ok, send_from_rx_ok_rc);
	goto done;
    }
    ctrl0 = _dw1000_reg_read8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0);
    if (!dw1000_tx_is_pending(dw)) {
	why = "the delayed send from rx_ok is not pending after the pass";
	goto done;
    }
    if (!dw->tx_clk_forced || ((ctrl0 & DW1000_MSK_PMSC_CTRL0_TXCLKS) == 0)) {
	why = REASON("PMSC_CTRL0 is 0x%02x and tx_clk_forced %u with the"
		      " delayed send from rx_ok pending: the earlier send's"
		      " completion released its TX clock",
		      (unsigned)ctrl0, (unsigned)dw->tx_clk_forced);
	goto done;
    }

    evt.tx_done = false;
    advance(f, MSEC(21));
    if (!sim_wait_for(dw, f, &evt.tx_done))
	why = "no completion for the delayed send from rx_ok";

done:
    fx_lock(f)->answer_tx = false;
    fx_unlock(f);
    sim_cfgp->cb.rx_ok = cb_rx_ok;
    dw1000_txrx_off(dw);
    return why;
}

/* rx_keep_on with no tx_done callback: TXFRS is then masked by default,
 * and a send's completion raises no interrupt, so no pass runs to put
 * the receiver back after it. A restart owed at the completion, by the
 * policy's standing ask at the send or by a start recorded over it,
 * must have that completion raise the line. The mask a configuration
 * without tx_done gets is reproduced here by clearing MTXFRS.
 */
static const char *
step_keep_on_without_tx_done_wakes(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    unsigned    pmsc;

    sim_cfgp->rx_keep_on = 1;
    sim_cfgp->cb.tx_done = NULL;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    /* The standing ask, there when the send starts. */
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, false);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f)) {
	why = "no interrupt for the send's completion under rx_keep_on"
	      " with no tx_done: nothing restarts the receiver";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5) {
	why = REASON("PMSC reads %u after the completion, not 5 (RX)", pmsc);
	goto done;
    }

    /* A start recorded over a send already on the air. */
    dw1000_txrx_off(dw);
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, false);
    fx_lock(f)->tx_done_delay = MSEC(100);
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send before the recorded start was refused";
	goto done;
    }
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start over the send was not recorded";
	goto done;
    }
    advance(f, MSEC(100));
    if (!sim_wait_irq(dw, f)) {
	why = "no interrupt for the completion of a send a start was"
	      " recorded over, with no tx_done: the start is never honoured";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u after the recorded start's completion,"
		      " not 5 (RX)", pmsc);

done:
    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    sim_cfgp->cb.tx_done = cb_tx_done;
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, true);
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* rx_keep_on with tx_done registered and TXFRS masked by the host: the
 * restart owed at the send's completion needs a pass all the same, so
 * the send unmasks TXFRS for it, as it does with no tx_done: what
 * decides is the mask, not the callback. Left masked, no pass runs at
 * the completion and the receiver stays down. */
static const char *
step_keep_on_masked_tx_done_wakes(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    unsigned    pmsc;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, false);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f)) {
	why = "no interrupt for the send's completion under rx_keep_on"
	      " with tx_done registered and TXFRS masked by the host:"
	      " nothing restarts the receiver";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5) {
	why = REASON("PMSC reads %u after the completion, not 5 (RX)", pmsc);
	goto done;
    }
    if (dw->sys_mask & DW1000_FLG_SYS_MASK_MTXFRS)
	why = "TXFRS left unmasked after the completion the send woke for";

done:
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, true);
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* Turns the transceiver off and pays a receiver reset still owed (a
 * start applies it), so that no step leaves rx_reset_due to the next:
 * left set, the next step's first start or response-expected send
 * would take a path its own setup never asked for. The done path of
 * every step built on owed_reset_over_w4r_send() ends with it. */
static void
owed_reset_paid(dw1000_t *dw)
{
    dw1000_txrx_off(dw);
    if (dw->rx_reset_due) {
	dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
	dw1000_txrx_off(dw);
    }
}

/* A bad frame latched, then a send expecting a response made over it
 * and held on the air for 100 ms, and the pass that reports the error
 * over that send: the receiver reset UM 4.1.6 asks for is owed, the
 * send's completion still to come. @p masked: the send is made with no
 * tx_done callback and MTXFRS masked, the mask a configuration without
 * tx_done gets. What the three steps below start from; the caller's
 * done path undoes it.
 */
static const char *
owed_reset_over_w4r_send(dw1000_t *dw, struct fx *f, bool masked)
{
    struct fx_policy *p;
    uint32_t status;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_NO_AUTO_CRC) != 0)
	return "the uncrc'd frame was refused";
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	return "the uncrc'd frame did not complete";

    fx_lock(f)->deliver = true;
    fx_unlock(f);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    if (!sim_wait_line(f))
	return "no interrupt for the bad frame";
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCE))
	return REASON("RXFCE not in the status (0x%08" PRIx32 ")", status);

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = MSEC(100);
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    if (masked) {
	sim_cfgp->cb.tx_done = NULL;
	dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, false);
    }
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0)
	return "the send expecting a response was refused";
    if (masked &&
	(dw1000_interrupt_get_mask(dw) & DW1000_FLG_SYS_MASK_MTXFRS))
	return "MTXFRS is unmasked by the send itself: the case under test"
	       " never arose";
    dw1000_process_events(dw);
    if (!evt.rx_error)
	return "the stale receive error was not reported";
    if (!dw->rx_reset_due)
	return "the receiver reset was not put off over the send";
    if (!dw1000_tx_is_expecting_response(dw))
	return "the pass over the send forgot its WAIT4RESP";
    return NULL;
}

/* Single buffered, no tx_done callback and MTXFRS masked: the receiver
 * reset owed from an error handled over a send expecting a response is
 * applied by that send's completion pass, before the receiver WAIT4RESP
 * puts up takes the response. The completion must therefore raise the
 * line, or no pass runs and that receiver listens unreset.
 *
 * The model keeps PMSC's SOFTRESET byte as written: set to 0xE0 before
 * the completion, it reads the 0xF0 of the reset's release after it.
 */
static const char *
step_owed_reset_wakes_masked_completion(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    uint8_t     softreset;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    if ((why = owed_reset_over_w4r_send(dw, f, true)) != NULL)
	goto done;
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xE0);
    advance(f, MSEC(100));
    if (!dw1000_tx_is_status_done(dw)) {
	why = "TXFRS is not up 100 ms after the send: the case under test"
	      " never arose";
	goto done;
    }
    if (!sim_wait_irq(dw, f)) {
	why = "no interrupt for the completion of a response-expected send"
	      " that owes a receiver reset, MTXFRS masked: no pass applies"
	      " the reset, and WAIT4RESP's receiver listens without it";
	goto done;
    }
    softreset = _dw1000_reg_read8(dw, DW1000_REG_PMSC,
				  DW1000_OFF_PMSC_CTRL0_SOFTRESET);
    if (dw->rx_reset_due || (softreset != 0xF0)) {
	why = REASON("rx_reset_due %u and SOFTRESET 0x%02x after the"
		     " completion's pass: the owed receiver reset was not"
		     " applied", dw->rx_reset_due, (unsigned)softreset);
	goto done;
    }
    if (!dw1000_tx_is_expecting_response(dw) ||
	(sys_state_pmsc(dw) != 5 && sys_state_pmsc(dw) != 3)) {
	why = REASON("dw->state %u and PMSC %u after the completion's pass:"
		     " the receiver is not waiting for the response",
		     dw->state, sys_state_pmsc(dw));
	goto done;
    }
    if (dw1000_interrupt_get_mask(dw) & DW1000_FLG_SYS_MASK_MTXFRS)
	why = "MTXFRS is left unmasked after the completion: every later"
	      " completion raises the line of a host that masked it";

done:
    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xF0);
    sim_cfgp->cb.tx_done = cb_tx_done;
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, true);
    owed_reset_paid(dw);
    return why;
}

/* A completion taken outside a pass, for a send expecting a response
 * that owes a receiver reset: the receiver WAIT4RESP put up is reset
 * there, as the completion's pass would have reset it, and still waits
 * for the response. @p polled: taken by a polling host's
 * dw1000_tx_clear_status_done(); otherwise by a dw1000_rx_start(), which
 * consumes the completion and applies the reset it finds owed.
 */
static const char *
owed_reset_at_taken_completion(dw1000_t *dw, struct fx *f, bool polled)
{
    const char *why = NULL;
    uint8_t     softreset;

    if ((why = owed_reset_over_w4r_send(dw, f, false)) != NULL)
	goto done;

    advance(f, MSEC(100));
    if (!dw1000_tx_is_status_done(dw)) {
	why = "TXFRS is not up 100 ms after the send: the case under test"
	      " never arose";
	goto done;
    }
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xE0);
    if (polled)
	dw1000_tx_clear_status_done(dw);        /* the polling host's ack */
    else if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start over the standing completion was refused";
	goto done;
    }

    softreset = _dw1000_reg_read8(dw, DW1000_REG_PMSC,
				  DW1000_OFF_PMSC_CTRL0_SOFTRESET);
    if (dw->rx_reset_due || (softreset != 0xF0)) {
	why = REASON("rx_reset_due %u and SOFTRESET 0x%02x once the"
		     " completion is taken: the owed receiver reset was not"
		     " applied, and WAIT4RESP's receiver listens without it",
		     dw->rx_reset_due, (unsigned)softreset);
	goto done;
    }
    if (dw1000_tx_is_pending(dw) ||
	(sys_state_pmsc(dw) != 5 && sys_state_pmsc(dw) != 3)) {
	why = REASON("dw->state %u and PMSC %u once the completion is"
		     " taken: the receiver is not listening", dw->state,
		     sys_state_pmsc(dw));
	goto done;
    }
    if (polled && !dw1000_tx_is_expecting_response(dw))
	why = "the reset applied at the polled acknowledgement dropped"
	      " WAIT4RESP";

done:
    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xF0);
    owed_reset_paid(dw);
    return why;
}

/* A host that polls: its acknowledgement of the response
 * (dw1000_rx_clear_status_done()) is where the response is in for it,
 * no pass running, and dw1000_tx_is_expecting_response() must answer
 * false from then on, as it does after the pass that reports one. */
static const char *
polled_response_frozen(dw1000_t *dw, struct fx *f)
{
    const uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);
    uint8_t	   frame[FRAME_LEN];
    struct fx_policy *p;
    const char	  *why = NULL;
    uint32_t	   status;

    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]	   = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    status = sim_wait_status(dw, f);
    if (!(status & DW1000_FLG_SYS_STATUS_TXFRS)) {
	why = "no TXFRS to acknowledge";
	goto done;
    }
    dw1000_tx_clear_status_done(dw);            /* the polling host's ack */
    if (!dw1000_tx_is_expecting_response(dw)) {
	why = "not expecting a response after the polled completion";
	goto done;
    }

    fx_deliver(f, 0, frame, sizeof(frame), false);
    status = sim_wait_status(dw, f);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("no RXFCG for the response (0x%08" PRIx32 ")", status);
	goto done;
    }
    if (!dw1000_rx_is_status_done(dw)) {
	why = "dw1000_rx_is_status_done() does not see the response";
	goto done;
    }
    dw1000_rx_clear_status_done(dw);            /* the polling host's ack */

    if (dw1000_tx_is_expecting_response(dw))
	why = REASON("dw1000_tx_is_expecting_response() is still true after"
		     " the response was received and acknowledged by"
		     " dw1000_rx_clear_status_done(): state %u, PMSC %u",
		     (unsigned)dw->state, sys_state_pmsc(dw));

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_polled_response_ends_expectation(dw1000_t *dw, struct fx *f)
{
    return frozen(polled_response_frozen, dw, f);
}

/* Single buffered, a response-expected send whose completion a polling
 * host takes (dw1000_tx_clear_status_done()), RX_W4R booked outside a
 * pass (rx_w4r_taken), then a good frame.
 *
 * W4R_CLEAN: the send made after dw1000_txrx_off(), no receiver up since
 * the flags were known clear and RXAUTR off: the frame can only have
 * come through WAIT4RESP's receiver, the only one enabled since. Its
 * pass books it as any frame: IDLE, no response expected, and the next
 * send writes no TRXOFF (its idle follows the state).
 * W4R_STANDING (the control): a frame left unreported before the send;
 * the pass cannot tell it from the response, and RX_W4R is kept.
 * W4R_AUTOACK: AUTOACK set, UM 5.4 (p. 53) re-enabling the receiver
 * after the ACK: RX_W4R is kept.
 * W4R_POLLED: the polled twin of the control, RXAUTR clear, the frame
 * acknowledged by dw1000_rx_clear_status_done(): WAIT4RESP's receiver
 * is up behind the frame that stood, and the state keeps RX_W4R, the
 * chip's.
 */
enum w4r_taken_kind { W4R_CLEAN, W4R_STANDING, W4R_AUTOACK, W4R_POLLED };

static const char *
w4r_taken_frame(dw1000_t *dw, struct fx *f, enum w4r_taken_kind kind)
{
    uint8_t	   frame[FX_BURST_FRAME_LEN];
    struct fx_policy *p;
    const char	  *why = NULL;
    uint32_t	   status;
    const bool	   standing = (kind == W4R_STANDING) || (kind == W4R_POLLED);
    const bool	   kept     = kind != W4R_CLEAN;

    if (TIMING_DBLBUFF)
	return NULL;		     /* single buffered only */

    fx_burst_frame(frame, 0x61);
    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    if (kind == W4R_AUTOACK) {
	dw->reg.sys_cfg |= DW1000_FLG_SYS_CFG_AUTOACK;
	_dw1000_reg_write32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE,
			    dw->reg.sys_cfg);
    }
    evt_reset();

    if (standing) {
	/* A frame in, left unreported. */
	if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	    why = "dw1000_rx_start did not start the reception";
	    goto done;
	}
	fx_deliver(f, 0, frame, sizeof(frame), false);
	(void)sim_wait_line(f);
    }

    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    status = sim_wait_status(dw, f);
    if (!(status & DW1000_FLG_SYS_STATUS_TXFRS)) {
	why = "no TXFRS to acknowledge";
	goto done;
    }
    dw1000_tx_clear_status_done(dw);            /* the polling host's ack */
    (void)sim_wait_line(f);
    if ((dw->state != DW1000_STATE_RX_W4R) || !dw->rx_w4r_taken) {
	why = REASON("state %u, rx_w4r_taken %u after the polled"
		     " completion: not RX_W4R taken outside a pass",
		     (unsigned)dw->state, (unsigned)dw->rx_w4r_taken);
	goto done;
    }

    if (!standing) {
	/* The response. */
	fx_deliver(f, 0, frame, sizeof(frame), false);
	settle(f);
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("no RXFCG (0x%08" PRIx32 "): the case under test never"
		     " arose", status);
	goto done;
    }
    if (kind == W4R_POLLED) {
	dw1000_rx_clear_status_done(dw);        /* the polling host's ack */
    } else {
	(void)sim_wait_line(f);
	dw1000_process_events(dw);
	if (!evt.rx_ok) {
	    why = "no rx_ok for the frame";
	    goto done;
	}
    }

    if (kept) {
	if ((dw->state != DW1000_STATE_RX_W4R) ||
	    !dw1000_tx_is_expecting_response(dw))
	    why = REASON("state %u, PMSC %u: RX_W4R not kept over a frame"
			 " that may be from before the send",
			 (unsigned)dw->state, sys_state_pmsc(dw));
	else if ((kind == W4R_POLLED) && !receiver_is_up(dw))
	    why = REASON("PMSC %u after the polled acknowledgement: no"
			 " WAIT4RESP receiver up behind the standing frame",
			 sys_state_pmsc(dw));
	goto done;
    }

    if ((dw->state != DW1000_STATE_IDLE) ||
	dw1000_tx_is_expecting_response(dw) || (sys_state_pmsc(dw) != 1)) {
	why = REASON("state %u, expecting %d, PMSC %u after the response's"
		     " pass: not IDLE over an idle chip, the next send would"
		     " pay a TRXOFF", (unsigned)dw->state,
		     (int)dw1000_tx_is_expecting_response(dw),
		     sys_state_pmsc(dw));
	goto done;
    }
    /* The next send: its idle follows the state, IDLE here, so it
     * writes no TRXOFF; it goes out. */
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the next send was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	why = "no completion for the next send";

done:
    if (kind == W4R_AUTOACK) {
	dw->reg.sys_cfg &= ~DW1000_FLG_SYS_CFG_AUTOACK;
	_dw1000_reg_write32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE,
			    dw->reg.sys_cfg);
    }
    dw1000_txrx_off(dw);
    (void)sim_wait_line(f);
    evt_reset();
    return why;
}

static const char *
step_w4r_taken_clean_response(dw1000_t *dw, struct fx *f)
{ return w4r_taken_frame(dw, f, W4R_CLEAN); }

static const char *
step_w4r_taken_standing_frame(dw1000_t *dw, struct fx *f)
{ return w4r_taken_frame(dw, f, W4R_STANDING); }

static const char *
step_w4r_taken_autoack(dw1000_t *dw, struct fx *f)
{ return w4r_taken_frame(dw, f, W4R_AUTOACK); }

static const char *
step_w4r_taken_polled_standing_frame(dw1000_t *dw, struct fx *f)
{ return w4r_taken_frame(dw, f, W4R_POLLED); }

/* The polled twin with a receiver wanted: rx_keep_on (@p once false) or
 * a dw1000_rx_start() recorded over the send (@p once true). A frame
 * stands from before a response-expected send, the completion and then
 * the response are acknowledged by a polling host. The acknowledgement
 * cannot tell the standing frame from the response; with the receiver
 * wanted it takes the transceiver down (TRXOFF, events kept), which
 * leaves the chip idle whichever it was, and the restore enables the
 * receiver: RX, PMSC 5, and the next frame is received. */
static const char *
w4r_taken_polled_wanted(dw1000_t *dw, struct fx *f, bool once)
{
    uint8_t	   frame[FX_BURST_FRAME_LEN];
    struct fx_policy *p;
    const char	  *why = NULL;
    uint32_t	   status;
    unsigned	   pmsc;

    if (TIMING_DBLBUFF)
	return NULL;		     /* single buffered only */

    sim_cfgp->rx_keep_on = once ? 0 : 1;
    rearm = false;
    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    evt_reset();

    /* A frame in, left unreported. */
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    fx_burst_frame(frame, 0x71);
    fx_deliver(f, 0, frame, sizeof(frame), false);
    (void)sim_wait_line(f);

    /* The send, a start recorded over it for @p once, its completion
     * acknowledged by the polling host. */
    if (once) {
	fx_lock(f)->hold_for_step = true;
	fx_unlock(f);
    }
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    if (once) {
	if (!hold_taken(f)) {
	    why = "the medium holds no completion for the send";
	    goto done;
	}
	if ((dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) ||
	    (dw->rx_want != DW1000_RX_WANT_ONCE)) {
	    why = "dw1000_rx_start over the send was not recorded";
	    goto done;
	}
	fx_release_held(f);
    }
    status = sim_wait_status(dw, f);
    if (!(status & DW1000_FLG_SYS_STATUS_TXFRS)) {
	why = "no TXFRS to acknowledge";
	goto done;
    }
    dw1000_tx_clear_status_done(dw);
    if ((dw->state != DW1000_STATE_RX_W4R) || !dw->rx_w4r_taken) {
	why = REASON("state %u, rx_w4r_taken %u after the polled"
		     " completion: not RX_W4R taken outside a pass",
		     (unsigned)dw->state, (unsigned)dw->rx_w4r_taken);
	goto done;
    }

    /* The response, then the polled acknowledgement. */
    fx_burst_frame(frame, 0x72);
    fx_deliver(f, 0, frame, sizeof(frame), false);
    status = sim_wait_status(dw, f);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("no RXFCG (0x%08" PRIx32 "): the case under test never"
		     " arose", status);
	goto done;
    }
    dw1000_rx_clear_status_done(dw);
    pmsc = sys_state_pmsc(dw);
    if ((dw->state != DW1000_STATE_RX) || (pmsc != 5)) {
	why = REASON("state %u, PMSC %u after the polled acknowledgement,"
		     " the receiver wanted (%s): not RX and listening",
		     (unsigned)dw->state, pmsc, once ? "ONCE" : "KEEP");
	goto done;
    }

    /* The next frame is received. */
    fx_burst_frame(frame, 0x73);
    fx_deliver(f, 0, frame, sizeof(frame), false);
    status = sim_wait_status(dw, f);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG))
	why = REASON("no RXFCG for the next frame (0x%08" PRIx32 ")",
		     status);

done:
    fx_lock(f)->hold_for_step = false;
    fx_unlock(f);
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    (void)sim_wait_line(f);
    evt_reset();
    return why;
}

static const char *
step_w4r_taken_polled_keep_on(dw1000_t *dw, struct fx *f)
{ return w4r_taken_polled_wanted(dw, f, false); }

static const char *
step_w4r_taken_polled_once(dw1000_t *dw, struct fx *f)
{ return w4r_taken_polled_wanted(dw, f, true); }

/* rx_keep_on, a host that polls, single buffered: the chip is idle once
 * a good frame is in, and the acknowledgement of that frame
 * (dw1000_rx_clear_status_done()) is where the receiver the policy
 * keeps on must be back, no pass running to put it back. */
static const char *
polled_frame_keeps_on_frozen(dw1000_t *dw, struct fx *f)
{
    const uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);
    uint8_t	   frame[FRAME_LEN];
    struct fx_policy *p;
    const char	  *why = NULL;
    uint32_t	   status;
    unsigned	   pmsc;

    if (TIMING_DBLBUFF)
	return NULL;		     /* single buffered only */

    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]	   = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);

    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);

    sim_cfgp->rx_keep_on = 1;
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    fx_deliver(f, 0, frame, sizeof(frame), false);
    status = sim_wait_status(dw, f);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("no RXFCG for the frame (0x%08" PRIx32 ")", status);
	goto done;
    }
    dw1000_rx_clear_status_done(dw);            /* the polling host's ack */
    pmsc = sys_state_pmsc(dw);
    if ((pmsc != 5) && (pmsc != 3))
	why = REASON("PMSC reads %u after the polled acknowledgement of a"
		     " frame (state %u, rx_want %u): the receiver kept on is"
		     " down, the state says it is up, and no pass is coming",
		     pmsc, (unsigned)dw->state, (unsigned)dw->rx_want);

done:
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_polled_frame_ack_keeps_on(dw1000_t *dw, struct fx *f)
{
    return frozen(polled_frame_keeps_on_frozen, dw, f);
}

static const char *
step_owed_reset_at_polled_completion(dw1000_t *dw, struct fx *f)
{
    return owed_reset_at_taken_completion(dw, f, true);
}

static const char *
step_owed_reset_at_rx_start_over_completion(dw1000_t *dw, struct fx *f)
{
    return owed_reset_at_taken_completion(dw, f, false);
}

/* Single buffered, no tx_done callback and MTXFRS masked: a receive
 * error handled over a plain send owes the receiver reset (no wake, the
 * send expecting nothing), and the next send, made with
 * DW1000_TX_RESPONSE_EXPECTED and no dw1000_rx_start() between, brings
 * the receiver up through WAIT4RESP. That send's completion must raise
 * the line, so that its pass applies the owed reset before the
 * response; otherwise the receiver takes the response unreset.
 */
static const char *
step_owed_reset_from_plain_send_wakes_w4r(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t    status;
    uint8_t     softreset;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_NO_AUTO_CRC) != 0) {
	why = "the uncrc'd frame was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the uncrc'd frame did not complete";
	goto done;
    }

    fx_lock(f)->deliver = true;
    fx_unlock(f);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the bad frame";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCE)) {
	why = REASON("RXFCE not in the status (0x%08" PRIx32 ")", status);
	goto done;
    }

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = MSEC(100);
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    sim_cfgp->cb.tx_done = NULL;
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, false);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the plain send was refused";
	goto done;
    }
    dw1000_process_events(dw);
    if (!evt.rx_error) {
	why = "the stale receive error was not reported";
	goto done;
    }
    if (!dw->rx_reset_due) {
	why = "the receiver reset was not put off over the plain send";
	goto done;
    }

    advance(f, MSEC(100));
    if (!dw1000_tx_is_status_done(dw)) {
	why = "TXFRS is not up 100 ms after the plain send: the case under"
	      " test never arose";
	goto done;
    }

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the send expecting a response was refused";
	goto done;
    }
    if (!dw->rx_reset_due) {
	why = "the owed reset is gone before the response-expected send:"
	      " the case under test never arose";
	goto done;
    }
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xE0);
    advance(f, MSEC(100));
    if (!dw1000_tx_is_status_done(dw)) {
	why = "TXFRS is not up 100 ms after the response-expected send: the"
	      " case under test never arose";
	goto done;
    }
    if (!sim_wait_irq(dw, f)) {
	why = "no interrupt for the completion of a response-expected send"
	      " made while a reset owed from a plain send stands, MTXFRS"
	      " masked: no pass applies the reset, and WAIT4RESP's receiver"
	      " takes the response without it";
	goto done;
    }
    softreset = _dw1000_reg_read8(dw, DW1000_REG_PMSC,
				  DW1000_OFF_PMSC_CTRL0_SOFTRESET);
    if (dw->rx_reset_due || (softreset != 0xF0)) {
	why = REASON("rx_reset_due %u and SOFTRESET 0x%02x after the"
		     " completion's pass: the owed receiver reset was not"
		     " applied", dw->rx_reset_due, (unsigned)softreset);
	goto done;
    }
    if (!dw1000_tx_is_expecting_response(dw) ||
	(sys_state_pmsc(dw) != 5 && sys_state_pmsc(dw) != 3)) {
	why = REASON("dw->state %u and PMSC %u after the completion's pass:"
		     " the receiver is not waiting for the response",
		     dw->state, sys_state_pmsc(dw));
	goto done;
    }
    if (dw1000_interrupt_get_mask(dw) & DW1000_FLG_SYS_MASK_MTXFRS)
	why = "MTXFRS is left unmasked after the completion: every later"
	      " completion raises the line of a host that masked it";

done:
    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xF0);
    sim_cfgp->cb.tx_done = cb_tx_done;
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, true);
    owed_reset_paid(dw);
    return why;
}

/* The response landed inside the completion's pass, after the status
 * word the pass was entered with: the gap hook delivers it at the
 * pass's first SPI write, once. */
static struct {
    bool           armed;
    bool           landed;
    struct fx     *f;
    const uint8_t *frame;
    size_t         len;
} land_in_pass;

static void
land_in_pass_hook(void *arg, bool frame)
{
    (void)arg; (void)frame;
    if (!land_in_pass.armed)
	return;
    land_in_pass.armed = false;      /* the delivery is an input too */
    fx_deliver(land_in_pass.f, 0, land_in_pass.frame, land_in_pass.len,
	       false);
    land_in_pass.landed = true;
}

/* A response that lands after the completion's pass read its status
 * word, and before that pass applies the receiver reset owed from an
 * error handled over the send: the reset (TRXOFF, SOFTRESET, RXENAB)
 * must not be applied over it. The frame is reported, and the reset
 * stays owed to the next start.
 */
static const char *
step_owed_reset_spares_response_in_pass(dw1000_t *dw, struct fx *f)
{
    const uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);
    uint8_t        frame[FRAME_LEN];
    const char    *why = NULL;
    uint8_t        softreset;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]     = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);

    if ((why = owed_reset_over_w4r_send(dw, f, false)) != NULL)
	goto done;
    evt_reset();
    advance(f, MSEC(100));
    if (!dw1000_tx_is_status_done(dw)) {
	why = "TXFRS is not up 100 ms after the send: the case under test"
	      " never arose";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the completion";
	goto done;
    }
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xE0);

    land_in_pass.f      = f;
    land_in_pass.frame  = frame;
    land_in_pass.len    = sizeof(frame);
    land_in_pass.landed = false;
    land_in_pass.armed  = true;
    dw1000_emulation_gap_hook(fx_emulation(f), land_in_pass_hook, NULL);
    dw1000_process_events(dw);
    dw1000_emulation_gap_hook(fx_emulation(f), NULL, NULL);
    land_in_pass.armed = false;

    if (!land_in_pass.landed) {
	why = "the pass made no SPI write to land the response at: the"
	      " case under test never arose";
	goto done;
    }
    if (!evt.tx_done) {
	why = "the completion's pass did not report the send";
	goto done;
    }
    softreset = _dw1000_reg_read8(dw, DW1000_REG_PMSC,
				  DW1000_OFF_PMSC_CTRL0_SOFTRESET);
    if (softreset != 0xE0) {
	why = REASON("SOFTRESET reads 0x%02x after the completion's pass"
		     " (rx_reset_due %u): the owed receiver reset was"
		     " applied over a response that had landed",
		     (unsigned)softreset, dw->rx_reset_due);
	goto done;
    }
    if (!sim_wait_for(dw, f, &evt.rx_ok)) {
	why = "the response that landed inside the completion's pass was"
	      " never reported";
	goto done;
    }
    if (!dw->rx_reset_due)
	why = "the owed receiver reset is no longer owed, and was not"
	      " applied";

done:
    dw1000_emulation_gap_hook(fx_emulation(f), NULL, NULL);
    land_in_pass.armed = false;
    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xF0);
    owed_reset_paid(dw);
    return why;
}

/* A raw start into a listening receiver, found dropped by an event
 * pass: the driver's state says IDLE from there, so the chip must be
 * idle too, and the next dw1000_tx_send(), which idles only a receiver
 * the state has up, reaches the medium. Left listening, the receiver
 * would drop that send as it dropped the raw start, and every send
 * after it.
 *
 * On the frozen clocks the start is looked at 3 ms after it was made and
 * again 3 ms after that, to the tick: suspected, then found out.
 */
static const char *
dropped_into_listening_then_send_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    unsigned    before;
    int         rc;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    rc = dw1000_tx_start(dw, DW1000_TX_IMMEDIATE);
    if (rc != 0 || sys_state_pmsc(dw) != 5) {
	why = REASON("the raw start answered %d and PMSC reads %u, not 0"
		     " and 5 (RX): the chip did not drop it", rc,
		     sys_state_pmsc(dw));
	goto done;
    }

    sightings_advance(f, 3000);
    dw1000_process_events(dw);
    if (evt.tx_dropped) {
	why = "the first pass over the suspected raw start dropped it";
	goto done;
    }
    sightings_advance(f, 3000);
    dw1000_process_events(dw);
    if (!evt.tx_dropped || dw1000_tx_is_pending(dw)) {
	why = REASON("tx_dropped=%d, pending=%d after the second pass: the"
		     " raw start was not found dropped",
		     (int)evt.tx_dropped, (int)dw1000_tx_is_pending(dw));
	goto done;
    }
    if (dw->state != DW1000_STATE_IDLE) {
	why = REASON("dw->state is %u, not DW1000_STATE_IDLE (%d), after"
		     " the drop: the case under test never arose",
		     dw->state, DW1000_STATE_IDLE);
	goto done;
    }

    before = fx_counts(f).tx;
    evt_reset();
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (rc != 0) {
	why = REASON("the send after the dropped raw start answered %d,"
		     " not 0", rc);
	goto done;
    }
    settle(f);
    if (fx_counts(f).tx != before + 1) {
	why = REASON("%u frame(s) reached the medium from the send after"
		     " the dropped raw start, want 1 (PMSC %u): the receiver"
		     " was left listening under a state that says IDLE, and"
		     " dropped this send too", fx_counts(f).tx - before,
		     sys_state_pmsc(dw));
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	why = "no completion for the send after the dropped raw start";

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_dropped_into_listening_then_send(dw1000_t *dw, struct fx *f)
{
    return frozen_sighted(dropped_into_listening_then_send_frozen, dw, f);
}

/* A delayed receive requested over an immediate send on the air keeps
 * its mode and its deadline: once the send completes the receiver waits
 * for DX_TIME (PMSC 3, RX_WAIT) instead of listening at once (PMSC 5),
 * and it comes up at that time. The medium holds the completion until the
 * step releases it, so that the request finds the send on the air.
 *
 * On the frozen clock the receiver comes up at DX_TIME to the tick (its
 * low nine bits cleared, as the chip's): one tick short of it the state
 * is still RX_WAIT and the medium has not been asked to receive; at it,
 * RX and one request.
 */
static const char *
delayed_rx_over_send_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    uint64_t    now, dx;
    int64_t     ahead;
    unsigned    pmsc, before, count;
    int         rc;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    p->hold_for_step = true;
    fx_unlock(f);

    dw1000_txrx_idle(dw);
    evt_reset();
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }

    now   = dw1000_get_system_time(dw);
    dx    = (now + MSEC(5)) & ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    ahead = delta(now, dx & ~0x1FFull);
    dw1000_txrx_set_time(dw, dx);
    rc = dw1000_rx_start(dw, DW1000_RX_DELAYED_START);
    if (rc != 0) {
	why = REASON("a delayed rx_start over a send on the air answered"
		     " %d, not 0", rc);
	goto done;
    }

    if (!hold_taken(f)) {
	why = "the medium holds no completion for the send";
	goto done;
    }
    before = fx_counts(f).rx_config;
    fx_release_held(f);
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "no completion for the send";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 3) {
	why = REASON("PMSC reads %u after the send's completion, not 3"
		     " (RX_WAIT): the receiver did not wait for DX_TIME",
		     pmsc);
	goto done;
    }

    advance(f, (uint64_t)ahead - 1);
    pmsc = sys_state_pmsc(dw);
    count = fx_counts(f).rx_config;
    if (pmsc != 3) {
	why = REASON("PMSC reads %u a tick before DX_TIME, not 3 (RX_WAIT)",
		     pmsc);
	goto done;
    }
    if (count != before) {
	why = "the receiver asked the medium to receive a tick before"
	      " DX_TIME";
	goto done;
    }

    advance(f, 1);
    pmsc = sys_state_pmsc(dw);
    count = fx_counts(f).rx_config;
    if (pmsc != 5) {
	why = REASON("PMSC reads %u at DX_TIME, not 5 (RX)", pmsc);
	goto done;
    }
    if (count != before + 1)
	why = REASON("the medium was asked to receive %u times at DX_TIME,"
		     " want 1", count - before);

done:
    /* A completion still held is let go: landing before the TRXOFF it
     * completes the send, after it the model drops it. */
    fx_release_held(f);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_delayed_rx_over_send_keeps_deadline(dw1000_t *dw, struct fx *f)
{
    return frozen(delayed_rx_over_send_frozen, dw, f);
}

/* rx_keep_on, the receiver up: a delayed receive programmed in the
 * past and refused with DW1000_RX_ERR_TOO_LATE under
 * DW1000_RX_IDLE_ON_DELAY_ERROR leaves the receiver down, and the next
 * pass must not bring it back for a policy the refusal ended.
 */
static const char *
step_refused_delayed_start_ends_keep_on(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    uint64_t    dx;
    unsigned    pmsc;
    int         rc;

    sim_cfgp->rx_keep_on = 1;
    rearm = false;

    fx_lock(f)->deliver = false;
    fx_unlock(f);

    evt_reset();
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    dx = (dw1000_get_system_time(dw) - MSEC(5)) &
	 ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    dw1000_txrx_set_time(dw, dx);
    rc = dw1000_rx_start(dw, DW1000_RX_DELAYED_START |
			     DW1000_RX_IDLE_ON_DELAY_ERROR);
    if (rc != DW1000_RX_ERR_TOO_LATE) {
	why = REASON("a late delayed receive with"
		     " DW1000_RX_IDLE_ON_DELAY_ERROR answered %d, not"
		     " DW1000_RX_ERR_TOO_LATE (%d)", rc,
		     DW1000_RX_ERR_TOO_LATE);
	goto done;
    }

    dw1000_process_events(dw);
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 1)
	why = REASON("PMSC reads %u after a pass with nothing pending, not"
		     " 1 (IDLE): the refused start was still wanted", pmsc);
    else if (dw->rx_want != DW1000_RX_WANT_NONE)
	why = "dw->rx_want is set after a start refused with"
	      " DW1000_RX_ERR_TOO_LATE";

done:
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}


/* dw1000_configure() over a delayed send still waiting for its DX_TIME.
 * The TRXOFF it ends on cancels the send, and the chip raises no TXFRS
 * for it, so nothing of the send may stand afterwards: still pending, it
 * refuses the next send until the dropped-send check gives up on it, and
 * the TX clock forced on for it (Errata 1.4 3.1, TX-1) stays forced.
 */
static const char *
step_reconfigure_over_pending_send(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    uint8_t     ctrl0;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) + MSEC(300)) &
			 ((1ull << DW1000_TIME_CLOCK_BITS) - 1));
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_DELAYED_START) != 0) {
	why = "the delayed send was refused";
	goto done;
    }
    if (!dw1000_tx_is_pending(dw) || !dw->tx_clk_forced) {
	why = "the delayed send is not pending with its TX clock forced:"
	      " the case under test never arose";
	goto done;
    }

    if (dw1000_configure(dw, &radio) != 0) {
	why = "dw1000_configure refused the radio";
	goto done;
    }

    ctrl0 = _dw1000_reg_read8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0);
    if (dw1000_tx_is_pending(dw))
	why = REASON("dw->state is %u after dw1000_configure() cancelled"
		     " the delayed send: the send still reads pending",
		     dw->state);
    else if (dw->tx_clk_forced ||
	     ((ctrl0 & DW1000_MSK_PMSC_CTRL0_TXCLKS) != 0))
	why = REASON("PMSC_CTRL0 is 0x%02x and tx_clk_forced %u after"
		     " dw1000_configure() cancelled the delayed send: its"
		     " TX clock is still forced on",
		     (unsigned)ctrl0, (unsigned)dw->tx_clk_forced);
    else if (dw->tx_suspect != 0)
	why = "tx_suspect still stamped after dw1000_configure()";

done:
    dw1000_txrx_off(dw);
    return why;
}

/* A dw1000_rx_start() made over a response-expected send on the air, its
 * response landing in the same pass as the completion. The start is
 * recorded (ONCE), to be honoured at the completion. Single buffered,
 * the WAIT4RESP receiver is one-shot and has finished with that frame,
 * so the recorded start has to bring the receiver back up; left in
 * RX_W4R, the pass takes the chip for listening, spends the start, and
 * the receiver the host asked for never comes up. Double buffered, the
 * good-frame branch already restarts it.
 *
 * On the frozen clock the medium holds the send's completion until the
 * start is recorded, so the send is on the air at the start whatever
 * the host's pace, and the release sends the completion and then the
 * send's own frame as its response.
 */
static const char *
once_start_response_beside_completion_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const uint32_t both = DW1000_FLG_SYS_STATUS_RXFCG |
			  DW1000_FLG_SYS_STATUS_TXFRS;
    const char    *why  = NULL;
    uint32_t       status;
    unsigned       pmsc;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->answer_tx     = true;
    p->tx_done_delay = 0;
    p->hold_for_step = true;
    fx_unlock(f);

    dw1000_txrx_off(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    if (!hold_taken(f)) {
	why = "the medium holds no completion for the send";
	goto done;
    }
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start over the send was not recorded";
	goto done;
    }
    if (dw->rx_want != DW1000_RX_WANT_ONCE) {
	why = REASON("dw->rx_want is %u after a start over the send, not"
		     " ONCE", (unsigned)dw->rx_want);
	goto done;
    }

    fx_release_held(f);
    status = sim_wait_status(dw, f);
    if ((status & both) != both) {
	why = REASON("the status word does not carry both RXFCG and TXFRS"
		     " (0x%08" PRIx32 ") after the completion and its"
		     " response", status);
	goto done;
    }

    dw1000_process_events(dw);
    if (!evt.rx_ok || !evt.tx_done) {
	why = REASON("rx_ok=%d tx_done=%d after the pass carrying the"
		     " response and the completion",
		     (int)evt.rx_ok, (int)evt.tx_done);
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (pmsc != 5)
	why = REASON("PMSC reads %u and dw->state %u after the response"
		     " beside its completion, not 5 (RX): the start"
		     " recorded over the send was lost", pmsc, dw->state);

done:
    /* A completion still held is let go: landing before the TRXOFF it
     * completes the send, after it the model drops it. */
    fx_release_held(f);
    fx_lock(f)->answer_tx = false;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_once_start_response_beside_completion(dw1000_t *dw, struct fx *f)
{
    return frozen(once_start_response_beside_completion_frozen, dw, f);
}

/* rx_keep_on with no tx_done callback: TXFRS is unmasked at a send that
 * owes the receiver a restart (step_keep_on_without_tx_done_wakes), and
 * masked again once that completion has been seen. Left unmasked, every
 * later completion raises the interrupt of a host that asked for none.
 * A mask the host set itself is not the driver's, and stays.
 */
static const char *
step_wake_masked_after_completion(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t    mask;

    sim_cfgp->rx_keep_on = 1;
    sim_cfgp->cb.tx_done = NULL;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, false);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f)) {
	why = "no interrupt for the send's completion: the case under test"
	      " never arose";
	goto done;
    }
    mask = _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE);
    if (mask & DW1000_FLG_SYS_MASK_MTXFRS) {
	why = REASON("SYS_MASK is 0x%08" PRIx32 " after the completion"
		     " the driver unmasked TXFRS for: MTXFRS is still set",
		     mask);
	goto done;
    }

    /* The host's own unmask is left as it is. */
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, true);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the second send was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f)) {
	why = "no interrupt for the second send's completion";
	goto done;
    }
    mask = _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE);
    if (!(mask & DW1000_FLG_SYS_MASK_MTXFRS))
	why = REASON("SYS_MASK is 0x%08" PRIx32 " after a completion with"
		     " MTXFRS set by the host: the driver masked it",
		     mask);

done:
    sim_cfgp->cb.tx_done = cb_tx_done;
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MTXFRS, true);
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* The nodes' host masks its whole SYS_MASK before every pass and unmasks
 * it after (dw1000_interrupt()), MTXFRS in it. A send made inside the
 * pass, from tx_done under rx_keep_on, finds MTXFRS masked and unmasks
 * it for the receiver restart its completion owes (_dw1000_tx_wake()).
 * The host's unmask after the pass is its own word on TXFRS: the
 * completion, taken outside a pass as Spank takes it (idle, then the
 * acknowledgement), leaves MTXFRS unmasked.
 */
static bool wrap_send_once;
static int  wrap_send_rc;

static void
cb_tx_done_send_once(dw1000_t *dw, uint32_t status)
{
    (void)status;
    evt.tx_done = true;
    if (wrap_send_once) {
	wrap_send_once = false;
	wrap_send_rc   = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
					DW1000_TX_IMMEDIATE);
    }
}

static const char *
step_wake_host_unmask_around_pass(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const uint32_t host = dw->sys_mask;
    const char    *why  = NULL;
    uint32_t       mask;

    if (!(host & DW1000_FLG_SYS_MASK_MTXFRS))
	return "the host's mask holds no MTXFRS: the case under test never"
	       " arose";
    sim_cfgp->rx_keep_on = 1;
    sim_cfgp->cb.tx_done = cb_tx_done_send_once;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    wrap_send_once = true;
    wrap_send_rc   = -1000;
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the first send was refused";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the first send's completion";
	goto done;
    }

    /* The pass, the whole mask off around it; tx_done sends. */
    dw1000_interrupt(dw, host, false);
    dw1000_process_events(dw);
    dw1000_interrupt(dw, host, true);
    if (wrap_send_rc != 0) {
	why = REASON("the send from tx_done answered %d, not 0",
		     wrap_send_rc);
	goto done;
    }

    /* Its completion, taken outside a pass. */
    (void)sim_wait_line(f);
    dw1000_txrx_idle(dw);
    dw1000_tx_clear_status_done(dw);
    mask = _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE);
    if (!(mask & DW1000_FLG_SYS_MASK_MTXFRS) ||
	!(dw->sys_mask & DW1000_FLG_SYS_MASK_MTXFRS))
	why = REASON("SYS_MASK is 0x%08" PRIx32 " (the driver's copy 0x%08"
		     PRIx32 ") after the completion of a send made with"
		     " MTXFRS masked by the host and unmasked by it after"
		     " the pass: the driver masked it", mask, dw->sys_mask);

done:
    wrap_send_once       = false;
    sim_cfgp->cb.tx_done = cb_tx_done;
    dw1000_interrupt(dw, host, true);
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

/* dw1000_tx_fctrl() handed a length past dw1000_tx_get_frame_maxsize()
 * refuses it with DW1000_TX_ERR_FRAME_SIZE and leaves TX_FCTRL as it
 * was: shifted into place, the length would reach the bitrate bits, and
 * held to the maximum, the frame would go out short. An offset past the
 * 10-bit TXBOFFS field is refused the same way. The maximum length
 * itself is written.
 */
static const char *
step_tx_fctrl_refuses_too_long(dw1000_t *dw, struct fx *f)
{
    const size_t max = dw1000_tx_get_frame_maxsize(dw);
    uint32_t     before, after;
    int          rc;

    (void)f;
    if ((rc = dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE)) != 0)
	return REASON("a %d byte frame answered %d, not 0", FRAME_LEN, rc);
    before = _dw1000_reg_read32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE);

    rc = dw1000_tx_fctrl(dw, max + 1, 0, DW1000_TX_IMMEDIATE);
    if (rc != DW1000_TX_ERR_FRAME_SIZE)
	return REASON("a %zu byte frame, one over the %zu byte maximum,"
		      " answered %d, not DW1000_TX_ERR_FRAME_SIZE (%d)",
		      max + 1, max, rc, DW1000_TX_ERR_FRAME_SIZE);
    after = _dw1000_reg_read32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE);
    if (after != before)
	return REASON("TX_FCTRL went from 0x%08" PRIx32 " to 0x%08" PRIx32
		      " for a refused length", before, after);

    /* An offset past the 10-bit TXBOFFS field, the same way. */
    rc = dw1000_tx_fctrl(dw, FRAME_LEN, 1024, DW1000_TX_IMMEDIATE);
    if (rc != DW1000_TX_ERR_FRAME_SIZE)
	return REASON("a buffer offset of 1024, one past TXBOFFS, answered"
		      " %d, not DW1000_TX_ERR_FRAME_SIZE (%d)",
		      rc, DW1000_TX_ERR_FRAME_SIZE);
    after = _dw1000_reg_read32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE);
    if (after != before)
	return REASON("TX_FCTRL went from 0x%08" PRIx32 " to 0x%08" PRIx32
		      " for a refused offset", before, after);

    if ((rc = dw1000_tx_fctrl(dw, max, 0, DW1000_TX_IMMEDIATE)) != 0)
	return REASON("a %zu byte frame, the maximum, answered %d, not 0",
		      max, rc);
    after = _dw1000_reg_read32(dw, DW1000_REG_TX_FCTRL, DW1000_OFF_NONE);
    if ((after & DW1000_MSK_TX_FCTRL_TFLE_TFLEN) != max)
	return REASON("TX_FCTRL is 0x%08" PRIx32 " for a %zu byte frame",
		      after, max);

    /* Left as the other transmit steps expect it. */
    (void)dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    return NULL;
}

/* A delayed receive recorded over a send, whose DX_TIME has passed by the
 * time the send completes: the chip refuses the delay when the driver
 * enables the receiver for it, and the receiver listens at once. The
 * host, whose dw1000_rx_start() returned 0 long before, is told through
 * rx_error, its status HPDWARN with no receive error bit. A delay still
 * ahead at the completion reports nothing, and waits.
 */
static const char *
step_delayed_rx_over_send_late_reported(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    const char    *why  = NULL;
    unsigned       pmsc;
    int            pass;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = MSEC(100);
    fx_unlock(f);

    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);

    /* Pass 0: the delay passes while the completion is held. Pass 1, the
     * control: the delay is well past the completion. */
    for (pass = 0; pass < 2; pass++) {
	const uint64_t ahead = pass == 0 ? MSEC(10) : MSEC(400);
	int            rc;

	dw1000_txrx_off(dw);
	evt_reset();
	if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			   DW1000_TX_IMMEDIATE) != 0) {
	    why = "the send was refused";
	    goto done;
	}
	dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) + ahead) & mask);
	rc = dw1000_rx_start(dw, DW1000_RX_DELAYED_START);
	if (rc != 0) {
	    why = REASON("a delayed rx_start over a send on the air"
			 " answered %d, not 0", rc);
	    goto done;
	}
	advance(f, MSEC(100));
	if (!sim_wait_for(dw, f, &evt.tx_done)) {
	    why = "no completion for the send";
	    goto done;
	}
	pmsc = sys_state_pmsc(dw);
	if (pass == 0) {
	    if (!evt.rx_error ||
		(evt.rx_error_status != DW1000_FLG_SYS_STATUS_HPDWARN)) {
		why = REASON("rx_error %s (status 0x%08" PRIx32 ", PMSC %u)"
			     " for the completion whose recorded delayed"
			     " receive found its DX_TIME passed, not called"
			     " with HPDWARN alone: the dropped delay went"
			     " unreported",
			     evt.rx_error ? "called" : "not called",
			     evt.rx_error_status, pmsc);
		goto done;
	    }
	    if (pmsc != 5) {
		why = REASON("PMSC reads %u after the late delayed receive,"
			     " not 5 (RX): no fallback to an immediate"
			     " start", pmsc);
		goto done;
	    }
	} else {
	    if (evt.rx_error) {
		why = REASON("rx_error called (status 0x%08" PRIx32 ") for a"
			     " delayed receive still ahead",
			     evt.rx_error_status);
		goto done;
	    }
	    if (pmsc != 3) {
		why = REASON("PMSC reads %u after the completion, not 3"
			     " (RX_WAIT): the receiver did not wait for"
			     " DX_TIME", pmsc);
		goto done;
	    }
	}
    }

done:
    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    return why;
}

/*----------------------------------------------------------------------*/
/* Harness                                                              */
/*----------------------------------------------------------------------*/

/* A word whose coarse field is 111 is the output turned off; decoding it
 * as a gain would report a 61 half-dB output from a silent transmitter.
 */
static const char *
step_tx_power_off_sentinel(void)
{
    static const uint32_t off[] = { 0x00E00000, 0xE0E0E0E0, 0x00FF0000 };

    for (size_t i = 0 ; i < sizeof(off) / sizeof(off[0]) ; i++) {
	unsigned got = dw1000_tx_power_to_05db(off[i]);
	if (got != UINT8_MAX)
	    return REASON("0x%08" PRIx32 " decodes to %u half-dB, want the"
			  " off sentinel %u", off[i], got, (unsigned)UINT8_MAX);
    }
    if (dw1000_tx_power_to_05db(0x00000000) != 30)
	return REASON("0x00 decodes to %u half-dB, want 30",
		      (unsigned)dw1000_tx_power_to_05db(0x00000000));
    return NULL;
}

/* With lde_loading off the driver clears LDERUNE, and the chip then
 * posts every good frame with RXFCG and the detect bits but never
 * LDEDONE. That word is also the mark of a frame whose LDE run a TRXOFF
 * cut, and a driver that tests for the cut without asking whether the
 * LDE runs at all reports every frame such a node receives through
 * rx_error, and none through rx_ok.
 */
static const char *
step_lde_off_good_frame(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t    status;

    static const struct dw1000_emulation_rx_diagnostics knob = {
	.fp_index = 0x1103, .fp_ampl1 = 0x1104,
    };
    uint64_t    stamp = ~0ull;
    uint16_t    fp_index = 0xFFFF, fp_ampl1 = 0xFFFF;

    sim_cfgp->rx_keep_on  = 0;
    sim_cfgp->lde_loading = 0;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    dw1000_hardreset(dw);
    if (dw1000_initialise(dw) != 0) {
	why = "dw1000_initialise failed with LDE loading off";
	goto done;
    }
    if (dw1000_configure(dw, &radio) != 0) {
	why = "dw1000_configure failed with LDE loading off";
	goto done;
    }

    /* After the reset, which empties the plans. */
    dw1000_emulation_rx_default(fx_emulation(f),
	&(struct dw1000_emulation_rx_plan){ .diag = knob });

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the frame did not complete";
	goto done;
    }

    /* Get it back, and look at the word before the pass does. */
    fx_lock(f)->deliver = true;
    fx_unlock(f);

    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the good frame";
	goto done;
    }
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG) ||
	(status & DW1000_FLG_SYS_STATUS_LDEDONE)) {
	why = REASON("status 0x%08" PRIx32 " after the good frame, want"
		     " RXFCG set and LDEDONE clear with LDERUNE clear",
		     status);
	goto done;
    }

    /* No LDE run: RX_STAMP, FP_INDEX and FP_AMPL1 read 0 (DW1000.md),
     * whatever the plan's diagnostics hold.
     */
    _dw1000_reg_read(dw, DW1000_REG_RX_TIME, DW1000_OFF_RX_TIME_RX_STAMP,
		     (uint8_t *)&stamp, 5);
    stamp &= 0xFFFFFFFFFFull;
    fp_index = _dw1000_reg_read16(dw, DW1000_REG_RX_TIME,
				  DW1000_OFF_RX_TIME_FP_INDEX);
    fp_ampl1 = _dw1000_reg_read16(dw, DW1000_REG_RX_TIME,
				  DW1000_OFF_RX_TIME_FP_AMPL1);
    if (stamp != 0 || fp_index != 0 || fp_ampl1 != 0) {
	why = REASON("RX_STAMP 0x%" PRIx64 ", FP_INDEX %u, FP_AMPL1 %u with"
		     " LDERUNE clear, want 0 each", stamp,
		     (unsigned)fp_index, (unsigned)fp_ampl1);
	goto done;
    }

    dw1000_process_events(dw);
    if (!evt.rx_ok || evt.rx_error)
	why = REASON("rx_ok %d and rx_error %d for a good frame received"
		     " with LDE loading off (status 0x%08" PRIx32 ")",
		     evt.rx_ok ? 1 : 0, evt.rx_error ? 1 : 0, status);

done:
    dw1000_emulation_rx_default(fx_emulation(f), NULL);
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_txrx_off(dw);

    /* Back to the configuration main() set up. */
    sim_cfgp->lde_loading = 1;
    dw1000_hardreset(dw);
    if ((dw1000_initialise(dw) != 0 || dw1000_configure(dw, &radio) != 0)
	&& (why == NULL))
	why = "the node could not be set up again with LDE loading on";
    return why;
}

/* LDE loading asked for and not done: the node is initialised with
 * lde_loading off, so no LDELOAD is written, then LDERUNE is set again
 * and lde_loading turned on, as a driver whose load was skipped. The
 * frame ends with RXDFR alone (UM 7.2.17, p. 88, the NOTE under RXDFR).
 * Shared by the two steps below; @p lone_status gets the word.
 */
static const char *
lde_absent_setup(dw1000_t *dw, struct fx *f, uint32_t *lone_status)
{
    struct fx_policy *p;
    uint32_t          status, ctrl1;

    sim_cfgp->lde_loading = 0;
    rearm = false;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);

    dw1000_hardreset(dw);
    if ((dw1000_initialise(dw) != 0) || (dw1000_configure(dw, &radio) != 0))
	return "dw1000_initialise or dw1000_configure failed with LDE"
	       " loading off";
    ctrl1 = _dw1000_reg_read32(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL1);
    _dw1000_reg_write32(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL1,
			ctrl1 | DW1000_FLG_PMSC_CTRL1_LDERUNE);
    sim_cfgp->lde_loading = 1;

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0)
	return "the frame was refused";
    if (!sim_wait_irq(dw, f) || !evt.tx_done)
	return "the frame did not complete";

    fx_lock(f)->deliver = true;
    fx_unlock(f);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    settle(f);
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    *lone_status = status;
    if ((status & (DW1000_FLG_SYS_STATUS_RXDFR   | DW1000_FLG_SYS_STATUS_RXFCG |
		   DW1000_FLG_SYS_STATUS_RXFCE   |
		   DW1000_FLG_SYS_STATUS_LDEDONE |
		   DW1000_FLG_SYS_STATUS_LDEERR)) != DW1000_FLG_SYS_STATUS_RXDFR)
	return REASON("SYS_STATUS 0x%08" PRIx32 " after the frame, not RXDFR"
		      " alone of RXDFR, RXFCG, RXFCE, LDEDONE and LDEERR: the"
		      " case under test never arose", status);
    if (sys_state_pmsc(dw) != 1)
	return REASON("PMSC %u after the lone RXDFR, not 1 (IDLE): the case"
		      " under test never arose", sys_state_pmsc(dw));
    return NULL;
}

static const char *
lde_absent_restore(dw1000_t *dw, struct fx *f, const char *why)
{
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    sim_cfgp->rx_keep_on  = 0;
    sim_cfgp->lde_loading = 1;
    dw1000_hardreset(dw);
    if ((dw1000_initialise(dw) != 0 || dw1000_configure(dw, &radio) != 0)
	&& (why == NULL))
	why = "the node could not be set up again with LDE loading on";
    evt_reset();
    return why;
}

/* The lone RXDFR with the LDE asked for: the pass takes the errors'
 * route. rx_error gets the word with RXDFR in it, rx_ok is not called,
 * the receiver is reset (UM 4.1.6: SOFTRESET, written 0xE0 by the step
 * first, reads 0xF0 once the driver's reset has run) and, under
 * rx_keep_on, up again. */
static const char *
step_lde_absent_is_an_error(dw1000_t *dw, struct fx *f)
{
    const char *why;
    uint32_t    lone = 0;
    uint8_t     softreset;

    sim_cfgp->rx_keep_on = 1;
    if ((why = lde_absent_setup(dw, f, &lone)) != NULL)
	goto done;

    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xE0);
    evt_reset();
    dw1000_process_events(dw);
    softreset = _dw1000_reg_read8(dw, DW1000_REG_PMSC,
				  DW1000_OFF_PMSC_CTRL0_SOFTRESET);
    if (!evt.rx_error || evt.rx_ok ||
	!(evt.rx_error_status & DW1000_FLG_SYS_STATUS_RXDFR)) {
	why = REASON("rx_error %d (status 0x%08" PRIx32 "), rx_ok %d for a"
		     " lone RXDFR (0x%08" PRIx32 "): want rx_error with RXDFR"
		     " and no rx_ok", (int)evt.rx_error, evt.rx_error_status,
		     (int)evt.rx_ok, lone);
	goto done;
    }
    if (softreset != 0xF0) {
	why = REASON("SOFTRESET reads 0x%02x after the pass: the receiver"
		     " was not reset", (unsigned)softreset);
	goto done;
    }
    if (!receiver_is_up(dw))
	why = REASON("PMSC %u after the pass under rx_keep_on: the receiver"
		     " was not started again", sys_state_pmsc(dw));

done:
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xF0);
    return lde_absent_restore(dw, f, why);
}

/* A dw1000_rx_start() over a lone RXDFR, no pass run: no frame is due
 * (RXFCG is not set), so the start is made at once and not recorded
 * for a pass, the enable clearing RXDFR (UM 7.2.17, p. 88). */
static const char *
step_rx_start_over_lde_absent(dw1000_t *dw, struct fx *f)
{
    const char *why;
    uint32_t    lone = 0;
    unsigned    pmsc;

    sim_cfgp->rx_keep_on = 0;
    if ((why = lde_absent_setup(dw, f, &lone)) != NULL)
	goto done;

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start over the lone RXDFR failed";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if ((pmsc != 5) || (dw->rx_want != DW1000_RX_WANT_NONE))
	why = REASON("PMSC %u and rx_want %u after a start over a lone RXDFR"
		     " (0x%08" PRIx32 "), not 5 (RX) and 0: the start was not"
		     " made at once", pmsc, dw->rx_want, lone);

done:
    return lde_absent_restore(dw, f, why);
}

/* The late completion of an abandoned send does not complete the next.
 *
 * Send A reaches the medium and its completion is held there; the host
 * turns the transceiver off and starts send B, and only once B has
 * reached it does the medium send A's completion, then B's. A TRXOFF aborts
 * a send, so A's completion is owed to nobody: TXFRS and TX_TIME must
 * come from B's alone, or B ends early with A's timestamp.
 */
static const char *
step_late_completion_not_the_next_send(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    struct fx_policy *p;
    uint64_t    a_time, b_time, reported;
    unsigned    released;

    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    p->hold_tx_done  = true;
    fx_unlock(f);
    released = fx_counts(f).held_sent;

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "send A was refused";
	goto done;
    }
    a_time = fx_counts(f).tx_done_time;
    dw1000_txrx_off(dw);

    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "send B was refused after the TRXOFF";
	goto done;
    }
    if (!sim_wait_for(dw, f, &evt.tx_done)) {
	why = "no completion for send B";
	goto done;
    }

    b_time   = fx_counts(f).tx_done_time;
    released = fx_counts(f).held_sent - released;

    if (released != 1) {
	why = REASON("the medium released %u held completions, want 1",
		     released);
	goto done;
    }
    reported = dw1000_tx_get_rmarker_time(dw);
    if (reported != b_time)
	why = REASON("TX_STAMP is 0x%010" PRIx64 " after send B, want B's"
		     " 0x%010" PRIx64 " (A's late completion carried"
		     " 0x%010" PRIx64 ")", reported, b_time, a_time);

done:
    /* A completion still held, or a hold not taken, is let go: the next
     * step's send must not be held. */
    fx_release_held(f);
    dw1000_txrx_off(dw);
    return why;
}

/* A node on @p e, with the configuration @p cfg points at. */
static bool
node_start(dw1000_t *dw, dw1000_config_t *cfg, struct dw1000_emulation *e,
	   const char *name)
{
    cfg->irq->emulation   = e;
    cfg->reset->emulation = e;
    cfg->spi->emulation   = e;

    dw1000_init(dw, cfg);
    dw1000_hardreset(dw);
    if (dw1000_initialise(dw) != 0) {
	fprintf(stderr, "timing: dw1000_initialise failed on the %s\n", name);
	return false;
    }
    if (dw1000_configure(dw, &radio) != 0) {
	fprintf(stderr, "timing: dw1000_configure failed on the %s\n", name);
	return false;
    }
    return true;
}


/* Single buffered: a receiver the host enabled again over a frame not
 * yet reported is up when that frame's pass runs, and the state must say
 * so. The pass books IDLE ("the chip is idle once the frame is in"), the
 * next send then skips its TRXOFF, and its start goes into a listening
 * receiver, where the chip drops it (DW1000.md, "A transmit start
 * written into an enabled receiver is dropped").
 *
 * @p w4r: the frame is the response a WAIT4RESP receiver took in, and
 * the host's dw1000_rx_start() comes after it, the completion and the
 * response both unprocessed (a host that polls for its completion and
 * then listens). Else the frame lands in a receiver the host started,
 * and the host starts it again (the table's "RXENAB again, RX").
 */
static const char *
rx_start_over_unread(dw1000_t *dw, struct fx *f, bool w4r)
{
    const uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);
    uint8_t	   frame[FRAME_LEN];
    struct fx_policy *p;
    const char	  *why = NULL;
    unsigned	   pmsc;

    if (TIMING_DBLBUFF)
	return NULL;		     /* single buffered only */

    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]	   = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    evt_reset();

    if (w4r) {
	if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			   DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0)
	    return "the response-expected send was refused";
	settle(f);
	if (!dw1000_tx_is_status_done(dw) || (sys_state_pmsc(dw) != 5))
	    return "the send did not complete into a WAIT4RESP receiver";
    } else if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	return "dw1000_rx_start did not start the reception";
    }

    /* The frame in, its pass not run yet. */
    fx_deliver(f, 0, frame, sizeof(frame), false);
    (void)sim_wait_line(f);
    if (!(_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE) &
	  DW1000_FLG_SYS_STATUS_RXFCG))
	return "the frame did not raise RXFCG";

    /* The host listens again, then the frame's pass runs. */
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "the second dw1000_rx_start was refused";
	goto done;
    }
    dw1000_process_events(dw);
    if (!evt.rx_ok) {
	why = "the frame was not reported";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (((pmsc != 5) && (pmsc != 3)) || (dw->state != DW1000_STATE_RX))
	why = REASON("after the frame's pass PMSC reads %u and dw->state"
		     " %u, not the receiver the host started over the unread"
		     " frame", pmsc, dw->state);
    if ((pmsc == 5) && (dw->state == DW1000_STATE_IDLE)) {
	/* What it costs: the next send. */
	evt_reset();
	if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			   DW1000_TX_IMMEDIATE) != 0) {
	    why = "the send after the frame was refused";
	    goto done;
	}
	advance(f, MSEC(1));
	(void)sim_wait_for(dw, f, &evt.tx_done);
	why = REASON("after the frame's pass the state is IDLE and PMSC"
		     " reads 5 (RX): the receiver the host started over the"
		     " unread frame is up unseen; the next send %s (PMSC %u,"
		     " tx pending %d)",
		     evt.tx_done ? "completed" : "never completed, its"
		     " start written into the listening receiver",
		     sys_state_pmsc(dw), (int)dw1000_tx_is_pending(dw));
    }

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_rx_start_over_unread_frame(dw1000_t *dw, struct fx *f)
{ return rx_start_over_unread(dw, f, false); }

static const char *
step_rx_start_over_unread_response(dw1000_t *dw, struct fx *f)
{ return rx_start_over_unread(dw, f, true); }

/* Single buffered: a frame whose pass is due is RXFCG, not RXDFR. A
 * frame failed on its FCS leaves RXDFR beside RXFCE; with MRXFCE masked
 * no pass is due for it, and a start made over it is made at once, the
 * enable clearing RXDFR (UM 7.2.17, p. 88): nothing is recorded. Taken
 * for a frame, the start was recorded for a pass that never comes and
 * the receiver stayed down. The control: a good frame left unread, its
 * RXFCG and RXDFR standing, still has the start recorded and made by
 * its pass. */
static const char *
step_rx_start_over_masked_bad_frame(dw1000_t *dw, struct fx *f)
{
    const uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);
    uint8_t        bad[FRAME_LEN];
    uint8_t        good[FX_BURST_FRAME_LEN];
    struct fx_policy *p;
    const char    *why = NULL;
    uint32_t       status;
    unsigned       pmsc;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    memcpy(bad, payload, PAYLOAD_LEN);
    bad[PAYLOAD_LEN]     = (uint8_t)(fcs & 0xFF);
    bad[PAYLOAD_LEN + 1] = (uint8_t)((fcs >> 8) ^ 0xFF);   /* bad FCS */
    fx_burst_frame(good, 0x33);

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    evt_reset();

    /* The bad frame in, its error masked, no pass run. */
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MRXFCE, false);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    fx_deliver(f, 0, bad, sizeof(bad), false);
    settle(f);
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if ((status & (DW1000_FLG_SYS_STATUS_RXDFR | DW1000_FLG_SYS_STATUS_RXFCE |
		   DW1000_FLG_SYS_STATUS_RXFCG)) !=
	(DW1000_FLG_SYS_STATUS_RXDFR | DW1000_FLG_SYS_STATUS_RXFCE)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " after the bad frame does"
		     " not carry RXDFR and RXFCE alone of the three: the"
		     " case under test never arose", status);
	goto done;
    }

    /* The start over it: made, not recorded. */
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start over the masked bad frame failed";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if ((dw->rx_want != DW1000_RX_WANT_NONE) || (pmsc != 5)) {
	why = REASON("rx_want %u and PMSC %u after a start over a bad frame"
		     " with MRXFCE masked, not 0 and 5 (RX): the start was"
		     " recorded for a pass that is not due", dw->rx_want,
		     pmsc);
	goto done;
    }

    /* The control: a good frame left unread. */
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MRXFCE, true);
    dw1000_txrx_off(dw);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "the control's dw1000_rx_start did not start the reception";
	goto done;
    }
    fx_deliver(f, 0, good, sizeof(good), false);
    (void)sim_wait_line(f);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "the control's start over the unread frame failed";
	goto done;
    }
    if (dw->rx_want != DW1000_RX_WANT_ONCE) {
	why = REASON("rx_want %u after a start over an unread good frame,"
		     " not ONCE: the start was not recorded", dw->rx_want);
	goto done;
    }
    dw1000_process_events(dw);
    pmsc = sys_state_pmsc(dw);
    if (!evt.rx_ok || (pmsc != 5) || (dw->rx_want != DW1000_RX_WANT_NONE))
	why = REASON("rx_ok %d, PMSC %u, rx_want %u after the control's"
		     " pass, not 1, 5 (RX) and 0", (int)evt.rx_ok, pmsc,
		     dw->rx_want);

done:
    dw1000_interrupt(dw, DW1000_FLG_SYS_MASK_MRXFCE, true);
    dw1000_txrx_off(dw);
    (void)sim_wait_line(f);
    evt_reset();
    return why;
}

/* Double buffered: two frames in before the pass, the receiver down when
 * it runs, and both are reported.
 *
 * A frame lands and is left unread; the host sends over it, a response
 * expected; the response lands in the other buffer through WAIT4RESP's
 * receiver before any pass runs. Both buffers are held, the pointers on
 * one buffer, the chip idle. The pass that reports the first frame does
 * not enable the receiver again (a frame beside a completion), so it
 * clears RXDFR|RXFCG|LDEDONE, and with both buffers held that clear
 * wipes the newer frame's (DW1000.md, "With both buffers held, a status
 * clear of the swinging bits wipes the newer frame's"): the toggle lands
 * on a buffer with nothing to report.
 */
static unsigned both_held_ok_count;
static uint8_t  both_held_ok_first[4];

static void
cb_rx_ok_first_octet(dw1000_t *dw, uint32_t status, size_t length, bool rng)
{
    uint8_t b = 0;
    (void)status; (void)length; (void)rng;
    dw1000_rx_read_frame_data(dw, &b, 1, 0);
    if (both_held_ok_count < 4)
	both_held_ok_first[both_held_ok_count] = b;
    both_held_ok_count++;
}

static const char *
step_both_held_beside_completion(dw1000_t *dw, struct fx *f)
{
    uint8_t	   one[FX_BURST_FRAME_LEN], two[FX_BURST_FRAME_LEN];
    struct fx_policy *p;
    const char	  *why = NULL;
    uint32_t	   before, after;
    int		   i;

    if (!TIMING_DBLBUFF)
	return NULL;		     /* double buffered only */

    fx_burst_frame(one, 0x11);
    fx_burst_frame(two, 0x22);

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    evt_reset();
    both_held_ok_count = 0;
    sim_cfgp->cb.rx_ok = cb_rx_ok_first_octet;

    /* A frame in, unread. */
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    fx_deliver(f, 0, one, sizeof(one), false);
    (void)sim_wait_line(f);

    /* The send over it, a response expected, and the response in. */
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    settle(f);
    if (!dw1000_tx_is_status_done(dw) || (sys_state_pmsc(dw) != 5)) {
	why = "the send did not complete into a WAIT4RESP receiver";
	goto done;
    }
    fx_deliver(f, 0, two, sizeof(two), false);
    settle(f);
    before = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);

    /* Every pass a host would run, and one more. */
    for (i = 0; i < 4; i++) {
	(void)sim_wait_line(f);
	dw1000_process_events(dw);
    }
    after = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if ((both_held_ok_count != 2) || (both_held_ok_first[1] != 0x22))
	why = REASON("two frames in before the pass (SYS_STATUS 0x%08" PRIx32
		     "), rx_ok called %u time(s), first octets 0x%02x 0x%02x:"
		     " the response in the other buffer was never reported"
		     " (SYS_STATUS 0x%08" PRIx32 " after 4 passes, rx_error %d)",
		     before, both_held_ok_count, both_held_ok_first[0],
		     both_held_ok_count > 1 ? both_held_ok_first[1] : 0, after,
		     (int)evt.rx_error);

done:
    sim_cfgp->cb.rx_ok = cb_rx_ok;
    dw1000_txrx_off(dw);
    return why;
}

/* Double buffered, RXAUTR clear: a frame reported with both buffers held
 * and no completion beside it. ICRBP is back on the buffer rx_ok reads,
 * so a receiver enabled before the read-out would take the next frame
 * there and overrun both (UM 4.3.5; DW1000.md, "With both buffers held").
 * The pass leaves the receiver down through rx_ok, as beside a
 * completion, and the end of the pass enables it after the toggle. A
 * frame delivered from inside rx_ok is then lost to a receiver that is
 * off, not an overrun of both buffers.
 *
 * Two ways to both buffers held: a dw1000_rx_start() over an unread
 * frame (@p after_w4r false) and a second frame in after it; or, after
 * the pass of step_both_held_beside_completion, which enables the
 * receiver at its end with the newer frame unread, one more frame
 * before the next pass (@p after_w4r true).
 */
static struct fx *both_held_inject_f;
static uint8_t    both_held_inject[FX_BURST_FRAME_LEN];
static bool       both_held_inject_due;

static void
cb_rx_ok_inject(dw1000_t *dw, uint32_t status, size_t length, bool rng)
{
    cb_rx_ok_first_octet(dw, status, length, rng);
    if (both_held_inject_due) {
	both_held_inject_due = false;
	fx_deliver(both_held_inject_f, 0, both_held_inject,
		   sizeof(both_held_inject), false);
    }
}

static const char *
both_held_no_rearm(dw1000_t *dw, struct fx *f, bool after_w4r)
{
    uint8_t	   one[FX_BURST_FRAME_LEN], two[FX_BURST_FRAME_LEN];
    uint8_t	   three[FX_BURST_FRAME_LEN];
    const uint8_t  want0 = after_w4r ? 0x22 : 0x11;
    const uint8_t  want1 = after_w4r ? 0x33 : 0x22;
    struct fx_policy *p;
    const char	  *why = NULL;
    unsigned	   base, pmsc;
    int		   i;

    if (!TIMING_DBLBUFF)
	return NULL;		     /* double buffered only */

    fx_burst_frame(one,   0x11);
    fx_burst_frame(two,   0x22);
    fx_burst_frame(three, 0x33);
    fx_burst_frame(both_held_inject, 0x44);
    both_held_inject_f   = f;
    both_held_inject_due = false;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    evt_reset();
    both_held_ok_count = 0;
    sim_cfgp->cb.rx_ok = cb_rx_ok_inject;

    /* A frame in, unread. */
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    fx_deliver(f, 0, one, sizeof(one), false);
    (void)sim_wait_line(f);

    if (!after_w4r) {
	/* A start over it, and a second frame in the other buffer. */
	if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	    why = "dw1000_rx_start over the unread frame failed";
	    goto done;
	}
	fx_deliver(f, 0, two, sizeof(two), false);
	settle(f);
    } else {
	/* The send over it, a response expected, the response in, and the
	 * pass that reports the first frame and enables the receiver at
	 * its end; then one more frame. */
	if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			   DW1000_TX_IMMEDIATE |
			   DW1000_TX_RESPONSE_EXPECTED) != 0) {
	    why = "the response-expected send was refused";
	    goto done;
	}
	settle(f);
	fx_deliver(f, 0, two, sizeof(two), false);
	settle(f);
	(void)sim_wait_line(f);
	dw1000_process_events(dw);
	if ((both_held_ok_count != 1) || (both_held_ok_first[0] != 0x11) ||
	    (sys_state_pmsc(dw) != 5)) {
	    why = REASON("the pass beside the completion reported %u"
			 " frame(s), PMSC %u: not the first frame, the"
			 " receiver up", both_held_ok_count,
			 sys_state_pmsc(dw));
	    goto done;
	}
	fx_deliver(f, 0, three, sizeof(three), false);
	settle(f);
    }

    /* Both buffers held: the pointers on one buffer, two frames in. */
    {
	const uint32_t st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
					       DW1000_OFF_NONE);
	if ((((st & DW1000_FLG_SYS_STATUS_HSRBP) != 0) !=
	     ((st & DW1000_FLG_SYS_STATUS_ICRBP) != 0)) ||
	    !(st & DW1000_FLG_SYS_STATUS_RXFCG)) {
	    why = REASON("SYS_STATUS 0x%08" PRIx32 ": both buffers are not"
			 " held, the case under test never arose", st);
	    goto done;
	}
    }

    /* The pass, a frame delivered from inside its rx_ok, and every pass
     * a host would run after it. */
    base = both_held_ok_count;
    both_held_inject_due = true;
    (void)sim_wait_line(f);
    dw1000_process_events(dw);
    if (evt.rx_error) {
	why = "a frame delivered during rx_ok overran both buffers: the"
	      " pass enabled the receiver with both held";
	goto done;
    }
    for (i = 0; i < 3; i++) {
	(void)sim_wait_line(f);
	dw1000_process_events(dw);
    }
    pmsc = sys_state_pmsc(dw);
    if ((both_held_ok_count != base + 2) ||
	(both_held_ok_first[base] != want0) ||
	(both_held_ok_first[base + 1] != want1) || evt.rx_error ||
	(pmsc != 5))
	why = REASON("rx_ok %u time(s) after both held, first octets 0x%02x"
		     " 0x%02x, rx_error %d, PMSC %u: not the two held frames"
		     " in order, no error, the receiver up",
		     both_held_ok_count - base, both_held_ok_first[base],
		     both_held_ok_count > base + 1
			 ? both_held_ok_first[base + 1] : 0,
		     (int)evt.rx_error, pmsc);

done:
    both_held_inject_due = false;
    sim_cfgp->cb.rx_ok = cb_rx_ok;
    dw1000_txrx_off(dw);
    (void)sim_wait_line(f);
    evt_reset();
    return why;
}

static const char *
step_both_held_after_start_no_rearm(dw1000_t *dw, struct fx *f)
{ return both_held_no_rearm(dw, f, false); }

static const char *
step_both_held_after_w4r_pass_no_rearm(dw1000_t *dw, struct fx *f)
{ return both_held_no_rearm(dw, f, true); }

/* Double buffered: an event dw1000_txrx_idle() keeps is still shown by
 * dw1000_pending_interrupt(), the poll README.md gives as the other way
 * to run the pass.
 *
 * A frame (@p bad: failing its CRC) lands and raises IRQS. The host idles
 * the transceiver, "leaving the event status untouched". The idle holds
 * the swinging group out of SYS_MASK (rx_irq_held), IRQS and the line
 * fall with the event still standing, and nothing raises them again: a
 * host that polls, or one whose level interrupt is looked at after the
 * idle, never runs the pass, and under rx_keep_on the receiver the
 * policy keeps on stays down.
 */
static const char *
idle_keeps_event_pending(dw1000_t *dw, struct fx *f, bool bad)
{
    const uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);
    uint8_t	   frame[FRAME_LEN];
    struct fx_policy *p;
    const char	  *why = NULL;
    uint32_t	   status;
    const uint32_t bit = bad ? DW1000_FLG_SYS_STATUS_RXFCE
			     : DW1000_FLG_SYS_STATUS_RXFCG;

    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]	   = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)((fcs >> 8) ^ (bad ? 0xFF : 0));

    rearm = false;
    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    sim_cfgp->rx_keep_on = 1;
    evt_reset();

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    fx_deliver(f, 0, frame, sizeof(frame), false);
    settle(f);
    if (!dw1000_pending_interrupt(dw)) {
	why = "the frame raised no interrupt";
	goto done;
    }

    dw1000_txrx_idle(dw);
    settle(f);
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if ((status & bit) && !dw1000_pending_interrupt(dw))
	why = REASON("after dw1000_txrx_idle() SYS_STATUS reads 0x%08" PRIx32
		     " (%s kept, unreported) and dw1000_pending_interrupt()"
		     " answers false: SYS_MASK on the chip 0x%08" PRIx32
		     ", the driver's 0x%08" PRIx32 "; PMSC %u under"
		     " rx_keep_on", status, bad ? "RXFCE" : "RXFCG",
		     _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK,
					DW1000_OFF_NONE),
		     dw->sys_mask, sys_state_pmsc(dw));

done:
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_idle_keeps_frame_pending(dw1000_t *dw, struct fx *f)
{ return idle_keeps_event_pending(dw, f, false); }

static const char *
step_idle_keeps_error_pending(dw1000_t *dw, struct fx *f)
{ return idle_keeps_event_pending(dw, f, true); }

/* Single buffered: a frame unread from before a response-expected send,
 * the completion acknowledged by a polling host
 * (dw1000_tx_clear_status_done()), then the frame's pass: WAIT4RESP's
 * receiver is listening, and the pass books IDLE.
 */
static const char *
step_polled_ack_then_stale_frame(dw1000_t *dw, struct fx *f)
{
    const uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);
    uint8_t	   frame[FRAME_LEN];
    struct fx_policy *p;
    const char	  *why = NULL;

    if (TIMING_DBLBUFF)
	return NULL;		     /* single buffered only */

    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]	   = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    evt_reset();

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    fx_deliver(f, 0, frame, sizeof(frame), false);
    (void)sim_wait_line(f);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    settle(f);
    if (!dw1000_tx_is_status_done(dw)) {
	why = "the send did not complete";
	goto done;
    }
    dw1000_tx_clear_status_done(dw);            /* the polling host's ack */
    dw1000_process_events(dw);
    if (!evt.rx_ok) {
	why = "the frame was not reported";
	goto done;
    }
    if ((sys_state_pmsc(dw) == 5) && (dw->state == DW1000_STATE_IDLE)) {
	evt_reset();
	(void)dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			     DW1000_TX_IMMEDIATE);
	advance(f, MSEC(1));
	why = REASON("after the pass the state is IDLE and PMSC reads 5:"
		     " WAIT4RESP's receiver is up unseen; the next send %s",
		     dw1000_tx_is_status_done(dw) ? "completed"
		     : "never completed (start dropped)");
    }

done:
    dw1000_txrx_off(dw);
    return why;
}

/* Single buffered, a dw1000_rx_start() made over a frame landed and not
 * yet reported enables the chip's receiver again; the frame's pass then
 * writes the state IDLE (_dw1000_state_rx_frame_in()) with that receiver
 * up. The next dw1000_tx_send() believes the state, skips its idle, and
 * writes its start into the listening receiver, where the chip drops it
 * (DW1000.md, "A transmit start written into an enabled receiver is
 * dropped"; the model does, tx.c). */
static const char *
send_after_rx_start_over_unread_frozen(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    unsigned    before;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    /* A frame for the receiver to take, sent now and looped back. */
    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the frame to receive was refused";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.tx_done) {
	why = "the frame to receive did not complete";
	goto done;
    }
    fx_lock(f)->deliver = true;
    fx_unlock(f);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    if (!sim_wait_line(f)) {
	why = "no interrupt for the frame";
	goto done;
    }
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    /* The host re-arms, the frame's pass not yet run. */
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "the second dw1000_rx_start was refused";
	goto done;
    }
    dw1000_process_events(dw);
    if (!evt.rx_ok) {
	why = "the frame was not reported: the case under test never arose";
	goto done;
    }

    before = fx_counts(f).tx;
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send after the pass was refused";
	goto done;
    }
    advance(f, MSEC(5));
    if (fx_counts(f).tx == before) {
	/* How long it lasts: sends retried once each is found dropped. */
	unsigned drops = 0, tries;
	for (tries = 0 ; tries < 4 ; tries++) {
	    int i;
	    evt.tx_dropped = false;
	    for (i = 0 ; i < 3 && !evt.tx_dropped ; i++) {
		sightings_advance(f, 3000);
		dw1000_process_events(dw);
	    }
	    drops += evt.tx_dropped ? 1 : 0;
	    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			       DW1000_TX_IMMEDIATE) != 0)
		break;
	}
	why = REASON("the send after the pass never reached the medium:"
		     " dw->state read IDLE with PMSC 5 before it, so its start"
		     " went into the listening receiver; then %u sends retried,"
		     " %u found dropped, %u frames on the medium, PMSC %u",
		     tries, drops, fx_counts(f).tx - before,
		     sys_state_pmsc(dw));
    }

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_send_after_rx_start_over_unread(dw1000_t *dw, struct fx *f)
{
    return frozen_sighted(send_after_rx_start_over_unread_frozen, dw, f);
}

/* A send abandoned by hand with dw1000_txrx_idle() while on the air
 * leaves TXFRB standing (UM 7.2.17: cleared at the next transmitter
 * enable or by a write of 1; a TRXOFF is neither). A start the chip then
 * drops is not an enable either, so it inherits the flag, and
 * _dw1000_tx_dropped() takes it for proof the send is on the air: the
 * drop is never found out and every later send is refused
 * DW1000_TX_ERR_BUSY. The drop is the documented one, a raw start into
 * a listening receiver, as step_raw_start_into_listening_dropped. */
static const char *
dropped_after_abandoned_frozen(dw1000_t *dw, struct fx *f)
{
    const uint32_t tx_flags = DW1000_FLG_SYS_STATUS_TXFRB |
			      DW1000_FLG_SYS_STATUS_TXPRS |
			      DW1000_FLG_SYS_STATUS_TXPHS |
			      DW1000_FLG_SYS_STATUS_TXFRS;
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t    status;
    unsigned    before;
    int         rc, i;

    sim_cfgp->rx_keep_on = 0;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    p->hold_for_step = true;
    fx_unlock(f);

    /* A send on the air, abandoned by hand. */
    dw1000_txrx_idle(dw);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send to abandon was refused";
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & tx_flags) || (status & DW1000_FLG_SYS_STATUS_TXFRS)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " before the send is"
		     " abandoned: it is not on the air, the case under test"
		     " never arose", status);
	goto done;
    }
    dw1000_txrx_idle(dw);
    fx_release_held(f);
    settle(f);

    /* The documented drop: a raw start into a listening receiver. */
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    before = fx_counts(f).tx;
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    rc = dw1000_tx_start(dw, DW1000_TX_IMMEDIATE);
    if ((rc != 0) || (sys_state_pmsc(dw) != 5)) {
	why = REASON("the raw start answered %d, PMSC %u: the case under"
		     " test never arose", rc, sys_state_pmsc(dw));
	goto done;
    }

    /* Looked at five times, 3 ms apart: two are enough for any drop. */
    for (i = 0 ; i < 5 ; i++) {
	sightings_advance(f, 3000);
	dw1000_process_events(dw);
    }
    if (fx_counts(f).tx != before) {
	why = "the raw start reached the medium: the case never arose";
	goto done;
    }
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_IMMEDIATE);
    if (!evt.tx_dropped || (rc != 0))
	why = REASON("15 ms and five passes after a dropped start,"
		     " tx_dropped=%d, tx_done=%d, pending=%d and the next send"
		     " answers %d: the abandoned send's flags (status 0x%08"
		     PRIx32 " when it was abandoned) pass for this one on"
		     " the air",
		     (int)evt.tx_dropped, (int)evt.tx_done,
		     (int)dw1000_tx_is_pending(dw), rc, status);

done:
    fx_release_held(f);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_dropped_after_abandoned(dw1000_t *dw, struct fx *f)
{
    return frozen_sighted(dropped_after_abandoned_frozen, dw, f);
}


/* A receiver reset owed from an error handled over a send (UM 4.1.6) is
 * applied to a receiver that is down. dw1000_rx_start() over the
 * standing completion of a response-expected send finds WAIT4RESP's
 * receiver up: it is taken down before the reset and enabled after it,
 * as the completion's pass does (_dw1000_rx_reset_up()); the manual
 * says nothing of a reset applied to a listening receiver.
 *
 * The model drops the enable that start writes
 * (dw1000_emulation_drop_next_rx_enable()), so PMSC reads the receiver
 * as the reset found it: 1 (IDLE) when it was taken down first, 5 (RX)
 * when it was reset as it listened.
 */
static const char *
owed_reset_finds_receiver_down_frozen(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    unsigned	pmsc;

    if ((why = owed_reset_over_w4r_send(dw, f, false)) != NULL)
	goto done;
    advance(f, MSEC(100));
    if (!dw1000_tx_is_status_done(dw) || (sys_state_pmsc(dw) != 5)) {
	why = "the send did not complete into a WAIT4RESP receiver: the"
	      " case under test never arose";
	goto done;
    }
    if (!dw->rx_reset_due) {
	why = "no receiver reset is owed: the case under test never arose";
	goto done;
    }
    dw1000_emulation_drop_next_rx_enable(fx_emulation(f));
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start over the standing completion was refused";
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (dw->rx_reset_due || (pmsc != 1))
	why = REASON("rx_reset_due %u and PMSC %u after the start, its"
		     " enable dropped, not 0 and 1 (IDLE): the owed receiver"
		     " reset was applied to a listening receiver, with no"
		     " TRXOFF before it", dw->rx_reset_due, pmsc);

done:
    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    owed_reset_paid(dw);
    return why;
}

static const char *
step_owed_reset_finds_receiver_down(dw1000_t *dw, struct fx *f)
{
    return frozen(owed_reset_finds_receiver_down_frozen, dw, f);
}

/* A dw1000_rx_start() recorded over a send is made by the completion's
 * pass when that pass also reports a timeout and a receive error.
 *
 * A frame failing in its PHY header leaves RXPHE standing; the host
 * listens again, unprocessed, and the frame wait timeout leaves RXRFTO
 * beside it; the host then sends, and starts the receiver over the send
 * (ONCE). The completion's
 * pass carries all three. The timeout and the error each take the
 * receiver down, and the recorded start, made once, has to be what
 * stands at the end of the pass.
 */
static const char *
once_start_beside_timeout_and_error_frozen(dw1000_t *dw, struct fx *f)
{
    const uint32_t all = DW1000_FLG_SYS_STATUS_RXPHE |
			 DW1000_FLG_SYS_STATUS_RXRFTO |
			 DW1000_FLG_SYS_STATUS_TXFRS;
    uint8_t	frame[FX_BURST_FRAME_LEN];
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t	status;
    unsigned	pmsc;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    fx_burst_frame(frame, 0x12);

    /* A frame that fails in its PHY header, left unprocessed. */
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    dw1000_emulation_rx_next(fx_emulation(f),
	&(struct dw1000_emulation_rx_plan){ .phy_fail = true });
    fx_deliver(f, 0, frame, sizeof(frame), false);
    (void)sim_wait_line(f);

    /* The receiver again, to its frame wait timeout. The receive errors
     * are masked for the start: unmasked, a start over the standing
     * RXPHE is recorded for its pass (_dw1000_rx_start_waits_for()). */
    dw1000_rx_set_timeout_preamble(dw, 0);      /* RXPTO out of the way */
    dw1000_rx_set_timeout(dw, FWTO_UNITS);
    dw1000_interrupt(dw, DW1000_MSK_SYS_MASK_ALL_RX_ERR, false);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	dw1000_interrupt(dw, DW1000_MSK_SYS_MASK_ALL_RX_ERR, true);
	why = "the second dw1000_rx_start was refused";
	goto done;
    }
    dw1000_interrupt(dw, DW1000_MSK_SYS_MASK_ALL_RX_ERR, true);
    advance(f, FWTO_TICKS);
    (void)sim_wait_line(f);

    /* The send, and the start recorded over it. */
    fx_lock(f)->hold_for_step = true;
    fx_unlock(f);
    evt_reset();
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send was refused";
	goto done;
    }
    if (!hold_taken(f)) {
	why = "the medium holds no completion for the send";
	goto done;
    }
    if ((dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) ||
	(dw->rx_want != DW1000_RX_WANT_ONCE)) {
	why = "dw1000_rx_start over the send was not recorded";
	goto done;
    }
    fx_release_held(f);
    settle(f);
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if ((status & all) != all) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " does not carry RXPHE,"
		     " RXRFTO and TXFRS: the case under test never arose",
		     status);
	goto done;
    }

    dw1000_process_events(dw);
    if (!evt.tx_done || !evt.rx_timeout || !evt.rx_error) {
	why = REASON("tx_done=%d rx_timeout=%d rx_error=%d after the pass",
		     (int)evt.tx_done, (int)evt.rx_timeout,
		     (int)evt.rx_error);
	goto done;
    }
    pmsc = sys_state_pmsc(dw);
    if (((pmsc != 5) && (pmsc != 3)) || (dw->state != DW1000_STATE_RX))
	why = REASON("PMSC reads %u and dw->state %u after the pass, not"
		     " the receiver up: the start recorded over the send"
		     " was spent at the timeout and taken down at the"
		     " error", pmsc, dw->state);

done:
    fx_release_held(f);
    dw1000_rx_set_timeout(dw, 0);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_once_start_beside_timeout_and_error(dw1000_t *dw, struct fx *f)
{
    return frozen(once_start_beside_timeout_and_error_frozen, dw, f);
}

/* Double buffered, under rx_keep_on, RXAUTR clear: a send refused from
 * rx_ok once a second frame has landed during that callback leaves the
 * receiver down until the end of the pass.
 *
 * The pass re-enables the receiver before rx_ok, and the second frame
 * lands in the other buffer: both buffers are held, ICRBP back on the
 * buffer the host is reading, the chip idle. The refused send took down
 * the receiver the policy keeps on; enabled again from inside rx_ok, it
 * listens on that buffer, and a third frame is an overrun over both
 * (UM §4.3.5). The end of the pass enables it after the toggle, and the
 * next pass reports the second frame.
 */
static struct fx *held_refused_fx;
static unsigned   held_refused_calls;
static uint8_t    held_refused_first[3];
static int        held_refused_rc;
static unsigned   held_refused_pmsc;
static uint32_t   held_refused_status;

static void
cb_rx_ok_second_in_then_refused(dw1000_t *dw, uint32_t status, size_t length,
				bool rng)
{
    static uint8_t big[200];
    uint8_t	   two[FX_BURST_FRAME_LEN], three[FX_BURST_FRAME_LEN];
    uint8_t	   b = 0;

    (void)status; (void)length; (void)rng;
    evt.rx_ok = true;
    dw1000_rx_read_frame_data(dw, &b, 1, 0);
    if (held_refused_calls < 3)
	held_refused_first[held_refused_calls] = b;
    if (held_refused_calls++ != 0)
	return;

    fx_burst_frame(two, 0x22);
    fx_deliver(held_refused_fx, 0, two, sizeof(two), false);
    settle(held_refused_fx);
    held_refused_status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
					     DW1000_OFF_NONE);
    memset(big, 0x5a, sizeof(big));
    held_refused_rc   = dw1000_tx_send(dw, big, sizeof(big),
				       DW1000_TX_IMMEDIATE);
    held_refused_pmsc = sys_state_pmsc(dw);

    /* A third frame, while rx_ok still reads the first. */
    fx_burst_frame(three, 0x33);
    fx_deliver(held_refused_fx, 0, three, sizeof(three), false);
    settle(held_refused_fx);
}

static const char *
keep_on_refused_with_both_held_frozen(dw1000_t *dw, struct fx *f)
{
    uint8_t	      one[FX_BURST_FRAME_LEN];
    struct fx_policy *p;
    const char	     *why = NULL;
    const uint32_t    ptrs = DW1000_FLG_SYS_STATUS_ICRBP |
			     DW1000_FLG_SYS_STATUS_HSRBP;
    int		      i;

    if (!TIMING_DBLBUFF)
	return NULL;		     /* double buffered only */

    fx_burst_frame(one, 0x11);
    rearm = false;
    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    sim_cfgp->rx_keep_on = 1;
    evt_reset();
    held_refused_fx	= f;
    held_refused_calls	= 0;
    held_refused_rc	= -1000;
    held_refused_pmsc	= 0;
    held_refused_status = 0;
    sim_cfgp->cb.rx_ok	= cb_rx_ok_second_in_then_refused;

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    fx_deliver(f, 0, one, sizeof(one), false);
    if (!sim_wait_line(f)) {
	why = "no interrupt for the first frame";
	goto done;
    }
    dw1000_process_events(dw);
    if ((held_refused_calls == 0) ||
	(held_refused_rc != DW1000_TX_ERR_FRAME_SIZE) ||
	!(held_refused_status & DW1000_FLG_SYS_STATUS_RXFCG) ||
	(((held_refused_status & ptrs) != 0) &&
	 ((held_refused_status & ptrs) != ptrs))) {
	why = REASON("rx_ok called %u time(s), the send from it answered %d,"
		     " SYS_STATUS 0x%08" PRIx32 " before it: the case under"
		     " test (both buffers held, a refused send) never arose",
		     held_refused_calls, held_refused_rc,
		     held_refused_status);
	goto done;
    }
    if ((held_refused_pmsc == 5) || (held_refused_pmsc == 3)) {
	why = REASON("PMSC read %u inside rx_ok after the refused send with"
		     " both buffers held: the refusal enabled the receiver"
		     " over the buffer being read (rx_ok %u time(s), rx_error"
		     " %d, status 0x%08" PRIx32 ")", held_refused_pmsc,
		     held_refused_calls, (int)evt.rx_error,
		     evt.rx_error_status);
	goto done;
    }

    /* Every pass a host would run, and one more. */
    for (i = 0; i < 4; i++) {
	(void)sim_wait_line(f);
	dw1000_process_events(dw);
    }
    if ((held_refused_calls != 2) || (held_refused_first[1] != 0x22) ||
	evt.rx_error)
	why = REASON("rx_ok called %u time(s), first octets 0x%02x 0x%02x,"
		     " rx_error %d (0x%08" PRIx32 "): the second frame was"
		     " not reported once", held_refused_calls,
		     held_refused_first[0],
		     held_refused_calls > 1 ? held_refused_first[1] : 0,
		     (int)evt.rx_error, evt.rx_error_status);
    else if (!receiver_is_up(dw))
	why = REASON("PMSC reads %u after the passes: the receiver kept on"
		     " is down", sys_state_pmsc(dw));

done:
    sim_cfgp->cb.rx_ok	 = cb_rx_ok;
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_keep_on_refused_with_both_held(dw1000_t *dw, struct fx *f)
{
    return frozen(keep_on_refused_with_both_held_frozen, dw, f);
}

/* Double buffered, no rx_keep_on: a frame landed and not yet reported,
 * then a delayed send the chip finds too late. The send's idle keeps the
 * frame's event and its interrupt (step_idle_keeps_frame_pending); the
 * refusal must keep them too, so that the next pass reports the frame.
 */
static const char *
late_send_keeps_frame_pending_frozen(dw1000_t *dw, struct fx *f)
{
    uint8_t	      frame[FX_BURST_FRAME_LEN];
    struct fx_policy *p;
    const char	     *why = NULL;
    uint64_t	      dx;
    int		      rc;

    if (!TIMING_DBLBUFF)
	return NULL;		     /* double buffered only */

    fx_burst_frame(frame, 0x44);
    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    evt_reset();

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    fx_deliver(f, 0, frame, sizeof(frame), false);
    settle(f);
    if (!dw1000_pending_interrupt(dw)) {
	why = "the frame raised no interrupt";
	goto done;
    }

    dx = (dw1000_get_system_time(dw) - MSEC(5)) &
	 ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    dw1000_txrx_set_time(dw, dx);
    rc = dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			DW1000_TX_DELAYED_START);
    if (rc != DW1000_TX_ERR_TOO_LATE) {
	why = REASON("the delayed send answered %d, not"
		     " DW1000_TX_ERR_TOO_LATE (%d): the case under test never"
		     " arose", rc, DW1000_TX_ERR_TOO_LATE);
	goto done;
    }
    settle(f);
    if (!dw1000_pending_interrupt(dw)) {
	why = REASON("after the send refused as too late SYS_STATUS reads"
		     " 0x%08" PRIx32 " and dw1000_pending_interrupt() answers"
		     " false: SYS_MASK on the chip 0x%08" PRIx32 ", the"
		     " driver's 0x%08" PRIx32 ", rx_irq_held %u",
		     _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
					DW1000_OFF_NONE),
		     _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK,
					DW1000_OFF_NONE),
		     dw->sys_mask, (unsigned)dw->rx_irq_held);
	goto done;
    }
    dw1000_process_events(dw);
    if (!evt.rx_ok)
	why = "the pass after the refused send reported no frame";

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_late_send_keeps_frame_pending(dw1000_t *dw, struct fx *f)
{
    return frozen(late_send_keeps_frame_pending_frozen, dw, f);
}

/* A host that polls: a dw1000_rx_start() recorded over a
 * response-expected send is spent by the WAIT4RESP receiver its
 * completion leaves up, as the completion's pass spends it. The
 * response then ends the reception, and its acknowledgement
 * (dw1000_rx_clear_status_done()) enables no second receiver.
 *
 * @p early: the response is in before the completion is acknowledged.
 * That receiver has stopped on it, as a response beside the completion
 * stops it for the pass, and the recorded start brings the receiver
 * back at the response's acknowledgement
 * (step_once_start_response_beside_completion).
 */
static const char *
polled_recorded_start(dw1000_t *dw, struct fx *f, bool early)
{
    uint8_t	      frame[FX_BURST_FRAME_LEN];
    struct fx_policy *p;
    const char	     *why = NULL;
    uint32_t	      status;
    bool	      up;

    fx_burst_frame(frame, 0x55);
    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver	     = false;
    p->answer_tx     = false;
    p->tx_done_delay = 0;
    p->hold_for_step = true;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    evt_reset();

    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    if (!hold_taken(f)) {
	why = "the medium holds no completion for the send";
	goto done;
    }
    if ((dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) ||
	(dw->rx_want != DW1000_RX_WANT_ONCE)) {
	why = REASON("dw->rx_want is %u after a start over the send, not"
		     " ONCE: the case under test never arose",
		     (unsigned)dw->rx_want);
	goto done;
    }

    fx_release_held(f);
    status = sim_wait_status(dw, f);
    if (!(status & DW1000_FLG_SYS_STATUS_TXFRS)) {
	why = REASON("no TXFRS to acknowledge (0x%08" PRIx32 ")", status);
	goto done;
    }
    if (early) {
	fx_deliver(f, 0, frame, sizeof(frame), false);
	(void)sim_wait_status(dw, f);
    }
    dw1000_tx_clear_status_done(dw);            /* the polling host's ack */
    if (!early) {
	fx_deliver(f, 0, frame, sizeof(frame), false);
	(void)sim_wait_status(dw, f);
    }
    status = sim_wait_status(dw, f);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("no RXFCG for the response (0x%08" PRIx32 ")", status);
	goto done;
    }
    dw1000_rx_clear_status_done(dw);            /* the polling host's ack */

    up = receiver_is_up(dw);
    if (!early && up)
	why = REASON("PMSC reads %u after the response's acknowledgement"
		     " (state %u, rx_want %u): the start recorded over the"
		     " send, spent by its WAIT4RESP receiver, enabled a"
		     " second receiver", sys_state_pmsc(dw),
		     (unsigned)dw->state, (unsigned)dw->rx_want);
    else if (early && !up)
	why = REASON("PMSC reads %u after the response's acknowledgement"
		     " (state %u, rx_want %u): the start recorded over the"
		     " send, whose WAIT4RESP receiver had stopped on the"
		     " response before the completion was acknowledged, was"
		     " lost", sys_state_pmsc(dw), (unsigned)dw->state,
		     (unsigned)dw->rx_want);

done:
    fx_release_held(f);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_polled_recorded_start_spent(dw1000_t *dw, struct fx *f)
{ return polled_recorded_start(dw, f, false); }

static const char *
step_polled_recorded_start_beside_response(dw1000_t *dw, struct fx *f)
{ return polled_recorded_start(dw, f, true); }

/* RXAUTR on the chip and in the configuration, as dw1000_initialise()
 * sets it for cfg rxauto, or off again. */
static void
rxauto_set(dw1000_t *dw, bool on)
{
    sim_cfgp->rxauto = on ? 1 : 0;
    if (on)
	dw->reg.sys_cfg |=  DW1000_FLG_SYS_CFG_RXAUTR;
    else
	dw->reg.sys_cfg &= ~DW1000_FLG_SYS_CFG_RXAUTR;
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE,
			dw->reg.sys_cfg);
}

/* A step that failed half way may leave RXOVRR standing, which only a
 * pass recovers (HRBPT): run one, so that the next step starts clean. */
static void
rx_unstick(dw1000_t *dw)
{
    if (_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE) &
	DW1000_FLG_SYS_STATUS_RXOVRR)
	dw1000_process_events(dw);
    dw1000_txrx_off(dw);
}

/* Whether the state says the receiver is up as the chip has it. */
static const char *
state_follows_chip(dw1000_t *dw, const char *where)
{
    const bool chip_up  = receiver_is_up(dw);
    const bool state_up = dw->state != DW1000_STATE_IDLE;

    if (chip_up == state_up)
	return NULL;
    return REASON("dw->state %u and PMSC %u %s: the state says the"
		  " receiver is %s, the chip has it %s", (unsigned)dw->state,
		  sys_state_pmsc(dw), where, state_up ? "up" : "down",
		  chip_up ? "up" : "down");
}

/* The response lands at the gap of the nth SPI write after arming. */
static struct {
    unsigned       countdown;
    bool           landed;
    struct fx     *f;
    const uint8_t *frame;
    size_t         len;
} land_at_write;

static void
land_at_write_hook(void *arg, bool frame)
{
    (void)arg; (void)frame;
    if ((land_at_write.countdown == 0) || (--land_at_write.countdown != 0))
	return;
    fx_deliver(land_at_write.f, 0, land_at_write.frame, land_at_write.len,
	       false);
    land_at_write.landed = true;
}

/* The response lands right after the kth SYS_STATUS read once armed
 * (dw1000_emulation_read_hook()): between a status read and the write
 * that acts on it. `in_rx` records whether the receiver was on to take
 * it. */
static struct {
    unsigned       countdown;
    bool           landed;
    bool           in_rx;
    struct fx     *f;
    const uint8_t *frame;
    size_t         len;
} land_at_read;

static void
land_at_read_hook(void *arg, uint8_t reg)
{
    (void)arg;
    if ((reg != DW1000_REG_SYS_STATUS) || (land_at_read.countdown == 0) ||
	(--land_at_read.countdown != 0))
	return;
    land_at_read.in_rx = E_IS_STATE(&fx_emulation(land_at_read.f)->core, RX);
    fx_deliver(land_at_read.f, 0, land_at_read.frame, land_at_read.len,
	       false);
    land_at_read.landed = true;
}

/* A receiver reset owed from an error handled over a response-expected
 * send (UM 4.1.6), and the response landing right after the kth
 * SYS_STATUS read of the completion's handling, k from 1 until a read
 * no longer comes: in the pass (@p polled false, _dw1000_event_tx_done())
 * or at a polling host's acknowledgement (dw1000_tx_clear_status_done()).
 * Wherever it lands with the receiver on, the reset (TRXOFF, SOFTRESET,
 * RXENAB) must not be applied over it: SOFTRESET still reads the 0xE0
 * the step wrote, the reset stays owed, and the response is reported
 * (the pass) or standing whole (polled). Landed with the receiver off,
 * after the TRXOFF, the frame is not received and nothing is asked. The
 * first read must find the receiver on, or the case never arose.
 */
static const char *
owed_reset_spares_response_at_read(dw1000_t *dw, struct fx *f, bool polled)
{
    const uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);
    uint8_t        frame[FRAME_LEN], got[FRAME_LEN];
    const char    *why = NULL;
    uint8_t        softreset;
    uint32_t       status;

    if (!polled && TIMING_DBLBUFF)
	return NULL;                 /* single buffered only, as in the pass */

    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]     = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);

    bool over = false;

    for (unsigned k = 1; (why == NULL) && !over && (k <= 8); k++) {
	if ((why = owed_reset_over_w4r_send(dw, f, false)) != NULL)
	    goto next;
	evt_reset();
	advance(f, MSEC(100));
	if (!dw1000_tx_is_status_done(dw)) {
	    why = "TXFRS is not up 100 ms after the send: the case under"
		  " test never arose";
	    goto next;
	}
	if (!polled && !sim_wait_line(f)) {
	    why = "no interrupt for the completion";
	    goto next;
	}
	_dw1000_reg_write8(dw, DW1000_REG_PMSC,
			   DW1000_OFF_PMSC_CTRL0_SOFTRESET, 0xE0);

	land_at_read.f         = f;
	land_at_read.frame     = frame;
	land_at_read.len       = sizeof(frame);
	land_at_read.landed    = false;
	land_at_read.in_rx     = false;
	land_at_read.countdown = k;
	dw1000_emulation_read_hook(fx_emulation(f), land_at_read_hook, NULL);
	if (polled)
	    dw1000_tx_clear_status_done(dw);
	else
	    dw1000_process_events(dw);
	dw1000_emulation_read_hook(fx_emulation(f), NULL, NULL);
	land_at_read.countdown = 0;

	if (!land_at_read.landed || !land_at_read.in_rx) {
	    if (k == 1)
		why = REASON("the first status read %s: the case under test"
			     " never arose", land_at_read.landed
			     ? "found the receiver off" : "never came");
	    if (!land_at_read.landed)
		over = true;             /* no kth read: the sweep is over */
	    goto next;
	}
	softreset = _dw1000_reg_read8(dw, DW1000_REG_PMSC,
				      DW1000_OFF_PMSC_CTRL0_SOFTRESET);
	if ((softreset != 0xE0) || !dw->rx_reset_due) {
	    why = REASON("read %u: SOFTRESET reads 0x%02x and rx_reset_due"
			 " %u: the owed receiver reset was applied over a"
			 " response that had landed", k, (unsigned)softreset,
			 dw->rx_reset_due);
	    goto next;
	}
	if (!polled) {
	    if (!sim_wait_for(dw, f, &evt.rx_ok))
		why = REASON("read %u: the response that landed was never"
			     " reported", k);
	    goto next;
	}
	fx_quiet(f);
	status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
				    DW1000_OFF_NONE);
	memset(got, 0, sizeof(got));
	if (dw1000_rx_get_frame_length(dw) == FRAME_LEN)
	    dw1000_rx_read_frame_data(dw, got, PAYLOAD_LEN, 0);
	if (!(status & DW1000_FLG_SYS_STATUS_RXFCG) ||
	    (memcmp(got, payload, PAYLOAD_LEN) != 0))
	    why = REASON("read %u: the response is not standing whole after"
			 " the acknowledgement (0x%08" PRIx32 ")", k, status);
	dw1000_rx_clear_status_done(dw);

    next:
	dw1000_emulation_read_hook(fx_emulation(f), NULL, NULL);
	land_at_read.countdown = 0;
	fx_lock(f)->tx_done_delay = 0;
	fx_unlock(f);
	_dw1000_reg_write8(dw, DW1000_REG_PMSC,
			   DW1000_OFF_PMSC_CTRL0_SOFTRESET, 0xF0);
	owed_reset_paid(dw);
	fx_quiet(f);
	evt_reset();
    }
    return why;
}

static const char *
step_owed_reset_spares_response_at_pass_read(dw1000_t *dw, struct fx *f)
{ return owed_reset_spares_response_at_read(dw, f, false); }

static const char *
step_owed_reset_spares_response_at_polled_read(dw1000_t *dw, struct fx *f)
{ return owed_reset_spares_response_at_read(dw, f, true); }

/* A good frame of FRAME_LEN octets carrying the payload. */
static void
airtime_frame(uint8_t frame[FRAME_LEN])
{
    const uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);

    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]     = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);
}

/* A frame received over its airtime (a plan's `airtime`): RXPRD at its
 * arrival, then RXSFDD, RXPHD, and RXDFR with RXFCG at its end, the end
 * within 64 preamble symbols of dw1000_tx_get_frame_airtime() (the
 * model counts the standard SFD). Then a TRXOFF, written raw, between
 * RXSFDD and the end cuts it: RXPRD and RXSFDD stay, no RXDFR, no RXFCG.
 */
static const char *
airtime_phases_and_cut_frozen(dw1000_t *dw, struct fx *f)
{
    static const struct dw1000_emulation_rx_plan plan = { .airtime = true };
    const uint64_t step  = USEC(1);
    const uint64_t want  = dw1000_tx_get_frame_airtime(dw, FRAME_LEN);
    const uint64_t slack = 64 * 508 * 128 + step;
    uint8_t     frame[FRAME_LEN];
    struct fx_policy *p;
    const char *why = NULL;
    uint64_t    t, t_sfd = 0, t_phd = 0, t_dfr = 0;
    uint32_t    status;

    airtime_frame(frame);
    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    evt_reset();

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    dw1000_emulation_rx_next(fx_emulation(f), &plan);
    fx_deliver(f, 0, frame, sizeof(frame), false);
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXPRD) ||
	(status & (DW1000_FLG_SYS_STATUS_RXSFDD | DW1000_FLG_SYS_STATUS_RXDFR))) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " at the arrival, want RXPRD"
		     " alone of RXPRD, RXSFDD, RXDFR", status);
	goto done;
    }
    for (t = step; (t_dfr == 0) && (t <= 2 * want); t += step) {
	advance(f, step);
	status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
				    DW1000_OFF_NONE);
	if ((t_sfd == 0) && (status & DW1000_FLG_SYS_STATUS_RXSFDD)) t_sfd = t;
	if ((t_phd == 0) && (status & DW1000_FLG_SYS_STATUS_RXPHD))  t_phd = t;
	if ((t_dfr == 0) && (status & DW1000_FLG_SYS_STATUS_RXDFR))  t_dfr = t;
    }
    if ((t_sfd == 0) || (t_sfd >= t_phd) || (t_phd >= t_dfr) ||
	!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("RXSFDD at %" PRIu64 ", RXPHD at %" PRIu64 ", RXDFR at"
		     " %" PRIu64 " ticks, status 0x%08" PRIx32 ": want them"
		     " in that order, RXFCG at the end", t_sfd, t_phd, t_dfr,
		     status);
	goto done;
    }
    if ((t_dfr + slack < want) || (t_dfr > want + slack)) {
	why = REASON("the frame ended %" PRIu64 " ticks after its arrival,"
		     " want %" PRIu64 " within %" PRIu64, t_dfr, want, slack);
	goto done;
    }
    dw1000_process_events(dw);
    dw1000_txrx_off(dw);

    /* The cut. */
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			DW1000_MSK_SYS_STATUS_ALL_RX);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "the second dw1000_rx_start did not start the reception";
	goto done;
    }
    dw1000_emulation_rx_next(fx_emulation(f), &plan);
    fx_deliver(f, 0, frame, sizeof(frame), false);
    advance(f, t_sfd);
    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
		       DW1000_FLG_SYS_CTRL_TRXOFF);
    advance(f, 2 * want);
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (((status & (DW1000_FLG_SYS_STATUS_RXPRD | DW1000_FLG_SYS_STATUS_RXSFDD))
	 != (DW1000_FLG_SYS_STATUS_RXPRD | DW1000_FLG_SYS_STATUS_RXSFDD)) ||
	(status & (DW1000_FLG_SYS_STATUS_RXDFR | DW1000_FLG_SYS_STATUS_RXFCG)))
	why = REASON("SYS_STATUS 0x%08" PRIx32 " after a TRXOFF past RXSFDD,"
		     " want RXPRD and RXSFDD, no RXDFR, no RXFCG", status);

done:
    dw1000_emulation_rx_default(fx_emulation(f), NULL);
    dw1000_txrx_off(dw);
    fx_quiet(f);
    evt_reset();
    return why;
}

static const char *
step_airtime_phases_and_cut(dw1000_t *dw, struct fx *f)
{
    return frozen(airtime_phases_and_cut_frozen, dw, f);
}

/* A polling host acknowledges the completion of a response-expected
 * send that owes a receiver reset (UM 4.1.6) while the response is
 * being received: its preamble detected, its end to come
 * (dw1000_emulation_rx_plan's `airtime`). The acknowledgement's status
 * read finds no frame, the TRXOFF of _dw1000_rx_reset_up() cuts the
 * response, the read after it finds none either, and the reset is paid
 * and the WAIT4RESP receiver put back. The cut response is lost: no
 * RXDFR, no RXFCG, nothing for the host to read; the reset is no
 * longer owed (SOFTRESET, written 0xE0 by the step, reads 0xF0).
 */
static const char *
step_owed_reset_cuts_response_in_progress(dw1000_t *dw, struct fx *f)
{
    static const struct dw1000_emulation_rx_plan plan = { .airtime = true };
    uint8_t     frame[FRAME_LEN];
    const char *why = NULL;
    uint32_t    status;
    uint8_t     softreset;

    airtime_frame(frame);
    if ((why = owed_reset_over_w4r_send(dw, f, false)) != NULL)
	goto done;
    advance(f, MSEC(100));
    if (!dw1000_tx_is_status_done(dw) || !receiver_is_up(dw)) {
	why = "the send did not complete into a WAIT4RESP receiver: the"
	      " case under test never arose";
	goto done;
    }
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xE0);

    dw1000_emulation_rx_next(fx_emulation(f), &plan);
    fx_deliver(f, 0, frame, sizeof(frame), false);
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXPRD) ||
	(status & DW1000_FLG_SYS_STATUS_RXDFR)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " after the response's"
		     " arrival: not in progress, the case under test never"
		     " arose", status);
	goto done;
    }

    evt_reset();
    dw1000_tx_clear_status_done(dw);            /* the polling host's ack */
    advance(f, MSEC(5));
    fx_quiet(f);

    softreset = _dw1000_reg_read8(dw, DW1000_REG_PMSC,
				  DW1000_OFF_PMSC_CTRL0_SOFTRESET);
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if ((softreset != 0xF0) || dw->rx_reset_due) {
	why = REASON("SOFTRESET 0x%02x, rx_reset_due %u after the"
		     " acknowledgement: the owed reset was not paid",
		     (unsigned)softreset, dw->rx_reset_due);
	goto done;
    }
    if ((status & (DW1000_FLG_SYS_STATUS_RXDFR | DW1000_FLG_SYS_STATUS_RXFCG)) ||
	dw1000_rx_is_status_done(dw) || evt.rx_ok) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 ", rx_ok %d after the cut:"
		     " a frame is reported", status, (int)evt.rx_ok);
	goto done;
    }
    if (!receiver_is_up(dw) || !dw1000_tx_is_expecting_response(dw))
	why = REASON("PMSC %u, state %u after the acknowledgement: the"
		     " WAIT4RESP receiver was not put back",
		     sys_state_pmsc(dw), (unsigned)dw->state);

done:
    dw1000_emulation_rx_default(fx_emulation(f), NULL);
    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xF0);
    owed_reset_paid(dw);
    fx_quiet(f);
    evt_reset();
    return why;
}

/* A polling host acknowledges the completion of a response-expected
 * send that owes a receiver reset (UM 4.1.6), and the response lands
 * after the status read that guards the reset and before the TRXOFF
 * that starts it: the gap hook delivers it at the acknowledgement's
 * second SPI write, the first being the clear of the transmit events
 * and the second the mask write that opens the TRXOFF. The reset and
 * the enable must not be applied over it: the response is the host's
 * to read, whole, with the chip idle under it, and the reset stays owed
 * to the next start.
 */
static const char *
step_owed_reset_spares_response_at_polled_completion(dw1000_t *dw,
						     struct fx *f)
{
    const uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);
    uint8_t        frame[FRAME_LEN], got[FRAME_LEN];
    const char    *why = NULL;
    uint32_t       status;
    uint8_t        softreset;

    memcpy(frame, payload, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]     = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);

    if ((why = owed_reset_over_w4r_send(dw, f, false)) != NULL)
	goto done;
    advance(f, MSEC(100));
    if (!dw1000_tx_is_status_done(dw) || !receiver_is_up(dw)) {
	why = "the send did not complete into a WAIT4RESP receiver: the"
	      " case under test never arose";
	goto done;
    }
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xE0);

    land_at_write.f         = f;
    land_at_write.frame     = frame;
    land_at_write.len       = sizeof(frame);
    land_at_write.landed    = false;
    land_at_write.countdown = 2;
    dw1000_emulation_gap_hook(fx_emulation(f), land_at_write_hook, NULL);
    dw1000_tx_clear_status_done(dw);            /* the polling host's ack */
    dw1000_emulation_gap_hook(fx_emulation(f), NULL, NULL);
    land_at_write.countdown = 0;
    fx_quiet(f);

    if (!land_at_write.landed) {
	why = "the acknowledgement made no second SPI write to land the"
	      " response at: the case under test never arose";
	goto done;
    }
    softreset = _dw1000_reg_read8(dw, DW1000_REG_PMSC,
				  DW1000_OFF_PMSC_CTRL0_SOFTRESET);
    if ((softreset != 0xE0) || !dw->rx_reset_due) {
	why = REASON("SOFTRESET reads 0x%02x and rx_reset_due %u after the"
		     " polled acknowledgement: the owed receiver reset was"
		     " applied over a response that had landed",
		     (unsigned)softreset, dw->rx_reset_due);
	goto done;
    }
    if ((why = state_follows_chip(dw, "after the polled acknowledgement"))
	!= NULL)
	goto done;
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG) ||
	!dw1000_rx_is_status_done(dw)) {
	why = REASON("no RXFCG for the response that landed (0x%08" PRIx32
		     ")", status);
	goto done;
    }
    memset(got, 0, sizeof(got));
    if (dw1000_rx_get_frame_length(dw) == FRAME_LEN)
	dw1000_rx_read_frame_data(dw, got, PAYLOAD_LEN, 0);
    if (memcmp(got, payload, PAYLOAD_LEN) != 0) {
	why = REASON("the response reads back %zu octets, not the %u sent:"
		     " it was not left whole", dw1000_rx_get_frame_length(dw),
		     (unsigned)FRAME_LEN);
	goto done;
    }
    dw1000_rx_clear_status_done(dw);            /* the polling host's ack */
    why = state_follows_chip(dw, "once the response is acknowledged");

done:
    dw1000_emulation_gap_hook(fx_emulation(f), NULL, NULL);
    land_at_write.countdown = 0;
    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xF0);
    dw1000_txrx_off(dw);
    if (dw->rx_reset_due) {          /* paid, not carried to later steps */
	dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
	dw1000_txrx_off(dw);
    }
    return why;
}

/* A polling host receives frames in a row: it waits for RXFCG, reads the
 * frame out, then acknowledges it (dw1000_rx_clear_status_done()), the
 * order its header documents. Each frame must be read once, whole and in
 * order, from the buffer it landed in, and the state must follow the
 * chip after each acknowledgement.
 *
 * @p keep_on: under rx_keep_on the acknowledgement puts the receiver
 * back; otherwise the host starts it again, unless RXAUTR has it up.
 * @p rxauto: RXAUTR set. Double buffered it re-enables the receiver
 * after a good frame, and the frames then come two at a time, the second
 * landing in the other buffer before the host reads the first.
 */
#define POLLED_FRAMES 6

static const char *
polled_frames_in_a_row(dw1000_t *dw, struct fx *f, bool keep_on, bool rxauto)
{
    const bool  pairs = rxauto && TIMING_DBLBUFF;
    uint8_t     frame[FX_BURST_FRAME_LEN], got[FX_BURST_FRAME_LEN];
    const char *why = NULL;
    uint32_t    status;
    size_t      len;
    unsigned    i;

    sim_cfgp->rx_keep_on = keep_on;
    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    rxauto_set(dw, rxauto);
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    evt_reset();

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    for (i = 0 ; i < POLLED_FRAMES ; i++) {
	if (!pairs || ((i % 2) == 0)) {
	    fx_burst_frame(frame, 0x30 + i);
	    fx_deliver(f, 0, frame, sizeof(frame), false);
	    if (pairs) {
		fx_burst_frame(frame, 0x30 + i + 1);
		fx_deliver(f, 0, frame, sizeof(frame), false);
	    }
	}
	status = sim_wait_status(dw, f);
	if (!(status & DW1000_FLG_SYS_STATUS_RXFCG) ||
	    !dw1000_rx_is_status_done(dw)) {
	    why = REASON("frame %u: no RXFCG for it (0x%08" PRIx32 ", state"
			 " %u, PMSC %u)", i, status, (unsigned)dw->state,
			 sys_state_pmsc(dw));
	    goto done;
	}
	len = dw1000_rx_get_frame_length(dw);
	memset(got, 0, sizeof(got));
	if (len == FX_BURST_FRAME_LEN)
	    dw1000_rx_read_frame_data(dw, got, sizeof(got), 0);
	if ((len != FX_BURST_FRAME_LEN) || (got[0] != 0x30 + i)) {
	    why = REASON("frame %u reads %zu octets, first 0x%02x, not frame"
			 " 0x%02x: a frame lost, repeated, or read from the"
			 " wrong buffer", i, len, (unsigned)got[0], 0x30 + i);
	    goto done;
	}
	dw1000_rx_clear_status_done(dw);        /* the polling host's ack */
	if ((why = state_follows_chip(dw, "after the acknowledgement"))
	    != NULL)
	    goto done;
	if ((keep_on || (rxauto && TIMING_DBLBUFF)) && !receiver_is_up(dw)) {
	    why = REASON("frame %u: PMSC %u after its acknowledgement, the"
			 " receiver down", i, sys_state_pmsc(dw));
	    goto done;
	}
	if (!keep_on && !receiver_is_up(dw) &&
	    (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)) {
	    why = REASON("frame %u: the host's start was refused", i);
	    goto done;
	}
    }
    status = sim_wait_status(dw, f);
    if (status & DW1000_FLG_SYS_STATUS_RXFCG)
	why = REASON("RXFCG stands after the last frame is acknowledged"
		     " (0x%08" PRIx32 "): a frame read twice", status);

done:
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    rxauto_set(dw, false);
    rx_unstick(dw);
    evt_reset();
    return why;
}

static const char *
step_polled_frames_keep_on(dw1000_t *dw, struct fx *f)
{ return polled_frames_in_a_row(dw, f, true, false); }

static const char *
step_polled_frames_rxauto(dw1000_t *dw, struct fx *f)
{ return polled_frames_in_a_row(dw, f, false, true); }

static const char *
step_polled_frames_keep_on_rxauto(dw1000_t *dw, struct fx *f)
{ return polled_frames_in_a_row(dw, f, true, true); }


/* Double buffered, a polling host: the acknowledgement of a good frame
 * (dw1000_rx_clear_status_done()) toggles the host onto the other buffer
 * (HRBPT), as the pass does after rx_ok, whatever RXAUTR and whether a
 * send is on the air: without it the host stays on the buffer it has
 * read, the next frame lands in the other, ICRBP comes back, and the
 * registers read the old frame again, both buffers held.
 *
 * @p rxauto false: RXAUTR clear, response-expected exchanges in a row,
 * no dw1000_rx_start() nor dw1000_txrx_off() between, each response
 * read and acknowledged. @p rxauto true: RXAUTR set, a frame read and
 * acknowledged while a response-expected send is on the air, then that
 * send's response.
 */
#define POLLED_W4R_EXCHANGES 3

static const char *
polled_w4r_in_a_row(dw1000_t *dw, struct fx *f, bool rxauto)
{
    uint8_t     frame[FX_BURST_FRAME_LEN], got[FX_BURST_FRAME_LEN];
    const unsigned n = rxauto ? 1 : POLLED_W4R_EXCHANGES;
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t    status;
    size_t      len;
    unsigned    i;

    if (!TIMING_DBLBUFF)
	return NULL;		     /* double buffered only */

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver	     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    rxauto_set(dw, rxauto);
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    evt_reset();

    if (rxauto) {
	/* A frame in under RXAUTR, read out, the receiver up again on the
	 * other buffer. */
	if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	    why = "dw1000_rx_start did not start the reception";
	    goto done;
	}
	fx_burst_frame(frame, 0x4F);
	fx_deliver(f, 0, frame, sizeof(frame), false);
	status = sim_wait_status(dw, f);
	if (!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	    why = REASON("no RXFCG for the first frame (0x%08" PRIx32 ")",
			 status);
	    goto done;
	}
	memset(got, 0, sizeof(got));
	dw1000_rx_read_frame_data(dw, got, 1, 0);
	if (got[0] != 0x4F) {
	    why = REASON("the first frame reads 0x%02x, not 0x4f", got[0]);
	    goto done;
	}
    }

    for (i = 0 ; i < n ; i++) {
	if (rxauto) {
	    fx_lock(f)->hold_for_step = true;
	    fx_unlock(f);
	}
	if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			   DW1000_TX_IMMEDIATE |
			   DW1000_TX_RESPONSE_EXPECTED) != 0) {
	    why = REASON("exchange %u: the response-expected send was"
			 " refused", i);
	    goto done;
	}
	if (rxauto) {
	    /* The first frame acknowledged with the send on the air. */
	    if (!hold_taken(f)) {
		why = "the medium holds no completion for the send";
		goto done;
	    }
	    dw1000_rx_clear_status_done(dw);
	    fx_release_held(f);
	}
	status = sim_wait_status(dw, f);
	if (!(status & DW1000_FLG_SYS_STATUS_TXFRS)) {
	    why = REASON("exchange %u: no TXFRS to acknowledge", i);
	    goto done;
	}
	dw1000_tx_clear_status_done(dw);
	fx_burst_frame(frame, 0x50 + i);
	fx_deliver(f, 0, frame, sizeof(frame), false);
	status = sim_wait_status(dw, f);
	if (!(status & DW1000_FLG_SYS_STATUS_RXFCG) ||
	    (status & DW1000_FLG_SYS_STATUS_RXOVRR) ||
	    !dw1000_rx_is_status_done(dw)) {
	    why = REASON("exchange %u: no RXFCG for the response, or RXOVRR"
			 " (0x%08" PRIx32 ")", i, status);
	    goto done;
	}
	len = dw1000_rx_get_frame_length(dw);
	memset(got, 0, sizeof(got));
	if (len == FX_BURST_FRAME_LEN)
	    dw1000_rx_read_frame_data(dw, got, sizeof(got), 0);
	if ((len != FX_BURST_FRAME_LEN) || (got[0] != 0x50 + i)) {
	    why = REASON("exchange %u: the response reads %zu octets, first"
			 " 0x%02x, not 0x%02x: the host is on the buffer of"
			 " an earlier frame", i, len, (unsigned)got[0],
			 0x50 + i);
	    goto done;
	}
	dw1000_rx_clear_status_done(dw);        /* the polling host's ack */
    }

done:
    fx_lock(f)->hold_for_step = false;
    fx_unlock(f);
    /* Buffers a failure left held are handed back, two HRBPTs leaving
     * the host where it was, so that the next step does not start with
     * both held; the off then realigns the pointers. */
    dw1000_txrx_off(dw);
    for (i = 0 ; i < 2 ; i++)
	_dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, 3,
			   (1 << (DW1000_SFT_SYS_CTRL_HRBPT - 24)));
    dw1000_txrx_off(dw);
    rxauto_set(dw, false);
    rx_unstick(dw);
    evt_reset();
    return why;
}

static const char *
step_polled_w4r_in_a_row(dw1000_t *dw, struct fx *f)
{ return polled_w4r_in_a_row(dw, f, false); }

static const char *
step_polled_ack_over_send_rxauto(dw1000_t *dw, struct fx *f)
{ return polled_w4r_in_a_row(dw, f, true); }

/* Double buffered: the UM 4.1.6 receiver reset is written only by a
 * start, the receiver off and no frame held: what the chip does with a
 * reset beside an unread frame is not documented (INVESTIGATE.md, entry
 * 8). The model counts the resets written while a buffer holds a frame
 * not released or the receiver is on (dw1000_emulation_rx_resets_exposed()),
 * claiming nothing of their effect; each step asks that the count does
 * not move. SOFTRESET is set to 0x70, which is no reset, before the pass
 * that must not reset, and reads the 0xF0 of the reset's release once
 * one is written.
 *
 * owed_rx_reset_frame_and_error: a frame and RXPHE in one word, RXAUTR
 * set, a frame delivered from inside rx_ok into the other buffer. The
 * error's reset is owed while that frame is held; it is reported by the
 * next pass, after which the reset is written, the receiver up.
 */
static uint8_t
softreset_octet(dw1000_t *dw)
{
    return _dw1000_reg_read8(dw, DW1000_REG_PMSC,
			     DW1000_OFF_PMSC_CTRL0_SOFTRESET);
}

static void
softreset_mark(dw1000_t *dw)
{
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0x70);
}

static void
owed_rx_reset_cleanup(dw1000_t *dw, struct fx *f)
{
    unsigned i;

    both_held_inject_due = false;
    sim_cfgp->cb.rx_ok   = cb_rx_ok;
    fx_lock(f)->hold_for_step = false;
    fx_unlock(f);
    fx_release_held(f);
    for (i = 0 ; i < 3 ; i++) {
	(void)sim_wait_line(f);
	dw1000_process_events(dw);
    }
    dw1000_txrx_off(dw);
    rxauto_set(dw, false);
    rx_unstick(dw);
    if (dw->rx_reset_due) {          /* paid, not carried to later steps */
	dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
	dw1000_txrx_off(dw);
    }
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xF0);
    (void)sim_wait_line(f);
    evt_reset();
}

static const char *
step_owed_rx_reset_frame_and_error(dw1000_t *dw, struct fx *f)
{
    uint8_t	   a[FX_BURST_FRAME_LEN], b[FX_BURST_FRAME_LEN];
    const char	  *why = NULL;
    uint32_t	   status;
    unsigned	   exposed, i;

    if (!TIMING_DBLBUFF)
	return NULL;		     /* double buffered only */

    fx_burst_frame(a, 0x11);
    fx_burst_frame(b, 0x22);
    fx_burst_frame(both_held_inject, 0x33);
    both_held_inject_f   = f;
    both_held_inject_due = false;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    rxauto_set(dw, true);
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    evt_reset();
    both_held_ok_count = 0;
    sim_cfgp->cb.rx_ok = cb_rx_ok_inject;

    /* A frame in, then one failing its PHY header, RXAUTR listening on
     * after each. */
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    fx_deliver(f, 0, a, sizeof(a), false);
    settle(f);
    dw1000_emulation_rx_next(fx_emulation(f),
	&(struct dw1000_emulation_rx_plan){ .phy_fail = true });
    fx_deliver(f, 0, b, sizeof(b), false);
    settle(f);
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if ((status & (DW1000_FLG_SYS_STATUS_RXFCG | DW1000_FLG_SYS_STATUS_RXPHE))
	!= (DW1000_FLG_SYS_STATUS_RXFCG | DW1000_FLG_SYS_STATUS_RXPHE)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " does not carry RXFCG and"
		     " RXPHE: the case under test never arose", status);
	goto done;
    }

    /* The pass, the third frame delivered from inside its rx_ok. */
    exposed = dw1000_emulation_rx_resets_exposed(fx_emulation(f));
    softreset_mark(dw);
    both_held_inject_due = true;
    (void)sim_wait_line(f);
    dw1000_process_events(dw);
    if (!evt.rx_error || (both_held_ok_count != 1) ||
	(both_held_ok_first[0] != 0x11)) {
	why = REASON("rx_error %d, rx_ok %u time(s) in the pass over the"
		     " frame and the error", (int)evt.rx_error,
		     both_held_ok_count);
	goto done;
    }
    if (dw1000_emulation_rx_resets_exposed(fx_emulation(f)) != exposed) {
	why = "the pass wrote the receiver reset with the frame delivered"
	      " during rx_ok held in the other buffer";
	goto done;
    }
    if ((softreset_octet(dw) != 0x70) || !dw->rx_reset_due) {
	why = REASON("SOFTRESET 0x%02x, rx_reset_due %u after the pass: the"
		     " reset was not left owed to the held frame's pass",
		     (unsigned)softreset_octet(dw), (unsigned)dw->rx_reset_due);
	goto done;
    }

    /* The held frame's pass, and every pass a host would run after. */
    for (i = 0 ; i < 3 ; i++) {
	(void)sim_wait_line(f);
	dw1000_process_events(dw);
    }
    if ((both_held_ok_count != 2) || (both_held_ok_first[1] != 0x33))
	why = REASON("rx_ok %u time(s), second first octet 0x%02x: the"
		     " frame delivered during rx_ok was not reported",
		     both_held_ok_count,
		     both_held_ok_count > 1 ? both_held_ok_first[1] : 0);
    else if (dw1000_emulation_rx_resets_exposed(fx_emulation(f)) != exposed)
	why = "a receiver reset was written with a frame held or the"
	      " receiver on";
    else if ((softreset_octet(dw) != 0xF0) || dw->rx_reset_due)
	why = REASON("SOFTRESET 0x%02x, rx_reset_due %u: the owed reset was"
		     " not written", (unsigned)softreset_octet(dw),
		     (unsigned)dw->rx_reset_due);
    else if (!receiver_is_up(dw))
	why = REASON("PMSC %u: the receiver is not up after the reset",
		     sys_state_pmsc(dw));

done:
    owed_rx_reset_cleanup(dw, f);
    return why;
}

/* RXAUTR set, a frame that fails its PHY header, then a response-expected
 * send held on the air, and the pass over it: the reset is owed to the
 * send's completion (rx_reset_due). */
static const char *
owed_rx_reset_over_w4r(dw1000_t *dw, struct fx *f)
{
    uint8_t	   bad[FX_BURST_FRAME_LEN];

    fx_burst_frame(bad, 0x0B);
    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    rxauto_set(dw, true);
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    evt_reset();

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    dw1000_emulation_rx_next(fx_emulation(f),
	&(struct dw1000_emulation_rx_plan){ .phy_fail = true });
    fx_deliver(f, 0, bad, sizeof(bad), false);
    settle(f);

    fx_lock(f)->hold_for_step = true;
    fx_unlock(f);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0)
	return "the response-expected send was refused";
    if (!hold_taken(f))
	return "the medium holds no completion for the send";
    (void)sim_wait_line(f);
    dw1000_process_events(dw);
    if (!evt.rx_error || !dw->rx_reset_due)
	return REASON("rx_error %d, rx_reset_due %u after the pass over the"
		      " send: the reset was not owed", (int)evt.rx_error,
		      (unsigned)dw->rx_reset_due);
    evt_reset();
    return NULL;
}

/* The reset owed to a response-expected send's completion, and at that
 * completion's pass both buffers held: the response and the frame
 * RXAUTR took in after it. The reset waits for the second frame's pass,
 * then is written once before the enable. */
static const char *
step_owed_rx_reset_both_held_at_completion(dw1000_t *dw, struct fx *f)
{
    uint8_t	   one[FX_BURST_FRAME_LEN], two[FX_BURST_FRAME_LEN];
    const char	  *why;
    uint32_t	   status;
    unsigned	   exposed, i;

    if (!TIMING_DBLBUFF)
	return NULL;		     /* double buffered only */

    if ((why = owed_rx_reset_over_w4r(dw, f)) != NULL)
	goto done;

    fx_burst_frame(one, 0x11);
    fx_burst_frame(two, 0x22);
    both_held_ok_count = 0;
    sim_cfgp->cb.rx_ok = cb_rx_ok_first_octet;

    /* The completion, the response through WAIT4RESP's receiver, and a
     * second frame through RXAUTR's. */
    fx_release_held(f);
    settle(f);
    fx_deliver(f, 0, one, sizeof(one), false);
    settle(f);
    fx_deliver(f, 0, two, sizeof(two), false);
    settle(f);
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_TXFRS) ||
	!(status & DW1000_FLG_SYS_STATUS_RXFCG) ||
	(((status & DW1000_FLG_SYS_STATUS_HSRBP) != 0) !=
	 ((status & DW1000_FLG_SYS_STATUS_ICRBP) != 0))) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 ": not the completion with"
		     " both buffers held, the case under test never arose",
		     status);
	goto done;
    }

    /* The completion's pass: the first frame reported, the reset owed. */
    exposed = dw1000_emulation_rx_resets_exposed(fx_emulation(f));
    softreset_mark(dw);
    (void)sim_wait_line(f);
    dw1000_process_events(dw);
    if ((both_held_ok_count != 1) || (both_held_ok_first[0] != 0x11)) {
	why = REASON("rx_ok %u time(s) in the completion's pass",
		     both_held_ok_count);
	goto done;
    }
    if (dw1000_emulation_rx_resets_exposed(fx_emulation(f)) != exposed) {
	why = "the completion's pass wrote the owed reset with the second"
	      " frame held";
	goto done;
    }
    if ((softreset_octet(dw) != 0x70) || !dw->rx_reset_due) {
	why = REASON("SOFTRESET 0x%02x, rx_reset_due %u after the"
		     " completion's pass: the reset was not left owed to the"
		     " held frame's pass", (unsigned)softreset_octet(dw),
		     (unsigned)dw->rx_reset_due);
	goto done;
    }

    /* The second frame's pass, then the reset and the enable. */
    for (i = 0 ; i < 3 ; i++) {
	(void)sim_wait_line(f);
	dw1000_process_events(dw);
    }
    if ((both_held_ok_count != 2) || (both_held_ok_first[1] != 0x22))
	why = REASON("rx_ok %u time(s): the second frame was not reported",
		     both_held_ok_count);
    else if (dw1000_emulation_rx_resets_exposed(fx_emulation(f)) != exposed)
	why = "a receiver reset was written with a frame held or the"
	      " receiver on";
    else if ((softreset_octet(dw) != 0xF0) || dw->rx_reset_due)
	why = REASON("SOFTRESET 0x%02x, rx_reset_due %u: the owed reset was"
		     " not written", (unsigned)softreset_octet(dw),
		     (unsigned)dw->rx_reset_due);
    else if (!receiver_is_up(dw))
	why = REASON("PMSC %u: the receiver is not up after the reset",
		     sys_state_pmsc(dw));

done:
    owed_rx_reset_cleanup(dw, f);
    return why;
}

/* The control: the reset owed to the completion, nothing held at its
 * pass: written there, once, before the WAIT4RESP receiver's enable. */
static const char *
step_owed_rx_reset_nothing_held(dw1000_t *dw, struct fx *f)
{
    const char	  *why;
    unsigned	   exposed;

    if (!TIMING_DBLBUFF)
	return NULL;		     /* double buffered only */

    if ((why = owed_rx_reset_over_w4r(dw, f)) != NULL)
	goto done;

    exposed = dw1000_emulation_rx_resets_exposed(fx_emulation(f));
    softreset_mark(dw);
    fx_release_held(f);
    (void)sim_wait_line(f);
    dw1000_process_events(dw);
    if (!evt.tx_done)
	why = "no tx_done for the completion";
    else if (dw1000_emulation_rx_resets_exposed(fx_emulation(f)) != exposed)
	why = "the owed reset was written with a frame held or the receiver"
	      " on";
    else if ((softreset_octet(dw) != 0xF0) || dw->rx_reset_due)
	why = REASON("SOFTRESET 0x%02x, rx_reset_due %u after the"
		     " completion's pass: the owed reset was not written",
		     (unsigned)softreset_octet(dw), (unsigned)dw->rx_reset_due);
    else if (!receiver_is_up(dw) || !dw1000_tx_is_expecting_response(dw))
	why = REASON("PMSC %u, expecting %d: the WAIT4RESP receiver is not"
		     " up after the reset", sys_state_pmsc(dw),
		     (int)dw1000_tx_is_expecting_response(dw));

done:
    owed_rx_reset_cleanup(dw, f);
    return why;
}
/* RXAUTR set, a polling host: a reception failure acknowledged with
 * dw1000_rx_clear_status_done(). @p kind is the failure: a frame that
 * fails its PHY header (RXPHE; a bad FCS is no use here, double buffered
 * RXAUTR's re-enable taking RXFCE out of the host's sight with the
 * pointers aligned), a preamble detection timeout (RXPTO), or a frame
 * wait timeout (RXRFTO). @p w4r: the receiver is the one a
 * response-expected send put up, its completion acknowledged with
 * dw1000_tx_clear_status_done(); otherwise a dw1000_rx_start().
 *
 * UM 7.2.6 (p. 73) has RXAUTR re-enable the receiver after every
 * failure but RXRFTO. After the acknowledgement the receiver reset UM
 * 4.1.6 asks for is applied (SOFTRESET, kept by the model, reads the
 * 0xF0 of its release), the state follows the chip, and a receiver
 * RXAUTR has up still hears the next frame.
 *
 * @p drop: the model drops the next receiver enable
 * (dw1000_emulation_drop_next_rx_enable()), so PMSC reads the receiver
 * as the reset found it: the receiver RXAUTR re-enabled is to be taken
 * down before the reset, as dw1000_rx_start() takes down a listening
 * receiver before an owed reset; the manual says nothing of a reset
 * applied to a listening receiver.
 */
enum polled_fail { FAIL_PHE, FAIL_RXPTO, FAIL_RXRFTO };

static const char *
polled_rxauto_failure(dw1000_t *dw, struct fx *f, enum polled_fail kind,
		      bool w4r, bool drop)
{
    static const char *const name[] = { "RXPHE", "RXPTO", "RXRFTO" };
    const uint32_t bit[] = { DW1000_FLG_SYS_STATUS_RXPHE,
			     DW1000_FLG_SYS_STATUS_RXPTO,
			     DW1000_FLG_SYS_STATUS_RXRFTO };
    struct fx_policy *p;
    uint8_t     frame[FX_BURST_FRAME_LEN], got[FX_BURST_FRAME_LEN];
    const char *why = NULL;
    uint32_t    status;
    uint8_t     softreset;
    bool        listens;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->answer_tx     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    rxauto_set(dw, true);
    dw1000_rx_set_timeout(dw, (kind == FAIL_RXRFTO) ? FWTO_UNITS : 0);
    dw1000_rx_set_timeout_preamble(dw, (kind == FAIL_RXPTO) ? RXPTO_PRETOC
							    : 0);
    evt_reset();

    if (w4r) {
	if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			   DW1000_TX_IMMEDIATE |
			   DW1000_TX_RESPONSE_EXPECTED) != 0) {
	    why = "the response-expected send was refused";
	    goto done;
	}
	status = sim_wait_status(dw, f);
	if (!(status & DW1000_FLG_SYS_STATUS_TXFRS)) {
	    why = "no TXFRS to acknowledge";
	    goto done;
	}
	dw1000_tx_clear_status_done(dw);        /* the polling host's ack */
	if (!dw1000_tx_is_expecting_response(dw) || !receiver_is_up(dw)) {
	    why = REASON("state %u and PMSC %u after the polled completion:"
			 " no WAIT4RESP receiver", (unsigned)dw->state,
			 sys_state_pmsc(dw));
	    goto done;
	}
    } else if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }

    switch (kind) {
    case FAIL_PHE:
	fx_burst_frame(frame, 0x41);
	dw1000_emulation_rx_next(fx_emulation(f),
	    &(struct dw1000_emulation_rx_plan){ .phy_fail = true });
	fx_deliver(f, 0, frame, sizeof(frame), false);
	break;
    case FAIL_RXPTO:  advance(f, RXPTO_TICKS); break;
    case FAIL_RXRFTO: advance(f, FWTO_TICKS);  break;
    }
    status  = sim_wait_status(dw, f);
    listens = kind != FAIL_RXRFTO;
    if (!(status & bit[kind]) || (receiver_is_up(dw) != listens)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " and PMSC %u after the %s:"
		     " the case under test never arose", status,
		     sys_state_pmsc(dw), name[kind]);
	goto done;
    }

    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xE0);
    if (drop)
	dw1000_emulation_drop_next_rx_enable(fx_emulation(f));
    dw1000_rx_clear_status_done(dw);            /* the polling host's ack */
    softreset = _dw1000_reg_read8(dw, DW1000_REG_PMSC,
				  DW1000_OFF_PMSC_CTRL0_SOFTRESET);
    if (softreset != 0xF0) {
	why = REASON("SOFTRESET is 0x%02x after the %s's acknowledgement:"
		     " the receiver was not reset", (unsigned)softreset,
		     name[kind]);
	goto done;
    }
    if (drop) {
	if (sys_state_pmsc(dw) != 1)
	    why = REASON("PMSC %u after the %s's acknowledgement, its enable"
			 " dropped, not 1 (IDLE): the receiver reset was"
			 " applied to the receiver RXAUTR had re-enabled, with"
			 " no TRXOFF before it", sys_state_pmsc(dw),
			 name[kind]);
	goto done;
    }
    if ((why = state_follows_chip(dw, "after the acknowledgement")) != NULL)
	goto done;
    if (receiver_is_up(dw) != listens) {
	why = REASON("PMSC %u after the %s's acknowledgement: the receiver"
		     " is not where RXAUTR leaves it", sys_state_pmsc(dw),
		     name[kind]);
	goto done;
    }
    if (!listens)
	goto done;

    /* The receiver hears the next frame */
    fx_burst_frame(frame, 0x42);
    fx_deliver(f, 0, frame, sizeof(frame), false);
    status = sim_wait_status(dw, f);
    memset(got, 0, sizeof(got));
    if (dw1000_rx_get_frame_length(dw) == FX_BURST_FRAME_LEN)
	dw1000_rx_read_frame_data(dw, got, sizeof(got), 0);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG) || (got[0] != 0x42)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 ", first octet 0x%02x: the"
		     " receiver left up after the %s did not hear the next"
		     " frame", status, (unsigned)got[0], name[kind]);
	goto done;
    }
    dw1000_rx_clear_status_done(dw);            /* the polling host's ack */
    why = state_follows_chip(dw, "after the next frame's acknowledgement");

done:
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xF0);
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    dw1000_txrx_off(dw);
    rxauto_set(dw, false);
    rx_unstick(dw);
    if (drop) {                     /* an enable left to drop is spent */
	dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
	dw1000_txrx_off(dw);
    }
    if (dw->rx_reset_due) {
	dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
	dw1000_txrx_off(dw);
    }
    evt_reset();
    return why;
}

static const char *
step_polled_rxauto_phe(dw1000_t *dw, struct fx *f)
{ return polled_rxauto_failure(dw, f, FAIL_PHE, false, false); }

static const char *
step_polled_rxauto_rxpto(dw1000_t *dw, struct fx *f)
{ return polled_rxauto_failure(dw, f, FAIL_RXPTO, false, false); }

static const char *
step_polled_rxauto_rxrfto(dw1000_t *dw, struct fx *f)
{ return polled_rxauto_failure(dw, f, FAIL_RXRFTO, false, false); }

static const char *
step_polled_rxauto_w4r_phe(dw1000_t *dw, struct fx *f)
{ return polled_rxauto_failure(dw, f, FAIL_PHE, true, false); }

static const char *
step_polled_rxauto_w4r_rxpto(dw1000_t *dw, struct fx *f)
{ return polled_rxauto_failure(dw, f, FAIL_RXPTO, true, false); }

static const char *
step_polled_rxauto_w4r_rxrfto(dw1000_t *dw, struct fx *f)
{ return polled_rxauto_failure(dw, f, FAIL_RXRFTO, true, false); }

static const char *
step_polled_rxauto_phe_reset_down(dw1000_t *dw, struct fx *f)
{ return polled_rxauto_failure(dw, f, FAIL_PHE, false, true); }

static const char *
step_polled_rxauto_rxpto_reset_down(dw1000_t *dw, struct fx *f)
{ return polled_rxauto_failure(dw, f, FAIL_RXPTO, false, true); }

/* RXAUTR set, a polling host: the response to a response-expected send
 * whose completion was acknowledged with dw1000_tx_clear_status_done(),
 * read out, then acknowledged. Single buffered RXAUTR leaves the chip
 * idle after a good frame, double buffered it re-enables the receiver;
 * the state must follow, and dw1000_tx_is_expecting_response() answer
 * false once the response is acknowledged.
 */
/* Double buffered, under rx_keep_on, a polling host: a third frame lands
 * while the host still holds the first two, and RXOVRR stands when it
 * acknowledges the first (dw1000_rx_clear_status_done()). The
 * acknowledgement recovers as the pass recovers (UM 4.3.5): rx_error
 * with RXOVRR, both buffers dropped, RXOVRR gone, the receiver back on;
 * the next frame is then received and acknowledged as usual.
 *
 * @p rxauto: RXAUTR takes the three frames in by itself. Without it the
 * chip idles after each frame, and the host reaches both buffers held
 * only by starting the receiver over frames it has not read: a
 * dw1000_rx_start() after the first, then a raw RXENAB after the
 * second, which no start writes with both buffers held.
 */
static const char *
polled_overrun(dw1000_t *dw, struct fx *f, bool rxauto)
{
    uint8_t     frame[FX_BURST_FRAME_LEN], got[FX_BURST_FRAME_LEN];
    const char *why = NULL;
    uint32_t    status;
    unsigned    i;

    if (!TIMING_DBLBUFF)
	return NULL;                 /* double buffered only */

    sim_cfgp->rx_keep_on = 1;
    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    rxauto_set(dw, rxauto);
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    evt_reset();

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    for (i = 0 ; i < 3 ; i++) {
	fx_burst_frame(frame, 0x50 + i);
	fx_deliver(f, 0, frame, sizeof(frame), false);
	fx_quiet(f);
	if (!rxauto && (i == 0))
	    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
	else if (!rxauto && (i == 1))
	    _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
				DW1000_FLG_SYS_CTRL_RXENAB);
    }
    status = sim_wait_status(dw, f);
    if (!(status & DW1000_FLG_SYS_STATUS_RXOVRR) ||
	!(status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 " after three frames: no"
		     " overrun beside a frame, the case under test never"
		     " arose", status);
	goto done;
    }
    memset(got, 0, sizeof(got));
    dw1000_rx_read_frame_data(dw, got, sizeof(got), 0);
    evt_reset();
    dw1000_rx_clear_status_done(dw);            /* the polling host's ack */

    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (status & DW1000_FLG_SYS_STATUS_RXOVRR) {
	why = REASON("RXOVRR stands after the acknowledgement (0x%08" PRIx32
		     "): the overrun was not recovered", status);
	goto done;
    }
    /* UM 4.3.5 (p. 39): both frames are corrupted and "must be
     * discarded"; the other buffer's is not offered to the poller. */
    if (status & DW1000_FLG_SYS_STATUS_RXFCG) {
	why = REASON("RXFCG stands after the acknowledgement (0x%08" PRIx32
		     "): the frame the overrun corrupted is offered",
		     status);
	goto done;
    }
    if (!evt.rx_error ||
	!(evt.rx_error_status & DW1000_FLG_SYS_STATUS_RXOVRR)) {
	why = REASON("rx_error %s (status 0x%08" PRIx32 ") at the"
		     " acknowledgement: the overrun was not reported",
		     evt.rx_error ? "called" : "not called",
		     evt.rx_error_status);
	goto done;
    }
    if ((why = state_follows_chip(dw, "after the overrun's acknowledgement"))
	!= NULL)
	goto done;
    if (!receiver_is_up(dw)) {
	why = REASON("PMSC %u after the overrun's acknowledgement: the"
		     " receiver kept on is down", sys_state_pmsc(dw));
	goto done;
    }

    fx_burst_frame(frame, 0x5A);
    fx_deliver(f, 0, frame, sizeof(frame), false);
    status = sim_wait_status(dw, f);
    memset(got, 0, sizeof(got));
    if (dw1000_rx_get_frame_length(dw) == FX_BURST_FRAME_LEN)
	dw1000_rx_read_frame_data(dw, got, sizeof(got), 0);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG) || (got[0] != 0x5A)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 ", first octet 0x%02x: the"
		     " frame after the overrun was not received", status,
		     (unsigned)got[0]);
	goto done;
    }
    dw1000_rx_clear_status_done(dw);            /* the polling host's ack */
    if ((why = state_follows_chip(dw, "after the next frame's"
				  " acknowledgement")) != NULL)
	goto done;
    status = sim_wait_status(dw, f);
    if (status & (DW1000_FLG_SYS_STATUS_RXFCG | DW1000_FLG_SYS_STATUS_RXOVRR))
	why = REASON("SYS_STATUS 0x%08" PRIx32 " after the next frame's"
		     " acknowledgement: a frame read twice, or an overrun",
		     status);

done:
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    rxauto_set(dw, false);
    rx_unstick(dw);
    evt_reset();
    return why;
}

static const char *
step_polled_overrun_rxauto(dw1000_t *dw, struct fx *f)
{ return polled_overrun(dw, f, true); }

static const char *
step_polled_overrun_started_over_frames(dw1000_t *dw, struct fx *f)
{ return polled_overrun(dw, f, false); }

static const char *
step_polled_rxauto_w4r_response(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    uint8_t     frame[FX_BURST_FRAME_LEN], got[FX_BURST_FRAME_LEN];
    const char *why = NULL;
    uint32_t    status;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->answer_tx     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    rxauto_set(dw, true);
    evt_reset();

    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    status = sim_wait_status(dw, f);
    if (!(status & DW1000_FLG_SYS_STATUS_TXFRS)) {
	why = "no TXFRS to acknowledge";
	goto done;
    }
    dw1000_tx_clear_status_done(dw);            /* the polling host's ack */
    if ((why = state_follows_chip(dw, "after the polled completion"))
	!= NULL)
	goto done;

    fx_burst_frame(frame, 0x43);
    fx_deliver(f, 0, frame, sizeof(frame), false);
    status = sim_wait_status(dw, f);
    memset(got, 0, sizeof(got));
    if (dw1000_rx_get_frame_length(dw) == FX_BURST_FRAME_LEN)
	dw1000_rx_read_frame_data(dw, got, sizeof(got), 0);
    if (!(status & DW1000_FLG_SYS_STATUS_RXFCG) || (got[0] != 0x43)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 ", first octet 0x%02x: the"
		     " response was not read", status, (unsigned)got[0]);
	goto done;
    }
    dw1000_rx_clear_status_done(dw);            /* the polling host's ack */
    if ((why = state_follows_chip(dw, "once the response is acknowledged"))
	!= NULL)
	goto done;
    if (dw1000_tx_is_expecting_response(dw))
	why = "still expecting a response once it is acknowledged";
    else if (receiver_is_up(dw) != (bool)TIMING_DBLBUFF)
	why = REASON("PMSC %u once the response is acknowledged: the"
		     " receiver is not where RXAUTR leaves it",
		     sys_state_pmsc(dw));

done:
    dw1000_txrx_off(dw);
    rxauto_set(dw, false);
    rx_unstick(dw);
    evt_reset();
    return why;
}


/* A dw1000_rx_start() made over a receive timeout that no pass has
 * reported yet is up once that pass has run. The pass takes the receiver
 * down and resets it for the timeout (UM 4.1.6); an enable written
 * before it would be taken down with it, and nothing would bring it
 * back. Both buffer modes.
 *
 * On the frozen clock the timeout comes due at its tick, and the
 * receiver the pass brings back cannot time out before PMSC is read:
 * the frame wait timeout is off by then.
 */
static const char *
rx_start_over_unreported_timeout_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t    st;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    evt_reset();

    dw1000_rx_set_timeout_preamble(dw, 0);      /* RXPTO out of the way */
    dw1000_rx_set_timeout(dw, FWTO_UNITS);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    advance(f, FWTO_TICKS);
    st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(st & DW1000_FLG_SYS_STATUS_RXRFTO) || receiver_is_up(dw)) {
	why = REASON("SYS_STATUS 0x%08" PRIx32 ", PMSC %u at the frame wait"
		     " timeout: the case under test never arose", st,
		     sys_state_pmsc(dw));
	goto done;
    }

    /* The host listens again before its pass, the timeout unreported. */
    dw1000_rx_set_timeout(dw, 0);
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start over the unreported timeout did not answer 0";
	goto done;
    }
    if (!sim_wait_irq(dw, f) || !evt.rx_timeout) {
	why = "the timeout was not reported";
	goto done;
    }
    if (!receiver_is_up(dw) || (dw->state != DW1000_STATE_RX))
	why = REASON("PMSC reads %u and dw->state %u after the timeout's"
		     " pass (rx_want %u): the start made over the unreported"
		     " timeout was taken down by that pass, and nothing"
		     " brought it back", sys_state_pmsc(dw),
		     (unsigned)dw->state, (unsigned)dw->rx_want);

done:
    dw1000_rx_set_timeout(dw, 0);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_rx_start_over_unreported_timeout(dw1000_t *dw, struct fx *f)
{
    return frozen(rx_start_over_unreported_timeout_frozen, dw, f);
}

/* A raw dw1000_tx_start() made with no idle over the standing completion
 * of a response-expected send: the start consumes that completion
 * (dw1000_tx_get_consumed()) and goes into the receiver WAIT4RESP put up,
 * which drops it (DW1000.md, "A transmit start written into an enabled
 * receiver is dropped"). dw1000_tx_start() keeps the IDLE precondition
 * (README.md, "A send reaches IDLE itself"): nothing is lost silently
 * all the same. The response that receiver takes is reported through
 * rx_ok, the start through tx_dropped, and the state ends IDLE with the
 * chip. Both buffer modes.
 */
static const char *
raw_start_over_w4r_completion_frozen(dw1000_t *dw, struct fx *f)
{
    uint8_t           frame[FX_BURST_FRAME_LEN];
    struct fx_policy *p;
    const char       *why = NULL;
    uint32_t          consumed;
    unsigned          before;
    int               rc, i;

    fx_burst_frame(frame, 0x66);
    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->answer_tx     = false;
    p->tx_done_delay = 0;
    p->hold_for_step = true;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    evt_reset();

    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    fx_release_held(f);
    settle(f);
    if (!dw1000_tx_is_status_done(dw) ||
	(dw->state != DW1000_STATE_TX_W4R) || !receiver_is_up(dw)) {
	why = REASON("dw->state %u, PMSC %u with the completion standing:"
		     " the case under test never arose", (unsigned)dw->state,
		     sys_state_pmsc(dw));
	goto done;
    }

    consumed = dw1000_tx_get_consumed(dw);
    before   = fx_counts(f).tx;
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    rc = dw1000_tx_start(dw, DW1000_TX_IMMEDIATE);
    settle(f);
    if ((rc != 0) || (dw1000_tx_get_consumed(dw) != consumed + 1) ||
	(fx_counts(f).tx != before)) {
	why = REASON("the raw start answered %d, consumed %" PRIu32
		     " completion(s), put %u frame(s) on the air: not 0, 1"
		     " and 0", rc, dw1000_tx_get_consumed(dw) - consumed,
		     fx_counts(f).tx - before);
	goto done;
    }

    fx_deliver(f, 0, frame, sizeof(frame), false);
    settle(f);
    for (i = 0 ; (i < 3) && !evt.tx_dropped ; i++) {
	sightings_advance(f, 3000);
	dw1000_process_events(dw);
    }
    if (!evt.rx_ok || !evt.tx_dropped || evt.tx_done ||
	(dw->state != DW1000_STATE_IDLE) || receiver_is_up(dw))
	why = REASON("rx_ok %d, tx_dropped %d, tx_done %d, dw->state %u,"
		     " PMSC %u after the passes: want 1, 1, 0, IDLE and 1",
		     (int)evt.rx_ok, (int)evt.tx_dropped, (int)evt.tx_done,
		     (unsigned)dw->state, sys_state_pmsc(dw));

done:
    fx_release_held(f);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_raw_start_over_w4r_completion(dw1000_t *dw, struct fx *f)
{
    return frozen_sighted(raw_start_over_w4r_completion_frozen, dw, f);
}

/* A dropped start found out by a pass leaves dw->state IDLE over the
 * listening receiver that dropped it unless the drop takes that receiver
 * down. The send that follows, through dw1000_tx_send(), believes the
 * state, skips its idle, and would be dropped in its turn. The first drop
 * is the documented one, a raw start into a listening receiver, found
 * out within three passes.
 */
static const char *
send_after_found_drop_frozen(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    unsigned    before;
    int         i;

    sim_cfgp->rx_keep_on = 0;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    dw1000_txrx_off(dw);
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    dw1000_tx_write_frame_data(dw, (uint8_t *)payload, PAYLOAD_LEN, 0);
    dw1000_tx_fctrl(dw, FRAME_LEN, 0, DW1000_TX_IMMEDIATE);
    if (dw1000_tx_start(dw, DW1000_TX_IMMEDIATE) != 0) {
	why = "the raw start was refused: the case never arose";
	goto done;
    }
    for (i = 0 ; i < 3 && !evt.tx_dropped ; i++) {
	sightings_advance(f, 3000);
	dw1000_process_events(dw);
    }
    if (!evt.tx_dropped) {
	why = "the raw start was not found dropped: the case never arose";
	goto done;
    }

    before = fx_counts(f).tx;
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "the send after the drop was refused";
	goto done;
    }
    advance(f, MSEC(5));
    if (fx_counts(f).tx == before)
	why = REASON("the dw1000_tx_send() after tx_dropped never reached"
		     " the medium: dw->state was IDLE over PMSC %u, and its"
		     " start went into the receiver that dropped the first",
		     sys_state_pmsc(dw));

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_send_after_found_drop(dw1000_t *dw, struct fx *f)
{
    return frozen_sighted(send_after_found_drop_frozen, dw, f);
}

/* A soft reset resets the chip, and the driver's bookkeeping of the chip
 * goes with it: dw1000_initialise() runs one, and every field that
 * describes the transceiver, its receive flags or its interrupt mask
 * reads as after dw1000_init(). The receiver is left waiting on a delayed
 * start first, which sets rx_exposed and rx_delayed.
 */
static const char *
softreset_resets_bookkeeping_frozen(dw1000_t *dw, struct fx *f)
{
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    struct fx_policy *p;
    const char *why = NULL;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    evt_reset();

    dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) + MSEC(100)) & mask);
    if (dw1000_rx_start(dw, DW1000_RX_DELAYED_START) != 0) {
	why = "the delayed receive was refused";
	goto done;
    }
    if (!dw->rx_exposed || !dw->rx_delayed) {
	why = REASON("rx_exposed %u, rx_delayed %u after a delayed start:"
		     " the case under test never arose",
		     (unsigned)dw->rx_exposed, (unsigned)dw->rx_delayed);
	goto done;
    }

    if ((dw1000_initialise(dw) != 0) || (dw1000_configure(dw, &radio) != 0)) {
	why = "dw1000_initialise or dw1000_configure failed";
	goto done;
    }
    if ((dw->state != DW1000_STATE_IDLE) || dw->rx_exposed ||
	dw->rx_delayed || dw->rx_w4r_taken || dw->rx_reset_due ||
	dw->rx_irq_held || dw->tx_wake || dw->tx_delayed ||
	dw->tx_clk_forced || (dw->tx_suspect != 0) ||
	(dw->rx_want != DW1000_RX_WANT_NONE))
	why = REASON("after the soft reset: state %u, rx_exposed %u,"
		     " rx_delayed %u, rx_w4r_taken %u, rx_reset_due %u,"
		     " rx_irq_held %u, tx_wake %u, tx_delayed %u,"
		     " tx_clk_forced %u, tx_suspect %d, rx_want %u: want all"
		     " 0", (unsigned)dw->state, (unsigned)dw->rx_exposed,
		     (unsigned)dw->rx_delayed, (unsigned)dw->rx_w4r_taken,
		     (unsigned)dw->rx_reset_due, (unsigned)dw->rx_irq_held,
		     (unsigned)dw->tx_wake, (unsigned)dw->tx_delayed,
		     (unsigned)dw->tx_clk_forced, dw->tx_suspect != 0,
		     (unsigned)dw->rx_want);

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_softreset_resets_bookkeeping(dw1000_t *dw, struct fx *f)
{
    return frozen(softreset_resets_bookkeeping_frozen, dw, f);
}

/* A full soft reset (UM 7.2.50.1, p. 196: SOFTRESET cleared to all
 * zeros, then set to all ones) taken during a listen: the receiver is
 * off, SYS_CFG and SYS_MASK read their reset values (UM 7.2.6, p. 69:
 * 0x00001200; UM 7.2.16, p. 83: 0), and the AON block, which "is not
 * reset by this activity", keeps what it held. The reset is written
 * raw, as _dw1000_softreset() writes it; the node is set up again
 * after.
 */
static const char *
softreset_in_listen_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char *why = NULL;
    uint32_t    sys_cfg, sys_mask;
    uint8_t     aon;
    unsigned    pmsc;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    evt_reset();

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "the receive was refused";
	goto done;
    }
    if ((pmsc = sys_state_pmsc(dw)) != 5) {
	why = REASON("PMSC_STATE %u after the start, want 5 (RX): the case"
		     " under test never arose", pmsc);
	goto done;
    }
    if (_dw1000_reg_read32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE) == 0) {
	why = "SYS_MASK 0 before the reset: the case under test never arose";
	goto done;
    }
    _dw1000_reg_write8(dw, DW1000_REG_AON, DW1000_OFF_AON_ADDR, 0x5A);

    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0x00);
    _dw1000_reg_write8(dw, DW1000_REG_PMSC, DW1000_OFF_PMSC_CTRL0_SOFTRESET,
		       0xF0);

    pmsc     = sys_state_pmsc(dw);
    sys_cfg  = _dw1000_reg_read32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE);
    sys_mask = _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE);
    aon      = _dw1000_reg_read8(dw, DW1000_REG_AON, DW1000_OFF_AON_ADDR);
    if ((pmsc != 1) || (sys_cfg != 0x00001200) || (sys_mask != 0) ||
	(aon != 0x5A))
	why = REASON("after the soft reset: PMSC_STATE %u, SYS_CFG 0x%08"
		     PRIx32 ", SYS_MASK 0x%08" PRIx32 ", AON_ADDR 0x%02x;"
		     " want 1 (IDLE), 0x00001200, 0, 0x5a", pmsc, sys_cfg,
		     sys_mask, (unsigned)aon);

done:
    if ((dw1000_initialise(dw) != 0 || dw1000_configure(dw, &radio) != 0)
	&& (why == NULL))
	why = "the node could not be set up again";
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_softreset_in_listen(dw1000_t *dw, struct fx *f)
{
    return frozen(softreset_in_listen_frozen, dw, f);
}

/* A send refused for its arguments changes nothing: made while the
 * receiver WAIT4RESP put up waits for the response, with no receiver
 * wanted (no rx_keep_on, no start recorded), it leaves that receiver up
 * and the state RX_W4R, and the response is reported. Both buffer
 * modes.
 */
static const char *
refused_send_keeps_w4r_frozen(dw1000_t *dw, struct fx *f)
{
    static uint8_t    big[200];
    uint8_t           frame[FX_BURST_FRAME_LEN];
    struct fx_policy *p;
    const char       *why = NULL;
    int               rc;

    fx_burst_frame(frame, 0x68);
    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->answer_tx     = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    evt_reset();

    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    if (!sim_wait_for(dw, f, &evt.tx_done) ||
	(dw->state != DW1000_STATE_RX_W4R) || !receiver_is_up(dw)) {
	why = REASON("dw->state %u, PMSC %u after the completion: the case"
		     " under test never arose", (unsigned)dw->state,
		     sys_state_pmsc(dw));
	goto done;
    }

    memset(big, 0x5a, sizeof(big));
    rc = dw1000_tx_send(dw, big, sizeof(big), DW1000_TX_IMMEDIATE);
    if (rc != DW1000_TX_ERR_FRAME_SIZE) {
	why = REASON("the long send answered %d, not DW1000_TX_ERR_FRAME_SIZE"
		     " (%d): the case under test never arose", rc,
		     DW1000_TX_ERR_FRAME_SIZE);
	goto done;
    }
    if ((dw->state != DW1000_STATE_RX_W4R) || !receiver_is_up(dw)) {
	why = REASON("dw->state %u, PMSC %u after the refused send: the"
		     " WAIT4RESP receiver was taken down by a send that put"
		     " nothing on the air", (unsigned)dw->state,
		     sys_state_pmsc(dw));
	goto done;
    }

    fx_deliver(f, 0, frame, sizeof(frame), false);
    if (!sim_wait_for(dw, f, &evt.rx_ok))
	why = "the response after the refused send was never reported";

done:
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_refused_send_keeps_w4r(dw1000_t *dw, struct fx *f)
{
    return frozen(refused_send_keeps_w4r_frozen, dw, f);
}

/* A completion the host's own dw1000_txrx_idle() kept, standing
 * unprocessed when the next send starts, is consumed by that send and
 * counted (dw1000_tx_get_consumed()), as a completion standing over a
 * pending send is: the send's start clears TXFRS (UM 7.2.17), and
 * nothing would report it afterwards. Both buffer modes.
 */
static const char *
kept_completion_consumed_frozen(dw1000_t *dw, struct fx *f)
{
    struct fx_policy *p;
    const char       *why = NULL;
    uint32_t          consumed;

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->answer_tx     = false;
    p->tx_done_delay = 0;
    p->hold_for_step = true;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    evt_reset();

    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "send A was refused";
	goto done;
    }
    fx_release_held(f);
    settle(f);
    if (!dw1000_tx_is_status_done(dw)) {
	why = "send A's completion does not stand: the case under test"
	      " never arose";
	goto done;
    }
    dw1000_txrx_idle(dw);
    if (!dw1000_tx_is_status_done(dw) || (dw->state != DW1000_STATE_IDLE)) {
	why = REASON("dw->state %u after the idle, TXFRS %s: the case under"
		     " test never arose", (unsigned)dw->state,
		     dw1000_tx_is_status_done(dw) ? "kept" : "gone");
	goto done;
    }

    consumed = dw1000_tx_get_consumed(dw);
    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0) {
	why = "send B was refused";
	goto done;
    }
    if (dw1000_tx_get_consumed(dw) != consumed + 1) {
	why = REASON("send B consumed %" PRIu32 " completion(s), not 1: send"
		     " A's completion, kept by the idle, was wiped by B's"
		     " start unreported and uncounted",
		     dw1000_tx_get_consumed(dw) - consumed);
	goto done;
    }
    if (!sim_wait_for(dw, f, &evt.tx_done))
	why = "no completion for send B";

done:
    fx_release_held(f);
    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_kept_completion_consumed(dw1000_t *dw, struct fx *f)
{
    return frozen(kept_completion_consumed_frozen, dw, f);
}


/*----------------------------------------------------------------------*/
/* Frame filtering (UM 5.2)                                             */
/*----------------------------------------------------------------------*/

/* The node's addresses for the filtering steps (PANADR). */
#define FF_PAN          0x1234
#define FF_SHORT        0x0001
#define FF_FRAME_MAX    16

/* An IEEE 802.15.4 frame (UM 11.2) of @p type, FCS included: for an
 * acknowledgement (2) the frame control, the sequence number @p seq and
 * the FCS; for any other type also the destination PAN ID @p pan, the
 * short destination @p dst, PAN ID compression, the short source 0x0002
 * and one payload octet. @p ack_req sets the ACK request bit. Its
 * length. */
static size_t
ff_frame(uint8_t frame[FF_FRAME_MAX], unsigned type, bool ack_req,
	 uint16_t pan, uint16_t dst, uint8_t seq)
{
    uint16_t fc = (uint16_t)(type | (ack_req ? 0x20 : 0));
    size_t   n  = 0;

    if (type != 2)
	fc |= 0x40 | (2u << 10) | (2u << 14);
    frame[n++] = (uint8_t)fc;
    frame[n++] = (uint8_t)(fc >> 8);
    frame[n++] = seq;
    if (type != 2) {
	frame[n++] = (uint8_t)pan;  frame[n++] = (uint8_t)(pan >> 8);
	frame[n++] = (uint8_t)dst;  frame[n++] = (uint8_t)(dst >> 8);
	frame[n++] = 0x02;          frame[n++] = 0x00;
	frame[n++] = 0x5A;
    }
    const uint16_t fcs = crc16_ccitt(frame, n);
    frame[n++] = (uint8_t)fcs;
    frame[n++] = (uint8_t)(fcs >> 8);
    return n;
}

/* The receiver on, @p frame delivered, its pass run: whether rx_ok
 * took it (1), rx_error reported it filtered out, AFFREJ in its word
 * (0), or neither (-1). */
static int
ff_offer(dw1000_t *dw, struct fx *f, const uint8_t *frame, size_t len)
{
    evt_reset();
    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0)
	return -1;
    fx_deliver(f, 0, frame, len, false);
    (void)sim_wait_irq(dw, f);
    dw1000_txrx_off(dw);
    (void)sim_wait_line(f);

    if (evt.rx_ok && !evt.rx_error)
	return 1;
    if (!evt.rx_ok && evt.rx_error &&
	(evt.rx_error_status & DW1000_FLG_SYS_STATUS_AFFREJ))
	return 0;
    return -1;
}

/* The node's addresses and the policy the filtering steps run under;
 * ff_end() puts back the addresses and turns filtering off. */
static uint16_t ff_saved_pan, ff_saved_short;

static void
ff_begin(dw1000_t *dw, struct fx *f, bool keep_on)
{
    struct fx_policy *p = fx_lock(f);

    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    sim_cfgp->rx_keep_on = keep_on;
    rearm = false;
    dw1000_txrx_off(dw);
    ff_saved_pan   = dw1000_get_pan_id(dw);
    ff_saved_short = dw1000_get_short_address(dw);
    dw1000_set_pan_id(dw, FF_PAN);
    dw1000_set_short_address(dw, FF_SHORT);
    evt_reset();
}

static void
ff_end(dw1000_t *dw, struct fx *f)
{
    sim_cfgp->rx_keep_on = 0;
    dw1000_txrx_off(dw);
    (void)sim_wait_line(f);
    dw1000_rx_set_frame_filtering(dw, DW1000_FF_DISABLED);
    dw1000_set_pan_id(dw, ff_saved_pan);
    dw1000_set_short_address(dw, ff_saved_short);
    evt_reset();
}

/* dw1000_rx_set_frame_filtering(): the bits it sets are the ones the
 * chip filters with (UM 5.2.1). Each frame goes to rx_ok or, filtered
 * out, to rx_error with AFFREJ: the frame type against FFAD, FFAA,
 * FFAM, FFAB, the destination PAN ID against PAN_ID or 0xFFFF, the
 * short destination against SHORT_ADDR or 0xFFFF, and nothing filtered
 * once DW1000_FF_DISABLED clears FFEN.
 */
static const char *
step_frame_filtering_rules(dw1000_t *dw, struct fx *f)
{
    static const struct {
	const char *what;
	uint16_t    ff;
	unsigned    type;
	uint16_t    pan, dst;
	int         want;
    } cases[] = {
	{ "a data frame to SHORT_ADDR",	     DW1000_FF_DATA,
	  1, FF_PAN, FF_SHORT, 1 },
	{ "a data frame to another short address", DW1000_FF_DATA,
	  1, FF_PAN, 0x0002,   0 },
	{ "a data frame to the broadcast address", DW1000_FF_DATA,
	  1, FF_PAN, 0xFFFF,   1 },
	{ "a data frame to another PAN",     DW1000_FF_DATA,
	  1, 0x4321, FF_SHORT, 0 },
	{ "a data frame to the broadcast PAN", DW1000_FF_DATA,
	  1, 0xFFFF, FF_SHORT, 1 },
	{ "an acknowledgement, FFAA clear",  DW1000_FF_DATA,
	  2, 0,      0,        0 },
	{ "an acknowledgement, FFAA set",    DW1000_FF_DATA | DW1000_FF_ACK,
	  2, 0,      0,        1 },
	{ "a MAC command frame, FFAM set",   DW1000_FF_MAC,
	  3, FF_PAN, FF_SHORT, 1 },
	{ "a data frame, FFAB alone",	     DW1000_FF_BEACON,
	  1, FF_PAN, FF_SHORT, 0 },
	{ "a data frame to another short address, filtering disabled",
					     DW1000_FF_DISABLED,
	  1, FF_PAN, 0x0002,   1 },
    };
    const char *why = NULL;

    ff_begin(dw, f, false);
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
	uint8_t frame[FF_FRAME_MAX];
	size_t  len = ff_frame(frame, cases[i].type, false,
			       cases[i].pan, cases[i].dst, (uint8_t)i);

	dw1000_rx_set_frame_filtering(dw, cases[i].ff);
	const int got = ff_offer(dw, f, frame, len);
	if (got != cases[i].want) {
	    why = REASON("%s: %s, want %s", cases[i].what,
			 got == 1 ? "rx_ok" : got == 0 ? "rx_error with AFFREJ"
			 : "neither rx_ok nor rx_error with AFFREJ alone",
			 cases[i].want ? "rx_ok" : "rx_error with AFFREJ");
	    break;
	}
    }
    ff_end(dw, f);
    return why;
}

/* The pass over AFFREJ. A frame filtered out leaves the chip's receiver
 * on (UM 7.2.14, p. 79): the pass reports it through rx_error and takes
 * the receiver down, AFFREJ cleared; under rx_keep_on it puts the
 * receiver back, and the next frame, one the filter lets through, is
 * heard.
 */
static const char *
step_frame_filtered_out_pass(dw1000_t *dw, struct fx *f)
{
    uint8_t     out[FF_FRAME_MAX], in[FF_FRAME_MAX];
    size_t      out_len = ff_frame(out, 1, false, FF_PAN, 0x0002, 1);
    size_t      in_len  = ff_frame(in,  1, false, FF_PAN, FF_SHORT, 2);
    const char *why = NULL;
    uint32_t    status;

    for (int keep_on = 0; (keep_on < 2) && (why == NULL); keep_on++) {
	ff_begin(dw, f, keep_on);
	dw1000_rx_set_frame_filtering(dw, DW1000_FF_DATA);

	if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	    why = "dw1000_rx_start did not start the reception";
	    break;
	}
	fx_deliver(f, 0, out, out_len, false);
	if (!sim_wait_line(f)) {
	    why = "no interrupt for the frame filtered out";
	    break;
	}
	status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
				    DW1000_OFF_NONE);
	if (!(status & DW1000_FLG_SYS_STATUS_AFFREJ) ||
	    (status & (DW1000_FLG_SYS_STATUS_RXDFR |
		       DW1000_FLG_SYS_STATUS_RXFCG))) {
	    why = REASON("status 0x%08" PRIx32 " for the frame filtered"
			 " out: not AFFREJ without RXDFR and RXFCG", status);
	    break;
	}
	if (!receiver_is_up(dw)) {
	    why = REASON("PMSC %u after the frame filtered out: the chip's"
			 " receiver is not left on", sys_state_pmsc(dw));
	    break;
	}

	dw1000_process_events(dw);
	(void)sim_wait_line(f);
	if (evt.rx_ok || !evt.rx_error ||
	    !(evt.rx_error_status & DW1000_FLG_SYS_STATUS_AFFREJ)) {
	    why = REASON("rx_ok %d, rx_error %d (0x%08" PRIx32 "): the frame"
			 " filtered out not reported through rx_error with"
			 " AFFREJ", evt.rx_ok, evt.rx_error,
			 evt.rx_error_status);
	    break;
	}
	status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
				    DW1000_OFF_NONE);
	if (status & DW1000_FLG_SYS_STATUS_AFFREJ) {
	    why = REASON("AFFREJ still set after the pass (0x%08" PRIx32 ")",
			 status);
	    break;
	}

	if (!keep_on) {
	    if ((dw->state != DW1000_STATE_IDLE) || receiver_is_up(dw))
		why = REASON("state %u, PMSC %u after the pass: the receiver"
			     " the filtered frame left on is not taken down",
			     (unsigned)dw->state, sys_state_pmsc(dw));
	    ff_end(dw, f);
	    continue;
	}

	if ((dw->state != DW1000_STATE_RX) || !receiver_is_up(dw)) {
	    why = REASON("state %u, PMSC %u after the pass: rx_keep_on did"
			 " not put the receiver back", (unsigned)dw->state,
			 sys_state_pmsc(dw));
	    break;
	}
	evt_reset();
	fx_deliver(f, 0, in, in_len, false);
	if (!sim_wait_for(dw, f, &evt.rx_ok))
	    why = "the frame after the one filtered out was not heard";
	ff_end(dw, f);
    }
    if (why != NULL)
	ff_end(dw, f);
    return why;
}


/*----------------------------------------------------------------------*/
/* Automatic acknowledgement (UM 5.3) and W4R_TIM (UM 5.4)              */
/*----------------------------------------------------------------------*/

#define ACK_TIM_SYMBOLS 10      /* ACK_RESP_T.ACK_TIM for these steps */

/* AUTOACK and ACK_TIM on the chip and in the driver's copy, frame
 * filtering on for data frames: ff_begin() first. */
static void
autoack_on(dw1000_t *dw)
{
    dw1000_rx_set_frame_filtering(dw, DW1000_FF_DATA);
    dw->reg.sys_cfg |= DW1000_FLG_SYS_CFG_AUTOACK;
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE,
			dw->reg.sys_cfg);
    _dw1000_reg_write32(dw, DW1000_REG_ACK_RESP_T, DW1000_OFF_NONE,
			(uint32_t)ACK_TIM_SYMBOLS << DW1000_SFT_ACK_RESP_T_ACK_TIM);
}

/* ff_end() after it. */
static void
autoack_off(dw1000_t *dw)
{
    dw->reg.sys_cfg &= ~DW1000_FLG_SYS_CFG_AUTOACK;
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE,
			dw->reg.sys_cfg);
    _dw1000_reg_write32(dw, DW1000_REG_ACK_RESP_T, DW1000_OFF_NONE, 0);
}

/* The model's automatic ACK: a data frame to this node with the ACK
 * request bit, AUTOACK and frame filtering on, raises AAT with RXFCG;
 * ACK_TIM symbols on the chip sends the 5-octet acknowledgement of its
 * sequence number, and TXFRS. Single buffered, RXAUTR off: the chip is
 * idle after it.
 */
static const char *
autoack_sends_ack_frozen(dw1000_t *dw, struct fx *f)
{
    uint8_t     req[FF_FRAME_MAX];
    size_t      len = ff_frame(req, 1, true, FF_PAN, FF_SHORT, 0x5C);
    const char *why = NULL;
    uint32_t    status;
    unsigned    tx0;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    ff_begin(dw, f, false);
    autoack_on(dw);
    tx0 = fx_counts(f).tx;

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "dw1000_rx_start did not start the reception";
	goto done;
    }
    fx_deliver(f, 0, req, len, false);
    settle(f);
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if ((status & (DW1000_FLG_SYS_STATUS_RXFCG | DW1000_FLG_SYS_STATUS_AAT))
	!= (DW1000_FLG_SYS_STATUS_RXFCG | DW1000_FLG_SYS_STATUS_AAT)) {
	why = REASON("status 0x%08" PRIx32 " for the frame: not RXFCG with"
		     " AAT", status);
	goto done;
    }
    if (fx_counts(f).tx != tx0) {
	why = "the ACK left before ACK_TIM";
	goto done;
    }

    advance(f, DW1000_USEC_TO_CLOCK(2 * ACK_TIM_SYMBOLS));
    struct fx_counts c = fx_counts(f);
    if ((c.tx != tx0 + 1) || (c.framelen != 5) || (c.frame[0] != 0x02) ||
	(c.frame[1] != 0x00) || (c.frame[2] != 0x5C)) {
	why = REASON("%u send(s) after ACK_TIM, the last %zu octets (%02x"
		     " %02x %02x): not the ACK of #0x5c", c.tx - tx0,
		     c.framelen, c.frame[0], c.frame[1], c.frame[2]);
	goto done;
    }
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if (!(status & DW1000_FLG_SYS_STATUS_TXFRS) || (sys_state_pmsc(dw) != 1))
	why = REASON("status 0x%08" PRIx32 ", PMSC %u after the ACK: not"
		     " TXFRS and idle", status, sys_state_pmsc(dw));

done:
    dw1000_txrx_off(dw);
    (void)sim_wait_line(f);
    autoack_off(dw);
    ff_end(dw, f);
    return why;
}

static const char *
step_autoack_sends_ack(dw1000_t *dw, struct fx *f)
{
    return frozen(autoack_sends_ack_frozen, dw, f);
}

/* The driver's AUTOACK path in the completion's pass
 * (_dw1000_event_tx_done(), UM 5.4): a response-expected send, its
 * completion not yet processed, a response requesting an ACK lands on
 * WAIT4RESP's receiver, AAT beside RXFCG and TXFRS in one word, the ACK
 * still ACK_TIM away. The pass reports the response and takes the chip
 * down with TRXOFF and the receiver reset: the ACK never leaves, and the
 * receiver UM 5.4 would re-enable after it never comes on.
 */
static const char *
autoack_completion_pass_frozen(dw1000_t *dw, struct fx *f)
{
    uint8_t     resp[FF_FRAME_MAX];
    size_t      len = ff_frame(resp, 1, true, FF_PAN, FF_SHORT, 0x6D);
    const char *why = NULL;
    uint32_t    status;
    unsigned    tx0;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    ff_begin(dw, f, false);
    autoack_on(dw);

    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    settle(f);
    tx0 = fx_counts(f).tx;
    fx_deliver(f, 0, resp, len, false);
    settle(f);
    status = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    if ((status & (DW1000_FLG_SYS_STATUS_TXFRS | DW1000_FLG_SYS_STATUS_RXFCG |
		   DW1000_FLG_SYS_STATUS_AAT)) !=
	(DW1000_FLG_SYS_STATUS_TXFRS | DW1000_FLG_SYS_STATUS_RXFCG |
	 DW1000_FLG_SYS_STATUS_AAT)) {
	why = REASON("status 0x%08" PRIx32 " before the pass: not TXFRS,"
		     " RXFCG and AAT, the case under test never arose",
		     status);
	goto done;
    }

    (void)sim_wait_line(f);
    dw1000_process_events(dw);
    advance(f, DW1000_USEC_TO_CLOCK(2 * ACK_TIM_SYMBOLS));
    (void)sim_wait_line(f);

    if (!evt.tx_done || !evt.rx_ok) {
	why = REASON("tx_done %d, rx_ok %d: the pass did not report the"
		     " completion and the response", evt.tx_done, evt.rx_ok);
	goto done;
    }
    if (fx_counts(f).tx != tx0)
	why = REASON("%u send(s) after the pass: the ACK went out, the"
		     " pass's TRXOFF did not stop it", fx_counts(f).tx - tx0);
    else if ((sys_state_pmsc(dw) != 1) || (dw->state != DW1000_STATE_IDLE))
	why = REASON("PMSC %u, state %u after the pass: not idle",
		     sys_state_pmsc(dw), (unsigned)dw->state);

done:
    dw1000_txrx_off(dw);
    (void)sim_wait_line(f);
    autoack_off(dw);
    ff_end(dw, f);
    return why;
}

static const char *
step_autoack_completion_pass(dw1000_t *dw, struct fx *f)
{
    return frozen(autoack_completion_pass_frozen, dw, f);
}

/* A response-expected send with W4R_TIM set
 * (dw1000_tx_set_rx_activation_delay()): the receiver comes on W4R_TIM
 * units of 65536 ticks after the send completes (UM 7.2.28). A frame
 * halfway is not heard; one after the delay is.
 */
static const char *
w4r_tim_delays_receiver_frozen(dw1000_t *dw, struct fx *f)
{
    const uint32_t    w4r   = 100;
    const uint64_t    delay = (uint64_t)w4r * 65536;
    uint8_t           frame[FX_BURST_FRAME_LEN];
    struct fx_policy *p;
    const char       *why = NULL;

    fx_burst_frame(frame, 0x71);
    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    p = fx_lock(f);
    p->deliver       = false;
    p->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_txrx_off(dw);
    dw1000_tx_set_rx_activation_delay(dw, w4r);
    evt_reset();

    if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED) != 0) {
	why = "the response-expected send was refused";
	goto done;
    }
    if (!sim_wait_for(dw, f, &evt.tx_done)) {
	why = "no completion for the send";
	goto done;
    }

    advance(f, delay / 2);
    fx_deliver(f, 0, frame, sizeof(frame), false);
    (void)sim_wait_irq(dw, f);
    if (evt.rx_ok) {
	why = "a frame W4R_TIM/2 after the completion was heard: the"
	      " receiver came on before W4R_TIM";
	goto done;
    }

    advance(f, delay - delay / 2 + DW1000_USEC_TO_CLOCK(1));
    fx_deliver(f, 0, frame, sizeof(frame), false);
    if (!sim_wait_for(dw, f, &evt.rx_ok))
	why = "a frame after W4R_TIM was not heard";

done:
    dw1000_tx_set_rx_activation_delay(dw, 0);
    dw1000_txrx_off(dw);
    (void)sim_wait_line(f);
    evt_reset();
    return why;
}

static const char *
step_w4r_tim_delays_receiver(dw1000_t *dw, struct fx *f)
{
    return frozen(w4r_tim_delays_receiver_frozen, dw, f);
}

/* Single buffered: a receiver enable clears the frame's flags. RXDFR,
 * RXFCG, RXFCE and LDEDONE are each "automatically cleared by the RX
 * enable" (UM 7.2.17, pp. 82-83). A frame lands and stands unreported,
 * the chip idle (RXAUTR clear); an RXENAB written raw over it leaves
 * none of the four standing. Once for a good frame, once for one that
 * fails its FCS. Double buffered the enable drops the bits of the
 * buffer it is into, which dblbuff.c covers.
 */
static const char *
enable_clears_frame_flags_frozen(dw1000_t *dw, struct fx *f)
{
    const uint32_t swing = DW1000_FLG_SYS_STATUS_RXDFR |
			   DW1000_FLG_SYS_STATUS_RXFCG |
			   DW1000_FLG_SYS_STATUS_RXFCE |
			   DW1000_FLG_SYS_STATUS_LDEDONE;
    const uint16_t fcs   = crc16_ccitt(payload, PAYLOAD_LEN);
    uint8_t        frame[FRAME_LEN];
    const char    *why = NULL;
    uint32_t       status;

    if (TIMING_DBLBUFF)
	return NULL;                 /* single buffered only */

    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    for (int bad = 0; bad <= 1; bad++) {
	const uint32_t want = bad
	    ? DW1000_FLG_SYS_STATUS_RXFCE
	    : (DW1000_FLG_SYS_STATUS_RXFCG | DW1000_FLG_SYS_STATUS_LDEDONE);

	memcpy(frame, payload, PAYLOAD_LEN);
	frame[PAYLOAD_LEN]     = (uint8_t)(fcs & 0xFF);
	frame[PAYLOAD_LEN + 1] = (uint8_t)((fcs >> 8) ^ (bad ? 0xFF : 0));

	dw1000_txrx_off(dw);
	(void)sim_wait_line(f);
	evt_reset();
	if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	    why = "dw1000_rx_start did not start the reception";
	    goto done;
	}
	fx_deliver(f, 0, frame, sizeof(frame), false);
	status = sim_wait_status(dw, f);
	if ((status & (want | DW1000_FLG_SYS_STATUS_RXDFR)) !=
	    (want | DW1000_FLG_SYS_STATUS_RXDFR)) {
	    why = REASON("SYS_STATUS 0x%08" PRIx32 " once the %s frame"
			 " landed: its flags are not standing", status,
			 bad ? "bad" : "good");
	    goto done;
	}

	_dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
			    DW1000_FLG_SYS_CTRL_RXENAB);
	status = sim_wait_status(dw, f);
	if (status & swing) {
	    why = REASON("SYS_STATUS 0x%08" PRIx32 " after an RXENAB over"
			 " the %s frame: the enable left 0x%08" PRIx32
			 " of RXDFR RXFCG RXFCE LDEDONE standing", status,
			 bad ? "bad" : "good", status & swing);
	    goto done;
	}
    }

done:
    dw1000_txrx_off(dw);
    (void)sim_wait_line(f);
    evt_reset();
    return why;
}

static const char *
step_enable_clears_frame_flags(dw1000_t *dw, struct fx *f)
{
    return frozen(enable_clears_frame_flags_frozen, dw, f);
}

/* dw1000_rx_start() over a receiver the state has up. The start reads
 * SYS_STATUS before it decides; a frame, an error or a timeout landing
 * between that read and an RXENAB written after it is cleared by the
 * enable (UM 7.2.17: RXDFR, RXFCG, RXFCE "automatically cleared by the
 * RX enable", the error bits "by the next receiver enable"), so it is
 * never reported and an error's UM 4.1.6 reset is skipped. Each case
 * lands frame A right after the start's first SYS_STATUS read
 * (land_at_read) and asserts it is reported:
 *
 *   OVER_UP_PLAIN    nothing lands: no turn-on is written, the
 *                    receiver listening since the first start
 *   OVER_UP_FRAME    a good frame lands: rx_ok for it
 *   OVER_UP_ERROR    a frame failing its FCS lands: rx_error with RXFCE
 *   OVER_UP_DELAYED  a delayed start, a good frame landing: rx_ok for
 *                    it, then the receiver waits for its DX_TIME
 *
 * Then frame B, delivered once the passes have run, is reported when the
 * receiver is up: double buffered, the frame's pass has enabled it
 * again; single buffered, A has stopped it, as any frame does.
 */
enum over_up_kind {
    OVER_UP_PLAIN, OVER_UP_FRAME, OVER_UP_ERROR, OVER_UP_DELAYED
};

/* What the rx_ok callback of these steps saw: how many frames, and the
 * first octet of each of the first two. */
static struct {
    unsigned n_ok;
    uint8_t  tag[2];
} over_up;

static void
cb_rx_ok_over_up(dw1000_t *dw, uint32_t status, size_t length, bool rng)
{
    uint8_t b = 0;

    (void)status; (void)length; (void)rng;
    dw1000_rx_read_frame_data(dw, &b, 1, 0);
    if (over_up.n_ok < 2)
	over_up.tag[over_up.n_ok] = b;
    over_up.n_ok++;
    evt.rx_ok = true;
}

/* The payload as a frame, its first octet xored with @p tag, with its
 * FCS, which @p bad spoils. */
static void
over_up_frame(uint8_t *frame, uint8_t tag, bool bad)
{
    uint16_t fcs;

    memcpy(frame, payload, PAYLOAD_LEN);
    frame[0] ^= tag;
    fcs = crc16_ccitt(frame, PAYLOAD_LEN);
    frame[PAYLOAD_LEN]     = (uint8_t)(fcs & 0xFF);
    frame[PAYLOAD_LEN + 1] = (uint8_t)((fcs >> 8) ^ (bad ? 0xFF : 0));
}

/* Every edge due now, processed. */
static void
over_up_drain(dw1000_t *dw, struct fx *f)
{
    while (sim_wait_irq(dw, f))
	;
}

static const char *
rx_start_over_up(dw1000_t *dw, struct fx *f, enum over_up_kind kind)
{
    const uint64_t   mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    const uint8_t    tag_a = 0x00, tag_b = 0x5A;
    struct emu_core *core = &fx_emulation(f)->core;
    uint8_t          a[FRAME_LEN], b[FRAME_LEN];
    const char      *why = NULL;
    uint64_t         on_at;
    int              rc;

    over_up_frame(a, tag_a, kind == OVER_UP_ERROR);
    over_up_frame(b, tag_b, false);
    sim_cfgp->rx_keep_on = 0;
    rearm = false;
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    sim_cfgp->cb.rx_ok = cb_rx_ok_over_up;
    memset(&over_up, 0, sizeof(over_up));
    dw1000_txrx_off(dw);
    (void)sim_wait_line(f);
    evt_reset();

    if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	why = "the first dw1000_rx_start did not start the reception";
	goto done;
    }
    advance(f, MSEC(1));
    on_at = core->rx_on_at;
    if (kind == OVER_UP_DELAYED)
	dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) + MSEC(2)) &
			     mask);

    land_at_read.f         = f;
    land_at_read.frame     = a;
    land_at_read.len       = sizeof(a);
    land_at_read.landed    = false;
    land_at_read.in_rx     = false;
    land_at_read.countdown = (kind == OVER_UP_PLAIN) ? 0 : 1;
    dw1000_emulation_read_hook(fx_emulation(f), land_at_read_hook, NULL);
    rc = dw1000_rx_start(dw, (kind == OVER_UP_DELAYED)
			 ? DW1000_RX_DELAYED_START : DW1000_RX_IMMEDIATE);
    dw1000_emulation_read_hook(fx_emulation(f), NULL, NULL);
    land_at_read.countdown = 0;

    if (rc != 0) {
	why = REASON("dw1000_rx_start over the listening receiver answered"
		     " %d, not 0", rc);
	goto done;
    }
    if (kind == OVER_UP_PLAIN) {
	if (core->rx_on_at != on_at) {
	    why = "dw1000_rx_start over a listening receiver turned it on"
		  " again: an enable written over it";
	    goto done;
	}
	if (!receiver_is_up(dw) || (dw->state != DW1000_STATE_RX)) {
	    why = REASON("state %u, PMSC %u after dw1000_rx_start over a"
			 " listening receiver: not RX and listening",
			 (unsigned)dw->state, sys_state_pmsc(dw));
	    goto done;
	}
    } else if (!land_at_read.landed || !land_at_read.in_rx) {
	why = REASON("frame A landed %d, receiver on %d at the start's"
		     " status read: the case under test never arose",
		     (int)land_at_read.landed, (int)land_at_read.in_rx);
	goto done;
    }

    over_up_drain(dw, f);
    if (kind == OVER_UP_ERROR) {
	if (!evt.rx_error ||
	    !(evt.rx_error_status & DW1000_FLG_SYS_STATUS_RXFCE)) {
	    why = REASON("rx_error %s (status 0x%08" PRIx32 ") for a frame"
			 " failing its FCS at the start's status read: the"
			 " error was cleared by an enable, unreported",
			 evt.rx_error ? "called" : "not called",
			 evt.rx_error_status);
	    goto done;
	}
    } else if (kind != OVER_UP_PLAIN) {
	if ((over_up.n_ok != 1) || (over_up.tag[0] != payload[0])) {
	    why = REASON("%u frame(s) reported, the first 0x%02x, for frame"
			 " A (0x%02x) landed at the start's status read: A"
			 " was cleared by an enable, unreported",
			 over_up.n_ok, over_up.tag[0], payload[0]);
	    goto done;
	}
    }

    /* Frame B: heard when the receiver is up after A's pass. */
    if (kind == OVER_UP_DELAYED)
	advance(f, MSEC(3));
    if (receiver_is_up(dw)) {
	const unsigned before = over_up.n_ok;

	fx_deliver(f, 0, b, sizeof(b), false);
	over_up_drain(dw, f);
	if ((over_up.n_ok != before + 1) ||
	    (over_up.tag[before < 2 ? before : 1] !=
	     (uint8_t)(payload[0] ^ tag_b)))
	    why = REASON("frame B, delivered with the receiver up (PMSC"
			 " %u), was not reported", sys_state_pmsc(dw));
    } else if (TIMING_DBLBUFF && (kind != OVER_UP_ERROR)) {
	why = REASON("double buffered, the receiver is down (PMSC %u,"
		     " state %u) after the frame's pass", sys_state_pmsc(dw),
		     (unsigned)dw->state);
    }

done:
    sim_cfgp->cb.rx_ok = cb_rx_ok;
    dw1000_emulation_read_hook(fx_emulation(f), NULL, NULL);
    land_at_read.countdown = 0;
    dw1000_txrx_off(dw);
    (void)sim_wait_line(f);
    evt_reset();
    return why;
}

static const char *
rx_start_over_up_frozen(dw1000_t *dw, struct fx *f)
{
    static const struct {
	enum over_up_kind kind;
	const char       *name;
    } kinds[] = {
	{ OVER_UP_PLAIN,   "nothing landing"            },
	{ OVER_UP_FRAME,   "a frame at the status read" },
	{ OVER_UP_ERROR,   "an error at the status read" },
	{ OVER_UP_DELAYED, "a delayed start, a frame at the status read" },
    };

    static char first[sizeof(reason)];
    bool        failed = false;

    /* Every case runs, each failure printed, the first one returned. */
    for (size_t i = 0; i < sizeof(kinds) / sizeof(kinds[0]); i++) {
	const char *why = rx_start_over_up(dw, f, kinds[i].kind);
	char        line[sizeof(reason)];

	if (why == NULL)
	    continue;
	snprintf(line, sizeof(line), "%s: %s", kinds[i].name, why);
	printf("    %s\n", line);
	if (!failed)
	    memcpy(first, line, sizeof(first));
	failed = true;
    }
    return failed ? first : NULL;
}

static const char *
step_rx_start_over_up(dw1000_t *dw, struct fx *f)
{
    return frozen(rx_start_over_up_frozen, dw, f);
}

/* dw1000_rx_start() from inside rx_error, a frame or an error landing
 * right after the start's first SYS_STATUS read (land_at_read), as a
 * host that re-arms from rx_error does:
 *
 *   IN_ERROR_LATE   the rx_error HPDWARN alone the end of a pass raises
 *                   for a delayed start recorded over a send and found
 *                   late, the receiver already listening at once
 *   IN_ERROR_ERROR  the rx_error of a frame failing its FCS, rx_keep_on
 *                   set: the pass has put the receiver back (double
 *                   buffered, onto the other buffer) before the
 *                   callback
 *
 * What lands is reported, rx_ok for a good frame, rx_error with RXFCE
 * for a bad one, and the receiver ends where the state says.
 */
enum in_error_kind { IN_ERROR_LATE, IN_ERROR_ERROR };

static struct {
    bool     arm;               /* the next rx_error starts, armed      */
    uint32_t arm_on;            /* ... when its word carries these bits */
    int      rc;                /* what that start answered             */
    uint32_t after;             /* the words rx_error got after it      */
} in_error;

static void
cb_rx_error_in_error(dw1000_t *dw, uint32_t status)
{
    evt.rx_error = true;
    evt.rx_error_status = status;
    if (!in_error.arm) {
	in_error.after |= status;
	return;
    }
    if ((status & in_error.arm_on) != in_error.arm_on)
	return;
    in_error.arm           = false;
    land_at_read.countdown = 1;
    dw1000_emulation_read_hook(fx_emulation(land_at_read.f),
			       land_at_read_hook, NULL);
    in_error.rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    dw1000_emulation_read_hook(fx_emulation(land_at_read.f), NULL, NULL);
    land_at_read.countdown = 0;
}

static const char *
start_in_error_run(dw1000_t *dw, struct fx *f, enum in_error_kind kind,
		   bool bad)
{
    const uint64_t mask = (1ull << DW1000_TIME_CLOCK_BITS) - 1;
    uint8_t        a[FRAME_LEN], e[FRAME_LEN];
    const char    *why = NULL;

    over_up_frame(a, 0x00, bad);
    over_up_frame(e, 0x33, true);
    rearm = false;
    sim_cfgp->rx_keep_on = (kind == IN_ERROR_ERROR);
    fx_lock(f)->deliver = false;
    fx_unlock(f);
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    sim_cfgp->cb.rx_ok    = cb_rx_ok_over_up;
    sim_cfgp->cb.rx_error = cb_rx_error_in_error;
    memset(&over_up, 0, sizeof(over_up));
    memset(&in_error, 0, sizeof(in_error));
    land_at_read.f      = f;
    land_at_read.frame  = a;
    land_at_read.len    = sizeof(a);
    land_at_read.landed = false;
    land_at_read.in_rx  = false;
    dw1000_txrx_off(dw);
    (void)sim_wait_line(f);
    evt_reset();

    if (kind == IN_ERROR_LATE) {
	fx_lock(f)->tx_done_delay = MSEC(100);
	fx_unlock(f);
	if (dw1000_tx_send(dw, (uint8_t *)payload, PAYLOAD_LEN,
			   DW1000_TX_IMMEDIATE) != 0) {
	    why = "the send was refused";
	    goto done;
	}
	dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) + MSEC(10)) &
			     mask);
	if (dw1000_rx_start(dw, DW1000_RX_DELAYED_START) != 0) {
	    why = "the delayed start over the send was not recorded";
	    goto done;
	}
	in_error.arm    = true;
	in_error.arm_on = DW1000_FLG_SYS_STATUS_HPDWARN;
	advance(f, MSEC(100));
	if (!sim_wait_for(dw, f, &evt.tx_done)) {
	    why = "no completion for the send";
	    goto done;
	}
    } else {
	if (dw1000_rx_start(dw, DW1000_RX_IMMEDIATE) != 0) {
	    why = "dw1000_rx_start did not start the reception";
	    goto done;
	}
	advance(f, MSEC(1));
	in_error.arm    = true;
	in_error.arm_on = DW1000_FLG_SYS_STATUS_RXFCE;
	fx_deliver(f, 0, e, sizeof(e), false);
	(void)sim_wait_irq(dw, f);
    }

    if (in_error.arm) {
	why = REASON("no rx_error carrying 0x%08" PRIx32 " (last 0x%08"
		     PRIx32 "): the case under test never arose",
		     in_error.arm_on, evt.rx_error_status);
	goto done;
    }
    if (in_error.rc != 0) {
	why = REASON("dw1000_rx_start from rx_error answered %d",
		     in_error.rc);
	goto done;
    }
    if (!land_at_read.landed || !land_at_read.in_rx) {
	why = REASON("the frame landed %d, receiver on %d at the start's"
		     " status read: the case under test never arose",
		     (int)land_at_read.landed, (int)land_at_read.in_rx);
	goto done;
    }

    over_up_drain(dw, f);
    if (bad) {
	if (!(in_error.after & DW1000_FLG_SYS_STATUS_RXFCE))
	    why = REASON("no rx_error with RXFCE (0x%08" PRIx32 ") for the"
			 " bad frame landed at the start's status read:"
			 " cleared by an enable, unreported",
			 in_error.after);
    } else if ((over_up.n_ok != 1) || (over_up.tag[0] != payload[0])) {
	why = REASON("%u frame(s) reported, the first 0x%02x, for the"
		     " frame landed at the start's status read: cleared"
		     " by an enable, unreported", over_up.n_ok,
		     over_up.tag[0]);
    }
    if (why == NULL)
	why = state_follows_chip(dw, "after the frame's pass");

done:
    sim_cfgp->rx_keep_on  = 0;
    sim_cfgp->cb.rx_ok    = cb_rx_ok;
    sim_cfgp->cb.rx_error = cb_rx_error;
    fx_lock(f)->tx_done_delay = 0;
    fx_unlock(f);
    dw1000_emulation_read_hook(fx_emulation(f), NULL, NULL);
    land_at_read.countdown = 0;
    dw1000_txrx_off(dw);
    (void)sim_wait_line(f);
    evt_reset();
    return why;
}

static const char *
start_in_error_frozen(dw1000_t *dw, struct fx *f, enum in_error_kind kind)
{
    static char first[sizeof(reason)];
    bool        failed = false;

    for (int bad = 0; bad <= 1; bad++) {
	const char *why = start_in_error_run(dw, f, kind, bad);
	char        line[sizeof(reason)];

	if (why == NULL)
	    continue;
	snprintf(line, sizeof(line), "%s frame: %s", bad ? "bad" : "good",
		 why);
	printf("    %s\n", line);
	if (!failed)
	    memcpy(first, line, sizeof(first));
	failed = true;
    }
    return failed ? first : NULL;
}

static const char *
start_in_late_error_frozen(dw1000_t *dw, struct fx *f)
{
    return start_in_error_frozen(dw, f, IN_ERROR_LATE);
}

static const char *
start_in_rx_error_frozen(dw1000_t *dw, struct fx *f)
{
    return start_in_error_frozen(dw, f, IN_ERROR_ERROR);
}

static const char *
step_rx_start_in_late_error(dw1000_t *dw, struct fx *f)
{
    return frozen(start_in_late_error_frozen, dw, f);
}

static const char *
step_rx_start_in_rx_error(dw1000_t *dw, struct fx *f)
{
    return frozen(start_in_rx_error_frozen, dw, f);
}

int
main(void)
{
    char             dir[sizeof(((struct sockaddr_un *)0)->sun_path)];
    char            *slash;
    struct fx       *f, *sf;
    struct fx_wire  *wire;
    rsvc_t          *rsvc;
    uint32_t         seed;
    size_t           seedlen = sizeof(seed);
    struct stat      st;
    dw1000_t         dw, wdw, sdw;

    static struct dw1000_ioline ioline_irq   = { .line = DW1000_IOLINE_IRQ   };
    static struct dw1000_ioline ioline_reset = { .line = DW1000_IOLINE_RESET };
    static dw1000_spi_driver_t spi;
    static struct dw1000_ioline wire_irq     = { .line = DW1000_IOLINE_IRQ   };
    static struct dw1000_ioline wire_reset   = { .line = DW1000_IOLINE_RESET };
    static dw1000_spi_driver_t wire_spi;
    static struct dw1000_ioline sim_irq      = { .line = DW1000_IOLINE_IRQ   };
    static struct dw1000_ioline sim_reset    = { .line = DW1000_IOLINE_RESET };
    static dw1000_spi_driver_t sim_spi;

    static dw1000_config_t config = {
	.spi              = &spi,
	.irq              = &ioline_irq,
	.reset            = &ioline_reset,
	.wakeup           = NULL,
	.leds             = 0,
	.lde_loading      = 1,
	.dblbuff          = TIMING_DBLBUFF,
	.rxauto           = 0,
	.tx_antenna_delay = 16436,
	.rx_antenna_delay = 16436,
	.cb.tx_done       = cb_tx_done,
	.cb.rx_ok         = cb_rx_ok,
	.cb.rx_error      = cb_rx_error,
	.cb.rx_timeout    = cb_rx_timeout,
	.cb.tx_dropped    = cb_tx_dropped,
    };
    static dw1000_config_t wire_config;
    static dw1000_config_t sim_config;

    setvbuf(stdout, NULL, _IOLBF, 0);
    evt_init();
    signal(SIGALRM, on_alarm);
    alarm(60);

    /* The air: nothing is delivered unless a step says so. */
    f    = fx_create_live(line_cb, NULL);
    emup = fx_emulation(f);
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    /* The air in a sim, the same: its line callback reads the sim's
     * clock through sim_fx (line_cb()). */
    sf     = fx_create_sim(0x0000010000000ull, line_cb, &sim_fx);
    sim_fx = sf;
    fx_lock(sf)->deliver = false;
    fx_unlock(sf);

    /* The wire, before rsvc_open(), which sends RSVC_OPEN and waits for
     * the reply.
     */
    if ((wire = fx_wire_start("timing")) == NULL) {
	fprintf(stderr, "timing: cannot start the wire: %s\n",
		strerror(errno));
	return 1;
    }
    fx_wire_lock(wire)->deliver = false;
    fx_wire_unlock(wire);
    snprintf(dir, sizeof(dir), "%s", fx_wire_path(wire));
    if ((slash = strrchr(dir, '/')) != NULL)
	*slash = '\0';
    if ((rsvc = rsvc_open((char *)fx_wire_path(wire), (char *)"timing",
			  NULL)) == NULL) {
	fprintf(stderr, "timing: rsvc_open failed\n");
	return 1;
    }
    g_rsvc    = rsvc;
    wire_emup = dw1000_emulation_create(rsvc, line_cb, NULL);
    if (rsvc_o(rsvc, RSVC_SEED_GET, &seed, &seedlen) < 0) {
	fprintf(stderr, "timing: RSVC_SEED_GET failed\n");
	return 1;
    }

    wire_config       = config;
    wire_config.spi   = &wire_spi;
    wire_config.irq   = &wire_irq;
    wire_config.reset = &wire_reset;
    sim_cfgp          = &sim_config;
    sim_config        = config;
    sim_config.spi    = &sim_spi;
    sim_config.irq    = &sim_irq;
    sim_config.reset  = &sim_reset;

    if (!node_start(&dw, &config, emup, "air") ||
	!node_start(&sdw, &sim_config, fx_emulation(sf), "sim") ||
	!node_start(&wdw, &wire_config, wire_emup, "wire"))
	return 1;

    /* A frame for the wire to replay (step_late_frame_round_trip). */
    evt_reset();
    if (dw1000_tx_send(&wdw, (uint8_t *)payload, PAYLOAD_LEN,
		       DW1000_TX_IMMEDIATE) != 0 ||
	!wait_irq(&wdw, IRQ_TIMEOUT_MS) || !evt.tx_done) {
	fprintf(stderr, "timing: the wire node's first send did not complete\n");
	return 1;
    }

    step("sys_time runs",        step_sys_time(&sdw, sf));
    step("tx delayed",           step_tx_delayed(&sdw, sf));
    step("tx antenna delay kept with the send", step_tx_antd_kept(&sdw, sf));
    step("tx delayed, late",     step_tx_delayed_late(&sdw, sf));
    step("tx delayed after late",step_tx_delayed_after_late(&sdw, sf));
    step("tx delayed, flags cleared at the instant",
	 step_tx_delayed_flags_at_instant(&sdw, sf));
    step("tx delayed, two phases",
	 step_tx_delayed_two_phases(&sdw, sf));
    step("tx delayed, TRXOFF between the phases",
	 step_tx_delayed_trxoff_between_phases(&sdw, sf));
    step("tx delayed, TXFRB interrupt",
	 step_tx_delayed_txfrb_interrupt(&sdw, sf));
    step("tx embed timestamp",   step_tx_embed_timestamp(&sdw, sf));
    step("tx lead statistics",   step_tx_lead_stats(&sdw, sf));
    step("tx lead measurement",  step_tx_lead_measure(&dw, f));
    step("tx lead measure, busy",step_tx_lead_measure_busy(&sdw, sf));
    step("tx lead measure, a SYS_TIME read the bus failed",
	 step_tx_lead_measure_failed_read(&sdw, sf));
    step("tx lead measure, a transfer the bus failed",
	 step_tx_lead_measure_spi_error(&sdw, sf));
#if DW1000_HOST_CLOCK
    step("tx lead measure, a whole period held up",
	 step_tx_lead_measure_whole_period(&sdw, sf));
#endif
    step("tx lead, fixed and its lines", step_tx_lead_fixed(&sdw, sf));
    step("tx frame airtime",     step_tx_frame_airtime(&sdw, sf));
    step("tx too-late counters", step_tx_late_counters(&sdw, sf));
    step("tx late, retry disabled", step_tx_late_no_retry(&dw, f));
#if DW1000_WITH_PROFILING
    step("tx latency line",      step_tx_latency_format());
#if DW1000_WITH_PROFILING_TXSTRT
    step("tx latency line to TXSTRT", step_tx_latency_to_txstrt_format());
#endif
    step("tx latency saturates", step_tx_latency_saturates(&sdw, sf));
#endif
    step("tx frame length wraps", step_tx_frame_length_wraps(&sdw, sf));
    step("tx frame too long",    step_tx_frame_too_long(&sdw, sf));
    step("macros at their edges", step_macro_edges());
    step("rx frame wait timeout",step_rx_frame_wait_timeout(&sdw, sf));
    step("rx preamble timeout",  step_rx_preamble_timeout(&sdw, sf));
    step("rx frame beats timeout", step_rx_frame_beats_timeout(&sdw, sf));
    step("a late frame is dropped by the round trip",
	 step_late_frame_round_trip(&wdw, wire));
    step("unanswered call",      step_unanswered_call(&wdw, wire));
    step("late reply is dropped", step_late_reply(&wdw, wire));
    step("a send leaves on the thread that queued it, not the reader's",
	 step_send_stays_on_its_thread(&wdw, wire));
    step("rx delayed",           step_rx_delayed(&sdw, sf));
    step("rx delayed, late",     step_rx_delayed_late(&sdw, sf));
    step("rx delayed, timeout counts from DX_TIME",
	 step_rx_delayed_timeout(&sdw, sf));
    step("wait4resp auto-rx",    step_wait4resp(&sdw, sf));
    step("tx while busy",        step_tx_while_busy(&sdw, sf));
    step("tx over a stale rx error", step_tx_over_stale_rx_error(&sdw, sf));
    step("rx start beside the completion", step_rx_start_beside_completion(&sdw, sf));
    step("owed reset before auto-rx", step_owed_reset_before_auto_rx(&sdw, sf));
    step("wait4resp survives a stale frame", step_wait4resp_survives_stale_frame(&sdw, sf));
    step("keep-on after a timeout", step_rx_keep_on_after_timeout(&sdw, sf));
    step("keep-on after an error", step_rx_keep_on_after_error(&sdw, sf));
    step("keep-on after a single buffered good frame",
	 step_rx_keep_on_after_good_frame(&sdw, sf));
    step("keep-on after a completion", step_rx_keep_on_after_completion(&sdw, sf));
    step("a send from a listening receiver: TRXOFF and TXSTRT consecutive",
	 step_send_off_at_start(&sdw, sf));
    step("the SFD hotfix of a configuration leaves no transmit flag",
	 step_sfd_hotfix_leaves_no_tx_flag(&sdw, sf));
    step("deferred receive start", step_rx_keep_on_deferred_receive_start(&sdw, sf));
    step("keep-on stops at txrx_off", step_rx_keep_on_stops_at_txrx_off(&sdw, sf));
    step("dropped send is found out", step_dropped_send_found_out(&sdw, sf));
    step("a real send is not called dropped", step_real_send_not_dropped(&sdw, sf));
    step("a second sighting in the same microsecond only suspects",
	 step_second_sighting_same_usec(&sdw, sf));
    step("a dropped start after a consumed completion",
	 step_dropped_start_after_a_consumed_completion(&sdw, sf));
    step("a dropped delayed send, sighted ten seconds on",
	 step_dropped_delayed_found_out_late(&sdw, sf));
    step("a dropped embedding send, sighted ten seconds on",
	 step_dropped_embed_found_out_late(&sdw, sf));
    step("a dropped delayed send, armed past its time",
	 step_dropped_delayed_armed_late(&sdw, sf));
    step("a too-late send whose preamble began, then a dropped start",
	 step_late_send_began_then_dropped(&sdw, sf));
#if DW1000_HOST_CLOCK
    step("a send dated past its DX_TIME is due at once",
	 step_arm_due_at_once(&sdw, sf));
#endif
    step("a temperature read reports that it read",
	 step_temp_read_reports(&sdw, sf));
    step("a temperature read with the receiver up is refused",
	 step_temp_read_refuses_rx(&sdw, sf));
    step("a SAR read the bus failed is refused",
	 step_temp_read_failed_sar(&sdw, sf));
    step("a temperature read with a failed transfer is refused",
	 step_temp_read_spi_error(&sdw, sf));
    step("tx power octets at the ends of the coarse field",
	 step_tx_power_octets(&sdw, sf));
#if DW1000_WITH_TEMP_COMPENSATION
    step("a pulse generator calibration restores TC_PGDELAY and TC_PG_CTRL",
	 step_pg_calibration_restores(&sdw, sf));
#endif
    step("a send needs no idle",  step_send_needs_no_idle(&sdw, sf));
    step("a standing completion is consumed", step_standing_completion_is_consumed(&sdw, sf));
    step("state follows a re-arm from rx_ok", step_state_follows_rearm(&sdw, sf));
    step("a frame beside the completion leaves the state up", step_state_beside_completion(&sdw, sf));
    step("an owed receiver reset leaves the chip idle after the response",
         step_owed_reset_after_response(&sdw, sf));
    step("a send from rx_ok beside a WAIT4RESP completion goes out",
         step_send_from_rx_ok_beside_w4r(&sdw, sf));
    step("rx_keep_on: a refused send leaves the receiver on",
         step_keep_on_after_refused_send(&sdw, sf));
    step("rx_keep_on: a send refused in rx_ok leaves the restart to the pass",
         step_keep_on_refused_in_rx_ok(&sdw, sf));
    step("rx_keep_on and RXAUTR: a send refused in rx_ok leaves the restart"
	 " to the pass", step_keep_on_refused_in_rx_ok_rxauto(&sdw, sf));
    step("rx_keep_on: a send refused over an unread frame keeps the frame",
         step_keep_on_refused_over_unread_frame(&sdw, sf));
    step("rx_keep_on: a send refused over a standing completion leaves the"
	 " receiver on", step_keep_on_refused_over_completion(&sdw, sf));
    step("a start recorded over a send is made when the next send is refused"
	 " over its completion",
	 step_recorded_start_refused_over_completion(&sdw, sf));
    step("rx_keep_on: a send refused after the host's own idle leaves the"
	 " receiver on", step_keep_on_refused_after_host_idle(&sdw, sf));
    step("rx_keep_on: a raw delayed start found too late leaves the receiver"
	 " on", step_keep_on_raw_start_too_late(&sdw, sf));
    step("a frame beside the completion leaves a single buffered WAIT4RESP up",
	 step_state_beside_completion_single(&sdw, sf));
    step("rx_keep_on: a send refused in rx_ok beside a completion waits"
	 " for the pass", step_keep_on_refused_beside_completion(&sdw, sf));
    step("the delayed-receive fallback keeps the state", step_delayed_rx_fallback_keeps_state(&sdw, sf));
    step("a refused delayed start is not wanted", step_refused_delayed_start_not_wanted(&sdw, sf));
    step("stop with no flags stops the policy", step_stop_no_flags_stops_policy(&sdw, sf));
    step("a raw start into a listening receiver is dropped and found out", step_raw_start_into_listening_dropped(&sdw, sf));
    {
	step("embedding over NO_AUTO_CRC is refused",
	     step_embed_no_auto_crc_refused(&sdw, sf));
    }
    {
	step("an embedded send with no byte order is refused, not asserted",
	     step_embed_no_byte_order_refused(&sdw, sf));
    }
    step("create/destroy cycles",step_lifecycle(&wdw, wire));
    step("medium vanishes",      step_medium_vanishes(&wdw, wire));
    {
	step("a reconfiguration while listening keeps listening",
	     step_reconfigure_while_listening(&sdw, sf));
    }
    {
	step("a start recorded over a send a reconfiguration cancels is made",
	     step_recorded_start_over_reconfigure(&sdw, sf));
    }
    {
	step("a completion overtaken by rx_start is counted",
	     step_completion_overtaken_by_rx_start(&sdw, sf));
    }
    {
	step("dw1000_txrx_off onto a released buffer leaves the line down",
	     step_off_onto_released_buffer(&sdw, sf));
    }
    {
	step("the response to a send after dw1000_txrx_off raises the line",
	     step_response_after_off(&sdw, sf));
    }
    {
	step("the response after a frame reported over the send raises the"
	     " line",
	     step_response_after_frame_over_send(&sdw, sf));
    }
    {
	step("the response after an error reported over the send raises"
	     " the line",
	     step_response_after_error_over_send(&sdw, sf));
    }
    {
	step("a refused response-expected send leaves the line down",
	     step_refused_w4r_send_line(&sdw, sf));
    }
    {
	step("a dropped response-expected send leaves the line down",
	     step_dropped_w4r_send_line(&sdw, sf));
    }
    {
	step("the response after a polled completion raises the line",
	     step_response_after_polled_completion(&sdw, sf));
    }
    {
	step("a polled delayed-send acknowledgement releases the TX clock",
	     step_polled_delayed_ack_releases_tx_clock(&sdw, sf));
    step("rx_keep_on: a polled acknowledgement puts the receiver back",
	 step_polled_ack_keeps_on(&sdw, sf));
    step("a polled response acknowledgement ends the expectation",
	 step_polled_response_ends_expectation(&sdw, sf));
    step("rx_keep_on: a polled frame acknowledgement puts the receiver back",
	 step_polled_frame_ack_keeps_on(&sdw, sf));
    }
    {
	step("a polled RX timeout acknowledgement resets the receiver",
	     step_polled_rx_timeout_ack_resets_receiver(&sdw, sf));
	step("rxauto: a polled RXPTO acknowledgement leaves the receiver up",
	     step_polled_rxpto_rxauto_keeps_receiver(&sdw, sf));
	step("rxauto: the pass over an RXPTO books the receiver as the chip",
	     step_pass_rxpto_rxauto_books_receiver(&sdw, sf));
    }
    {
	step("keep-on listens after a response beside its completion",
	     step_keep_on_response_beside_completion(&sdw, sf));
    }
    {
	step("a delayed send from rx_ok keeps its forced TX clock",
	     step_send_from_rx_ok_keeps_tx_clock(&sdw, sf));
    }
    {
	step("keep-on without tx_done is woken by the completion",
	     step_keep_on_without_tx_done_wakes(&sdw, sf));
	step("keep-on with tx_done and TXFRS masked is woken by the"
	     " completion",
	     step_keep_on_masked_tx_done_wakes(&sdw, sf));
    }
    {
	step("an owed receiver reset has a masked completion raise the line",
	     step_owed_reset_wakes_masked_completion(&sdw, sf));
	step("an owed receiver reset is applied at a polled completion",
	     step_owed_reset_at_polled_completion(&sdw, sf));
	step("an owed receiver reset is applied by a start over a completion",
	     step_owed_reset_at_rx_start_over_completion(&sdw, sf));
	step("a reset owed from a plain send wakes a response-expected send",
	     step_owed_reset_from_plain_send_wakes_w4r(&sdw, sf));
	step("an owed receiver reset spares a response landed in the pass",
	     step_owed_reset_spares_response_in_pass(&sdw, sf));
	step("a send after a start dropped into a listening receiver goes out",
	     step_dropped_into_listening_then_send(&sdw, sf));
    }
    {
	step("a delayed receive over a send keeps its deadline",
	     step_delayed_rx_over_send_keeps_deadline(&sdw, sf));
    }
    {
	step("a refused delayed start ends the keep-on policy",
	     step_refused_delayed_start_ends_keep_on(&sdw, sf));
    }

    {
	step("a reconfiguration over a pending send leaves no send behind",
	     step_reconfigure_over_pending_send(&sdw, sf));
    }
    {
	step("a start recorded over a send survives a response beside its"
	     " completion",
	     step_once_start_response_beside_completion(&sdw, sf));
    }
    {
	step("TXFRS unmasked for an owed restart is masked again",
	     step_wake_masked_after_completion(&sdw, sf));
	step("a host's TXFRS unmask around a pass that sends stands after"
	     " the completion",
	     step_wake_host_unmask_around_pass(&sdw, sf));
    }
    {
	step("tx_fctrl refuses a frame too long",
	     step_tx_fctrl_refuses_too_long(&sdw, sf));
    }
    {
	step("a delayed receive over a send that found its time passed is"
	     " reported",
	     step_delayed_rx_over_send_late_reported(&sdw, sf));
    }
    {
	step("an output-off TX_POWER word decodes to the sentinel",
	     step_tx_power_off_sentinel());
    }
    {
	step("a send running past TX_BUFFER is dropped",
	     step_raw_start_past_tx_buffer_dropped(&sdw, sf));
#if DW1000_WITH_PROPRIETARY_LONG_FRAME
	/* TFLEN holds at most 1023, DW1000_FRAME_MAXSIZE with long
	 * frames: no length can exceed it. */
	printf("skip: a send above DW1000_FRAME_MAXSIZE is dropped"
	       " (TFLEN cannot exceed it with long frames)\n");
#else
	step("a send above DW1000_FRAME_MAXSIZE is dropped",
	     step_raw_start_over_frame_maxsize_dropped(&sdw, sf));
#endif
	step("CALSTART clears when the measurement is done",
	     step_pg_calstart_self_clears(&sdw, sf));
	step("with LDE loading off a good frame reaches rx_ok",
	     step_lde_off_good_frame(&sdw, sf));
	step("with the LDE not loaded a lone RXDFR is an error, the"
	     " receiver reset and restarted",
	     step_lde_absent_is_an_error(&sdw, sf));
	step("a start over a lone RXDFR is made at once",
	     step_rx_start_over_lde_absent(&sdw, sf));
	step("a read crossing into the next register segment stays in bounds",
	     step_reg_read_crosses_segment(&sdw, sf));
	step("a late completion does not complete the next send",
	     step_late_completion_not_the_next_send(&sdw, sf));
	step("a start over an unread frame is up after the frame's pass",
	     step_rx_start_over_unread_frame(&sdw, sf));
	step("a start over an unread response is up after its pass",
	     step_rx_start_over_unread_response(&sdw, sf));
	step("single buffered, a start over a bad frame with MRXFCE masked"
	     " is made at once",
	     step_rx_start_over_masked_bad_frame(&sdw, sf));
	step("a stale frame's pass after a polled completion leaves the"
	     " state up",
	     step_polled_ack_then_stale_frame(&sdw, sf));
	step("a send after a start over an unread frame goes out",
	     step_send_after_rx_start_over_unread(&sdw, sf));
	step("a start dropped after a send abandoned on the air is found out",
	     step_dropped_after_abandoned(&sdw, sf));
	step("two frames in before a pass beside a completion are both"
	     " reported",
	     frozen(step_both_held_beside_completion, &sdw, sf));
	step("double buffered, both held after a start over an unread frame:"
	     " no receiver enabled before rx_ok",
	     frozen(step_both_held_after_start_no_rearm, &sdw, sf));
	step("double buffered, both held after the pass beside a completion:"
	     " no receiver enabled before rx_ok",
	     frozen(step_both_held_after_w4r_pass_no_rearm, &sdw, sf));
	step("a frame kept by dw1000_txrx_idle is still pending",
	     frozen(step_idle_keeps_frame_pending, &sdw, sf));
	step("an error kept by dw1000_txrx_idle is still pending",
	     frozen(step_idle_keeps_error_pending, &sdw, sf));
	step("an owed receiver reset finds the receiver down",
	     step_owed_reset_finds_receiver_down(&sdw, sf));
	step("a start recorded over a send survives a timeout and an error"
	     " beside its completion",
	     step_once_start_beside_timeout_and_error(&sdw, sf));
	step("a send refused from rx_ok with both buffers held leaves the"
	     " receiver to the pass",
	     step_keep_on_refused_with_both_held(&sdw, sf));
	step("a frame kept by a send refused as too late is still pending",
	     step_late_send_keeps_frame_pending(&sdw, sf));
	step("a polled host's start recorded over a send is spent by its"
	     " response",
	     step_polled_recorded_start_spent(&sdw, sf));
	step("a polled host's start recorded over a send survives a"
	     " response in before the acknowledgement",
	     step_polled_recorded_start_beside_response(&sdw, sf));
	step("an owed reset at a polled completion spares a response landed"
	     " after its status read",
	     step_owed_reset_spares_response_at_polled_completion(&sdw, sf));
	step("an owed reset in the completion's pass spares a response"
	     " landed after a status read",
	     step_owed_reset_spares_response_at_pass_read(&sdw, sf));
	step("an owed reset at a polled completion spares a response landed"
	     " after a status read",
	     step_owed_reset_spares_response_at_polled_read(&sdw, sf));
	step("a frame over its airtime raises its phases in order, and a"
	     " TRXOFF cuts it",
	     step_airtime_phases_and_cut(&sdw, sf));
	step("an owed reset at a polled completion cuts a response in"
	     " progress, which is not reported",
	     step_owed_reset_cuts_response_in_progress(&sdw, sf));
	step("a polled host reads frames in a row under rx_keep_on",
	     step_polled_frames_keep_on(&sdw, sf));
	step("a response after a polled completion, nothing up before the"
	     " send, leaves the chip idle",
	     step_w4r_taken_clean_response(&sdw, sf));
	step("a frame standing before a polled completion keeps RX_W4R",
	     step_w4r_taken_standing_frame(&sdw, sf));
	step("under AUTOACK a response after a polled completion keeps RX_W4R",
	     step_w4r_taken_autoack(&sdw, sf));
	step("a polled acknowledgement of a frame standing before a polled"
	     " completion keeps RX_W4R",
	     step_w4r_taken_polled_standing_frame(&sdw, sf));
	step("rx_keep_on: a polled acknowledgement after a frame standing"
	     " before the send puts the receiver back",
	     step_w4r_taken_polled_keep_on(&sdw, sf));
	step("a start recorded over the send is made at a polled"
	     " acknowledgement after a frame standing before it",
	     step_w4r_taken_polled_once(&sdw, sf));
	step("a polled host reads frames in a row under rxauto",
	     step_polled_frames_rxauto(&sdw, sf));
	step("a polled host reads frames in a row under rx_keep_on and rxauto",
	     step_polled_frames_keep_on_rxauto(&sdw, sf));
	step("double buffered, a polled host's response-expected exchanges in"
	     " a row each read their own response",
	     step_polled_w4r_in_a_row(&sdw, sf));
	step("double buffered under rxauto, a polled frame acknowledged over"
	     " a send leaves the response readable",
	     step_polled_ack_over_send_rxauto(&sdw, sf));
	step("rxauto: a polled PHY header error is reset and heard after",
	     step_polled_rxauto_phe(&sdw, sf));
	step("rxauto: a polled RXPTO is reset and heard after",
	     step_polled_rxauto_rxpto(&sdw, sf));
	step("rxauto: a polled RXRFTO leaves the receiver down",
	     step_polled_rxauto_rxrfto(&sdw, sf));
	step("rxauto: a polled response is booked",
	     step_polled_rxauto_w4r_response(&sdw, sf));
	step("rxauto: a polled PHY header error after a send is reset and"
	     " heard after",
	     step_polled_rxauto_w4r_phe(&sdw, sf));
	step("rxauto: a polled RXPTO after a send is reset and heard after",
	     step_polled_rxauto_w4r_rxpto(&sdw, sf));
	step("rxauto: a polled RXRFTO after a send leaves the receiver down",
	     step_polled_rxauto_w4r_rxrfto(&sdw, sf));
	step("rxauto: a polled PHY header error's reset finds the receiver"
	     " down",
	     step_polled_rxauto_phe_reset_down(&sdw, sf));
	step("rxauto: a polled RXPTO's reset finds the receiver down",
	     step_polled_rxauto_rxpto_reset_down(&sdw, sf));
	step("a polled overrun under rxauto is recovered at the acknowledgement",
	     step_polled_overrun_rxauto(&sdw, sf));
	step("a polled overrun from starts over unread frames is recovered",
	     step_polled_overrun_started_over_frames(&sdw, sf));
	step("a start over an unreported timeout is up after its pass",
	     step_rx_start_over_unreported_timeout(&sdw, sf));
	step("a raw start over a standing response-expected completion is"
	     " found dropped, the response reported",
	     step_raw_start_over_w4r_completion(&sdw, sf));
	step("a send after a drop found out by a pass goes out",
	     step_send_after_found_drop(&sdw, sf));
	step("a soft reset resets the driver's bookkeeping of the chip",
	     step_softreset_resets_bookkeeping(&sdw, sf));
	step("a full soft reset during a listen leaves the chip idle, its"
	     " registers at their reset values",
	     step_softreset_in_listen(&sdw, sf));
	step("a send refused for its size leaves the WAIT4RESP receiver up",
	     step_refused_send_keeps_w4r(&sdw, sf));
	step("a completion kept by dw1000_txrx_idle is consumed by the next"
	     " send", step_kept_completion_consumed(&sdw, sf));
	step("double buffered, a frame and an error in one word owe the"
	     " receiver reset to the frame held after rx_ok",
	     frozen(step_owed_rx_reset_frame_and_error, &sdw, sf));
	step("double buffered, a reset owed to a completion with both buffers"
	     " held waits for the second frame",
	     frozen(step_owed_rx_reset_both_held_at_completion, &sdw, sf));
	step("double buffered, a reset owed to a completion with nothing held"
	     " is written before the enable",
	     frozen(step_owed_rx_reset_nothing_held, &sdw, sf));
	step("frame filtering passes and rejects by type, PAN ID and"
	     " address", step_frame_filtering_rules(&sdw, sf));
	step("a frame filtered out reaches rx_error with AFFREJ, the"
	     " receiver taken down or put back",
	     step_frame_filtered_out_pass(&sdw, sf));
	step("an automatic ACK goes out ACK_TIM after a frame that asks for"
	     " one", step_autoack_sends_ack(&sdw, sf));
	step("AUTOACK: the completion pass beside a response with AAT turns"
	     " the chip off before its ACK",
	     step_autoack_completion_pass(&sdw, sf));
	step("W4R_TIM delays the WAIT4RESP receiver",
	     step_w4r_tim_delays_receiver(&sdw, sf));
	step("single buffered, a receiver enable clears the frame's flags",
	     step_enable_clears_frame_flags(&sdw, sf));
	step("a start over a listening receiver loses nothing landing at its"
	     " status read", step_rx_start_over_up(&sdw, sf));
	step("a start from the rx_error of a late delayed start loses nothing"
	     " landing at its status read",
	     step_rx_start_in_late_error(&sdw, sf));
	step("a start from rx_error, the receiver put back, loses nothing"
	     " landing at its status read",
	     step_rx_start_in_rx_error(&sdw, sf));
    }

    dw1000_txrx_off(&dw);
    dw1000_txrx_off(&wdw);
    dw1000_txrx_off(&sdw);
    evt_drain(emup);
    evt_drain(wire_emup);
    fx_quiet(sf);
    fx_destroy(f);
    emup = NULL;
    fx_destroy(sf);
    sim_fx = NULL;

    /* The steps, in the order dw1000/emulation.h insists on: stop the
     * model's thread, close the connection (which joins the reader),
     * free the model, and only then free the connection, which the
     * model's destroy still reads.
     */
    dw1000_emulation_stop(wire_emup);
    rsvc_close(rsvc);
    dw1000_emulation_destroy(wire_emup);
    wire_emup = NULL;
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
