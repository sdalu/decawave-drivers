/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The double receive buffer of UM 4.3: the swinging set of table 7, the
 * HSRBP and ICRBP pointers, the HRBPT command, and the overrun.
 *
 * This one works at the register level rather than through the driver's
 * callbacks. What is being checked is which of two register sets an
 * access lands in, and that is a question about the model, not about
 * the driver's event loop, so the steps read SYS_STATUS, RX_FINFO and
 * RX_BUFFER directly and say where each byte came from.
 *
 * It runs on the air in a sim (fx_create_sim(), fixture.h), whose echo
 * of a send is off: a frame reaches the node only in a burst. On one
 * RX_CONFIG the air sends as many frames as the step asked for
 * (fx_policy.burst), back to back, each carrying its own number in its
 * first payload byte and a good FCS, all of them landed before the
 * enable that asked returns. That is what an overrun needs and what a
 * single-frame medium cannot produce, and it only works because the
 * model now honours RXAUTR, without which the receiver would be idle
 * again before the second frame arrived.
 *
 * Model time moves only when a step runs the sim: a deadline armed by a
 * frame is not due until the step moves the clock to it, to the tick.
 * The two steps that hold the deadline thread of a live node between
 * finding a deadline due and running it (dw1000_emulation_timer_hold())
 * run on the wire instead (fx_wire_start()), in real time, on a node of
 * their own.
 *
 * The rules smoke.c states about any medium hold here too.
 */

#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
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
#include "invariant.h"


/*----------------------------------------------------------------------*/
/* The node                                                             */
/*----------------------------------------------------------------------*/

/* The line callback only signals: on the sim node inside fx_quiet(), on
 * the main thread; on the wire node on its IRQ thread. The steps read
 * registers rather than watch callbacks; the wire steps alone wait for
 * the signal, as the mark that their frame has landed
 * (wire_frame_landed()).
 */
static struct {
    pthread_mutex_t lock;
    pthread_cond_t  wake;
    bool            irq;
} evt = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .wake = PTHREAD_COND_INITIALIZER,
};

static void cb_nothing(dw1000_t *dw, uint32_t status)
{ (void)dw; (void)status; }

static void
line_cb(int line, void *args)
{
    (void)args;
    if (line != DW1000_IOLINE_IRQ)
	return;

    pthread_mutex_lock(&evt.lock);
    evt.irq = true;
    pthread_cond_signal(&evt.wake);
    pthread_mutex_unlock(&evt.lock);
}


/*----------------------------------------------------------------------*/
/* Steps                                                                */
/*----------------------------------------------------------------------*/

/* The two pointers, as a host reads them out of SYS_STATUS. */
static void
buffer_pointers(dw1000_t *dw, int *host, int *ic)
{
    uint32_t st = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS,
				     DW1000_OFF_NONE);
    *host = DW1000_GET_FLG(st, SYS_STATUS_HSRBP);
    *ic   = DW1000_GET_FLG(st, SYS_STATUS_ICRBP);
}

/* PMSC_STATE, SYS_STATE bits 16..20 (UM 7.2.35): 1 IDLE, 5 RX. */
static unsigned
pmsc_state(dw1000_t *dw)
{
    uint32_t v = _dw1000_reg_read32(dw, DW1000_REG_SYS_STATE,
				    DW1000_OFF_NONE);
    return (v >> 16) & 0x1f;
}

static uint32_t
sys_status(dw1000_t *dw)
{
    return _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
}

/* The HRBPT command, as UM 7.2.15 has the host issue it: the last byte
 * of SYS_CTRL and nothing else.
 */
static void
hrbpt(dw1000_t *dw)
{
    _dw1000_reg_write8(dw, DW1000_REG_SYS_CTRL, 3,
		       1 << (DW1000_SFT_SYS_CTRL_HRBPT - 24));
}

/* Clear the four swinging status bits in the set the host is on, the way
 * UM 4.3.3 has it done between frames.
 */
static void
clear_rx_status(dw1000_t *dw)
{
    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			DW1000_FLG_SYS_STATUS_RXDFR   |
			DW1000_FLG_SYS_STATUS_RXFCG   |
			DW1000_FLG_SYS_STATUS_RXFCE   |
			DW1000_FLG_SYS_STATUS_LDEDONE);
}

/* The first payload byte of the frame in the set the host is on: which
 * burst frame this buffer holds.
 */
static int
buffered_frame_id(dw1000_t *dw)
{
    uint8_t byte = 0;
    _dw1000_reg_read(dw, DW1000_REG_RX_BUFFER, 0, &byte, 1);
    return byte;
}

/* RX_FINFO's RXFLEN in the set the host is on (UM 7.2.18): the length
 * of the frame that buffer holds, while the frame is intact.
 */
static unsigned
buffered_finfo_len(dw1000_t *dw)
{
    uint32_t finfo = _dw1000_reg_read32(dw, DW1000_REG_RX_FINFO,
					DW1000_OFF_NONE);
    return DW1000_GET_VAL(finfo, RX_FINFO_RXFLEN);
}

/* What the rx_ok callback of step_hold_survives_txrx_off() records.
 *
 * Inactive for every other step: dw1000_initialise() only unmasks the
 * events it has a callback for, so the config must carry an rx_ok
 * whether or not a step wants one, and the steps that do not must not
 * have it touching the chip underneath them.
 */
static struct {
    bool   active;
    bool   called;
    int    id_before;           /* frame the callback was handed */
    int    id_after;            /* and what it held afterwards */
    int    host_in, ic_in;      /* the pointers, as the callback saw them */
#if DW1000_WITH_PROPRIETARY_LONG_FRAME
    bool   rx1_mode;            /* run the errata RX-1 sends instead */
    int    rx1_long_rc;         /* 129 bytes: past TX index 127 */
    uint32_t rx1_long_octets;   /* what that refused send put on the bus */
    int      rx1_longv_rc;      /* the same 129 bytes, two segments */
    int      rx1_huge_rc;       /* a frame no build can carry */
    uint32_t rx1_longv_octets;  /* what that refused sendv put on the bus */
    int    rx1_short_rc;        /* 128 bytes: the last safe length */
#endif
} rx_probe;

/* What step_error_beside_a_good_frame() records.
 *
 * Separate from rx_probe: that one is about a frame held across
 * dw1000_txrx_off(), this one about what the driver's pass does with a
 * frame that lands while rx_ok is running. Both ride the same rx_ok
 * callback, which the config has to carry for every step.
 */
static struct {
    bool     active;
    bool     pass2;             /* which pass is running now          */
    unsigned rx_ok;             /* rx_ok callbacks, over both passes  */
    unsigned rx_error;          /* rx_error callbacks, likewise       */
    unsigned rx_ok_2;           /* ... and how many in the second     */
    unsigned rx_error_2;
    int      id_ok;             /* frame the first rx_ok was handed   */
    int      id_ok_2;           /* ... and the one in the second pass */
    int      host_in, ic_in;    /* the pointers, entering rx_ok       */
    bool     third_taken;       /* the model completed the third frame */
    uint32_t st_cb_entry;       /* SYS_STATUS entering rx_ok          */
    uint32_t st_cb_third;       /* ... once the third frame was in    */
    uint32_t st_error;          /* the word rx_error was handed       */
    /* step_reset_waits_for_frame_held() only */
    bool     window;            /* that step is the one running        */
    unsigned pmsc_in_error;     /* PMSC_STATE as rx_error found it     */
    int      ic_third;          /* ICRBP once the third frame was in    */
    int      ic_err_in;         /* ICRBP entering rx_error             */
    bool     fourth_taken;      /* a fourth frame completed in rx_error */
    uint32_t st_error_fourth;   /* SYS_STATUS once it had              */
    unsigned later_ok;          /* rx_ok over the passes after the first */
    int      later_id[2];       /* ... and the frames they were handed */
} err_probe;

/* What step_stale_frame_told_apart() records: how many times each
 * callback ran over the two passes, and which frame rx_ok was handed.
 * Like the two probes above it rides the callbacks the config carries
 * for every step, and does nothing while its step is not running.
 */
static struct {
    bool     active;
    unsigned rx_ok;
    unsigned tx_done;
    int      id_ok;                     /* the frame the first rx_ok got */
    int      id_again;                  /* ... and what a second was handed */
} stale_probe;

/* What the LDE step records: how often each callback ran, what the word
 * rx_error was handed for the cut frame was, and what the first rx_ok
 * was handed. The receive timestamp is read there and nowhere else:
 * RX_TIME swings with the buffer pointer and the driver releases the
 * buffer as soon as the callback returns, so a step that read it
 * afterwards would be reading the other buffer.
 */
static struct {
    bool     active;
    unsigned rx_ok;
    unsigned rx_error;
    unsigned tx_done;
    uint32_t st_error;                  /* the word rx_error was handed  */
    uint32_t st_first;                  /* the word the first rx_ok got  */
    int      id_first;                  /* ... and the frame it held     */
    uint64_t rmarker_first;             /* ... and the RX_TIME it read   */
    uint32_t st_later;                  /* the same, for a later rx_ok   */
    int      id_later;
    uint64_t rmarker_later;
} lde_probe;

/* What step_carrier_integrator_is_the_frames() records: what the driver
 * reported for the frame in rx_ok, before and after a second frame landed
 * in the other buffer, and what the live register held by then.
 */
static struct {
    bool     active;
    int32_t  next;              /* the default plan's, from rx_ok      */
    unsigned rx_ok;
    int32_t  cint_entry;        /* reported, entering rx_ok              */
    int32_t  cint_after;        /* ... once the next frame was in        */
    int32_t  cint_live;         /* the register itself, by then          */
    double   drift;             /* dw1000_rx_get_carrier_drift(), likewise */
    bool     next_taken;        /* the model completed the next frame    */
    int32_t  cint_second;       /* reported for that frame, next pass    */
} car_probe;

/* What step_overrun_recovered_in_the_pass() records: every rx_ok and
 * rx_error of its pass, the length and stamp the first rx_ok read, and
 * the word rx_error was handed.
 */
static struct {
    bool     active;
    unsigned rx_ok;
    unsigned rx_error;
    size_t   len_ok;            /* the length the first rx_ok was handed */
    uint64_t rmarker_ok;        /* ... and the RX_TIME it read           */
    uint32_t st_error;          /* the word rx_error was handed          */
} ovr_probe;

/* What step_rx_diagnostics_are_the_frames() records, as car_probe does
 * for the integrator: what dw1000_rx_get_diagnostics() reported for the
 * frame in rx_ok, before and after a second frame landed in the other
 * buffer, the live DRX_RXPACC_NOSAT by then, and the next pass's.
 */
static struct {
    bool     active;
    struct dw1000_emulation_rx_diagnostics next; /* the plan, from rx_ok */
    unsigned rx_ok;
    dw1000_rxdiag_t entry;      /* reported, entering rx_ok              */
    dw1000_rxdiag_t after;      /* ... once the next frame was in        */
    uint16_t nosat_live;        /* the register itself, by then          */
    bool     next_taken;        /* the model completed the next frame    */
    dw1000_rxdiag_t second;     /* reported for that frame, next pass    */
} diag_probe;

/* step_nosat_lost_under_rxauto: what rx_ok is handed, read there, where
 * the swinging registers are still the frame's. */
static struct {
    bool     active;
    unsigned rx_ok;
    uint16_t nosat;
    double   signal, firstpath;
} nosat_probe;

/* What step_held_samples_*() records: what the getters reported in each
 * rx_ok of passes entered with both buffers held, [0] the older frame,
 * [1] the newer.
 */
static struct {
    bool     active;
    unsigned rx_ok;
    struct held_got {
	dw1000_rxdiag_t diag;
	dw1000_rxinfo_t info;
	int32_t         cint;
	double          drift;
	double          signal;
	double          firstpath;
    } got[2];
} held_probe;

/* The model itself, for the steps that reach past the registers to ask
 * it for what it would never produce on its own: a failed frame, a
 * carrier integrator, a frame's receive diagnostics. Set by main().
 */
static struct dw1000_emulation *g_emulation;

/* The medium, reachable from inside a callback: the third frame is asked
 * for there rather than by the step, which is the whole point. Set by
 * main().
 */
static struct fx *g_fx;

/* The wire node, the live node of the two steps that hold its deadline
 * thread, and its medium. Set by main().
 */
static struct dw1000_emulation *g_wire;

/* Bounds on waiting for an event on the wire node, in real time: a step
 * that hangs tells nobody anything, so each wait gives up after this
 * long and its caller turns that into a REASON naming what was waited
 * for. No step asserts on how long an event took, only on whether it
 * came.
 */
#define EVENT_TIMEOUT_MS        5000

/* How long the held-deadline hooks may take (dw1000/emulation.h). */
#define HOLD_WAIT_MS            2000

/* Until every frame the medium has been asked for so far has been handled
 * by the model, whether it landed or was dropped, and the model has done
 * everything that set off at this instant: a frame dropped with nothing
 * listening leaves no mark to wait for. The air hands each burst frame
 * to the model inside the receiver enable that asked for it, so a burst
 * still asked for, or one not all landed, was never served; fx_quiet()
 * delivers the interrupt edges the frames raised. False when the burst
 * was not all handed over. A deadline a frame arms (a receive plan's
 * lde_delay) is later than now, so not run here: the step moves the
 * clock to it (advance()).
 */
static bool
frames_landed(struct fx *f)
{
    const unsigned   asked = fx_lock(f)->burst;
    struct fx_counts c;

    fx_unlock(f);
    c = fx_counts(f);
    if (asked != 0 || c.landed != c.sent)
	return false;
    fx_quiet(f);
    return true;
}

/* The word actually read is handed back either way: when the bits do
 * not all stand it is the evidence. Whether the frame has landed is
 * frames_landed()'s to say, so one read is the answer.
 */
static bool
status_stands(dw1000_t *dw, uint32_t bits, uint32_t *got)
{
    *got = sys_status(dw);
    return (*got & bits) == bits;
}

/* Whether the IC has moved off the buffer it was on, which is how the
 * model says it has taken a frame and written it away: the frame asked
 * for from inside a callback, waited for until the model has it.
 */
static bool
frame_taken(dw1000_t *dw, int ic_before)
{
    int host, ic;

    if (!frames_landed(g_fx))
	return false;
    buffer_pointers(dw, &host, &ic);
    return ic != ic_before;
}

/* Moves the sim's clock on by @p ticks, to the tick, running everything
 * that makes due on the way: what a step then asserts is an exact tick
 * count, and nothing it reads can have been outrun by the model.
 */
static void
advance(struct fx *f, uint64_t ticks)
{
    struct dw1000_emulation_sim *sim = fx_sim(f);

    dw1000_emulation_sim_run_until(sim,
				   dw1000_emulation_sim_now(sim) + ticks);
}

/* Until the line callback of the wire node has signalled since
 * wire_irq_clear(): the edge its frame raised, the frame having landed.
 * False at EVENT_TIMEOUT_MS.
 */
static bool
wire_frame_landed(void)
{
    struct timespec deadline;
    bool            got;

    clock_gettime(CLOCK_REALTIME, &deadline);
    deadline.tv_sec += EVENT_TIMEOUT_MS / 1000;

    pthread_mutex_lock(&evt.lock);
    while (!evt.irq &&
	   pthread_cond_timedwait(&evt.wake, &evt.lock, &deadline) == 0)
	;
    got = evt.irq;
    pthread_mutex_unlock(&evt.lock);
    return got;
}

/* Every edge the wire node has raised so far delivered, then the signal
 * cleared: the next one wire_frame_landed() sees is the next action's.
 */
static bool
wire_irq_clear(void)
{
    if (!dw1000_emulation_irq_drain(g_wire, EVENT_TIMEOUT_MS))
	return false;
    pthread_mutex_lock(&evt.lock);
    evt.irq = false;
    pthread_mutex_unlock(&evt.lock);
    return true;
}

/* Ask the medium for a burst without going through dw1000_rx_start().
 *
 * deliver() is the way a step does it; this is the way a callback does
 * it. Inside rx_ok the driver is part way through a pass, has already
 * re-enabled the receiver and holds the buffer being read out, and
 * dw1000_rx_start() would apply the driver's own receive policy on top
 * of that. RXENAB written straight into SYS_CTRL is what hrbpt() above
 * does for HRBPT: the one register write the chip needs, and the model
 * asks the medium for frames on every receiver enable, which is what
 * makes the burst arrive.
 */
static void
deliver_from_callback(dw1000_t *dw, struct fx *f, unsigned n)
{
    fx_lock(f)->burst = n;
    fx_unlock(f);

    _dw1000_reg_write16(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
			DW1000_FLG_SYS_CTRL_RXENAB);
}

/* rx_ok, for step_error_beside_a_good_frame().
 *
 * The first call is the one that matters: the driver has re-enabled the
 * receiver and is holding the first frame's buffer for this read-out, so
 * a third frame asked for here lands in the other buffer while the
 * callback runs, which is step 3 of the finding's trigger.
 */
static void
err_probe_rx_ok(dw1000_t *dw, uint32_t status)
{
    err_probe.rx_ok++;
    if (err_probe.pass2) {
	err_probe.rx_ok_2++;
	err_probe.id_ok_2 = buffered_frame_id(dw);
	if (err_probe.later_ok < 2)
	    err_probe.later_id[err_probe.later_ok] = err_probe.id_ok_2;
	err_probe.later_ok++;
	return;
    }
    if (err_probe.rx_ok > 1)
	return;

    err_probe.st_cb_entry = status;
    err_probe.id_ok       = buffered_frame_id(dw);
    buffer_pointers(dw, &err_probe.host_in, &err_probe.ic_in);

    deliver_from_callback(dw, g_fx, 1);
    err_probe.third_taken = frame_taken(dw, err_probe.ic_in);
    err_probe.st_cb_third = sys_status(dw);

    /* step_reset_waits_for_frame_held(): a fourth frame, asked of
     * the medium now and delivered on the next RXENAB the driver itself
     * writes -- the model asks the medium only on a host enable, never
     * when RXAUTR brings the receiver back -- so where that enable sits
     * in the pass is what decides whether rx_error already sees it.
     */
    if (err_probe.window) {
	int host;
	buffer_pointers(dw, &host, &err_probe.ic_third);
	fx_lock(g_fx)->burst = 1;
	fx_unlock(g_fx);
    }
}

/* What step_rx_rearm_stamp() records in rx_ok: the re-arm stamp, the
 * frame's RMARKER and SYS_TIME as rx_ok begins.
 */
static struct {
    bool     active;
    unsigned rx_ok;
    uint64_t rearm;
    uint64_t rmarker;
    uint64_t now;
} rearm_probe;

/* What step_rx_bad_frame() records: both receive-error callbacks, in the
 * order they ran, and what rx_bad_frame could read where it stood.
 * Inactive for every other step; rx_bad_frame is registered only for
 * that step (the config carries NULL otherwise).
 */
static struct {
    bool     active;
    unsigned seq;
    unsigned bad_seq;
    unsigned error_seq;
    unsigned bad_count;
    unsigned error_count;
    uint32_t bad_status;
    uint32_t error_status;
    size_t   length;
    uint8_t  data[DW1000_FRAME_MAXSIZE];
    uint64_t stamp;
    int      host;
    int      ic;
} bad_probe;

/* What the explorer's sequences record (seq_*() below): the frames
 * reported, by id in their order, and the receive errors. Inactive for
 * every other step.
 */
static struct {
    bool     active;
    unsigned rx_ok;
    unsigned rx_error;
    uint32_t st_error;
    int      ids[8];
    bool     rxstart;           /* rx_ok and rx_error start the receiver */
} seq_probe;

static void
cb_rx_bad_probe(dw1000_t *dw, uint32_t status, size_t length)
{
    if (! bad_probe.active)
	return;

    bad_probe.bad_count++;
    bad_probe.bad_seq    = ++bad_probe.seq;
    bad_probe.bad_status = status;
    bad_probe.length     = length;
    if (length <= sizeof(bad_probe.data))
	dw1000_rx_read_frame_data(dw, bad_probe.data, length, 0);
    bad_probe.stamp = dw1000_rx_get_rmarker_time(dw);
    buffer_pointers(dw, &bad_probe.host, &bad_probe.ic);
}

static void
cb_rx_error_probe(dw1000_t *dw, uint32_t status)
{
    if (seq_probe.active) {
	seq_probe.rx_error++;
	seq_probe.st_error = status;
	if (seq_probe.rxstart)
	    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
	return;
    }

    if (ovr_probe.active) {
	ovr_probe.rx_error++;
	ovr_probe.st_error = status;
	return;
    }

    if (bad_probe.active) {
	bad_probe.error_count++;
	bad_probe.error_seq    = ++bad_probe.seq;
	bad_probe.error_status = status;
	return;
    }

    /* The LDE step, whose cut frame comes through here and nowhere
     * else. Ahead of the err_probe guard, as cb_rx_probe() does it, and
     * with nothing of err_probe touched: the two are never active at
     * once.
     */
    if (lde_probe.active) {
	lde_probe.rx_error++;
	lde_probe.st_error = status;
	return;
    }

    if (! err_probe.active)
	return;

    err_probe.rx_error++;
    if (err_probe.pass2) {
	err_probe.rx_error_2++;
	return;
    }
    err_probe.st_error = status;
    if (! err_probe.window)
	return;

    /* Is the receiver already back? PMSC_STATE says; and if it is, the
     * fourth frame asked for in rx_ok has landed on that enable: the air
     * hands it over inside the enable, so before this callback is
     * entered, which ICRBP having moved on since the third frame shows;
     * frame_taken() still says whether a frame not in yet is. Either way
     * it is inside the window the end-of-pass enable left open.
     */
    int host;
    err_probe.pmsc_in_error = pmsc_state(dw);
    buffer_pointers(dw, &host, &err_probe.ic_err_in);
    err_probe.fourth_taken = (err_probe.pmsc_in_error == 5) &&
	((err_probe.ic_err_in != err_probe.ic_third) ||
	 frame_taken(dw, err_probe.ic_err_in));
    err_probe.st_error_fourth = sys_status(dw);
}

/* tx_done, for step_stale_frame_told_apart(): the completion of the send
 * that pass was run under. Inactive for every other step, which is why
 * the config could carry cb_nothing before.
 */
static void
cb_tx_done_probe(dw1000_t *dw, uint32_t status)
{
    (void)dw; (void)status;

    if (stale_probe.active)
	stale_probe.tx_done++;
    if (lde_probe.active)
	lde_probe.tx_done++;
}

static void
cb_rx_probe(dw1000_t *dw, uint32_t status, size_t len, bool rng)
{
    (void)len; (void)rng;

    if (seq_probe.active) {
	(void)status;
	if (seq_probe.rx_ok < 8)
	    seq_probe.ids[seq_probe.rx_ok] = buffered_frame_id(dw);
	seq_probe.rx_ok++;
	if (seq_probe.rxstart)
	    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
	return;
    }

    if (ovr_probe.active) {
	(void)status;
	if (ovr_probe.rx_ok++ == 0) {
	    ovr_probe.len_ok     = len;
	    ovr_probe.rmarker_ok = dw1000_rx_get_rmarker_time(dw);
	}
	return;
    }

    if (held_probe.active) {
	(void)status;
	if (held_probe.rx_ok < 2) {
	    unsigned i = held_probe.rx_ok;
	    dw1000_rx_get_diagnostics(dw, &held_probe.got[i].diag);
	    dw1000_rx_get_info(dw, &held_probe.got[i].info);
	    held_probe.got[i].cint  = dw1000_rx_get_carrier_integrator(dw);
	    held_probe.got[i].drift = dw1000_rx_get_carrier_drift(dw);
	    dw1000_rx_get_power_estimate(dw, &held_probe.got[i].signal,
					 &held_probe.got[i].firstpath);
	}
	held_probe.rx_ok++;
	return;
    }

    if (rearm_probe.active) {
	(void)status;
	rearm_probe.rx_ok++;
	rearm_probe.rearm   = dw1000_rx_get_rearm_time(dw);
	rearm_probe.rmarker = dw1000_rx_get_rmarker_time(dw);
	rearm_probe.now     = dw1000_get_system_time(dw);
	return;
    }

    if (lde_probe.active) {
	if (lde_probe.rx_ok++ == 0) {
	    lde_probe.st_first      = status;
	    lde_probe.id_first      = buffered_frame_id(dw);
	    lde_probe.rmarker_first = dw1000_rx_get_rmarker_time(dw);
	} else {
	    lde_probe.st_later      = status;
	    lde_probe.id_later      = buffered_frame_id(dw);
	    lde_probe.rmarker_later = dw1000_rx_get_rmarker_time(dw);
	}
	return;
    }

    if (stale_probe.active) {
	(void)status;
	if (stale_probe.rx_ok++ == 0)
	    stale_probe.id_ok = buffered_frame_id(dw);
	else
	    stale_probe.id_again = buffered_frame_id(dw);
	return;
    }

    if (err_probe.active) {
	err_probe_rx_ok(dw, status);
	return;
    }

    if (nosat_probe.active) {
	dw1000_rxdiag_t d;

	if (nosat_probe.rx_ok++ == 0) {
	    dw1000_rx_get_diagnostics(dw, &d);
	    nosat_probe.nosat = d.rxpacc_nosat;
	    dw1000_rx_get_power_estimate(dw, &nosat_probe.signal,
					 &nosat_probe.firstpath);
	}
	return;
    }

    if (diag_probe.active) {
	if (diag_probe.rx_ok++ > 0) {
	    dw1000_rx_get_diagnostics(dw, &diag_probe.second);
	    return;
	}
	int host, ic;
	dw1000_rx_get_diagnostics(dw, &diag_probe.entry);
	buffer_pointers(dw, &host, &ic);
	dw1000_emulation_rx_default(g_emulation,
	    &(struct dw1000_emulation_rx_plan){ .diag = diag_probe.next });
	deliver_from_callback(dw, g_fx, 1);
	diag_probe.next_taken = frame_taken(dw, ic);
	dw1000_rx_get_diagnostics(dw, &diag_probe.after);
	diag_probe.nosat_live =
	    _dw1000_reg_read16(dw, DW1000_REG_DRX_CONF,
			       DW1000_OFF_DRX_RXPACC_NOSAT);
	return;
    }

    if (car_probe.active) {
	if (car_probe.rx_ok++ > 0) {
	    car_probe.cint_second = dw1000_rx_get_carrier_integrator(dw);
	    return;
	}
	int host, ic;
	car_probe.cint_entry = dw1000_rx_get_carrier_integrator(dw);
	buffer_pointers(dw, &host, &ic);
	dw1000_emulation_rx_default(g_emulation,
	    &(struct dw1000_emulation_rx_plan){
		.carrier_integrator = car_probe.next });
	deliver_from_callback(dw, g_fx, 1);
	car_probe.next_taken = frame_taken(dw, ic);
	car_probe.cint_after = dw1000_rx_get_carrier_integrator(dw);
	car_probe.drift      = dw1000_rx_get_carrier_drift(dw);
	uint8_t b[DW1000_LEN_DRX_CAR_INT];
	_dw1000_reg_read(dw, DW1000_REG_DRX_CONF, DW1000_OFF_DRX_CAR_INT,
			 b, sizeof(b));
	int32_t x = (int32_t)(((uint32_t)b[0] | ((uint32_t)b[1] << 8) |
			       ((uint32_t)b[2] << 16)) & DW1000_MSK_DRX_CAR_INT);
	car_probe.cint_live = (x ^ (1 << 20)) - (1 << 20);
	return;
    }

    (void)status;

    if (! rx_probe.active)
	return;
    rx_probe.called = true;

#if DW1000_WITH_PROPRIETARY_LONG_FRAME
    if (rx_probe.rx1_mode) {
	static uint8_t big[160];
	memset(big, 0x33, sizeof(big));

	/* The send functions want IDLE, and in double buffered mode the
	 * driver re-enabled the receiver before entering this callback,
	 * so a responder answering from here has to stop it first. This
	 * is the call their @pre names for the double buffered case:
	 * dw1000_txrx_off() would drop the receive status of the frame
	 * being held, and holding it is the whole point here.
	 */
	dw1000_txrx_idle(dw);

	/* A frame is held right now, which is the erratum's "before
	 * reading the received frame". 129 bytes from offset 0 touches
	 * TX index 128; 128 bytes stops at 127.
	 */
#if DW1000_WITH_SPI_COUNT
	uint32_t o0, o1;
	dw1000_spi_count_get(dw, &o0, NULL);
#endif
	rx_probe.rx1_long_rc  = dw1000_tx_send(dw, big, 129,
					       DW1000_TX_IMMEDIATE);
#if DW1000_WITH_SPI_COUNT
	dw1000_spi_count_get(dw, &o1, NULL);
	rx_probe.rx1_long_octets = o1 - o0;

	/* The same 129 bytes as two segments, through the vector send */
	struct iovec seg[2] = { { big, 100 }, { big + 100, 29 } };
	dw1000_txrx_idle(dw);
	dw1000_spi_count_get(dw, &o0, NULL);
	rx_probe.rx1_longv_rc = dw1000_tx_sendv(dw, seg, 2,
						DW1000_TX_IMMEDIATE);
	dw1000_spi_count_get(dw, &o1, NULL);
	rx_probe.rx1_longv_octets = o1 - o0;
#endif

	/* Past the longest frame the chip carries: a permanent refusal,
	 * whatever is held */
	static uint8_t huge[DW1000_LEN_TX_BUFFER + 1];
	dw1000_txrx_idle(dw);
	rx_probe.rx1_huge_rc = dw1000_tx_send(dw, huge, sizeof(huge),
					      DW1000_TX_IMMEDIATE);

	/* Back to IDLE before the second one. When the guard is in place
	 * the first send was refused and the chip never left IDLE, but
	 * this step has to report that refusal failing rather than die on
	 * the model's state assertion, which is what a send issued into a
	 * transmitter still busy with the first one would do.
	 */
	dw1000_txrx_idle(dw);

	rx_probe.rx1_short_rc = dw1000_tx_send(dw, big, 128,
					       DW1000_TX_IMMEDIATE);
	return;
    }
#endif

    buffer_pointers(dw, &rx_probe.host_in, &rx_probe.ic_in);
    rx_probe.id_before = buffered_frame_id(dw);

    /* What a responder answering from here has to do first: the send
     * functions require IDLE, and in double buffered mode the driver
     * re-enabled the receiver before this callback was entered. This is
     * the call their @pre names.
     */
    dw1000_txrx_off(dw);

    rx_probe.id_after = buffered_frame_id(dw);
}

/* Put the chip back to a known state.
 *
 * The steps below each make claims about which buffer holds what, and a
 * step that inherited a half-consumed buffer or a stray RXOVRR from the
 * one before it would be testing the previous step's leftovers. A hard
 * reset is the honest way to get there: it is what a host has, it
 * resets the model's pointers and pending count along with the
 * registers, and re-running initialise and configure afterwards is what
 * any host would do.
 */
/* Not const: step_reset_waits_for_frame_held() flips rx_keep_on for
 * its own run, the way timing.c's keep-on steps do, and clears it before
 * every return.
 */
static dw1000_config_t *g_config;
static struct dw1000_radio    g_radio;

/* The wire node's configuration, g_config's with its own lines and SPI;
 * its steps flip rxauto in it as the others do in g_config.
 */
static dw1000_config_t *g_wire_config;

/* @p f is the sim node's fixture, whose edges the restart raised are
 * then delivered (fx_quiet()); NULL for the wire node, whose IRQ thread
 * delivers them. Each node restarts with the configuration it was
 * initialised with.
 */
static const char *
restart(dw1000_t *dw, struct fx *f)
{
    dw1000_init(dw, dw->config);
    dw1000_hardreset(dw);
    if (dw1000_initialise(dw) != 0)
	return "dw1000_initialise failed on restart";
    if (dw1000_configure(dw, &g_radio) != 0)
	return "dw1000_configure failed on restart";

    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    if (f != NULL)
	fx_quiet(f);
    return NULL;
}

/* What a landed frame leaves in SYS_STATUS: a good frame, a damaged one,
 * a header error, a frame lost to a full buffer pair.
 */
#define RX_END_BITS     (DW1000_FLG_SYS_STATUS_RXFCG |  \
			 DW1000_FLG_SYS_STATUS_RXFCE |  \
			 DW1000_FLG_SYS_STATUS_RXPHE |  \
			 DW1000_FLG_SYS_STATUS_RXRFSL | \
			 DW1000_FLG_SYS_STATUS_RXOVRR)

/* How the pointers stand when a burst has landed. */
enum ptrs { PTRS_ANY, PTRS_EQUAL };

static void
start_burst(dw1000_t *dw, struct fx *f, unsigned n)
{
    fx_lock(f)->burst = n;
    fx_unlock(f);

    dw1000_rx_start(dw, DW1000_RX_IMMEDIATE | DW1000_RX_NO_DBLBUFF_SYNC);
}

/* Ask the medium for a burst, wait for the model to have handled all of
 * it, and say whether `bits` all stand in SYS_STATUS and the pointers
 * stand as `ptrs` says: the state its last frame leaves, which a step
 * names because the earlier frames of a burst leave a different one.
 * False when the burst had not landed or the state is not that, which
 * the step reports, since every check after it would be reading what
 * the burst never left.
 */
static bool
deliver_until(dw1000_t *dw, struct fx *f, unsigned n, uint32_t bits,
	      enum ptrs ptrs)
{
    uint32_t st;
    int      host, ic;

    start_burst(dw, f, n);
    if (!frames_landed(f))
	return false;

    st = sys_status(dw);
    buffer_pointers(dw, &host, &ic);
    return (st & bits) == bits && (ptrs == PTRS_ANY || host == ic);
}

/* Ask the medium for one frame and wait for the model to have handled
 * it: the frame has left its mark by then, which a step reads. NULL, or
 * why the frame had not landed.
 */
static const char *
deliver(dw1000_t *dw, struct fx *f)
{
    start_burst(dw, f, 1);
    if (!frames_landed(f))
	return "the frame the medium was asked for was not handled by the"
	       " model";
    return NULL;
}

/* A frame whose LDE run is armed and not yet due (the run has a length,
 * and the sim's clock stands until advance()): handed back once it has
 * landed, RXFCG
 * standing and LDEDONE not. The word read is handed back either way.
 */
static bool
deliver_and_catch(dw1000_t *dw, struct fx *f, uint32_t bits, uint32_t *got)
{
    start_burst(dw, f, 1);
    if (!frames_landed(f)) {
	*got = sys_status(dw);
	return false;
    }
    return status_stands(dw, bits, got);
}

/* Whether the medium holds the completion hold_for_step asked for: the
 * air takes the hold inside the send that reaches it, and clears the
 * flag as it does.
 */
static bool
hold_taken(struct fx *f)
{
    const bool pending = fx_lock(f)->hold_for_step;

    fx_unlock(f);
    return !pending;
}

/* Sends the completion the medium holds, and runs what it set off at this
 * instant. False when none was held.
 */
static bool
release_tx_done(struct fx *f)
{
    if (!fx_release_held(f))
	return false;
    return frames_landed(f);
}

/* Nothing received yet: the two pointers must agree, which is what UM
 * 4.3.1 requires before the receiver is enabled at all.
 */
static const char *
step_aligned_at_reset(dw1000_t *dw, struct fx *f)
{
    int host, ic;

    (void)f;
    buffer_pointers(dw, &host, &ic);
    if (host != ic)
	return REASON("HSRBP is %d and ICRBP is %d before any frame",
		      host, ic);
    return NULL;
}

/* One frame. UM 4.3.2: a good CRC moves ICRBP and nothing moves HSRBP,
 * so the two must now differ: that difference is how a host knows
 * there is a frame waiting.
 */
static const char *
step_one_frame_moves_ic(dw1000_t *dw, struct fx *f)
{
    int host, ic, id;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    if ((why = deliver(dw, f)) != NULL)
	return why;

    buffer_pointers(dw, &host, &ic);
    if (host == ic)
	return REASON("ICRBP did not move for a good frame (both %d)", host);
    if (!(sys_status(dw) & DW1000_FLG_SYS_STATUS_RXFCG))
	return "RXFCG is not set in the set the host is on";

    id = buffered_frame_id(dw);
    if (id != 0)
	return REASON("the host's buffer holds frame %d, want 0", id);

    /* And releasing it brings them back together. */
    clear_rx_status(dw);
    hrbpt(dw);
    buffer_pointers(dw, &host, &ic);
    if (host != ic)
	return REASON("HRBPT left HSRBP at %d and ICRBP at %d", host, ic);

    return NULL;
}

/* Two frames, neither released. They must be in different sets, and the
 * host must reach them one at a time, in order.
 */
static const char *
step_two_frames_two_sets(dw1000_t *dw, struct fx *f)
{
    int host, ic, first, second;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    if (! deliver_until(dw, f, 2, DW1000_FLG_SYS_STATUS_RXFCG, PTRS_EQUAL))
	return REASON("a burst of two left no RXFCG with the pointers"
		      " together once handled (status 0x%08" PRIx32 ")",
		      sys_status(dw));

    /* Both buffers are full, so the IC has come all the way round and
     * the pointers agree again, with two frames outstanding, not none.
     */
    buffer_pointers(dw, &host, &ic);
    if (host != ic)
	return REASON("after two frames HSRBP is %d and ICRBP is %d",
		      host, ic);

    first = buffered_frame_id(dw);
    if (first != 1)
	return REASON("the first buffer holds frame %d, want 1", first);

    clear_rx_status(dw);
    hrbpt(dw);

    second = buffered_frame_id(dw);
    if (second != 2)
	return REASON("the second buffer holds frame %d, want 2", second);
    if (!(sys_status(dw) & DW1000_FLG_SYS_STATUS_RXFCG))
	return "the second buffer carries no RXFCG of its own";

    clear_rx_status(dw);
    hrbpt(dw);
    return NULL;
}

/* Three frames, none released: the third has nowhere to go. UM 4.3.5
 * sets RXOVRR and abandons it.
 */
static const char *
step_overrun(dw1000_t *dw, struct fx *f)
{
    unsigned before, after;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    before = fx_counts(f).sent;

    if (! deliver_until(dw, f, 3, DW1000_FLG_SYS_STATUS_RXOVRR, PTRS_ANY))
	return REASON("a third frame with both buffers full did not set"
		      " RXOVRR once handled (status 0x%08" PRIx32 ")",
		      sys_status(dw));

    /* The two buffers hold the first two frames of the burst; the third
     * was abandoned, so neither buffer carries it. UM 4.3.5 (p. 39):
     * the overrun corrupts the good frames previously received, "The
     * RX_FINFO, RX_TIME and RX_FQUAL registers are affected": in both
     * buffers, RX_FINFO no longer gives the frame's length.
     */
    if (buffered_frame_id(dw) != (int)before)
	return REASON("the host's buffer holds frame %d, want %u",
		      buffered_frame_id(dw), before);
    if (buffered_finfo_len(dw) == FX_BURST_FRAME_LEN)
	return REASON("the host's buffer still gives the frame's length"
		      " (%u) after the overrun", FX_BURST_FRAME_LEN);
    clear_rx_status(dw);
    hrbpt(dw);
    if (buffered_frame_id(dw) != (int)(before + 1))
	return REASON("the other buffer holds frame %d, want %u",
		      buffered_frame_id(dw), before + 1);
    if (buffered_finfo_len(dw) == FX_BURST_FRAME_LEN)
	return REASON("the other buffer still gives the frame's length"
		      " (%u) after the overrun", FX_BURST_FRAME_LEN);

    /* UM 4.3.5: RXOVRR "will be cleared as soon as the host issues the
     * HRBPT command", and the one just issued did release a buffer, so
     * it is already gone.
     */
    if (sys_status(dw) & DW1000_FLG_SYS_STATUS_RXOVRR)
	return "RXOVRR survived the HRBPT that freed a buffer";

    clear_rx_status(dw);
    hrbpt(dw);

    after = fx_counts(f).sent;
    if (after != before + 3)
	return REASON("the medium sent %u frames in total, expected %u",
		      after, before + 3);

    return NULL;
}

/* The same overrun, reported by the driver's pass. UM 4.3.5 (p. 39):
 * "Received frames must be discarded due to corruption if an overrun
 * (RXOVRR) occurs", and the model has corrupted both (RX_FINFO, RX_TIME,
 * RX_FQUAL). So the pass (_dw1000_rx_overrun_recover()) hands neither to
 * rx_ok: one rx_error carrying RXOVRR, RXOVRR gone afterwards, the
 * pointers together.
 */
static const char *
step_overrun_recovered_in_the_pass_body(dw1000_t *dw, struct fx *f)
{
    int host, ic;
    uint32_t st;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    if (! deliver_until(dw, f, 3, DW1000_FLG_SYS_STATUS_RXOVRR, PTRS_ANY))
	return REASON("a third frame with both buffers full did not set"
		      " RXOVRR once handled (status 0x%08" PRIx32 ")",
		      sys_status(dw));
    if (buffered_finfo_len(dw) == FX_BURST_FRAME_LEN)
	return "the held frame was not corrupted by the overrun: this"
	       " step would prove nothing";

    memset(&ovr_probe, 0, sizeof(ovr_probe));
    ovr_probe.active = true;
    dw1000_process_events(dw);
    fx_quiet(f);
    ovr_probe.active = false;

    printf("    pass: %u rx_ok, %u rx_error (0x%08" PRIx32 ")\n",
	   ovr_probe.rx_ok, ovr_probe.rx_error, ovr_probe.st_error);

    if (ovr_probe.rx_ok != 0)
	return REASON("rx_ok was handed a frame corrupted by the overrun"
		      " (%u calls, the first with length %zu, RX_TIME"
		      " 0x%010" PRIx64 ")", ovr_probe.rx_ok,
		      ovr_probe.len_ok, ovr_probe.rmarker_ok);
    if (ovr_probe.rx_error != 1)
	return REASON("rx_error ran %u times for the overrun, want 1",
		      ovr_probe.rx_error);
    if (!(ovr_probe.st_error & DW1000_FLG_SYS_STATUS_RXOVRR))
	return REASON("rx_error was handed 0x%08" PRIx32 ", without RXOVRR",
		      ovr_probe.st_error);

    st = sys_status(dw);
    if (st & DW1000_FLG_SYS_STATUS_RXOVRR)
	return REASON("RXOVRR stands after the pass (0x%08" PRIx32 ")", st);
    buffer_pointers(dw, &host, &ic);
    if (host != ic)
	return REASON("after the recovery HSRBP is %d and ICRBP is %d",
		      host, ic);
    return NULL;
}

static const char *
step_overrun_recovered_in_the_pass(dw1000_t *dw, struct fx *f)
{
    const char *why = step_overrun_recovered_in_the_pass_body(dw, f);
    ovr_probe.active = false;
    dw1000_txrx_off(dw);
    return why;
}

/* With DIS_DRXB set there is one buffer. Neither pointer moves however
 * many frames arrive, every frame lands in the same place, and there is
 * nothing to overrun.
 *
 * The two bits are not checked against zero: the manual does not say
 * they are reset when double buffering is turned off, so they keep
 * whatever they last were. What matters is that they stop moving.
 */
static const char *
step_single_buffered(dw1000_t *dw, struct fx *f)
{
    int host0, ic0, host1, ic1, id;
    unsigned first;
    uint32_t cfg;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    cfg = _dw1000_reg_read32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE);
    DW1000_SET_FLG(cfg, SYS_CFG_DIS_DRXB);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CFG, DW1000_OFF_NONE, cfg);

    buffer_pointers(dw, &host0, &ic0);

    first = fx_counts(f).sent;

    /* The second frame arrives with nothing listening and is dropped,
     * which leaves no mark of its own: deliver_until() waits for the
     * model to have handled the whole burst, the dropped frame included.
     */
    if (! deliver_until(dw, f, 2, DW1000_FLG_SYS_STATUS_RXFCG, PTRS_ANY))
	return REASON("a burst of two left no RXFCG once handled"
		      " (status 0x%08" PRIx32 ")", sys_status(dw));

    buffer_pointers(dw, &host1, &ic1);
    if (host1 != host0 || ic1 != ic0)
	return REASON("single buffered, but the pointers moved from"
		      " (%d,%d) to (%d,%d)", host0, ic0, host1, ic1);
    if (sys_status(dw) & DW1000_FLG_SYS_STATUS_RXOVRR)
	return "single buffered, but an overrun was reported";

    /* The buffer holds the FIRST frame of the burst, not the last.
     *
     * UM 7.2.6 gives RXAUTR two different meanings: double buffered it
     * re-enables "after a frame reception event or failure", single
     * buffered only "after a frame reception failure". So a good frame
     * stops the receiver here, and the second frame of the burst arrives
     * with nothing listening and is dropped. A model that re-enabled on
     * a good frame in single-buffered mode would leave frame 2 in the
     * buffer, and that is what this used to assert.
     */
    id = buffered_frame_id(dw);
    if (id != (int)first)
	return REASON("the single buffer holds frame %d, want %u"
		      " (a good frame must not re-enable the receiver when"
		      " single buffered)", id, first);

    clear_rx_status(dw);
    return NULL;
}


/* The second buffered frame must raise the interrupt line.
 *
 * IRQS is the OR of the unmasked status bits *as the host sees them*
 * (UM 7.2.17), and four of those bits are per-buffer. A model that took
 * them from the IC's set instead would, with both buffers full, look at
 * the set the IC had already swung away from and find nothing: IRQS
 * reads zero, no edge is raised, and the second frame sits unnoticed
 * until a third one arrives. That is what this pins.
 */
static const char *
step_second_frame_interrupts(dw1000_t *dw, struct fx *f)
{
    uint32_t mask, st;
    unsigned first;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    first = fx_counts(f).sent;

    mask = _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK, DW1000_OFF_NONE);
    if (!(mask & DW1000_FLG_SYS_STATUS_RXFCG))
	return "RXFCG is masked, so this step would prove nothing";

    if (! deliver_until(dw, f, 2, DW1000_FLG_SYS_STATUS_RXFCG, PTRS_EQUAL))
	return REASON("a burst of two left no RXFCG with the pointers"
		      " together once handled (status 0x%08" PRIx32 ")",
		      sys_status(dw));

    // First frame: in the set the host is on, and the line is asserted.
    if (buffered_frame_id(dw) != (int)first)
	return REASON("the host's buffer holds frame %d, want %u",
		      buffered_frame_id(dw), first);
    st = sys_status(dw);
    if (!(st & DW1000_FLG_SYS_STATUS_IRQS))
	return "IRQS is clear with a frame waiting in the host's buffer";

    // Consume it and move on to the second.
    clear_rx_status(dw);
    hrbpt(dw);

    if (buffered_frame_id(dw) != (int)(first + 1))
	return REASON("the second buffer holds frame %d, want %u",
		      buffered_frame_id(dw), first + 1);

    st = sys_status(dw);
    if (!(st & DW1000_FLG_SYS_STATUS_RXFCG))
	return "the second buffer carries no RXFCG";
    if (!(st & DW1000_FLG_SYS_STATUS_IRQS))
	return REASON("IRQS is clear although RXFCG is set and unmasked in"
		      " the set the host is now on (status 0x%08" PRIx32
		      ", mask 0x%08" PRIx32 ")", st, mask);

    clear_rx_status(dw);
    hrbpt(dw);
    return NULL;
}

/* A frame with a bad FCS does not move the IC pointer.
 *
 * UM 4.3.2: "In the case that a received frame is rejected by frame
 * filtering or bad CRC the ICRBP will not move on and the buffer will be
 * reused for the next incoming frame." So of a burst of two whose first
 * is damaged, only the second is kept, and it is kept in the buffer the
 * damaged one landed in.
 */
static const char *
step_bad_crc_keeps_buffer(dw1000_t *dw, struct fx *f)
{
    int host_before, ic_before, host_after, ic_after, id;
    unsigned first;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    buffer_pointers(dw, &host_before, &ic_before);

    first = fx_counts(f).sent;
    fx_lock(f)->corrupt = 0;      /* damage the first of the two */
    fx_unlock(f);

    if (! deliver_until(dw, f, 2, DW1000_FLG_SYS_STATUS_RXFCG, PTRS_ANY))
	return REASON("a damaged frame then a good one left no RXFCG"
		      " once handled (status 0x%08" PRIx32 ")",
		      sys_status(dw));

    /* One frame was kept, not two: the IC pointer moved once, so it now
     * differs from the host's, which has not moved at all.
     */
    buffer_pointers(dw, &host_after, &ic_after);
    if (host_after != host_before)
	return REASON("HSRBP moved on its own, %d to %d",
		      host_before, host_after);
    /* The pointer is one bit, so two moves read like none: the buffer
     * the host is on tells them apart, holding the damaged frame when
     * both were kept.
     */
    id = buffered_frame_id(dw);
    if (ic_after == ic_before) {
	if (id == (int)first)
	    return "ICRBP moved twice, so the damaged frame was kept";
	return "ICRBP did not move for the good frame of the pair";
    }

    // And what is in the buffer is the good frame, not the damaged one.
    if (id != (int)(first + 1))
	return REASON("the buffer holds frame %d, want %u: the damaged"
		      " frame's buffer must have been reused",
		      id, first + 1);

    /* RXFCE is deliberately not checked. The damaged frame set it in
     * this buffer and the good frame then reused the very same buffer,
     * which is the behaviour under test, so its RXFCG has replaced it.
     * A buffer that still showed RXFCE here would mean the good frame
     * had gone somewhere else.
     */

    clear_rx_status(dw);
    hrbpt(dw);
    return NULL;
}


/* Double buffering with nowhere to report an overrun is refused.
 *
 * The overrun recovery re-arms nothing by itself: it puts the chip back
 * in order and reports a receive error, and the host's rx_error callback
 * is what enables the receiver again, as it does for any other error.
 * With no callback registered the recovery still runs and the receiver
 * stays off for good, which is silent and permanent, so
 * dw1000_initialise() refuses the pairing instead.
 *
 * Refused before any SPI traffic, which is why this step can run a
 * second driver context against the same model without disturbing it.
 */
static const char *
step_dblbuff_needs_rx_error(dw1000_t *dw, struct fx *f)
{
    dw1000_config_t cfg = *g_config;
    dw1000_t        other;

    (void)dw; (void)f;

    cfg.cb.rx_error = NULL;
    dw1000_init(&other, &cfg);
    if (dw1000_initialise(&other) == 0)
	return "dblbuff with no rx_error callback was accepted";

    /* And it is that pairing that is refused, not double buffering: the
     * same configuration with the callback back is accepted. Every other
     * step in this file relies on that, restart() included.
     */
    cfg.cb.rx_error = cb_nothing;
    dw1000_init(&other, &cfg);
    if (dw1000_initialise(&other) != 0)
	return "dblbuff with an rx_error callback was refused";

    /* Single buffered, still with no callback: not this check's business,
     * and a check that refused it would break every host that receives
     * into one buffer and ignores errors.
     */
    cfg.dblbuff     = 0;
    cfg.cb.rx_error = NULL;
    dw1000_init(&other, &cfg);
    if (dw1000_initialise(&other) != 0)
	return "a single buffered configuration with no rx_error callback"
	       " was refused";

    return NULL;
}

/* A crystal trim above the 5 bits FS_XTALT holds is refused, not cut to
 * a trim nobody asked for: 0x20 would write 0, the end of the range, and
 * dw->xtrim would still read 0x20. 0x1F is the most, and accepted. */
static const char *
step_xtrim_out_of_range(dw1000_t *dw, struct fx *f)
{
    dw1000_config_t cfg = *g_config;
    dw1000_t        other;

    (void)dw; (void)f;

    cfg.xtrim = 0x20;
    dw1000_init(&other, &cfg);
    if (dw1000_initialise(&other) == 0)
	return REASON("xtrim 0x20 was accepted (dw->xtrim 0x%02x)",
		      other.xtrim);
    cfg.xtrim = 0x1F;
    dw1000_init(&other, &cfg);
    if (dw1000_initialise(&other) != 0)
	return "xtrim 0x1f was refused";
    if (other.xtrim != 0x1F)
	return REASON("xtrim 0x1f gave dw->xtrim 0x%02x", other.xtrim);
    return NULL;
}

/* A host that turns the transceiver off from inside rx_ok keeps its frame.
 *
 * In double buffered mode the two pointers are misaligned on purpose
 * while a frame is read out: ICRBP is on the buffer the chip is filling,
 * HSRBP on the one being read. dw1000_txrx_off() drops the receive
 * status, and that used to take _dw1000_rx_sync_dblbuff() with it:
 * aligning the pointers there issues HRBPT (UM 4.3.3, figure 14), which
 * hands the buffer being read straight back to the chip. The rest of the
 * read-out then came from the other buffer and the driver's own toggle
 * afterwards left the pointers inverted, so the next frame was read from
 * the wrong one too. Nothing reported any of it.
 *
 * A responder reaches this by doing exactly what the send functions ask:
 * they require IDLE, and the driver has already re-enabled the receiver
 * by the time rx_ok runs.
 */
static const char *
step_hold_survives_txrx_off(dw1000_t *dw, struct fx *f)
{
    unsigned    first;
    int         host, ic;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    first = fx_counts(f).sent;

    if ((why = deliver(dw, f)) != NULL)
	return why;

    memset(&rx_probe, 0, sizeof(rx_probe));
    rx_probe.active = true;
    bool processed  = dw1000_process_events(dw);
    rx_probe.active = false;

    if (! processed)
	return "dw1000_process_events() reported nothing for the frame";
    if (! rx_probe.called)
	return "the rx_ok callback never ran";

    /* The premise: a frame is held, so the pointers differ on entry.
     * Without that this step proves nothing, whichever way it ends.
     */
    if (rx_probe.host_in == rx_probe.ic_in)
	return REASON("HSRBP and ICRBP were both %d inside the callback:"
		      " no frame was being held, so nothing was at risk",
		      rx_probe.host_in);

    if (rx_probe.id_before != (int)first)
	return REASON("the callback was handed frame %d, want %u",
		      rx_probe.id_before, first);

    if (rx_probe.id_after != rx_probe.id_before)
	return REASON("the frame read %d before dw1000_txrx_off() and %d"
		      " after: the buffer was handed back mid-read-out",
		      rx_probe.id_before, rx_probe.id_after);

    /* And the driver's own toggle still lands the pointers together,
     * which is where UM 4.3.1 wants them before the next frame. A sync
     * that fired inside the callback leaves them inverted instead.
     */
    buffer_pointers(dw, &host, &ic);
    if (host != ic)
	return REASON("HSRBP is %d and ICRBP is %d after the read-out:"
		      " the host pointer moved twice", host, ic);
    return NULL;
}


/* dw1000_rx_start() on a receiver that already holds a frame the host
 * has not been told about yet. The transition table's cell for it in RX
 * is "RXENAB again, RX", and the call reports success;
 * _dw1000_rx_sync_dblbuff() used to read ICRBP != HSRBP as a
 * misalignment to repair and issue HRBPT, which hands that frame back to
 * the chip with its RXFCG swinging out behind it, so nothing is left to
 * show it existed. rx_held guards only the read-out window, which a
 * frame reported by the chip and not yet reported to the host has not
 * reached.
 */
static const char *
step_rx_start_keeps_a_queued_frame(dw1000_t *dw, struct fx *f)
{
    unsigned    first;
    int         host, ic, rc;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    first = fx_counts(f).sent;

    if ((why = deliver(dw, f)) != NULL)
	return why;

    /* The premise: a frame is queued and unprocessed, so the pointers
     * differ and the chip's RXFCG stands. Without that this step proves
     * nothing, whichever way it ends.
     */
    buffer_pointers(dw, &host, &ic);
    if (host == ic)
	return REASON("HSRBP and ICRBP are both %d: no frame is queued, so"
		      " nothing is at risk", host);
    if (!(sys_status(dw) & DW1000_FLG_SYS_STATUS_RXFCG))
	return "RXFCG is not set for the queued frame";

    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0)
	return REASON("dw1000_rx_start() over the queued frame answered %d,"
		      " not 0", rc);

    memset(&rx_probe, 0, sizeof(rx_probe));
    rx_probe.active = true;
    bool processed  = dw1000_process_events(dw);
    rx_probe.active = false;

    if (! processed || ! rx_probe.called)
	return "no rx_ok for the queued frame: dw1000_rx_start() handed it"
	       " back to the chip unread";
    if (rx_probe.id_before != (int)first)
	return REASON("the callback was handed frame %d, want %u",
		      rx_probe.id_before, first);
    return NULL;
}

/* A receive error standing in the same status word as a good frame.
 *
 * The receive bits
 * that are NOT in the double buffered swinging set (RXPHE here, and
 * RXRFSL, RXSFDTO, AFFREJ, LDEERR, RXRFTO, RXPTO with it) can stand in
 * the same SYS_STATUS word as a good frame's RXFCG, and
 * dw1000_process_events() runs its branches over one snapshot in a fixed
 * order. The RXFCG branch goes first: it re-enables the receiver,
 * reports the frame and toggles HRBPT -- after which the other buffer's
 * swinging bits, a second frame's RXFCG included, are what the host
 * reads. The error branch then runs on the same snapshot: TRXOFF, and
 * ALL_RX_GOOD written into SYS_STATUS, which clears that second frame's
 * RXFCG and RXDFR although no branch has reported it, after which
 * _dw1000_txrx_off()'s own _dw1000_rx_sync_dblbuff() finds nothing left
 * to protect and issues HRBPT, handing the buffer back. The frame is
 * gone with no callback and no counter.
 *
 * Three frames make the case: one good and unreported, one that fails in
 * its PHY header (a receive plan's phy_fail, the model raising
 * no such error on its own), and a third delivered from inside rx_ok,
 * where the receiver the branch has just re-enabled is listening. The
 * third one is the one that must survive, and this step asks only that
 * it is still reported somehow: visible in SYS_STATUS when the pass
 * ends, or handed to rx_ok by the pass after it.
 *
 * rxauto matters and is why the finding's own trigger is not quite
 * reproducible as written: with RXAUTR clear the receiver is idle once a
 * good frame is in, so no error can arrive to stand beside its RXFCG.
 * The config this file runs has it set, which UM 4.3.1 recommends
 * alongside the double buffer anyway.
 */
static const char *
step_error_beside_a_good_frame_body(dw1000_t *dw, struct fx *f)
{
    unsigned    first;
    int         host, ic;
    uint32_t    st_one, st_two, st_after;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    first = fx_counts(f).sent;

    memset(&err_probe, 0, sizeof(err_probe));

    /* Frame 1: good, completed into the host's buffer, unreported. */
    if ((why = deliver(dw, f)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st_one))
	return REASON("no RXFCG for the first frame once handled"
		      " (status 0x%08" PRIx32 ")", st_one);
    printf("    status after frame 1        : 0x%08" PRIx32 "\n", st_one);

    /* Frame 2: fails in its PHY header, so RXPHE joins that RXFCG. */
    dw1000_emulation_rx_next(g_emulation,
	&(struct dw1000_emulation_rx_plan){ .phy_fail = true });
    if ((why = deliver(dw, f)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG |
			      DW1000_FLG_SYS_STATUS_RXPHE, &st_two))
	return REASON("RXPHE never stood beside RXFCG once handled"
		      " (status 0x%08" PRIx32 "): the plan did not raise a"
		      " PHY header error", st_two);
    printf("    status after frame 2        : 0x%08" PRIx32 "\n", st_two);

    /* The premise. Without a frame held in the other buffer -- pointers
     * apart -- the RXFCG branch has nothing to toggle onto and this step
     * proves nothing, whichever way it ends.
     */
    buffer_pointers(dw, &host, &ic);
    if (host == ic)
	return REASON("HSRBP and ICRBP are both %d: the good frame is not"
		      " waiting in a buffer of its own", host);
    if (st_two & DW1000_FLG_SYS_STATUS_RXOVRR)
	return REASON("an overrun stands in 0x%08" PRIx32 ": that is a"
		      " different path through the pass", st_two);

    /* The pass. rx_ok asks the medium for frame 3 and waits for the
     * model to complete it, which is the finding's step 3.
     */
    err_probe.active = true;
    bool processed   = dw1000_process_events(dw);

    printf("    status inside rx_ok, entry  : 0x%08" PRIx32 "\n",
	   err_probe.st_cb_entry);
    printf("    status inside rx_ok, frame 3: 0x%08" PRIx32 "\n",
	   err_probe.st_cb_third);
    printf("    status handed to rx_error   : 0x%08" PRIx32 "\n",
	   err_probe.st_error);

    st_after = sys_status(dw);
    buffer_pointers(dw, &host, &ic);
    printf("    status after the first pass : 0x%08" PRIx32
	   " (HSRBP %d, ICRBP %d)\n", st_after, host, ic);

    if (! processed)
	return "dw1000_process_events() reported nothing for a word"
	       " carrying both a good frame and a receive error";
    if (err_probe.rx_ok == 0)
	return "the rx_ok callback never ran for the good frame";
    if (err_probe.id_ok != (int)first)
	return REASON("rx_ok was handed frame %d, want %u",
		      err_probe.id_ok, first);
    if (err_probe.rx_error == 0)
	return "the rx_error callback never ran for RXPHE";
    if (! err_probe.third_taken)
	return REASON("the model did not complete a third frame"
		      " after rx_ok asked for one (status 0x%08" PRIx32 "):"
		      " nothing landed while the pass was running",
		      err_probe.st_cb_third);

    /* The pass after it. Frame 3 is still owed to the host: either it is
     * in the status word the pass left behind, or this second pass hands
     * it to rx_ok. Anything else and it was dropped between the two.
     */
    err_probe.pass2 = true;
    dw1000_process_events(dw);
    err_probe.active = false;

    printf("    second pass                 : %u rx_ok, %u rx_error\n",
	   err_probe.rx_ok_2, err_probe.rx_error_2);

    if (err_probe.rx_ok_2 > 0 || (st_after & DW1000_FLG_SYS_STATUS_RXFCG)) {
	/* Whether frame 3 stood in the word the pass left or not, the
	 * second pass reports it once, and not the first frame again. */
	if (err_probe.rx_ok_2 != 1)
	    return REASON("the second pass raised %u rx_ok, want 1 (frame"
			  " %u, once)", err_probe.rx_ok_2, first + 2);
	if (err_probe.id_ok_2 != (int)(first + 2))
	    return REASON("the second pass reported frame %d, want %u",
			  err_probe.id_ok_2, first + 2);
	return NULL;
    }

    return REASON("frame %u is gone: RXFCG stood with RXPHE (0x%08" PRIx32
		  "), the pass left 0x%08" PRIx32 " with no RXFCG and the"
		  " pointers aligned (%d,%d), and the second pass raised"
		  " %u rx_ok and %u rx_error",
		  first + 2, st_two, st_after, host, ic,
		  err_probe.rx_ok_2, err_probe.rx_error_2);
}

static const char *
step_error_beside_a_good_frame(dw1000_t *dw, struct fx *f)
{
    /* The probe rides callbacks every later step runs as well, so it is
     * put down on every way out of the body, a failing one included. */
    const char *why = step_error_beside_a_good_frame_body(dw, f);
    err_probe.active = false;
    return why;
}

/* The same word, RXPHE beside RXFCG, and the same third frame during
 * rx_ok; then what the error branch does with the receiver wanted
 * (rx_keep_on). The third frame is held in the other buffer, and the
 * UM 4.1.6 receiver reset is written only with no frame held: what it
 * does beside an unread frame is not documented (INVESTIGATE.md, entry
 * 8). So the reset is owed to the third frame's pass, and no receiver is
 * enabled before it: PMSC_STATE reads IDLE inside rx_error, the reset
 * owed, and the model counts no reset written beside a frame held or
 * with the receiver on (dw1000_emulation_rx_resets_exposed()). The
 * third frame's pass writes the reset, then the enable, on which the
 * fourth frame asked for in rx_ok lands: the two passes after it hand
 * frames 3 and 4 to rx_ok, in order.
 */
static const char *
step_reset_waits_for_frame_held_body(dw1000_t *dw, struct fx *f)
{
    unsigned    first;
    int         host, ic;
    uint32_t    st_one, st_two;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    first = fx_counts(f).sent;

    memset(&err_probe, 0, sizeof(err_probe));

    if ((why = deliver(dw, f)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st_one))
	return REASON("no RXFCG for the first frame once handled"
		      " (status 0x%08" PRIx32 ")", st_one);
    dw1000_emulation_rx_next(g_emulation,
	&(struct dw1000_emulation_rx_plan){ .phy_fail = true });
    if ((why = deliver(dw, f)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG |
			      DW1000_FLG_SYS_STATUS_RXPHE, &st_two))
	return REASON("RXPHE never stood beside RXFCG once handled"
		      " (status 0x%08" PRIx32 ")", st_two);
    buffer_pointers(dw, &host, &ic);
    if (host == ic)
	return REASON("HSRBP and ICRBP are both %d: the good frame is not"
		      " waiting in a buffer of its own", host);
    if (st_two & DW1000_FLG_SYS_STATUS_RXOVRR)
	return REASON("an overrun stands in 0x%08" PRIx32, st_two);

    const unsigned exposed = dw1000_emulation_rx_resets_exposed(g_emulation);
    err_probe.active = true;
    err_probe.window = true;
    dw1000_process_events(dw);

    printf("    PMSC_STATE inside rx_error  : %u (5 is RX, 1 is IDLE)\n",
	   err_probe.pmsc_in_error);
    printf("    fourth frame in rx_error    : %s (status 0x%08" PRIx32 ")\n",
	   err_probe.fourth_taken ? "complete" : "not taken",
	   err_probe.st_error_fourth);

    if (err_probe.rx_ok == 0)
	return "the rx_ok callback never ran for the good frame";
    if (! err_probe.third_taken)
	return REASON("the model did not complete a third frame"
		      " after rx_ok asked for one (status 0x%08" PRIx32 ")",
		      err_probe.st_cb_third);
    if (err_probe.rx_error == 0)
	return "the rx_error callback never ran for RXPHE";
    if ((err_probe.pmsc_in_error != 1) || err_probe.fourth_taken)
	return REASON("the receiver was up inside rx_error (PMSC_STATE %u,"
		      " fourth frame %s) with the third frame held: enabled"
		      " before the owed reset, or reset beside that frame",
		      err_probe.pmsc_in_error,
		      err_probe.fourth_taken ? "complete" : "not taken");
    if (! dw->rx_reset_due)
	return "the receiver reset was not owed to the third frame's pass";
    if (dw1000_emulation_rx_resets_exposed(g_emulation) != exposed)
	return "the pass wrote the receiver reset with the third frame held"
	       " or the receiver on";

    err_probe.pass2 = true;
    dw1000_process_events(dw);
    dw1000_process_events(dw);
    err_probe.active = false;

    printf("    two passes after            : %u rx_ok (frames %d, %d)\n",
	   err_probe.later_ok, err_probe.later_id[0], err_probe.later_id[1]);

    if (err_probe.later_ok != 2)
	return REASON("the two passes after it reported %u frame(s), want"
		      " frames %u and %u", err_probe.later_ok, first + 2,
		      first + 3);
    if (err_probe.later_id[0] != (int)(first + 2) ||
	err_probe.later_id[1] != (int)(first + 3))
	return REASON("the passes after it reported frames %d and %d, want"
		      " %u then %u", err_probe.later_id[0],
		      err_probe.later_id[1], first + 2, first + 3);
    if (dw->rx_reset_due)
	return "the owed receiver reset was never written";
    if (dw1000_emulation_rx_resets_exposed(g_emulation) != exposed)
	return "a receiver reset was written with a frame held or the"
	       " receiver on";
    return NULL;
}

static const char *
step_reset_waits_for_frame_held(dw1000_t *dw, struct fx *f)
{
    /* The receiver is the driver's to keep on for this step only; the
     * host's dw1000_rx_start() in deliver() records the wish. */
    g_config->rx_keep_on = 1;
    const char *why = step_reset_waits_for_frame_held_body(dw, f);
    g_config->rx_keep_on = 0;

    /* As in step_error_beside_a_good_frame(): the probe is put down on
     * every way out of the body. */
    err_probe.active = false;
    err_probe.window = false;
    return why;
}


/* A stale good frame, and the driver telling it apart.
 *
 * DW1000.md, "With the buffer pointers aligned, the swinging status bits
 * are the chip's flags, not the buffer's", third
 * observation, and the path the bench reached it by: a frame lands with
 * the receiver not coming back by itself (RXAUTR clear), the host sends,
 * and the event pass that runs while that send is on the air finds
 * RXFCG with no TXFRS. Double buffered, that branch does not enable the
 * receiver over a send: the frame is read out with the receiver off,
 * the clear takes, and the HRBPT after the callback lands the host on
 * the buffer the chip parked on, the two pointers aligned.
 *
 * What the host reads there is the chip's own record of that last
 * reception: RXFCG|RXDFR|LDEDONE again, with RXPRD|RXSFDD|RXPHD clear,
 * over receive registers that select the host's buffer (the frame
 * before the one just read). A masked clear written there does not
 * take; the next receiver enable is what resets them. That is the model
 * side of this step.
 *
 * The driver side is the guard of 273fb9d in dw1000_process_events():
 * the completion's pass, a separate later pass, sees exactly that word
 * and reports nothing, where before it delivered the previous frame a
 * second time with this one's flags.
 */
static const char *
step_stale_frame_told_apart_body(dw1000_t *dw, struct fx *f)
{
    const uint32_t swing  = DW1000_FLG_SYS_STATUS_RXDFR |
			    DW1000_FLG_SYS_STATUS_RXFCG |
			    DW1000_FLG_SYS_STATUS_LDEDONE;
    const uint32_t detect = DW1000_FLG_SYS_STATUS_RXPRD  |
			    DW1000_FLG_SYS_STATUS_RXSFDD |
			    DW1000_FLG_SYS_STATUS_RXPHD;
    uint8_t     payload[16];
    unsigned    first;
    int         host, ic, rc;
    uint32_t    st_frame, st_pass, st_clear, st_txfrs, st_pass2, st_enabled;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    memset(&stale_probe, 0, sizeof(stale_probe));
    memset(payload, 0x5A, sizeof(payload));

    first = fx_counts(f).sent;

    /* Frame 1. With RXAUTR clear the chip idles once it is in, which is
     * the bench's setting and what leaves the host to read it out over
     * its own send.
     */
    if ((why = deliver(dw, f)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st_frame))
	return REASON("no RXFCG for the frame once handled"
		      " (status 0x%08" PRIx32 ")", st_frame);
    printf("    status after frame 1        : 0x%08" PRIx32 "\n", st_frame);

    buffer_pointers(dw, &host, &ic);
    if (host == ic)
	return REASON("HSRBP and ICRBP are both %d: the frame is not"
		      " waiting in a buffer of its own", host);

    /* The send, held on the air by the medium until the step lets it
     * go. dw1000_tx_send() reaches IDLE keeping the receiver's events,
     * so the frame's RXFCG is still there, and with no TXFRS beside it:
     * the completion is a pass of its own.
     */
    fx_lock(f)->hold_for_step = true;
    fx_unlock(f);

    stale_probe.active = true;
    rc = dw1000_tx_send(dw, payload, sizeof(payload), DW1000_TX_IMMEDIATE);
    if (rc != 0)
	return REASON("the send over the buffered frame was refused (%d)",
		      rc);
    if (! hold_taken(f))
	return "the medium did not hold the send's completion";

    /* The pass over the send. */
    dw1000_process_events(dw);
    st_pass = sys_status(dw);
    buffer_pointers(dw, &host, &ic);
    printf("    status after the send's pass: 0x%08" PRIx32
	   " (HSRBP %d, ICRBP %d)\n", st_pass, host, ic);

    if (stale_probe.rx_ok != 1)
	return REASON("rx_ok ran %u times over the buffered frame, want 1",
		      stale_probe.rx_ok);
    if (stale_probe.id_ok != (int)first)
	return REASON("rx_ok was handed frame %d, want %u",
		      stale_probe.id_ok, first);
    if (host != ic)
	return REASON("the pass left HSRBP at %d and ICRBP at %d: the"
		      " toggle after the read-out did not land the host on"
		      " the chip's buffer", host, ic);

    /* The model side: the chip's flags, not the buffer's. */
    if ((st_pass & swing) != swing)
	return REASON("with the pointers aligned the word reads 0x%08" PRIx32
		      ": RXFCG|RXDFR|LDEDONE must read set again, the chip's"
		      " record of its last reception", st_pass);
    if (st_pass & detect)
	return REASON("0x%08" PRIx32 " carries RXPRD, RXSFDD or RXPHD: the"
		      " detect bits were cleared with the frame and nothing"
		      " has been received since", st_pass);

    _dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE, swing);
    st_clear = sys_status(dw);
    printf("    status after a masked clear : 0x%08" PRIx32 "\n", st_clear);
    if ((st_clear & swing) != swing)
	return REASON("a masked clear written with the pointers aligned"
		      " took (0x%08" PRIx32 "): no status write clears the"
		      " chip's own flags", st_clear);

    /* The send lands. The medium held its completion and delivers
     * nothing else meanwhile, so this is the frame leaving the air.
     */
    if (! release_tx_done(f))
	return "the held completion was not delivered and handled";
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_TXFRS, &st_txfrs))
	return REASON("no TXFRS for the held send once it was released"
		      " (status 0x%08" PRIx32 ")", st_txfrs);
    printf("    status at the completion    : 0x%08" PRIx32 "\n", st_txfrs);

    /* The driver side: the completion's pass, carrying the stale word. */
    dw1000_process_events(dw);
    st_pass2 = sys_status(dw);
    printf("    status after that pass      : 0x%08" PRIx32
	   " (%u rx_ok, %u tx_done)\n",
	   st_pass2, stale_probe.rx_ok, stale_probe.tx_done);

    if (stale_probe.rx_ok != 1)
	return REASON("rx_ok ran %u times: the completion's pass took the"
		      " stale RXFCG for a frame and read the host's buffer"
		      " out again (frame %d, first %d)", stale_probe.rx_ok,
		      stale_probe.id_again, stale_probe.id_ok);
    if (stale_probe.tx_done != 1)
	return REASON("tx_done ran %u times, want 1", stale_probe.tx_done);

    /* And the enable is what resets the flags, as the bench has it. */
    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0)
	return REASON("dw1000_rx_start() after the completion answered %d,"
		      " not 0", rc);
    st_enabled = sys_status(dw);
    printf("    status once enabled again   : 0x%08" PRIx32 "\n", st_enabled);
    if (st_enabled & swing)
	return REASON("the receiver enable left 0x%08" PRIx32 ": it is what"
		      " resets the chip's flags", st_enabled);

    return NULL;
}

static const char *
step_stale_frame_told_apart(dw1000_t *dw, struct fx *f)
{
    /* RXAUTR clear for this step only, which is how the bench measured
     * it: the receiver that comes back by itself resets the flags at
     * once and there is no stale word to read. The file's other steps
     * need the burst, and the burst needs RXAUTR.
     */
    g_config->rxauto = 0;
    const char *why = step_stale_frame_told_apart_body(dw, f);
    g_config->rxauto = 1;

    stale_probe.active = false;
    fx_lock(f)->hold_for_step = false;
    fx_unlock(f);

    return why;
}


/* The frame whose LDE run a TRXOFF cut.
 *
 * DW1000.md, "A TRXOFF between RXFCG and LDEDONE leaves the frame
 * without its timestamp, and the IC pointer where it was" (5 of 4482
 * and 11 of 4415 deliveries over two duplex soaks). UM 7.2.17 has
 * LDEDONE say "LDE processing done" and UM table 7 swings it with
 * RXDFR, RXFCG and RXFCE; the LDE is what writes RX_TIME, and UM
 * 4.3.2 moves ICRBP for a frame with a good CRC. A
 * TRXOFF that terminates a reception after its payload and CRC are in
 * and before the run leaves the frame with RXFCG and without LDEDONE:
 * RX_TIME still holds the previous frame's stamp, and ICRBP is where it
 * was. The bit never comes afterwards, so there is nothing for the
 * driver to wait for and it waits for nothing: 46 waits of up to 1 ms,
 * 0 of them ever seeing the bit.
 *
 * A receive plan's lde_delay is what makes the window reachable here:
 * it gives the run a length so that a TRXOFF has somewhere to fall
 * inside it. One step, for what the driver does with such a frame.
 *
 * What the driver does is report it through rx_error and offer no
 * payload for it. A survey of every consumer found none
 * that tests LDEDONE in its rx_ok, and in SPANK the status word never
 * reaches the place the timestamp is read, so a frame handed over
 * as a good one is a wrong distance or clock offset in every ranging
 * host and nothing says so. The status word rx_error is handed is the
 * one the pass was entered with, RXFCG set and LDEDONE clear beside a
 * detect bit, which is what a host that wants to count these tests.
 *
 * What the step falsifies is that re-route: with the cut left to the
 * good-frame branch the frame reaches rx_ok and no rx_error runs, and
 * the two assertions below on those two counts both fail.
 */

/* The run is timed on the model's clock from the reception. The sim's
 * clock stands until the step moves it, so the run is not due until the
 * step moves the clock past it: LDEDONE cannot stand at RXFCG, and the
 * TRXOFF falls inside the run however long the host takes.
 */
#define LDE_RUN_LONG_US         20000

static const char *
step_lde_cut_frame_is_an_error_body(dw1000_t *dw, struct fx *f)
{
    const uint64_t run    = DW1000_TX_DELAYED_US(LDE_RUN_LONG_US);
    const uint32_t good   = DW1000_MSK_SYS_STATUS_ALL_RX_GOOD;
    const uint32_t detect = DW1000_FLG_SYS_STATUS_RXPRD  |
			    DW1000_FLG_SYS_STATUS_RXSFDD |
			    DW1000_FLG_SYS_STATUS_RXPHD;
    unsigned    first, second;
    int         host, ic, host_before, ic_before;
    uint32_t    st_frame, st_off, st_pass;
    uint64_t    stamp;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    memset(&lde_probe, 0, sizeof(lde_probe));

    /* The run, armed so that the TRXOFF below falls inside it: that is
     * the cut, which is the case the driver has to report without
     * toggling.
     */
    dw1000_emulation_rx_default(g_emulation,
	&(struct dw1000_emulation_rx_plan){
	    .lde_delay = DW1000_TX_DELAYED_US(LDE_RUN_LONG_US) });

    first = fx_counts(f).sent;

    lde_probe.active = true;

    if (! deliver_and_catch(dw, f, DW1000_FLG_SYS_STATUS_RXFCG, &st_frame))
	return REASON("no RXFCG for the frame once handled"
		      " (status 0x%08" PRIx32 ")", st_frame);
    printf("    status at RXFCG            : 0x%08" PRIx32 "\n", st_frame);

    if (st_frame & DW1000_FLG_SYS_STATUS_LDEDONE)
	return REASON("LDEDONE is already set at RXFCG (0x%08" PRIx32 "),"
		      " with the run not yet due", st_frame);
    buffer_pointers(dw, &host_before, &ic_before);
    if (host_before != ic_before)
	return REASON("HSRBP is %d and ICRBP is %d before LDEDONE",
		      host_before, ic_before);

    /* The cut. dw1000_txrx_idle() and not dw1000_txrx_off(): the TRXOFF
     * is the same one, and it is the one the driver's own send path
     * issues (dw1000_tx_send() through _dw1000_tx_idle()), but
     * dw1000_txrx_off() clears ALL_RX_GOOD with it and takes the frame's
     * RXPRD, RXSFDD and RXPHD away. The pass would then read RXFCG with
     * the pointers aligned and no detect bit, which is the stale word of
     * DW1000.md, "With the buffer pointers aligned", and the strip above
     * the good-frame branch would eat it: nothing to report, and nothing
     * to test. A host that means to keep the frame it has been told
     * about uses this call, which is what its @details says.
     */
    dw1000_txrx_idle(dw);
    st_off = sys_status(dw);
    printf("    status after the TRXOFF    : 0x%08" PRIx32 "\n", st_off);
    if (st_off & DW1000_FLG_SYS_STATUS_LDEDONE)
	return REASON("LDEDONE came up across the TRXOFF (0x%08" PRIx32 "),"
		      " issued with the run not yet due: the run was not"
		      " cut", st_off);

    /* The clock then runs through the whole run: a run that was not
     * cut would complete here.
     */
    advance(f, run);
    st_off = sys_status(dw);
    if (st_off & DW1000_FLG_SYS_STATUS_LDEDONE)
	return REASON("LDEDONE came up once the cut run's time had passed"
		      " (0x%08" PRIx32 "): the run was not cancelled", st_off);

    dw1000_process_events(dw);
    st_pass = sys_status(dw);
    buffer_pointers(dw, &host, &ic);
    printf("    status after the pass      : 0x%08" PRIx32
	   " (HSRBP %d, ICRBP %d)\n", st_pass, host, ic);
    printf("    the word rx_error got      : 0x%08" PRIx32 "\n",
	   lde_probe.st_error);

    if (lde_probe.rx_ok != 0)
	return REASON("rx_ok ran %u times for the cut frame, want 0: the"
		      " frame has no timestamp of its own and no consumer"
		      " tests LDEDONE, so it is not offered as a good one",
		      lde_probe.rx_ok);
    if (lde_probe.rx_error != 1)
	return REASON("rx_error ran %u times for the cut frame, want 1",
		      lde_probe.rx_error);
    if (! (lde_probe.st_error & DW1000_FLG_SYS_STATUS_RXFCG))
	return REASON("rx_error was handed 0x%08" PRIx32 " with RXFCG clear:"
		      " the pass must hand over the word it was entered"
		      " with, not the one it stripped", lde_probe.st_error);
    if (lde_probe.st_error & DW1000_FLG_SYS_STATUS_LDEDONE)
	return REASON("rx_error was handed 0x%08" PRIx32 " with LDEDONE set:"
		      " RXFCG beside a clear LDEDONE is the whole mark of a"
		      " cut run", lde_probe.st_error);
    if (! (lde_probe.st_error & detect))
	return REASON("rx_error was handed 0x%08" PRIx32 " with no detect"
		      " bit: without one the word is the stale aligned"
		      " record and no frame at all", lde_probe.st_error);
    if ((host != ic) || (host != host_before) || (ic != ic_before))
	return REASON("the pass left HSRBP at %d and ICRBP at %d, and they"
		      " were %d and %d before it: ICRBP never moved, so"
		      " nothing may move HSRBP either",
		      host, ic, host_before, ic_before);
    /* The bits the pass could take away are gone: the drop clears the
     * detect bits and LDEDONE, which are single instances. RXFCG and
     * RXDFR are not among them and are not expected to be: with the two
     * pointers on one buffer they read as the chip's own record of its
     * last reception, which no status write clears and which the next
     * receiver enable resets (DW1000.md, "With the buffer pointers
     * aligned, the swinging status bits are the chip's flags, not the
     * buffer's"; modelled in port/emulation, dw/osal/src/status.c,
     * e_rx_live_set_locked()). What that leaves in SYS_STATUS
     * is exactly the stale aligned word the driver's own strip
     * discards, RXFCG with no detect bit beside it, and the two further
     * passes below are what show it discarded.
     */
    if (st_pass & (good & ~(DW1000_FLG_SYS_STATUS_RXFCG |
			    DW1000_FLG_SYS_STATUS_RXDFR)))
	return REASON("0x%08" PRIx32 " still carries a detect bit or"
		      " LDEDONE after the pass: the drop takes the bits"
		      " that are the frame's own", st_pass);

    /* And the next frame is a frame like any other. */
    dw1000_emulation_rx_default(g_emulation, NULL);

    second = fx_counts(f).sent;

    /* deliver() runs the dw1000_rx_start() this needs: the error route
     * re-arms nothing on its own, no more than it does after an RXPHE,
     * and the host asks for the receiver as it always does.
     */
    if ((why = deliver(dw, f)) != NULL)
	return why;
    stamp = fx_counts(f).last_rx_stamp;
    dw1000_process_events(dw);

    /* The first rx_ok of the step, the cut frame having had none. */
    if (lde_probe.rx_ok != 1)
	return REASON("rx_ok ran %u times over the two frames, want 1",
		      lde_probe.rx_ok);
    if (lde_probe.id_first != (int)second)
	return REASON("rx_ok was handed frame %d, want %u: the cut frame"
		      " (%u) was delivered after all",
		      lde_probe.id_first, second, first);
    if (! (lde_probe.st_first & DW1000_FLG_SYS_STATUS_LDEDONE))
	return REASON("the second frame reached rx_ok as 0x%08" PRIx32
		      " with LDEDONE clear", lde_probe.st_first);
    if (lde_probe.rmarker_first != stamp)
	return REASON("the second frame's rx_ok read RX_TIME 0x%010" PRIx64
		      ", and the medium stamped it 0x%010" PRIx64,
		      lde_probe.rmarker_first, stamp);
    if (lde_probe.rx_error != 1)
	return REASON("rx_error ran %u times over the two frames, want 1",
		      lde_probe.rx_error);

    dw1000_process_events(dw);
    dw1000_process_events(dw);
    if (lde_probe.rx_ok != 1)
	return REASON("rx_ok ran %u times over two further passes, the"
		      " second being frame %d", lde_probe.rx_ok,
		      lde_probe.id_later);
    if (lde_probe.rx_error != 1)
	return REASON("rx_error ran %u times over two further passes",
		      lde_probe.rx_error);

    return NULL;
}

static const char *
step_lde_cut_frame_is_an_error(dw1000_t *dw, struct fx *f)
{
    g_config->rxauto = 0;
    const char *why = step_lde_cut_frame_is_an_error_body(dw, f);
    g_config->rxauto = 1;

    lde_probe.active = false;
    dw1000_emulation_rx_default(g_emulation, NULL);

    return why;
}

/* A TRXOFF that lands after the model's thread has found the LDE run
 * due and before it runs it.
 *
 * The thread runs what is due in the hold that finds it due, so the cut
 * of the step above has two places to fall: before the run comes due,
 * and between the thread finding it due and running it. In both, the
 * TRXOFF disarms the slot and the thread must then find nothing to run.
 * dw1000_emulation_timer_hold() keeps the second place open so the
 * TRXOFF lands in it every time. A run that completes anyway
 * writes LDEDONE, the frame's RX_TIME and moves ICRBP after the cut,
 * and a host is then shown a timestamp for a frame the chip dropped.
 *
 * What the action did is read only once it has run: the model counts
 * the actions its thread completes, and the step waits for that count
 * to move past the held one. A sleep instead would read the registers
 * before a thread scheduled late had done anything, and pass whatever
 * the action then went on to write.
 *
 * Both steps run on the wire node (g_wire), in real time: the hold is the
 * live runtime's, on its deadline thread, as exchange.c uses it. The
 * deadline comes due as real time reaches it, and the thread is held from
 * then until the step lets it go.
 */
#define LDE_RUN_SHORT_US        1000

/* Let the held deadline go, and wait for its action to have run. */
static bool
release_held_action(void)
{
    unsigned ran = dw1000_emulation_timer_actions(g_wire);

    dw1000_emulation_timer_hold(g_wire, false);
    return dw1000_emulation_timer_wait_actions(g_wire, ran + 1,
					       HOLD_WAIT_MS);
}

static const char *
step_trxoff_cancels_lde_on_its_way_body(dw1000_t *dw, struct fx_wire *w)
{
    uint8_t     frame[FX_BURST_FRAME_LEN];
    size_t      len;
    int         host, ic, host_before, ic_before;
    uint32_t    st_frame, st_after;
    const char *why;

    if ((why = restart(dw, NULL)) != NULL)
	return why;

    dw1000_emulation_rx_default(g_wire,
	&(struct dw1000_emulation_rx_plan){
	    .lde_delay = DW1000_TX_DELAYED_US(LDE_RUN_SHORT_US) });
    dw1000_emulation_timer_hold(g_wire, true);

    /* The frame, the answer to the receiver enable; its landing is the
     * edge its RXFCG raises.
     */
    if (! wire_irq_clear())
	return REASON("the wire node's edges did not drain within %d ms",
		      EVENT_TIMEOUT_MS);
    len = fx_burst_frame(frame, 0);
    fx_wire_queue_rx(w, frame, len);
    dw1000_rx_start(dw, DW1000_RX_IMMEDIATE | DW1000_RX_NO_DBLBUFF_SYNC);
    if (! wire_frame_landed() ||
	! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st_frame)) {
	st_frame = sys_status(dw);
	return REASON("no RXFCG for the frame once handled"
		      " (status 0x%08" PRIx32 ")", st_frame);
    }

    /* The run comes due in real time: the thread takes it and is held. */
    if (! dw1000_emulation_timer_wait_held(g_wire, HOLD_WAIT_MS))
	return REASON("the model's thread took no deadline within %d ms"
		      " of RXFCG: the LDE run never came due", HOLD_WAIT_MS);

    /* The run is taken and waiting: nothing of it is written yet. */
    st_frame = sys_status(dw);
    buffer_pointers(dw, &host_before, &ic_before);
    printf("    status, run held           : 0x%08" PRIx32
	   " (HSRBP %d, ICRBP %d)\n", st_frame, host_before, ic_before);
    if (st_frame & DW1000_FLG_SYS_STATUS_LDEDONE)
	return REASON("LDEDONE is set while the run is held (0x%08" PRIx32
		      "): the hold is not in the gap", st_frame);

    /* The cut, as in the step above, then the run let go. */
    dw1000_txrx_idle(dw);
    if (! release_held_action())
	return REASON("the held LDE run's action did not run within %d ms"
		      " of its release", HOLD_WAIT_MS);

    st_after = sys_status(dw);
    buffer_pointers(dw, &host, &ic);
    printf("    status, run let go         : 0x%08" PRIx32
	   " (HSRBP %d, ICRBP %d)\n", st_after, host, ic);
    if (st_after & DW1000_FLG_SYS_STATUS_LDEDONE)
	return REASON("LDEDONE came up after the TRXOFF (0x%08" PRIx32 "):"
		      " a run already on its way was not cancelled",
		      st_after);
    if ((host != host_before) || (ic != ic_before))
	return REASON("HSRBP %d and ICRBP %d after the run was let go, and"
		      " they were %d and %d before the TRXOFF: the cut run"
		      " moved the IC pointer", host, ic, host_before,
		      ic_before);
    return NULL;
}

/* A frame arriving while the previous frame's LDE run is still pending:
 * a receive plan whose lde_delay is longer than the gap between two
 * frames, double buffered with RXAUTR. The second frame is dropped and
 * the first completes with its own values: its payload in the buffer,
 * its plan's FP_INDEX at LDEDONE, one ICRBP move and no RXOVRR (UM 4.3.5
 * raises an overrun only with both buffers held). The sim's clock
 * stands while the burst lands, so its two frames both land inside the
 * first frame's run.
 */
#define LDE_FIRST_FP_INDEX      0x111
#define LDE_SECOND_FP_INDEX     0x222

static const char *
step_frame_during_lde_dropped_body(dw1000_t *dw, struct fx *f)
{
    const uint64_t run = DW1000_TX_DELAYED_US(LDE_RUN_LONG_US);
    unsigned    first;
    int         id, host, ic, host_before, ic_before;
    uint16_t    fp_index;
    uint32_t    st;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    dw1000_emulation_rx_next(g_emulation,
	&(struct dw1000_emulation_rx_plan){
	    .lde_delay = run, .diag.fp_index = LDE_FIRST_FP_INDEX });
    dw1000_emulation_rx_next(g_emulation,
	&(struct dw1000_emulation_rx_plan){
	    .lde_delay = run, .diag.fp_index = LDE_SECOND_FP_INDEX });

    first = fx_counts(f).sent;
    buffer_pointers(dw, &host_before, &ic_before);

    start_burst(dw, f, 2);
    if (!frames_landed(f))
	return "the two frames the medium was asked for were not handled";

    id = buffered_frame_id(dw);
    if (id != (int)first)
	return REASON("the buffer holds frame %d during the first frame's"
		      " LDE run, want %u: the second frame overwrote it",
		      id, first);

    advance(f, run);
    st = sys_status(dw);
    buffer_pointers(dw, &host, &ic);
    fp_index = _dw1000_reg_read16(dw, DW1000_REG_RX_TIME,
				  DW1000_OFF_RX_TIME_FP_INDEX);
    printf("    status after the run       : 0x%08" PRIx32
	   " (HSRBP %d, ICRBP %d, FP_INDEX 0x%03x)\n", st, host, ic,
	   (unsigned)fp_index);

    if (!(st & DW1000_FLG_SYS_STATUS_LDEDONE))
	return REASON("no LDEDONE once the first frame's run was due"
		      " (0x%08" PRIx32 "): its run was replaced", st);
    if (fp_index != LDE_FIRST_FP_INDEX)
	return REASON("FP_INDEX is 0x%03x at LDEDONE, want the first"
		      " frame's 0x%03x", (unsigned)fp_index,
		      LDE_FIRST_FP_INDEX);
    if (st & DW1000_FLG_SYS_STATUS_RXOVRR)
	return REASON("RXOVRR stands (0x%08" PRIx32 ") with one buffer"
		      " held", st);
    if ((host != host_before) || (ic == ic_before))
	return REASON("HSRBP %d and ICRBP %d after the run, from %d and"
		      " %d: want one ICRBP move, for the first frame",
		      host, ic, host_before, ic_before);
    if ((id = buffered_frame_id(dw)) != (int)first)
	return REASON("the host's buffer holds frame %d after the run,"
		      " want %u", id, first);

    /* The run's second length: the dropped frame armed nothing. */
    advance(f, run);
    buffer_pointers(dw, &host, &ic);
    if (ic == ic_before)
	return REASON("ICRBP moved again (%d) a run later: the dropped"
		      " frame completed after all", ic);
    return NULL;
}

static const char *
step_frame_during_lde_dropped(dw1000_t *dw, struct fx *f)
{
    const char *why = step_frame_during_lde_dropped_body(dw, f);

    dw1000_txrx_off(dw);
    return why;
}

static const char *
step_trxoff_cancels_lde_on_its_way(dw1000_t *dw, struct fx_wire *w)
{
    g_wire_config->rxauto = 0;
    const char *why = step_trxoff_cancels_lde_on_its_way_body(dw, w);
    g_wire_config->rxauto = 1;

    dw1000_emulation_timer_hold(g_wire, false);
    dw1000_emulation_rx_default(g_wire, NULL);

    return why;
}

/* The same gap, for the frame wait timeout: a receive with RX_FWTO set
 * cancelled by a TRXOFF after the model's thread has found its timeout
 * due, and an untimed receive enabled at once in its place. Both
 * sessions read RX in the model's state, so only the disarmed slot
 * tells the thread that the timed receive is gone. A timeout that
 * fires anyway raises RXRFTO in the new session and turns its receiver
 * off: a host listening with no timeout set stops hearing anything.
 */
#define RX_FWTO_SHORT_UNITS     1000    /* of about 1.026 us */

static const char *
step_trxoff_cancels_rxto_on_its_way(dw1000_t *dw)
{
    const char *why;
    uint32_t    st;
    unsigned    pmsc;

    if ((why = restart(dw, NULL)) != NULL)
	return why;

    dw1000_rx_set_timeout(dw, RX_FWTO_SHORT_UNITS);
    dw1000_emulation_timer_hold(g_wire, true);
    dw1000_rx_start(dw, DW1000_RX_IMMEDIATE | DW1000_RX_NO_DBLBUFF_SYNC);

    /* The timeout comes due in real time: the thread takes it and is
     * held.
     */
    if (! dw1000_emulation_timer_wait_held(g_wire, HOLD_WAIT_MS)) {
	why = REASON("the model's thread took no deadline within %d ms:"
		     " the frame wait timeout never came due", HOLD_WAIT_MS);
	goto done;
    }

    /* The cut, a fresh untimed session, then the timeout let go. */
    dw1000_txrx_off(dw);
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_start(dw, DW1000_RX_IMMEDIATE | DW1000_RX_NO_DBLBUFF_SYNC);
    if (! release_held_action()) {
	why = REASON("the held timeout's action did not run within %d ms"
		     " of its release", HOLD_WAIT_MS);
	goto done;
    }

    st   = sys_status(dw);
    pmsc = pmsc_state(dw);
    printf("    status, timeout let go     : 0x%08" PRIx32
	   " (PMSC_STATE %u)\n", st, pmsc);
    if ((st & DW1000_FLG_SYS_STATUS_RXRFTO) || (pmsc != 5))
	why = REASON("the cancelled receive's timeout fired into the new"
		     " one (status 0x%08" PRIx32 ", PMSC_STATE %u, want 5)",
		     st, pmsc);

done:
    dw1000_emulation_timer_hold(g_wire, false);
    dw1000_txrx_off(dw);
    dw1000_rx_set_timeout(dw, 0);
    return why;
}


#if DW1000_WITH_PROPRIETARY_LONG_FRAME
/* Errata 1.4 3.2 (RX-1): a long transmit while a frame is held.
 *
 * "The 129th octet (i.e. buffer offset index[128]) of the second RX
 * buffer ... gets corrupted when the user writes TX data at offsets
 * greater than index 127, and issues a TX send command, before reading
 * the received frame." The send functions refuse that send rather than
 * corrupt the held frame.
 *
 * This step exists only in a long frame build, and that is the finding
 * as much as the guard is: without proprietary long frames
 * dw1000_tx_get_frame_maxsize() is 127, the largest payload is 125, and
 * no host can write past TX index 124 however hard it tries. The
 * erratum is unreachable in the configuration everything here ships in.
 */
static const char *
step_errata_rx1(dw1000_t *dw, struct fx *f)
{
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    if ((why = deliver(dw, f)) != NULL)
	return why;

    memset(&rx_probe, 0, sizeof(rx_probe));
    rx_probe.active   = true;
    rx_probe.rx1_mode = true;
    bool processed    = dw1000_process_events(dw);
    rx_probe.active   = false;

    if (! processed || ! rx_probe.called)
	return "the rx_ok callback never ran, so nothing was held";

    if (rx_probe.rx1_long_rc != DW1000_TX_ERR_BUFFER_HELD)
	return REASON("a 129 byte payload while a frame was held answered"
		      " %d, not DW1000_TX_ERR_BUFFER_HELD (%d): that write"
		      " reaches TX index 128",
		      rx_probe.rx1_long_rc, DW1000_TX_ERR_BUFFER_HELD);
    if (rx_probe.rx1_short_rc != 0)
	return REASON("a 128 byte payload was refused while a frame was"
		      " held (%d): the guard is one byte too eager",
		      rx_probe.rx1_short_rc);
    if (rx_probe.rx1_huge_rc != DW1000_TX_ERR_FRAME_SIZE)
	return REASON("a payload past TX_BUFFER while a frame was held"
		      " answered %d, not DW1000_TX_ERR_FRAME_SIZE (%d): a"
		      " frame no build can carry is not a held buffer",
		      rx_probe.rx1_huge_rc, DW1000_TX_ERR_FRAME_SIZE);
#if DW1000_WITH_SPI_COUNT
    /* Refused before any of its octets reach TX_BUFFER: the erratum is a
     * write past index 127, and a refusal after the write leaves it
     * there for the next accepted send to complete. */
    if (rx_probe.rx1_long_octets >= 129)
	return REASON("the refused 129 byte send put %" PRIu32 " octets on"
		      " the bus: its payload was written before the"
		      " refusal", rx_probe.rx1_long_octets);
    if (rx_probe.rx1_longv_rc != DW1000_TX_ERR_BUFFER_HELD)
	return REASON("a 129 byte sendv while a frame was held answered %d,"
		      " not DW1000_TX_ERR_BUFFER_HELD", rx_probe.rx1_longv_rc);
    if (rx_probe.rx1_longv_octets >= 129)
	return REASON("the refused 129 byte sendv put %" PRIu32 " octets on"
		      " the bus: its payload was written before the"
		      " refusal", rx_probe.rx1_longv_octets);
#endif
    return NULL;
}

#endif

#if DW1000_WITH_SPI_COUNT && DW1000_WITH_EXTENDED_SEND
/* An extended send its arguments alone refuse writes none of its frame:
 * the lead of either attempt (DW1000_TX_ERR_LEAD) and the offset of
 * the embedded timestamp (DW1000_TX_ERR_TIMESTAMP) are known before
 * TX_FCTRL and TX_BUFFER, and a refusal after them costs the host the
 * whole frame on the bus for nothing. Counted in octets: a refused send
 * of 100 octets puts fewer than 100 on the bus.
 */
static const char *
step_extended_refusal_writes_nothing(dw1000_t *dw, struct fx *f)
{
    static uint8_t frame[100];
    const int	   mode = DW1000_TX_DELAYED_EMBED_TIMESTAMP		   |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN |
			  DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT	   |
			  DW1000_TX_DELAYED_DELAY;
    const char	  *why;
    uint32_t	   o0, o1;
    int		   rc;

    if ((why = restart(dw, f)) != NULL)
	return why;
    dw1000_txrx_off(dw);
    memset(frame, 0x44, sizeof(frame));

    /* No lead: a delay of 0 is no delay at all */
    dw1000_spi_count_get(dw, &o0, NULL);
    rc = dw1000_tx_extended_send(dw, frame, sizeof(frame), mode,
				 (size_t)4, (uint32_t)0);
    dw1000_spi_count_get(dw, &o1, NULL);
    if (rc != DW1000_TX_ERR_LEAD)
	return REASON("an extended send with a lead of 0 answered %d, not"
		      " DW1000_TX_ERR_LEAD (%d)", rc, DW1000_TX_ERR_LEAD);
    if ((o1 - o0) >= sizeof(frame))
	return REASON("the extended send refused for its lead put %" PRIu32
		      " octets on the bus: its frame was written before"
		      " the refusal", o1 - o0);

    /* A timestamp that does not fit inside the frame, the lead a good
     * one: twice the preamble airtime */
    dw1000_spi_count_get(dw, &o0, NULL);
    rc = dw1000_tx_extended_send(dw, frame, sizeof(frame), mode,
				 sizeof(frame) - 4,
				 2 * dw1000_tx_get_preamble_airtime(dw));
    dw1000_spi_count_get(dw, &o1, NULL);
    if (rc != DW1000_TX_ERR_TIMESTAMP)
	return REASON("an extended send with its timestamp past the frame's"
		      " end answered %d, not DW1000_TX_ERR_TIMESTAMP (%d)",
		      rc, DW1000_TX_ERR_TIMESTAMP);
    if ((o1 - o0) >= sizeof(frame))
	return REASON("the extended send refused for its offset put %"
		      PRIu32 " octets on the bus: its frame was written"
		      " before the refusal", o1 - o0);

    /* A good lead and a retry lead the chip could never honour: the
     * retry's lead is as much an argument as the first attempt's */
    dw1000_spi_count_get(dw, &o0, NULL);
    rc = dw1000_tx_extended_send(dw, frame, sizeof(frame),
				 mode | DW1000_TX_DELAYED_RETRY_DELAY,
				 (size_t)4,
				 2 * dw1000_tx_get_preamble_airtime(dw),
				 (uint32_t)1);
    dw1000_spi_count_get(dw, &o1, NULL);
    if (rc != DW1000_TX_ERR_LEAD)
	return REASON("an extended send with a retry lead of 1 tick"
		      " answered %d, not DW1000_TX_ERR_LEAD (%d)",
		      rc, DW1000_TX_ERR_LEAD);
    if ((o1 - o0) >= sizeof(frame))
	return REASON("the extended send refused for its retry lead put %"
		      PRIu32 " octets on the bus: its frame was written"
		      " before the refusal", o1 - o0);
    return NULL;
}
#endif

#if DW1000_WITH_PROPRIETARY_LONG_FRAME
/* The model's CRC (port/emulation/dw/osal/src/core.c), for a long frame
 * with a good FCS. */
uint16_t e_crc16_ccitt(const uint8_t *src, size_t len);

/* A long frame (RX1_FRAME_LEN octets, octet i holding i & 0xff, a good
 * FCS) landed in the second buffer, set 1, which Errata 1.4 3.2 (RX-1)
 * corrupts: a first frame into set 0 is released (HRBPT), the host is
 * then on set 1, and the long frame lands there, unreported and unread.
 * NULL, or why the premise did not arise.
 */
#define RX1_FRAME_LEN   200

static const char *
rx1_long_frame_in_set1(dw1000_t *dw, struct fx *f)
{
    static uint8_t frame[RX1_FRAME_LEN];
    int         host, ic;
    uint32_t    st;
    uint16_t    fcs;
    const char *why;

    if ((why = deliver(dw, f)) != NULL)
	return why;
    clear_rx_status(dw);
    hrbpt(dw);

    for (size_t i = 0 ; i < RX1_FRAME_LEN - 2 ; i++)
	frame[i] = (uint8_t)i;
    fcs = e_crc16_ccitt(frame, RX1_FRAME_LEN - 2);
    frame[RX1_FRAME_LEN - 2] = (uint8_t)(fcs & 0xff);
    frame[RX1_FRAME_LEN - 1] = (uint8_t)(fcs >> 8);
    fx_deliver(f, 0, frame, sizeof(frame), false);
    fx_quiet(f);

    st = sys_status(dw);
    buffer_pointers(dw, &host, &ic);
    if (!(st & DW1000_FLG_SYS_STATUS_RXFCG) || (host != 1) || (ic != 0))
	return REASON("the long frame is not held in set 1 (SYS_STATUS"
		      " 0x%08" PRIx32 ", HSRBP %d, ICRBP %d)", st, host, ic);
    return NULL;
}

/* RX_BUFFER octet 128 in the set the host is on. */
static uint8_t
rx1_octet128(dw1000_t *dw)
{
    uint8_t b = 0;
    _dw1000_reg_read(dw, DW1000_REG_RX_BUFFER, 128, &b, 1);
    return b;
}

/* Errata 1.4 3.2 (RX-1), the model: "The 129th octet (i.e. buffer offset
 * index[128]) of the second RX buffer ... gets corrupted when the user
 * writes TX data at offsets greater than index 127, and issues a TX send
 * command, before reading the received frame." Register writes, no
 * driver send: a send command after a TX write that stops at index 127
 * leaves the octet; one after a write reaching index 128 changes it.
 */
static const char *
step_errata_rx1_model(dw1000_t *dw, struct fx *f)
{
    static uint8_t data[130];
    uint8_t     got;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;
    if ((why = rx1_long_frame_in_set1(dw, f)) != NULL)
	return why;
    memset(data, 0x33, sizeof(data));

    /* TX data up to index 127: a send command corrupts nothing */
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
			DW1000_FLG_SYS_CTRL_TRXOFF);
    _dw1000_reg_write(dw, DW1000_REG_TX_BUFFER, 0, data, 128);
    dw1000_tx_fctrl(dw, 130, 0, DW1000_TX_IMMEDIATE);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
			DW1000_FLG_SYS_CTRL_TXSTRT);
    fx_quiet(f);

    /* TX data at index 128: the next send command corrupts octet 128 */
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
			DW1000_FLG_SYS_CTRL_TRXOFF);
    _dw1000_reg_write(dw, DW1000_REG_TX_BUFFER, 0, data, 130);
    dw1000_tx_fctrl(dw, 132, 0, DW1000_TX_IMMEDIATE);
    _dw1000_reg_write32(dw, DW1000_REG_SYS_CTRL, DW1000_OFF_NONE,
			DW1000_FLG_SYS_CTRL_TXSTRT);
    fx_quiet(f);

    got = rx1_octet128(dw);
    dw1000_txrx_off(dw);
    if (got == 128)
	return "RX_BUFFER octet 128 of the second buffer is intact after a"
	       " send command following a TX write past index 127";
    return NULL;
}

/* Errata 1.4 3.2 (RX-1), before the pass: a frame has landed and no
 * dw1000_process_events() has reported it, so the driver holds nothing
 * (rx_held is the pass's own) while the chip holds, in its second
 * buffer, a frame the host has not read. A 200 octet send then reaches
 * TX index 128 just the same, and must be refused just the same, the
 * held frame's octet 128 intact (step_errata_rx1_model() shows the
 * model corrupts it otherwise).
 */
static const char *
step_errata_rx1_unreported(dw1000_t *dw, struct fx *f)
{
    static uint8_t big[200];
    const char *why;
    uint8_t     got;

    if ((why = restart(dw, f)) != NULL)
	return why;
    if ((why = rx1_long_frame_in_set1(dw, f)) != NULL)
	return why;
    if (dw->rx_held)
	return "rx_held is set with no pass run: not the unreported case";

    memset(big, 0x33, sizeof(big));
    const int rc = dw1000_tx_send(dw, big, sizeof(big), DW1000_TX_IMMEDIATE);
    fx_quiet(f);
    got = rx1_octet128(dw);
    dw1000_txrx_off(dw);
    if (rc != DW1000_TX_ERR_BUFFER_HELD)
	return REASON("a 200 byte payload with an unreported frame standing"
		      " answered %d, not DW1000_TX_ERR_BUFFER_HELD (%d):"
		      " that write reaches TX index 128",
		      rc, DW1000_TX_ERR_BUFFER_HELD);
    if (got != 128)
	return REASON("the held frame's octet 128 reads 0x%02x, not 0x80:"
		      " corrupted (errata RX-1)", got);
    return NULL;
}
#endif


/*----------------------------------------------------------------------*/
/* Harness                                                              */
/*----------------------------------------------------------------------*/

/* The carrier integrator is not in the swinging set (UM table 7), so a
 * frame that lands in the other buffer while rx_ok reads this one out
 * overwrites it. The driver samples it in the pass, as it does
 * DRX_RXPACC_NOSAT, and what rx_ok is handed must be this frame's.
 *
 * Two values the model reports for two frames, the first negative so
 * the 21-bit sign extension is exercised: rx_ok of the first asks for
 * the second and waits for it, then reads the integrator again. The
 * live register must by then hold the second value (else the step proves
 * nothing), and the driver must still report the first, converted by
 * UM 7.2.40.11 with this file's radio, channel 5 at 6.8 Mbps. The pass
 * after it must report the second.
 *
 * Run with rxauto clear, the one configuration in which the chip's
 * integrator can be read at all (RXAUTR clears it: DW1000.md); the
 * driver re-enables early itself, double buffered, which is what lets
 * the second frame land during rx_ok. With rxauto set again the drift
 * must be NAN, not a 0 that reads as no offset.
 */
static const char *
carrier_integrator_is_the_frames(dw1000_t *dw, struct fx *f)
{
    const int32_t first  = -1000;
    const int32_t second =  2000;
    uint32_t    st;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    memset(&car_probe, 0, sizeof(car_probe));
    car_probe.next = second;

    dw1000_emulation_rx_default(g_emulation,
	&(struct dw1000_emulation_rx_plan){ .carrier_integrator = first });
    if ((why = deliver(dw, f)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st))
	return REASON("no RXFCG for the first frame once handled"
		      " (status 0x%08" PRIx32 ")", st);

    car_probe.active = true;
    dw1000_process_events(dw);
    dw1000_process_events(dw);
    car_probe.active = false;
    dw1000_emulation_rx_default(g_emulation, NULL);

    printf("    integrator: entry %" PRId32 ", after %" PRId32
	   ", live %" PRId32 ", next pass %" PRId32 "\n",
	   car_probe.cint_entry, car_probe.cint_after,
	   car_probe.cint_live, car_probe.cint_second);

    if (car_probe.rx_ok == 0)
	return "the rx_ok callback never ran for the first frame";
    if (car_probe.cint_entry != first)
	return REASON("rx_ok was handed integrator %" PRId32 ", want %" PRId32,
		      car_probe.cint_entry, first);
    if (! car_probe.next_taken)
	return "the model did not complete a second frame after"
	       " rx_ok asked for one";
    if (car_probe.cint_live != second)
	return REASON("the live register holds %" PRId32 ", want %" PRId32
		      ": the second frame did not overwrite it, and the step"
		      " proves nothing", car_probe.cint_live, second);
    if (car_probe.cint_after != first)
	return REASON("once the second frame was in, rx_ok was handed %"
		      PRId32 ", the next frame's, want %" PRId32,
		      car_probe.cint_after, first);

    /* -Cint * 2^-17 / (2 * 1024 / 998.4e6) / 6489.6e6 */
    double want = -(double)first / 131072.0 / (2.0 * 1024.0 / 998.4e6)
		  / 6489.6e6;
    /* Written so that a NAN fails it rather than passing: every
     * comparison with a NAN is false. */
    if (! (fabs(car_probe.drift - want) <= 1e-15))
	return REASON("dw1000_rx_get_carrier_drift() gave %.6e, want %.6e",
		      car_probe.drift, want);
    if (! (car_probe.drift > 0.0))
	return "a negative integrator (local slower) gave a non-positive"
	       " drift: the sign is not the time tracking's";

    if (car_probe.rx_ok < 2)
	return "the pass after it never reported the second frame";
    if (car_probe.cint_second != second)
	return REASON("the second frame was handed %" PRId32 ", want %" PRId32,
		      car_probe.cint_second, second);

    return NULL;
}

/* The step proper runs with rxauto clear from start to finish: the
 * driver reads the flag at call time, through the config it keeps a
 * pointer to, so clearing it for the restart alone would leave every
 * drift in the step NAN. Restored on every path, then the NAN itself
 * is asked for, rxauto set and double buffered.
 */
static const char *
step_carrier_integrator_is_the_frames(dw1000_t *dw, struct fx *f)
{
    const char *why;

    g_config->rxauto = 0;
    why = carrier_integrator_is_the_frames(dw, f);
    g_config->rxauto = 1;
    if (why != NULL)
	return why;

    if ((why = restart(dw, f)) != NULL)
	return why;
    if (! isnan(dw1000_rx_get_carrier_drift(dw)))
	return "with rxauto set, double buffered, the carrier drift is a"
	       " number, not NAN";
    return NULL;
}

/* DRX_RXPACC_NOSAT under RXAUTR: the chip's own re-enable clears it, or a
 * reception since writes its own, before a pass can read it (DW1000.md),
 * so with rxauto set, double buffered, the driver reports it lost, 0,
 * whatever the register holds. The model leaves the plan's value in the
 * register either way, so a driver that read it would hand it over.
 * With rxauto clear the frame's own comes through. Without it the SFD
 * adjustment cannot be decided, so the power estimates are -INFINITY;
 * with it, numbers. Read inside rx_ok, while the buffer is the frame's. */
static const char *
nosat_of_one_frame(dw1000_t *dw, struct fx *f, uint16_t *got,
		   double *signal, double *firstpath)
{
    uint32_t        st;
    const char     *why;

    if ((why = restart(dw, f)) != NULL)
	return why;
    dw1000_emulation_rx_default(g_emulation,
	&(struct dw1000_emulation_rx_plan){
	    .diag = { .rxpacc = 777, .rxpacc_nosat = 777, .fp_ampl1 = 2001,
		      .fp_ampl2 = 2002, .fp_ampl3 = 2003, .cir_pwr = 1001 } });
    why = deliver(dw, f);
    if (why == NULL && ! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st))
	why = REASON("no RXFCG once handled (status 0x%08" PRIx32 ")", st);
    if (why == NULL) {
	memset(&nosat_probe, 0, sizeof(nosat_probe));
	nosat_probe.active = true;
	dw1000_process_events(dw);
	nosat_probe.active = false;
	if (nosat_probe.rx_ok == 0)
	    why = "rx_ok never ran";
	*got       = nosat_probe.nosat;
	*signal    = nosat_probe.signal;
	*firstpath = nosat_probe.firstpath;
    }
    dw1000_emulation_rx_default(g_emulation, NULL);
    return why;
}

static const char *
step_nosat_lost_under_rxauto(dw1000_t *dw, struct fx *f)
{
    uint16_t    got = 0xFFFF;
    double      sig = 0, fp = 0;
    const char *why;

    g_config->rxauto = 0;
    why = nosat_of_one_frame(dw, f, &got, &sig, &fp);
    g_config->rxauto = 1;
    if (why != NULL)
	return why;
    if (got != 777)
	return REASON("rxauto clear: rxpacc_nosat %u, want the frame's 777",
		      (unsigned)got);
    if (! (sig > -INFINITY && fp > -INFINITY))
	return REASON("rxauto clear: power estimates %g and %g, want numbers",
		      sig, fp);

    got = 0xFFFF;
    if ((why = nosat_of_one_frame(dw, f, &got, &sig, &fp)) != NULL)
	return why;
    if (got != 0)
	return REASON("rxauto set, double buffered: rxpacc_nosat %u, want 0"
		      " (lost)", (unsigned)got);
    /* Without it the SFD adjustment cannot be decided: no estimate. */
    if (! (isinf(sig) && sig < 0 && isinf(fp) && fp < 0))
	return REASON("rxauto set, double buffered: power estimates %g and"
		      " %g, want -INFINITY", sig, fp);
    return NULL;
}

/* The re-arm stamp, for the probe (dw1000_config_t::rx_rearm_stamp): set,
 * a good frame's pass enables the receiver again before rx_ok and dates
 * that enable, so rx_ok sees a stamp not before the frame's RMARKER and
 * not after its own start; clear, it sees DW1000_RX_REARM_NONE. The
 * fixture's clock stands during a pass, so the three may be equal: the
 * step proves the stamp is a system time read in order, not how long
 * after the frame it came. Run with rxauto clear, the configuration the
 * probe measures.
 */
static const char *
rx_rearm_stamp_run(dw1000_t *dw, struct fx *f, bool stamp)
{
    const uint64_t mask = (UINT64_C(1) << 40) - 1;
    uint32_t    st;
    const char *why;

    g_config->rx_rearm_stamp = stamp;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&rearm_probe, 0, sizeof(rearm_probe));
    if ((why = deliver(dw, f)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st))
	return REASON("no RXFCG once the frame was handled (status 0x%08"
		      PRIx32 ")", st);

    rearm_probe.active = true;
    dw1000_process_events(dw);
    rearm_probe.active = false;

    if (rearm_probe.rx_ok != 1)
	return REASON("rx_ok ran %u times for one frame", rearm_probe.rx_ok);
    if (! stamp) {
	if (rearm_probe.rearm != DW1000_RX_REARM_NONE)
	    return REASON("the setting clear, rx_ok saw stamp 0x%010" PRIx64
			  ", not DW1000_RX_REARM_NONE", rearm_probe.rearm);
	return NULL;
    }
    if (rearm_probe.rearm == DW1000_RX_REARM_NONE)
	return "the setting set, rx_ok saw no re-arm stamp";

    const uint64_t after  = (rearm_probe.rearm - rearm_probe.rmarker) & mask;
    const uint64_t before = (rearm_probe.now   - rearm_probe.rearm)   & mask;
    printf("    re-arm: %" PRIu64 " ticks after the RMARKER, %" PRIu64
	   " before rx_ok\n", after, before);
    if (after > mask / 2)
	return REASON("the stamp 0x%010" PRIx64 " is not after the RMARKER"
		      " 0x%010" PRIx64, rearm_probe.rearm, rearm_probe.rmarker);
    if (before > mask / 2)
	return REASON("the stamp 0x%010" PRIx64 " is after rx_ok began"
		      " (0x%010" PRIx64 ")", rearm_probe.rearm,
		      rearm_probe.now);
    return NULL;
}

static const char *
step_rx_rearm_stamp(dw1000_t *dw, struct fx *f)
{
    const char *why;

    g_config->rxauto = 0;
    why = rx_rearm_stamp_run(dw, f, true);
    if (why == NULL)
	why = rx_rearm_stamp_run(dw, f, false);
    g_config->rxauto = 1;
    g_config->rx_rearm_stamp = 0;
    return why;
}

/* A receiver enable the chip does not take, double buffered with RXAUTR
 * clear: the bench's stalled receiver (the driver in RX, the chip idle
 * for good). The frame's pass writes its in-pass RXENAB, which the model
 * drops, reads the frame out with the receiver off and toggles onto the
 * chip's buffer, which leaves the chip's stale record standing. The next
 * pass must take that record for what it says, no enable taken since,
 * and start the receiver again; without it nothing would, the end of the
 * pass enabling only from IDLE.
 */
static const char *
lost_rx_enable_body(dw1000_t *dw, struct fx *f)
{
    uint32_t    st;
    unsigned    after_frame, after_next;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&rearm_probe, 0, sizeof(rearm_probe));
    if ((why = deliver(dw, f)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st))
	return REASON("no RXFCG once the frame was handled (status 0x%08"
		      PRIx32 ")", st);

    dw1000_emulation_drop_next_rx_enable(g_emulation);
    rearm_probe.active = true;
    dw1000_process_events(dw);
    after_frame = pmsc_state(dw);
    st = sys_status(dw);
    printf("    after the frame's pass: state %d, PMSC %u, status 0x%08"
	   PRIx32 "\n", (int)dw->state, after_frame, st);
    if (rearm_probe.rx_ok != 1)
	return REASON("rx_ok ran %u times for one frame", rearm_probe.rx_ok);
    if (after_frame == 5 || after_frame == 3)
	return REASON("the dropped enable left the receiver on (PMSC %u):"
		      " the step proves nothing", after_frame);
    if (dw->state != DW1000_STATE_RX)
	return REASON("the driver is in state %d, not RX, after the frame's"
		      " pass: not the stalled case", (int)dw->state);

    dw1000_process_events(dw);
    rearm_probe.active = false;
    after_next = pmsc_state(dw);
    printf("    after the next pass   : state %d, PMSC %u, status 0x%08"
	   PRIx32 "\n", (int)dw->state, after_next, sys_status(dw));
    if (rearm_probe.rx_ok != 1)
	return REASON("rx_ok ran %u times: the stale record was reported"
		      " as a frame", rearm_probe.rx_ok);
    if (after_next != 5 && after_next != 3)
	return REASON("the pass after left the chip idle (PMSC %u) with"
		      " the driver in state %d: a lost enable stalls the"
		      " receiver for good", after_next, (int)dw->state);
    return NULL;
}

/* The next frame landing in the pass, between its receiver enable and
 * its status clear: RXAUTR clear, so the chip is idle with both buffers
 * held, and the clear must not wipe that newer frame's flags (DW1000.md,
 * "With both buffers held, a status clear of the swinging bits wipes the
 * newer frame's"). The burst asked for before the pass lands at the
 * pass's own RXENAB, which is the window. The frame must be reported by
 * the next pass, and the receiver back on after it.
 */
static const char *
frame_in_the_pass_body(dw1000_t *dw, struct fx *f)
{
    uint32_t    st;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&rearm_probe, 0, sizeof(rearm_probe));
    if ((why = deliver(dw, f)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st))
	return REASON("no RXFCG once the first frame was handled (status"
		      " 0x%08" PRIx32 ")", st);

    fx_lock(f)->burst = 1;
    fx_unlock(f);
    rearm_probe.active = true;
    dw1000_process_events(dw);
    st = sys_status(dw);
    printf("    after the first pass : rx_ok %u, PMSC %u, status 0x%08"
	   PRIx32 "\n", rearm_probe.rx_ok, pmsc_state(dw), st);
    if (rearm_probe.rx_ok != 1)
	return REASON("rx_ok ran %u times in the first pass",
		      rearm_probe.rx_ok);
    if (! frames_landed(f))
	return "the second frame never landed: the step proves nothing";

    dw1000_process_events(dw);
    rearm_probe.active = false;
    printf("    after the second pass: rx_ok %u, PMSC %u, status 0x%08"
	   PRIx32 "\n", rearm_probe.rx_ok, pmsc_state(dw), sys_status(dw));
    if (rearm_probe.rx_ok != 2)
	return REASON("the frame landed in the first pass was not reported"
		      " (rx_ok ran %u times): the pass's clear wiped it, and"
		      " the receiver is down for good (PMSC %u, state %d)",
		      rearm_probe.rx_ok, pmsc_state(dw), (int)dw->state);
    if (pmsc_state(dw) != 5 && pmsc_state(dw) != 3)
	return REASON("the receiver is not back after the second pass"
		      " (PMSC %u)", pmsc_state(dw));
    /* Both frames reported and both buffers released, the host is back
     * on the first one's buffer, whose swinging bits the first pass did
     * not clear: they went with the toggle, and hold no interrupt up. */
    st = sys_status(dw);
    if (st & (DW1000_FLG_SYS_STATUS_IRQS | DW1000_FLG_SYS_STATUS_RXFCG))
	return REASON("the status after both passes (0x%08" PRIx32 ") still"
		      " carries the first frame's flags or IRQS: the next"
		      " event raises no edge", st);
    return NULL;
}

static const char *
step_frame_in_the_pass(dw1000_t *dw, struct fx *f)
{
    g_config->rxauto = 0;
    const char *why = frame_in_the_pass_body(dw, f);
    g_config->rxauto = 1;
    rearm_probe.active = false;
    return why;
}

static const char *
step_lost_rx_enable(dw1000_t *dw, struct fx *f)
{
    g_config->rxauto = 0;
    const char *why = lost_rx_enable_body(dw, f);
    g_config->rxauto = 1;
    rearm_probe.active = false;
    return why;
}

/* Whether the driver's eight values are the model's, field by field. */
static bool
diag_is(const dw1000_rxdiag_t *got,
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

#define DIAG_FMT "rxpacc %u nosat %u fp_index %u ampl %u/%u/%u"	\
		 " noise %u cir %u"
#define DIAG_ARGS(d)							\
    (unsigned)(d).rxpacc, (unsigned)(d).rxpacc_nosat,			\
    (unsigned)(d).fp_index, (unsigned)(d).fp_ampl1,			\
    (unsigned)(d).fp_ampl2, (unsigned)(d).fp_ampl3,			\
    (unsigned)(d).std_noise, (unsigned)(d).cir_pwr

/* The eight raw receive values dw1000_rx_get_diagnostics() reads are the
 * frame's, double buffered: a first frame is given one set, and from
 * inside its rx_ok a second frame is given another and lands in the
 * other buffer. Six of the eight swing with the buffer (RX_FINFO,
 * RX_FQUAL, RX_TIME: UM table 7); DRX_RXPACC_NOSAT does not, the second
 * frame overwrites it, and the driver must hand back the value it
 * sampled for the first. Every field differs between the two sets, so
 * a value read from the wrong frame cannot pass for the right one. The
 * pass after it must report the second set.
 *
 * Run with rxauto clear: set, double buffered, the driver reports
 * DRX_RXPACC_NOSAT lost and samples nothing (step_nosat_lost_under_rxauto).
 */
static const char *
rx_diagnostics_are_the_frames(dw1000_t *dw, struct fx *f)
{
    static const struct dw1000_emulation_rx_diagnostics first = {
	.rxpacc   = 0x101, .rxpacc_nosat = 0x102,
	.fp_index = 0x1103, .fp_ampl1 = 0x1104, .fp_ampl2 = 0x1105,
	.fp_ampl3 = 0x1106, .std_noise = 0x1107, .cir_pwr = 0x1108,
    };
    static const struct dw1000_emulation_rx_diagnostics second = {
	.rxpacc   = 0x201, .rxpacc_nosat = 0x202,
	.fp_index = 0x2203, .fp_ampl1 = 0x2204, .fp_ampl2 = 0x2205,
	.fp_ampl3 = 0x2206, .std_noise = 0x2207, .cir_pwr = 0x2208,
    };
    uint32_t    st;
    const char *why;

    if ((why = restart(dw, f)) != NULL)
	return why;

    memset(&diag_probe, 0, sizeof(diag_probe));
    diag_probe.next = second;

    dw1000_emulation_rx_default(g_emulation,
	&(struct dw1000_emulation_rx_plan){ .diag = first });
    if ((why = deliver(dw, f)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st))
	return REASON("no RXFCG for the first frame once handled"
		      " (status 0x%08" PRIx32 ")", st);

    diag_probe.active = true;
    dw1000_process_events(dw);
    dw1000_process_events(dw);
    diag_probe.active = false;
    dw1000_emulation_rx_default(g_emulation, NULL);

    printf("    entry: " DIAG_FMT "\n", DIAG_ARGS(diag_probe.entry));
    printf("    after: " DIAG_FMT "\n", DIAG_ARGS(diag_probe.after));
    printf("    next pass: " DIAG_FMT "\n", DIAG_ARGS(diag_probe.second));

    if (diag_probe.rx_ok == 0)
	return "the rx_ok callback never ran for the first frame";
    if (! diag_is(&diag_probe.entry, &first))
	return REASON("rx_ok was handed " DIAG_FMT ", want " DIAG_FMT,
		      DIAG_ARGS(diag_probe.entry), DIAG_ARGS(first));
    if (! diag_probe.next_taken)
	return "the model did not complete a second frame after"
	       " rx_ok asked for one";
    if (diag_probe.nosat_live != second.rxpacc_nosat)
	return REASON("the live DRX_RXPACC_NOSAT holds %u, want %u: the"
		      " second frame did not overwrite it, and the step"
		      " proves nothing", (unsigned)diag_probe.nosat_live,
		      (unsigned)second.rxpacc_nosat);
    if (! diag_is(&diag_probe.after, &first))
	return REASON("once the second frame was in, rx_ok was handed "
		      DIAG_FMT ", want " DIAG_FMT,
		      DIAG_ARGS(diag_probe.after), DIAG_ARGS(first));
    if (diag_probe.rx_ok < 2)
	return "the pass after it never reported the second frame";
    if (! diag_is(&diag_probe.second, &second))
	return REASON("the second frame was handed " DIAG_FMT ", want "
		      DIAG_FMT, DIAG_ARGS(diag_probe.second),
		      DIAG_ARGS(second));
    return NULL;
}

static const char *
step_rx_diagnostics_are_the_frames(dw1000_t *dw, struct fx *f)
{
    const char *why;

    g_config->rxauto = 0;
    why = rx_diagnostics_are_the_frames(dw, f);
    g_config->rxauto = 1;
    return why;
}

/* A pass entered with both buffers held: the older frame is reported
 * first, and DRX_RXPACC_NOSAT, DRX_CAR_INT and LDE_THRESH, one live
 * instance each (UM table 7), already hold the newer frame's. The older
 * frame's are lost: its getters say unknown (rxpacc_nosat, max_noise
 * and the integrator 0, the carrier drift NAN, the power estimates
 * -INFINITY), and its swinging values are its own. The newer frame,
 * reported after the toggle, gets its own. Two ways in: RXAUTR set and
 * a burst of two before the pass; RXAUTR clear and dw1000_rx_start()
 * over the frame not yet reported, a second frame landing on it. There
 * the older frame was the last to land when the start enabled over it,
 * which sampled its values then: it gets its own too
 * (step_enable_over_frame_samples).
 */
static const char *
held_samples_run(dw1000_t *dw, struct fx *f, bool rxauto)
{
    static const struct dw1000_emulation_rx_plan p1 = {
	.carrier_integrator = -1000,
	.diag = { .rxpacc = 0x101, .rxpacc_nosat = 0x101, .fp_index = 0x1103,
		  .fp_ampl1 = 0x1104, .fp_ampl2 = 0x1105, .fp_ampl3 = 0x1106,
		  .std_noise = 0x1107, .cir_pwr = 0x1108 } };
    static const struct dw1000_emulation_rx_plan p2 = {
	.carrier_integrator = 2000,
	.diag = { .rxpacc = 0x201, .rxpacc_nosat = 0x2ff, .fp_index = 0x2203,
		  .fp_ampl1 = 0x2204, .fp_ampl2 = 0x2205, .fp_ampl3 = 0x2206,
		  .std_noise = 0x2207, .cir_pwr = 0x2208 } };
    int host, ic;
    const char *why;

    g_config->rxauto = rxauto;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&held_probe, 0, sizeof(held_probe));
    dw1000_emulation_rx_next(g_emulation, &p1);
    dw1000_emulation_rx_next(g_emulation, &p2);
    if (rxauto) {
	if (! deliver_until(dw, f, 2, DW1000_FLG_SYS_STATUS_RXFCG, PTRS_EQUAL))
	    return "the burst of two did not leave both buffers held";
    } else {
	if ((why = deliver(dw, f)) != NULL)
	    return why;
	fx_lock(f)->burst = 1;
	fx_unlock(f);
	int rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
	if (! frames_landed(f))
	    return REASON("no second frame after rx_start (rc %d)", rc);
    }
    buffer_pointers(dw, &host, &ic);
    if (host != ic)
	return REASON("HSRBP %d, ICRBP %d before the pass: both buffers are"
		      " not held, and the step proves nothing", host, ic);

    held_probe.active = true;
    dw1000_process_events(dw);
    dw1000_process_events(dw);
    held_probe.active = false;

    for (unsigned i = 0; i < 2; i++)
	printf("    frame %u: " DIAG_FMT ", max_noise %u, cint %" PRId32
	       ", drift %g, signal %g, firstpath %g\n", i + 1,
	       DIAG_ARGS(held_probe.got[i].diag),
	       (unsigned)held_probe.got[i].info.max_noise,
	       held_probe.got[i].cint, held_probe.got[i].drift,
	       held_probe.got[i].signal, held_probe.got[i].firstpath);

    if (held_probe.rx_ok != 2)
	return REASON("rx_ok ran %u times, want 2", held_probe.rx_ok);
    const struct held_got *o = &held_probe.got[0];
    const struct held_got *n = &held_probe.got[1];
    if (o->diag.rxpacc != p1.diag.rxpacc ||
	o->diag.fp_index != p1.diag.fp_index)
	return "the older frame's swinging values are not its own";
    if (! rxauto) {
	if (o->diag.rxpacc_nosat != p1.diag.rxpacc_nosat ||
	    o->cint != p1.carrier_integrator || isnan(o->drift) ||
	    ! (o->signal > -INFINITY))
	    return REASON("the older frame, sampled at the start over it,"
			  " was handed rxpacc_nosat 0x%x, integrator %"
			  PRId32 ", drift %g, signal %g: not its own",
			  (unsigned)o->diag.rxpacc_nosat, o->cint, o->drift,
			  o->signal);
    } else if (o->diag.rxpacc_nosat != 0 || o->info.max_noise != 0 ||
	       o->cint != 0)
	return REASON("the older frame was handed rxpacc_nosat %u, max_noise"
		      " %u, integrator %" PRId32 ", not the unknown 0s: the"
		      " newer frame's live registers",
		      (unsigned)o->diag.rxpacc_nosat,
		      (unsigned)o->info.max_noise, o->cint);
    if (rxauto && ! isnan(o->drift))
	return REASON("the older frame's carrier drift is %g, not NAN",
		      o->drift);
    if (rxauto && ! (isinf(o->signal) && o->signal < 0 &&
		     isinf(o->firstpath) && o->firstpath < 0))
	return REASON("the older frame's power estimates are %g and %g, not"
		      " -INFINITY", o->signal, o->firstpath);
    /* Under RXAUTR the two are lost on every frame, the newer's too. */
    if (rxauto ? (n->diag.rxpacc_nosat != 0 || n->cint != 0)
	       : (n->diag.rxpacc_nosat != p2.diag.rxpacc_nosat ||
		  n->cint != p2.carrier_integrator))
	return REASON("the newer frame was handed rxpacc_nosat 0x%x,"
		      " integrator %" PRId32 ", not %s",
		      (unsigned)n->diag.rxpacc_nosat, n->cint,
		      rxauto ? "the unknown 0s" : "its own");
    /* Under RXAUTR no frame has one: its DRX_RXPACC_NOSAT is lost. */
    if (rxauto ? ! (isinf(n->signal) && n->signal < 0)
	       : ! (n->signal > -INFINITY))
	return REASON("the newer frame's power estimate is %g, want %s",
		      n->signal, rxauto ? "-INFINITY" : "a number");
    if (! rxauto && isnan(n->drift))
	return "the newer frame has no carrier drift";
    return NULL;
}

static const char *
step_held_samples_rxauto(dw1000_t *dw, struct fx *f)
{
    const char *why = held_samples_run(dw, f, true);
    g_config->rxauto = 1;
    held_probe.active = false;
    return why;
}

static const char *
step_held_samples_start(dw1000_t *dw, struct fx *f)
{
    const char *why = held_samples_run(dw, f, false);
    g_config->rxauto = 1;
    held_probe.active = false;
    return why;
}

/* RXAUTR clear, one frame landed and not yet reported, then
 * dw1000_rx_start(): the receiver is enabled before that frame's pass
 * samples DRX_RXPACC_NOSAT, DRX_CAR_INT and LDE_THRESH, one live
 * instance each (UM table 7). What a host's RXENAB does to them the
 * manual does not say; RXAUTR's re-enable clears the integrator
 * (DW1000.md). The frame is the last to land, so the three are its own
 * before the enable: the driver samples them there and its pass reports
 * them. The model keeps them at an enable; the step overwrites them
 * right after it, standing for an enable that resets them, and the
 * frame must still get its own. The next frame, no enable written
 * between its landing and its pass, gets its own too.
 */
static const char *
enable_over_frame_samples_run(dw1000_t *dw, struct fx *f)
{
    static const struct dw1000_emulation_rx_plan p1 = {
	.carrier_integrator = -1000,
	.diag = { .rxpacc = 0x101, .rxpacc_nosat = 0x101, .fp_index = 0x1103,
		  .fp_ampl1 = 0x1104, .fp_ampl2 = 0x1105, .fp_ampl3 = 0x1106,
		  .std_noise = 0x1107, .cir_pwr = 0x1108 } };
    static const struct dw1000_emulation_rx_plan p2 = {
	.carrier_integrator = 2000,
	.diag = { .rxpacc = 0x201, .rxpacc_nosat = 0x2ff, .fp_index = 0x2203,
		  .fp_ampl1 = 0x2204, .fp_ampl2 = 0x2205, .fp_ampl3 = 0x2206,
		  .std_noise = 0x2207, .cir_pwr = 0x2208 } };
    int         host, ic, rc;
    uint32_t    st;
    const char *why;

    g_config->rxauto = 0;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&held_probe, 0, sizeof(held_probe));
    dw1000_emulation_rx_next(g_emulation, &p1);
    dw1000_emulation_rx_next(g_emulation, &p2);
    if ((why = deliver(dw, f)) != NULL)
	return why;
    buffer_pointers(dw, &host, &ic);
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st) ||
	(host == ic))
	return REASON("status 0x%08" PRIx32 ", HSRBP %d, ICRBP %d: no frame"
		      " standing unreported", st, host, ic);

    rc = dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    if (rc != 0)
	return REASON("dw1000_rx_start over the frame answered %d", rc);

    /* The live registers spoiled after the enable, the chip's side. */
    {
	uint8_t car[DW1000_LEN_DRX_CAR_INT] = { 0x09, 0x03, 0x00 };
	uint8_t nosat[2] = { 0xee, 0x03 }, thresh[2] = { 0x55, 0x05 };

	e_reg_write(&g_emulation->core, DW1000_REG_DRX_CONF,
		    DW1000_OFF_DRX_CAR_INT, car, sizeof(car), true);
	e_reg_write(&g_emulation->core, DW1000_REG_DRX_CONF,
		    DW1000_OFF_DRX_RXPACC_NOSAT, nosat, sizeof(nosat), true);
	e_reg_write(&g_emulation->core, DW1000_REG_LDE_IF,
		    DW1000_OFF_LDE_THRESH, thresh, sizeof(thresh), true);
    }

    held_probe.active = true;
    dw1000_process_events(dw);
    /* The medium hands a frame over at an enable, which a start over
     * the receiver the pass left listening does not write. */
    dw1000_txrx_off(dw);
    if ((why = deliver(dw, f)) != NULL) {
	held_probe.active = false;
	return why;
    }
    dw1000_process_events(dw);
    held_probe.active = false;

    for (unsigned i = 0; i < 2; i++)
	printf("    frame %u: " DIAG_FMT ", max_noise %u, cint %" PRId32
	       ", drift %g, signal %g, firstpath %g\n", i + 1,
	       DIAG_ARGS(held_probe.got[i].diag),
	       (unsigned)held_probe.got[i].info.max_noise,
	       held_probe.got[i].cint, held_probe.got[i].drift,
	       held_probe.got[i].signal, held_probe.got[i].firstpath);

    if (held_probe.rx_ok != 2)
	return REASON("rx_ok ran %u times, want 2", held_probe.rx_ok);
    const struct held_got *o = &held_probe.got[0];
    const struct held_got *n = &held_probe.got[1];
    if (o->diag.rxpacc != p1.diag.rxpacc ||
	o->diag.fp_index != p1.diag.fp_index)
	return "the first frame's swinging values are not its own";
    if (o->diag.rxpacc_nosat != p1.diag.rxpacc_nosat ||
	o->cint != p1.carrier_integrator || o->info.max_noise == 0x555)
	return REASON("the first frame was handed rxpacc_nosat 0x%x,"
		      " max_noise 0x%x, integrator %" PRId32 ", not its own:"
		      " sampled after the enable over it",
		      (unsigned)o->diag.rxpacc_nosat,
		      (unsigned)o->info.max_noise, o->cint);
    if (isnan(o->drift) || ! (o->signal > -INFINITY))
	return REASON("the first frame's carrier drift %g, signal %g: lost",
		      o->drift, o->signal);
    if (n->diag.rxpacc_nosat != p2.diag.rxpacc_nosat ||
	n->cint != p2.carrier_integrator)
	return REASON("the next frame was handed rxpacc_nosat 0x%x,"
		      " integrator %" PRId32 ", not its own",
		      (unsigned)n->diag.rxpacc_nosat, n->cint);
    if (! (n->signal > -INFINITY) || isnan(n->drift))
	return "the next frame has no power estimate or no carrier drift";
    return NULL;
}

static const char *
step_enable_over_frame_samples(dw1000_t *dw, struct fx *f)
{
    const char *why = enable_over_frame_samples_run(dw, f);
    g_config->rxauto = 1;
    held_probe.active = false;
    return why;
}

/* A frame that fails its CRC is handed to rx_bad_frame, whole, and
 * rx_error follows with the same status. One damaged frame, then the
 * pass, with the callback registered and then with it NULL: the second
 * run is rx_error alone, with the word the first run saw.
 */
static const char *
bad_frame_run(dw1000_t *dw, struct fx *f, bool with_cb, uint32_t *word)
{
    uint8_t     want[FX_BURST_FRAME_LEN];
    uint32_t    st;
    uint64_t    stamp;
    unsigned    first;
    const char *why;

    /* Without RXAUTR: the next receiver enable undoes the chip's own
     * record of the frame (port/emulation/README.md), and a status
     * read after the re-enable would no longer carry RXFCE.
     */
    g_config->rxauto = 0;
    if ((why = restart(dw, f)) != NULL)
	return why;

    memset(&bad_probe, 0, sizeof(bad_probe));
    g_config->cb.rx_bad_frame = with_cb ? cb_rx_bad_probe : NULL;

    first = fx_counts(f).sent;
    fx_lock(f)->corrupt = 0;
    fx_unlock(f);

    if ((why = deliver(dw, f)) != NULL)
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCE, &st))
	return REASON("no RXFCE for the damaged frame once handled"
		      " (status 0x%08" PRIx32 ")", st);

    bad_probe.active = true;
    dw1000_process_events(dw);
    bad_probe.active = false;

    if (bad_probe.error_count != 1)
	return REASON("rx_error ran %u times, want 1", bad_probe.error_count);
    if (! (bad_probe.error_status & DW1000_FLG_SYS_STATUS_RXFCE))
	return REASON("RXFCE not in the rx_error status (0x%08" PRIx32 ")",
		      bad_probe.error_status);
    *word = bad_probe.error_status;

    if (! with_cb) {
	if (bad_probe.bad_count != 0)
	    return "rx_bad_frame ran with the callback NULL";
	return NULL;
    }

    if (bad_probe.bad_count != 1)
	return REASON("rx_bad_frame ran %u times, want 1",
		      bad_probe.bad_count);
    if (bad_probe.bad_seq >= bad_probe.error_seq)
	return "rx_bad_frame did not run before rx_error";
    if (bad_probe.bad_status != bad_probe.error_status)
	return REASON("rx_bad_frame got 0x%08" PRIx32 ", rx_error got"
		      " 0x%08" PRIx32, bad_probe.bad_status,
		      bad_probe.error_status);
    if (bad_probe.length != FX_BURST_FRAME_LEN)
	return REASON("rx_bad_frame reports %zu bytes, want %d",
		      bad_probe.length, FX_BURST_FRAME_LEN);

    fx_burst_frame(want, first);
    want[FX_BURST_FRAME_LEN - 1] ^= 0xFF;
    if (memcmp(bad_probe.data, want, FX_BURST_FRAME_LEN) != 0)
	return "the frame read in rx_bad_frame is not the damaged frame"
	       " the medium sent";
    stamp = fx_counts(f).last_rx_stamp;
    if (bad_probe.stamp != stamp)
	return REASON("RX_STAMP read in rx_bad_frame is 0x%010" PRIx64
		      ", the medium sent 0x%010" PRIx64, bad_probe.stamp,
		      stamp);
    if (bad_probe.host != bad_probe.ic)
	return REASON("HSRBP %d and ICRBP %d differ at a bad frame",
		      bad_probe.host, bad_probe.ic);
    return NULL;
}

static const char *
step_rx_bad_frame(dw1000_t *dw, struct fx *f)
{
    uint32_t    with, without;
    const char *why;

    why = bad_frame_run(dw, f, true, &with);
    if (why == NULL)
	why = bad_frame_run(dw, f, false, &without);
    g_config->cb.rx_bad_frame = NULL;
    g_config->rxauto = 1;
    if (why != NULL)
	return why;
    if (with != without)
	return REASON("rx_error got 0x%08" PRIx32 " with rx_bad_frame and"
		      " 0x%08" PRIx32 " without", with, without);
    return NULL;
}

/* A frame that failed its CRC, double buffered, read from
 * rx_bad_frame with dw1000_rx_get_diagnostics() and
 * dw1000_rx_get_carrier_integrator(), as the callback's contract
 * allows. A good frame goes first with one set of values, then the
 * damaged one with another: what the callback is handed must be the
 * damaged frame's, the chip holding them live at that point.
 */
static struct {
    bool            active;
    unsigned        count;
    dw1000_rxdiag_t diag;
    int32_t         car_int;
    uint16_t        nosat_live;
    int32_t         car_int_live;
} bad_diag_probe;

static void
cb_rx_bad_diag(dw1000_t *dw, uint32_t status, size_t length)
{
    (void)status; (void)length;
    if (! bad_diag_probe.active)
	return;
    bad_diag_probe.count++;
    dw1000_rx_get_diagnostics(dw, &bad_diag_probe.diag);
    bad_diag_probe.car_int = dw1000_rx_get_carrier_integrator(dw);
    bad_diag_probe.nosat_live =
	_dw1000_reg_read16(dw, DW1000_REG_DRX_CONF,
			   DW1000_OFF_DRX_RXPACC_NOSAT);
    bad_diag_probe.car_int_live = _dw1000_rx_read_car_int(dw);
}

static const char *
step_bad_frame_diagnostics_are_the_frames(dw1000_t *dw, struct fx *f)
{
    static const struct dw1000_emulation_rx_diagnostics first = {
	.rxpacc   = 0x101, .rxpacc_nosat = 0x102,
	.fp_index = 0x1103, .fp_ampl1 = 0x1104, .fp_ampl2 = 0x1105,
	.fp_ampl3 = 0x1106, .std_noise = 0x1107, .cir_pwr = 0x1108,
    };
    static const struct dw1000_emulation_rx_diagnostics second = {
	.rxpacc   = 0x201, .rxpacc_nosat = 0x202,
	.fp_index = 0x2203, .fp_ampl1 = 0x2204, .fp_ampl2 = 0x2205,
	.fp_ampl3 = 0x2206, .std_noise = 0x2207, .cir_pwr = 0x2208,
    };
    uint32_t    st;
    const char *why;

    g_config->rxauto = 0;
    if ((why = restart(dw, f)) != NULL)
	goto done;
    memset(&bad_diag_probe, 0, sizeof(bad_diag_probe));
    g_config->cb.rx_bad_frame = cb_rx_bad_diag;

    /* The good frame, reported and read out. */
    dw1000_emulation_rx_default(g_emulation,
	&(struct dw1000_emulation_rx_plan){ .diag = first,
					    .carrier_integrator = 1111 });
    if ((why = deliver(dw, f)) != NULL)
	goto done;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCG, &st)) {
	why = REASON("no RXFCG for the good frame (status 0x%08" PRIx32 ")",
		     st);
	goto done;
    }
    dw1000_process_events(dw);
    dw1000_txrx_off(dw);

    /* The damaged one. */
    dw1000_emulation_rx_default(g_emulation,
	&(struct dw1000_emulation_rx_plan){ .diag = second,
					    .carrier_integrator = -2222 });
    fx_lock(f)->corrupt = 0;
    fx_unlock(f);
    if ((why = deliver(dw, f)) != NULL)
	goto done;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCE, &st)) {
	why = REASON("no RXFCE for the damaged frame (status 0x%08" PRIx32
		     ")", st);
	goto done;
    }
    bad_diag_probe.active = true;
    dw1000_process_events(dw);
    bad_diag_probe.active = false;

    printf("    rx_bad_frame: " DIAG_FMT ", car_int %ld (live nosat %u,"
	   " live car_int %ld)\n", DIAG_ARGS(bad_diag_probe.diag),
	   (long)bad_diag_probe.car_int, (unsigned)bad_diag_probe.nosat_live,
	   (long)bad_diag_probe.car_int_live);

    if (bad_diag_probe.count != 1) {
	why = REASON("rx_bad_frame ran %u times, want 1",
		     bad_diag_probe.count);
	goto done;
    }
    if (bad_diag_probe.nosat_live != second.rxpacc_nosat ||
	bad_diag_probe.car_int_live != -2222) {
	why = "the model does not hold the damaged frame's values live:"
	      " the step proves nothing";
	goto done;
    }
    if (! diag_is(&bad_diag_probe.diag, &second)) {
	why = REASON("rx_bad_frame was handed " DIAG_FMT ", the damaged"
		     " frame's are " DIAG_FMT,
		     DIAG_ARGS(bad_diag_probe.diag), DIAG_ARGS(second));
	goto done;
    }
    if (bad_diag_probe.car_int != -2222)
	why = REASON("rx_bad_frame was handed carrier integrator %ld, the"
		     " damaged frame's is -2222",
		     (long)bad_diag_probe.car_int);

done:
    dw1000_emulation_rx_default(g_emulation, NULL);
    g_config->cb.rx_bad_frame = NULL;
    g_config->rxauto = 1;
    return why;
}

/*----------------------------------------------------------------------*/
/* Sequences from the explorer (tests/emulation/explore.c)              */
/*----------------------------------------------------------------------*/

/* A good frame landed in the kth gap of the driver call under way, as
 * the explorer counts gaps: after each SPI write (the gap hook) and
 * after each SPI read (the read hook). The explorer's "call@good#k".
 * The frame is a burst frame whose first payload octet is @p id, or
 * the one @p frame names (a spoiled FCS, say), reset by each arm.
 */
static struct {
    unsigned       countdown;
    unsigned       id;
    bool           landed;
    bool           in_rx;      /* the receiver was on to take it */
    bool           release;    /* a held completion instead (fx_release_held()) */
    const struct dw1000_emulation_rx_plan *plan; /* the frame's, if any */
    const uint8_t *frame;
    size_t         len;
} gap_land;

static void
gap_land_now(void)
{
    uint8_t frame[FX_BURST_FRAME_LEN];
    size_t  len;

    if ((gap_land.countdown == 0) || (--gap_land.countdown != 0))
	return;
    gap_land.in_rx = E_IS_STATE(&g_emulation->core, RX);
    if (gap_land.plan != NULL)
	dw1000_emulation_rx_next(g_emulation, gap_land.plan);
    if (gap_land.release)
	(void)fx_release_held(g_fx);
    else if (gap_land.frame != NULL)
	fx_deliver(g_fx, 0, gap_land.frame, gap_land.len, false);
    else {
	len = fx_burst_frame(frame, gap_land.id);
	fx_deliver(g_fx, 0, frame, len, false);
    }
    gap_land.landed = true;
}

static void
gap_land_gap(void *arg, bool frame)
{
    (void)arg; (void)frame;
    gap_land_now();
}

static void
gap_land_read(void *arg, uint8_t reg)
{
    (void)arg; (void)reg;
    gap_land_now();
}

static void
gap_land_arm(unsigned k, unsigned id)
{
    gap_land.countdown = k;
    gap_land.id        = id;
    gap_land.landed    = false;
    dw1000_emulation_gap_hook(g_emulation, gap_land_gap, NULL);
    dw1000_emulation_read_hook(g_emulation, gap_land_read, NULL);
}

static void
gap_land_disarm(void)
{
    gap_land.countdown = 0;
    gap_land.frame     = NULL;
    gap_land.release   = false;
    gap_land.plan      = NULL;
    dw1000_emulation_gap_hook(g_emulation, NULL, NULL);
    dw1000_emulation_read_hook(g_emulation, NULL, NULL);
}

/* The passes an event-driven host runs while the line is up (IRQS), at
 * most eight. */
static void
seq_drain(dw1000_t *dw)
{
    for (unsigned n = 0; (n < 8) &&
	 (sys_status(dw) & DW1000_FLG_SYS_STATUS_IRQS); n++) {
	dw1000_process_events(dw);
	fx_quiet(g_fx);
    }
}

/* The clock moved on until @p bits stand, a millisecond at a time, at
 * most @p ms of them. */
static bool
seq_until(dw1000_t *dw, uint32_t bits, unsigned ms)
{
    for (unsigned n = 0; n < ms; n++) {
	if (sys_status(dw) & bits)
	    return true;
	advance(g_fx, DW1000_USEC_TO_CLOCK(1000));
	fx_quiet(g_fx);
    }
    return (sys_status(dw) & bits) != 0;
}

/* The explorer's preamble timeout, PACs (dw1000_rx_set_timeout_preamble()) */
#define SEQ_PRETOC_PACS 2000

/* The explorer's frame wait timeout, microseconds (dw1000_rx_set_timeout()) */
#define SEQ_FWTO_US     1000

/* Puts the node back as restart() leaves it for the other steps. */
static void
seq_end(dw1000_t *dw)
{
    gap_land_disarm();
    seq_probe.active     = false;
    seq_probe.rxstart    = false;
    g_config->rx_keep_on = 0;
    g_config->rxauto     = 1;
    g_config->dblbuff    = 1;
    dw1000_rx_set_timeout(dw, 0);
    dw1000_rx_set_timeout_preamble(dw, 0);
    dw1000_txrx_off(dw);
    fx_quiet(g_fx);
}

/* W2, the explorer's double-auto-keep-event 'rx,~pto,pass@good#2':
 * RXAUTR and rx_keep_on, a preamble timeout, and a good frame landing in
 * its pass after the status read, before the error branch's clear. The
 * clear must drop only what the pass read: the frame stands and the
 * next pass reports it.
 */
static const char *
w2_run(dw1000_t *dw, struct fx *f)
{
    const char *why;

    g_config->rxauto     = 1;
    g_config->rx_keep_on = 1;
    if ((why = restart(dw, f)) != NULL)
	return why;
    dw1000_rx_set_timeout_preamble(dw, SEQ_PRETOC_PACS);
    memset(&seq_probe, 0, sizeof(seq_probe));
    seq_probe.active = true;

    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    fx_quiet(f);
    if (! seq_until(dw, DW1000_FLG_SYS_STATUS_RXPTO, 100))
	return REASON("no preamble timeout (status 0x%08" PRIx32 ")",
		      sys_status(dw));

    gap_land_arm(2, 1);
    dw1000_process_events(dw);
    gap_land_disarm();
    fx_quiet(f);
    if (! gap_land.landed)
	return "the frame never landed in the pass: the step proves nothing";
    seq_drain(dw);

    if ((seq_probe.rx_ok != 1) || (seq_probe.ids[0] != 1))
	return REASON("rx_ok ran %u times (first id %d) for the frame landed"
		      " in the timeout's pass: the error branch's clear wiped"
		      " it (status 0x%08" PRIx32 ")", seq_probe.rx_ok,
		      seq_probe.ids[0], sys_status(dw));
    return NULL;
}

static const char *
step_w2_clear_spares_frame(dw1000_t *dw, struct fx *f)
{
    const char *why = w2_run(dw, f);
    seq_end(dw);
    return why;
}

/* W3, the explorer's double-auto-keep-event 'rx,rx@good#1': RXAUTR,
 * rx_keep_on and both receive timeouts programmed, the receiver up, then
 * dw1000_rx_start() again, a good frame landing right after its status
 * read. The frame wait timeout has the start take the listening
 * receiver down and read the status again: the frame found there is
 * left to its pass, and no enable is written over it (UM 7.2.17: an
 * enable clears what lands, the error bits in both modes). Each host
 * enable asks the medium for frames (an RX_CONFIG), which the step
 * counts. The frame is reported, the receiver up after its pass.
 */
static const char *
w3_run(dw1000_t *dw, struct fx *f)
{
    unsigned    rx_config;
    const char *why;

    g_config->rxauto     = 1;
    g_config->rx_keep_on = 1;
    if ((why = restart(dw, f)) != NULL)
	return why;
    dw1000_rx_set_timeout(dw, SEQ_FWTO_US);
    dw1000_rx_set_timeout_preamble(dw, SEQ_PRETOC_PACS);
    memset(&seq_probe, 0, sizeof(seq_probe));
    seq_probe.active = true;

    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    fx_quiet(f);
    rx_config = fx_counts(f).rx_config;
    gap_land_arm(1, 1);
    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    gap_land_disarm();
    fx_quiet(f);
    if (! gap_land.landed)
	return "the frame never landed in the start: the step proves nothing";
    if (fx_counts(f).rx_config != rx_config)
	return REASON("the start enabled the receiver over the frame landed"
		      " at its status read (status 0x%08" PRIx32 ")",
		      sys_status(dw));
    seq_drain(dw);

    if ((seq_probe.rx_ok != 1) || (seq_probe.ids[0] != 1))
	return REASON("rx_ok ran %u times (first id %d) for the frame landed"
		      " at the start's status read", seq_probe.rx_ok,
		      seq_probe.ids[0]);
    if ((pmsc_state(dw) != 5) && (pmsc_state(dw) != 3))
	return REASON("the receiver is not up after the pass (PMSC %u)",
		      pmsc_state(dw));
    return NULL;
}

static const char *
step_w3_start_leaves_frame(dw1000_t *dw, struct fx *f)
{
    const char *why = w3_run(dw, f);
    seq_end(dw);
    return why;
}

/* A good frame, first payload octet @p id, landed now: the explorer's
 * "~good". */
static void
land_now(unsigned id)
{
    uint8_t frame[FX_BURST_FRAME_LEN];
    size_t  len = fx_burst_frame(frame, id);

    fx_deliver(g_fx, 0, frame, len, false);
    fx_quiet(g_fx);
}

/* D1, the explorer's double-noauto-nokeep-event 'rx,~good,rx,~good,rx':
 * RXAUTR clear, a start over each frame not reported, until both
 * buffers are held. The third start must not enable the receiver: ICRBP
 * is back on the host's buffer, and a third frame would overrun both
 * (UM 4.3.5). It is recorded, made by the frames' pass; both frames are
 * reported, no overrun, and the receiver is up after.
 */
static const char *
d1_run(dw1000_t *dw, struct fx *f)
{
    const char *why;

    g_config->rxauto     = 0;
    g_config->rx_keep_on = 0;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&seq_probe, 0, sizeof(seq_probe));
    seq_probe.active = true;

    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    land_now(1);
    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    land_now(2);
    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    fx_quiet(f);
    printf("    after the third start: PMSC %u, status 0x%08" PRIx32 "\n",
	   pmsc_state(dw), sys_status(dw));
    land_now(3);
    seq_drain(dw);

    if (seq_probe.rx_error != 0)
	return REASON("rx_error ran %u times (status 0x%08" PRIx32 "): the"
		      " third start enabled the receiver with both buffers"
		      " held, and a third frame overran them",
		      seq_probe.rx_error, seq_probe.st_error);
    if ((seq_probe.rx_ok != 2) || (seq_probe.ids[0] != 1) ||
	(seq_probe.ids[1] != 2))
	return REASON("rx_ok ran %u times (ids %d, %d), want frames 1 and 2",
		      seq_probe.rx_ok, seq_probe.ids[0], seq_probe.ids[1]);
    if ((pmsc_state(dw) != 5) && (pmsc_state(dw) != 3))
	return REASON("the receiver is not up after the frames' pass (PMSC"
		      " %u)", pmsc_state(dw));
    return NULL;
}

static const char *
step_d1_start_both_held(dw1000_t *dw, struct fx *f)
{
    const char *why = d1_run(dw, f);
    seq_end(dw);
    return why;
}

/* RC: RXAUTR clear, rx_keep_on clear, a frame that fails its CRC. Its
 * pass reports it once and leaves the receiver down. Its RXFCE stands on
 * as the chip's record, the pointers on one buffer, which no status
 * clear takes (DW1000.md, "With the buffer pointers aligned"): the
 * swinging group stays out of the mask with the receiver down, or IRQS
 * and the line stay up with nothing to report.
 */
static void
land_bad_now(unsigned id)
{
    uint8_t frame[FX_BURST_FRAME_LEN];
    size_t  len = fx_burst_frame(frame, id);

    frame[len - 1] ^= 0xFF;
    fx_deliver(g_fx, 0, frame, len, false);
    fx_quiet(g_fx);
}

static const char *
rc_run(dw1000_t *dw, struct fx *f)
{
    const char *why;
    uint32_t    st;

    g_config->rxauto     = 0;
    g_config->rx_keep_on = 0;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&seq_probe, 0, sizeof(seq_probe));
    seq_probe.active = true;

    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    land_bad_now(1);
    if (!(sys_status(dw) & DW1000_FLG_SYS_STATUS_RXFCE))
	return REASON("no RXFCE after the damaged frame (status 0x%08" PRIx32
		      "): the case under test never arose", sys_status(dw));
    dw1000_process_events(dw);
    fx_quiet(f);
    if ((seq_probe.rx_error != 1) || (seq_probe.rx_ok != 0))
	return REASON("the error's pass ran rx_error %u times and rx_ok %u,"
		      " want 1 and 0", seq_probe.rx_error, seq_probe.rx_ok);
    st = sys_status(dw);
    if (st & DW1000_FLG_SYS_STATUS_IRQS)
	return REASON("IRQS stands after the error's pass, the receiver down"
		      " (status 0x%08" PRIx32 ", SYS_MASK 0x%08" PRIx32 "):"
		      " the line stays up with nothing to report", st,
		      _dw1000_reg_read32(dw, DW1000_REG_SYS_MASK,
					 DW1000_OFF_NONE));
    return NULL;
}

/* RD, the same pass: once the receiver is off and nothing stands but
 * the chip's record, the receiver has not been up since the flags were
 * last known clear (dw->rx_exposed clear), so the next host start reads
 * no status before its enable. */
static const char *
rd_run(dw1000_t *dw, struct fx *f)
{
    const char *why = rc_run(dw, f);

    if (why != NULL)
	return why;
    if (dw->rx_exposed)
	return REASON("rx_exposed stands after the error's pass, the receiver"
		      " off and nothing standing (status 0x%08" PRIx32 ")",
		      sys_status(dw));
    return NULL;
}

static const char *
step_rd_error_pass_unexposed(dw1000_t *dw, struct fx *f)
{
    const char *why = rd_run(dw, f);
    seq_end(dw);
    return why;
}

static const char *
step_rc_error_pass_holds(dw1000_t *dw, struct fx *f)
{
    const char *why = rc_run(dw, f);
    seq_end(dw);
    return why;
}

/* O1, as the explorer meets it ('rx,~good,rx,~good,off'): RXAUTR
 * clear, a start over each frame not reported until both buffers are
 * held, then dw1000_txrx_off(). Its clear does not take on the host's
 * buffer and wipes the newer frame's (DW1000.md, "With both buffers
 * held"): the off must leave no frame standing, both buffers given
 * back. The pass after it reports nothing, and a frame after the next
 * start is reported alone, no overrun.
 */
static const char *
o1_run(dw1000_t *dw, struct fx *f)
{
    const char *why;

    g_config->rxauto     = 0;
    g_config->rx_keep_on = 0;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&seq_probe, 0, sizeof(seq_probe));
    seq_probe.active = true;

    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    land_now(1);
    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    land_now(2);
    {
	const uint32_t st = sys_status(dw);
	if (!(st & DW1000_FLG_SYS_STATUS_RXFCG) ||
	    !(st & DW1000_FLG_SYS_STATUS_RXPRD) ||
	    (DW1000_GET_FLG(st, SYS_STATUS_HSRBP) !=
	     DW1000_GET_FLG(st, SYS_STATUS_ICRBP)))
	    return REASON("status 0x%08" PRIx32 " after the two frames: not"
			  " both buffers held, the case under test never"
			  " arose", st);
    }

    dw1000_txrx_off(dw);
    fx_quiet(f);
    dw1000_process_events(dw);
    if ((seq_probe.rx_ok != 0) || (seq_probe.rx_error != 0))
	return REASON("the pass after the off reported %u frames and %u"
		      " errors (status 0x%08" PRIx32 "), not none",
		      seq_probe.rx_ok, seq_probe.rx_error, sys_status(dw));

    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    land_now(3);
    seq_drain(dw);
    if (seq_probe.rx_error != 0)
	return REASON("rx_error ran %u times (status 0x%08" PRIx32 "): the"
		      " off left both buffers held, and the next frame"
		      " overran them", seq_probe.rx_error,
		      seq_probe.st_error);
    if ((seq_probe.rx_ok != 1) || (seq_probe.ids[0] != 3))
	return REASON("rx_ok ran %u times (first id %d), want frame 3 alone",
		      seq_probe.rx_ok, seq_probe.ids[0]);
    return NULL;
}

static const char *
step_o1_off_both_held(dw1000_t *dw, struct fx *f)
{
    const char *why = o1_run(dw, f);
    seq_end(dw);
    return why;
}

/* E1, as the explorer meets it event-driven (double-noauto-keep-event
 * 'rx,configure@pto#16'): RXAUTR clear, rx_keep_on, a preamble timeout
 * standing, its pass not yet run, then dw1000_configure(), whose closing
 * TRXOFF is followed by the restore of the receiver rx_keep_on wants.
 * The restore reads the timeout: it records the start, as a host's
 * start over it does, and writes no enable over it. Each host enable
 * asks the medium for frames (an RX_CONFIG), which the step counts. The
 * timeout's pass then reports it, and the receiver is up after it.
 */
static const char *
e1_run(dw1000_t *dw, struct fx *f)
{
    unsigned    rx_config;
    const char *why;

    g_config->rxauto     = 0;
    g_config->rx_keep_on = 1;
    if ((why = restart(dw, f)) != NULL)
	return why;
    dw1000_rx_set_timeout_preamble(dw, SEQ_PRETOC_PACS);
    memset(&seq_probe, 0, sizeof(seq_probe));
    seq_probe.active = true;

    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    fx_quiet(f);
    if (! seq_until(dw, DW1000_FLG_SYS_STATUS_RXPTO, 100))
	return REASON("no preamble timeout (status 0x%08" PRIx32 ")",
		      sys_status(dw));

    rx_config = fx_counts(f).rx_config;
    if (dw1000_configure(dw, &g_radio) != 0)
	return "dw1000_configure refused the radio";
    fx_quiet(f);
    if (fx_counts(f).rx_config != rx_config)
	return REASON("dw1000_configure() enabled the receiver over the"
		      " preamble timeout not reported (status 0x%08" PRIx32
		      ")", sys_status(dw));
    seq_drain(dw);
    if ((pmsc_state(dw) != 5) && (pmsc_state(dw) != 3))
	return REASON("the receiver is not up after the timeout's pass (PMSC"
		      " %u, status 0x%08" PRIx32 ")", pmsc_state(dw),
		      sys_status(dw));
    return NULL;
}

static const char *
step_e1_restore_leaves_timeout(dw1000_t *dw, struct fx *f)
{
    const char *why = e1_run(dw, f);
    seq_end(dw);
    return why;
}

#if DW1000_WITH_PROPRIETARY_LONG_FRAME
/* Errata 1.4 3.2 (RX-1), a frame landing between the send's status read
 * and its TRXOFF (the explorer's "call@good#1"): double buffered, RXAUTR,
 * the receiver listening, a 200 octet send. The frame stands once the
 * receiver is off, unread: the send is refused (DW1000_TX_ERR_BUFFER_HELD)
 * and the frame is reported by its pass.
 */
static const char *
rx1_after_trxoff_run(dw1000_t *dw, struct fx *f)
{
    static uint8_t big[200];
    const char *why;
    int         rc;

    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&seq_probe, 0, sizeof(seq_probe));
    seq_probe.active = true;
    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    fx_quiet(f);

    memset(big, 0x33, sizeof(big));
    gap_land_arm(1, 1);
    rc = dw1000_tx_send(dw, big, sizeof(big), DW1000_TX_IMMEDIATE);
    gap_land_disarm();
    fx_quiet(f);
    if (! gap_land.landed || ! gap_land.in_rx)
	return "the frame never landed on the receiver: the step proves"
	       " nothing";
    if (rc != DW1000_TX_ERR_BUFFER_HELD)
	return REASON("a 200 byte payload over a frame landed before the"
		      " send's TRXOFF answered %d, not"
		      " DW1000_TX_ERR_BUFFER_HELD (%d)", rc,
		      DW1000_TX_ERR_BUFFER_HELD);
    seq_drain(dw);
    if ((seq_probe.rx_ok != 1) || (seq_probe.ids[0] != 1))
	return REASON("rx_ok ran %u times (first id %d) for the frame landed"
		      " before the send's TRXOFF", seq_probe.rx_ok,
		      seq_probe.ids[0]);
    return NULL;
}

static const char *
step_errata_rx1_after_trxoff(dw1000_t *dw, struct fx *f)
{
    const char *why = rx1_after_trxoff_run(dw, f);
    seq_end(dw);
    return why;
}
#endif

/* A frame received and not reported, then dw1000_configure(): the
 * frame is dropped with the configure's TRXOFF (dw1000.h), its power
 * and carrier constants being the old configuration's. RXAUTR clear,
 * rx_keep_on, single and double buffered: no rx_ok after it, no event
 * standing, the receiver up again for the next frame, which is
 * reported.
 */
static const char *
cfg_drop_run(dw1000_t *dw, struct fx *f, bool dblbuff)
{
    uint8_t     frame[FX_BURST_FRAME_LEN];
    size_t      len;
    const char *why;

    g_config->dblbuff    = dblbuff;
    g_config->rxauto     = 0;
    g_config->rx_keep_on = 1;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&seq_probe, 0, sizeof(seq_probe));
    seq_probe.active = true;

    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    fx_quiet(f);
    len = fx_burst_frame(frame, 1);
    fx_deliver(f, 0, frame, len, false);
    fx_quiet(f);
    if (! (sys_status(dw) & DW1000_FLG_SYS_STATUS_RXFCG))
	return REASON("the frame did not land (status 0x%08" PRIx32 ")",
		      sys_status(dw));

    if (dw1000_configure(dw, &g_radio) != 0)
	return "dw1000_configure refused the radio";
    fx_quiet(f);
    seq_drain(dw);
    if (seq_probe.rx_ok != 0)
	return REASON("rx_ok ran %u times for the frame received before"
		      " dw1000_configure() (status 0x%08" PRIx32 ")",
		      seq_probe.rx_ok, sys_status(dw));
    if (sys_status(dw) & DW1000_MSK_SYS_STATUS_ALL_RX_DONE)
	return REASON("a receive event stands after dw1000_configure()"
		      " (status 0x%08" PRIx32 ")", sys_status(dw));
    if ((pmsc_state(dw) != 5) && (pmsc_state(dw) != 3))
	return REASON("the receiver is not up after dw1000_configure() (PMSC"
		      " %u, status 0x%08" PRIx32 ")", pmsc_state(dw),
		      sys_status(dw));

    len = fx_burst_frame(frame, 2);
    fx_deliver(f, 0, frame, len, false);
    fx_quiet(f);
    seq_drain(dw);
    if ((seq_probe.rx_ok != 1) || (seq_probe.ids[0] != 2))
	return REASON("rx_ok ran %u times (first id %d) for the frame after"
		      " dw1000_configure()", seq_probe.rx_ok,
		      seq_probe.ids[0]);
    return NULL;
}

static const char *
step_cfg_drops_frame(dw1000_t *dw, struct fx *f)
{
    const char *why = cfg_drop_run(dw, f, false);
    seq_end(dw);
    if (why != NULL)
	return why;
    why = cfg_drop_run(dw, f, true);
    seq_end(dw);
    return why;
}

/* E2, the explorer's single-auto-keep-event-rxstart
 * 'rx_dly,~time,~phy_err,pass@good#6': single buffered, RXAUTR,
 * rx_keep_on, rx_ok and rx_error starting the receiver. A delayed start
 * comes due, a frame fails in its PHY header, and its pass runs, a good
 * frame landing in it. Wherever it lands (every gap of the pass, as the
 * explorer counts them, one run each), the frame is reported once: no
 * enable of the pass is written over it, which would clear its flags
 * single buffered (UM 7.2.17).
 */
#define SEQ_RX_LEAD_US  500

static const char *
e2_run(dw1000_t *dw, struct fx *f, unsigned k, bool *landed)
{
    static const struct dw1000_emulation_rx_plan phy = { .phy_fail = true };
    uint8_t     frame[FX_BURST_FRAME_LEN];
    size_t      len;
    const char *why;

    g_config->dblbuff    = 0;
    g_config->rxauto     = 1;
    g_config->rx_keep_on = 1;
    if ((why = restart(dw, f)) != NULL)
	return why;
    dw1000_rx_set_timeout(dw, SEQ_FWTO_US);
    dw1000_rx_set_timeout_preamble(dw, SEQ_PRETOC_PACS);
    memset(&seq_probe, 0, sizeof(seq_probe));
    seq_probe.active  = true;
    seq_probe.rxstart = true;

    dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) +
			      DW1000_USEC_TO_CLOCK(SEQ_RX_LEAD_US)) &
			 ((1ull << DW1000_TIME_CLOCK_BITS) - 1));
    (void)dw1000_rx_start(dw, DW1000_RX_DELAYED_START);
    fx_quiet(f);
    advance(f, DW1000_USEC_TO_CLOCK(SEQ_RX_LEAD_US + 50));
    fx_quiet(f);

    dw1000_emulation_rx_next(g_emulation, &phy);
    len = fx_burst_frame(frame, 1);
    fx_deliver(f, 0, frame, len, false);
    fx_quiet(f);
    if (! (sys_status(dw) & DW1000_FLG_SYS_STATUS_RXPHE))
	return REASON("no PHY header error (status 0x%08" PRIx32 ")",
		      sys_status(dw));

    gap_land_arm(k, 2);
    dw1000_process_events(dw);
    gap_land_disarm();
    fx_quiet(f);
    *landed = gap_land.landed;
    if (! *landed || ! gap_land.in_rx)
	return NULL;              /* no landing, or nothing heard */
    seq_drain(dw);

    if ((seq_probe.rx_ok != 1) || (seq_probe.ids[0] != 2))
	return REASON("rx_ok ran %u times (first id %d) for the frame landed"
		      " in gap %u of the error's pass (status 0x%08" PRIx32
		      ")", seq_probe.rx_ok, seq_probe.ids[0], k,
		      sys_status(dw));
    return NULL;
}

static const char *
step_e2_pass_spares_frame(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    bool        landed = true;
    unsigned    k;

    unsigned    heard = 0;

    for (k = 1; (why == NULL) && landed; k++) {
	why = e2_run(dw, f, k, &landed);
	if (landed && gap_land.in_rx)
	    heard++;
	seq_end(dw);
    }
    if ((why == NULL) && (heard == 0))
	why = "the frame landed in no gap of the pass: the step proves"
	      " nothing";
    return why;
}

/* V1, the explorer's double-auto-keep-event
 * 'rx@good#1,rx@good#3,tx@good#1': RXAUTR, rx_keep_on, a frame after
 * each of two starts, both buffers held, then a send, a third frame
 * landing at its first SPI transfer, before its TRXOFF: an overrun (UM
 * 4.3.5), "the receiver will be in an errored state ... and its data
 * must be discarded". The pass recovers it and reports rx_error with
 * RXOVRR; no frame of either buffer is reported after that recovery,
 * their records (RX_FINFO among them) corrupted.
 */
static const char *
v1_run(dw1000_t *dw, struct fx *f)
{
    static uint8_t payload[20];
    const char    *why;

    g_config->rxauto     = 1;
    g_config->rx_keep_on = 1;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&seq_probe, 0, sizeof(seq_probe));
    seq_probe.active = true;

    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    land_now(1);
    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    land_now(2);
    fx_lock(f)->hold_for_step = true;
    fx_unlock(f);
    gap_land_arm(1, 3);
    (void)dw1000_tx_send(dw, payload, sizeof(payload), DW1000_TX_IMMEDIATE);
    gap_land_disarm();
    fx_quiet(f);
    if (! gap_land.landed || ! (sys_status(dw) & DW1000_FLG_SYS_STATUS_RXOVRR))
	return REASON("no overrun (status 0x%08" PRIx32 "): the step proves"
		      " nothing", sys_status(dw));
    seq_drain(dw);
    (void)release_tx_done(f);
    seq_drain(dw);

    if ((seq_probe.rx_error == 0) ||
	! (seq_probe.st_error & DW1000_FLG_SYS_STATUS_RXOVRR))
	return REASON("rx_error ran %u times (status 0x%08" PRIx32 "): the"
		      " overrun was not reported", seq_probe.rx_error,
		      seq_probe.st_error);
    if (seq_probe.rx_ok != 0)
	return REASON("rx_ok ran %u times (first id %d) after the overrun's"
		      " recovery: a frame the overrun corrupted was reported",
		      seq_probe.rx_ok, seq_probe.ids[0]);
    return NULL;
}

static const char *
step_v1_overrun_reports_no_frame(dw1000_t *dw, struct fx *f)
{
    const char *why = v1_run(dw, f);
    fx_lock(f)->hold_for_step = false;
    fx_unlock(f);
    seq_end(dw);
    return why;
}

/* B1, the explorer's double-auto-keep-event
 * 'rx,tx_resp@good#1,tx_resp@tx_done#1,pass@good#2': RXAUTR, rx_keep_on,
 * the receiver up, a response-expected send a frame lands in before its
 * TRXOFF, a second send asked while the first is on the air, its
 * completion landing in that call, then the pass, a second frame landing
 * in it after its status read. The pass reports the first frame beside
 * the completion and takes WAIT4RESP's receiver down: the second frame,
 * taken by that receiver, leaves both buffers held. One toggle for the
 * one frame reported: the second frame, its flags kept, is reported by
 * the next pass, never handed back to the chip unreported.
 */
static const char *
b1_run(dw1000_t *dw, struct fx *f)
{
    static uint8_t payload[20];
    const char    *why;

    g_config->rxauto     = 1;
    g_config->rx_keep_on = 1;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&seq_probe, 0, sizeof(seq_probe));
    seq_probe.active = true;

    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    fx_quiet(f);
    fx_lock(f)->hold_for_step = true;
    fx_unlock(f);
    gap_land_arm(1, 1);
    (void)dw1000_tx_send(dw, payload, sizeof(payload),
			 DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED);
    gap_land_disarm();
    fx_quiet(f);
    if (! gap_land.landed || ! gap_land.in_rx || ! hold_taken(f))
	return "the first frame or the send never happened: the step"
	       " proves nothing";

    gap_land_arm(1, 0);
    gap_land.release = true;
    (void)dw1000_tx_send(dw, payload, sizeof(payload),
			 DW1000_TX_IMMEDIATE | DW1000_TX_RESPONSE_EXPECTED);
    gap_land_disarm();
    fx_quiet(f);
    if (! gap_land.landed)
	return "the completion never landed in the second send: the step"
	       " proves nothing";

    gap_land_arm(2, 2);
    dw1000_process_events(dw);
    gap_land_disarm();
    fx_quiet(f);
    if (! gap_land.landed || ! gap_land.in_rx)
	return "the second frame never landed in the pass: the step proves"
	       " nothing";
    seq_drain(dw);

    if ((seq_probe.rx_ok != 2) || (seq_probe.ids[0] != 1) ||
	(seq_probe.ids[1] != 2))
	return REASON("rx_ok ran %u times (ids %d, %d), want frames 1 and 2:"
		      " the second, landed in the pass, was handed back to the"
		      " chip unreported (status 0x%08" PRIx32 ")",
		      seq_probe.rx_ok, seq_probe.ids[0], seq_probe.ids[1],
		      sys_status(dw));
    return NULL;
}

static const char *
step_b1_one_toggle_per_frame(dw1000_t *dw, struct fx *f)
{
    const char *why = b1_run(dw, f);
    fx_lock(f)->hold_for_step = false;
    fx_unlock(f);
    (void)fx_release_held(f);
    seq_end(dw);
    return why;
}

/* W1a: double buffered under RXAUTR the chip enables the receiver again
 * by itself after a frame (UM 7.2.6 (a)), and the pass writes no RXENAB
 * of its own. A frame, then its pass, a second frame arriving in a gap
 * of that pass (each gap up to the toggle, one run each, as the
 * explorer counts gaps), the receiver on to take it, received over its
 * airtime (a plan's `airtime`): an enable written after the pass's
 * status read cut its reception (UM 7.2.14: the enable has the receiver
 * hunt for a preamble afresh), and the frame was never reported. Both
 * are reported, the receiver up after.
 */
static const char *
w1a_frame_run(dw1000_t *dw, struct fx *f, unsigned k, bool *landed)
{
    static const struct dw1000_emulation_rx_plan plan = { .airtime = true };
    const char *why;

    g_config->rxauto     = 1;
    g_config->rx_keep_on = 1;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&seq_probe, 0, sizeof(seq_probe));
    seq_probe.active = true;

    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    land_now(1);
    gap_land_arm(k, 2);
    gap_land.plan = &plan;
    dw1000_process_events(dw);
    gap_land_disarm();
    fx_quiet(f);
    *landed = gap_land.landed;
    if (! gap_land.landed || ! gap_land.in_rx)
	return NULL;              /* past the pass, or nothing heard */
    advance(f, 2 * dw1000_tx_get_frame_airtime(dw, FX_BURST_FRAME_LEN));
    fx_quiet(f);
    seq_drain(dw);

    if ((seq_probe.rx_ok != 2) || (seq_probe.ids[1] != 2))
	return REASON("a second frame arriving in gap %u of the frame's"
		      " pass: rx_ok ran %u times (ids %d, %d), its reception"
		      " cut (status 0x%08" PRIx32 ")", k, seq_probe.rx_ok,
		      seq_probe.ids[0], seq_probe.ids[1], sys_status(dw));
    if ((pmsc_state(dw) != 5) && (pmsc_state(dw) != 3))
	return REASON("the receiver is not up after the passes (PMSC %u)",
		      pmsc_state(dw));
    return NULL;
}

static const char *
step_w1a_no_enable_under_rxauto(dw1000_t *dw, struct fx *f)
{
    const char *why = NULL;
    bool        landed = true;

    for (unsigned k = 1; (why == NULL) && landed && (k < 64); k++) {
	why = w1a_frame_run(dw, f, k, &landed);
	seq_end(dw);
    }
    return why;
}

/* W1a, no reliance on RXAUTR where UM 7.2.6 (b) says it does nothing:
 * single buffered under RXAUTR the chip is idle after a good frame. The
 * receiver comes back as asked: by rx_keep_on (@p keep), or by the host's
 * start from rx_ok. A second frame is then heard and reported.
 */
static const char *
w1a_single_run(dw1000_t *dw, struct fx *f, bool keep)
{
    const char *why;

    g_config->dblbuff    = 0;
    g_config->rxauto     = 1;
    g_config->rx_keep_on = keep;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&seq_probe, 0, sizeof(seq_probe));
    seq_probe.active  = true;
    seq_probe.rxstart = ! keep;

    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    land_now(1);
    seq_drain(dw);
    if ((pmsc_state(dw) != 5) && (pmsc_state(dw) != 3))
	return REASON("single buffered under RXAUTR, %s: the receiver is"
		      " down after the frame's pass (PMSC %u)",
		      keep ? "rx_keep_on" : "a start from rx_ok",
		      pmsc_state(dw));
    land_now(2);
    seq_drain(dw);
    if ((seq_probe.rx_ok != 2) || (seq_probe.ids[1] != 2))
	return REASON("rx_ok ran %u times (second id %d), want frames 1 and"
		      " 2", seq_probe.rx_ok, seq_probe.ids[1]);
    return NULL;
}

static const char *
step_w1a_single_rxauto_comes_back(dw1000_t *dw, struct fx *f)
{
    const char *why = w1a_single_run(dw, f, true);
    seq_end(dw);
    if (why == NULL) {
	why = w1a_single_run(dw, f, false);
	seq_end(dw);
    }
    return why;
}

/* W1a, no reliance: double buffered under RXAUTR, a frame failing in
 * its PHY header (RXPHE, outside the swinging set: a failed FCS shows
 * only in the chip's record, which the RXAUTR re-enable resets, with
 * the pointers on one buffer). Its pass reports it through rx_error,
 * and the receiver is up after that pass.
 */
static const char *
w1a_error_run(dw1000_t *dw, struct fx *f)
{
    static const struct dw1000_emulation_rx_plan phy = { .phy_fail = true };
    uint8_t     frame[FX_BURST_FRAME_LEN];
    size_t      len;
    const char *why;

    g_config->rxauto     = 1;
    g_config->rx_keep_on = 1;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&seq_probe, 0, sizeof(seq_probe));
    seq_probe.active = true;

    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    fx_quiet(f);
    dw1000_emulation_rx_next(g_emulation, &phy);
    len = fx_burst_frame(frame, 1);
    fx_deliver(f, 0, frame, len, false);
    fx_quiet(f);
    seq_drain(dw);
    if ((seq_probe.rx_error != 1) ||
	! (seq_probe.st_error & DW1000_FLG_SYS_STATUS_RXPHE))
	return REASON("rx_error ran %u times (status 0x%08" PRIx32 ") for a"
		      " frame failing in its PHY header", seq_probe.rx_error,
		      seq_probe.st_error);
    if ((pmsc_state(dw) != 5) && (pmsc_state(dw) != 3))
	return REASON("the receiver is down after the error's pass (PMSC"
		      " %u)", pmsc_state(dw));
    return NULL;
}

static const char *
step_w1a_error_rxauto_up(dw1000_t *dw, struct fx *f)
{
    const char *why = w1a_error_run(dw, f);
    seq_end(dw);
    return why;
}

/* W1a, no reliance: double buffered under RXAUTR, three frames with none
 * reported, an overrun (UM 4.3.5). Its recovery reports rx_error with
 * RXOVRR, and the receiver is up after it.
 */
static const char *
w1a_overrun_run(dw1000_t *dw, struct fx *f)
{
    const char *why;

    g_config->rxauto     = 1;
    g_config->rx_keep_on = 1;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&seq_probe, 0, sizeof(seq_probe));
    seq_probe.active = true;

    (void)dw1000_rx_start(dw, DW1000_RX_IMMEDIATE);
    land_now(1);
    land_now(2);
    land_now(3);
    if (! (sys_status(dw) & DW1000_FLG_SYS_STATUS_RXOVRR))
	return REASON("no overrun (status 0x%08" PRIx32 "): the step proves"
		      " nothing", sys_status(dw));
    seq_drain(dw);
    if (! (seq_probe.st_error & DW1000_FLG_SYS_STATUS_RXOVRR))
	return REASON("rx_error ran %u times (status 0x%08" PRIx32 "): the"
		      " overrun was not reported", seq_probe.rx_error,
		      seq_probe.st_error);
    if ((pmsc_state(dw) != 5) && (pmsc_state(dw) != 3))
	return REASON("the receiver is down after the overrun's recovery"
		      " (PMSC %u)", pmsc_state(dw));
    return NULL;
}

static const char *
step_w1a_overrun_rxauto_up(dw1000_t *dw, struct fx *f)
{
    const char *why = w1a_overrun_run(dw, f);
    seq_end(dw);
    return why;
}


/* F-M1, the nodes' send: double buffered, RXAUTR clear, rx_keep_on. A
 * frame fails its CRC and stands unreported; the host idles the
 * transceiver and acknowledges the last completion, as Spank does before
 * each send (dw1000_txrx_idle(), dw1000_tx_clear_status_done()), then
 * sends. The restore in the acknowledgement does not enable over the
 * error: its interrupt is unmasked, a pass is due for it, and that pass
 * reports it once (rx_error, rx_bad_frame) and resets the receiver (UM
 * 4.1.6), though the detect bits beside RXFCE are never in SYS_MASK.
 * With @p spank false the send alone: the pass over the send reports the
 * error, and the completion's pass does not report the chip's record of
 * it (the pointers on one buffer, no detect bit) a second time.
 */
static void
fm_policy(struct fx *f, unsigned burst, int corrupt, bool hold)
{
    struct fx_policy *p = fx_lock(f);

    p->burst         = burst;
    p->corrupt       = corrupt;
    p->hold_for_step = hold;
    fx_unlock(f);
}

static const char *
fm1_run(dw1000_t *dw, struct fx *f, bool spank)
{
    uint8_t     payload[10] = { 0 };
    uint32_t    st;
    const char *why;
    int         rc;

    g_config->rxauto          = 0;
    g_config->rx_keep_on      = 1;
    g_config->cb.rx_bad_frame = cb_rx_bad_probe;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&bad_probe, 0, sizeof(bad_probe));
    fm_policy(f, 0, 0, false);
    if ((why = deliver(dw, f)) != NULL)         /* one damaged frame */
	return why;
    if (! status_stands(dw, DW1000_FLG_SYS_STATUS_RXFCE, &st))
	return REASON("no RXFCE standing (0x%08" PRIx32 ")", st);

    if (spank) {
	dw1000_txrx_idle(dw);
	dw1000_tx_clear_status_done(dw);
    }
    fm_policy(f, 0, -1, true);
    rc = dw1000_tx_send(dw, payload, sizeof(payload), DW1000_TX_IMMEDIATE);
    if (rc != 0)
	return REASON("send refused (%d)", rc);
    if (! hold_taken(f))
	return "the medium did not hold the completion";

    bad_probe.active = true;
    dw1000_process_events(dw);                  /* the pass over the send */
    if (! release_tx_done(f))
	return "no completion released";
    dw1000_process_events(dw);                  /* the completion's pass */
    bad_probe.active = false;
    if ((bad_probe.error_count != 1) || (bad_probe.bad_count != 1))
	return REASON("one damaged frame: rx_error ran %u times,"
		      " rx_bad_frame %u, want 1 and 1",
		      bad_probe.error_count, bad_probe.bad_count);
    return NULL;
}

static const char *
step_fm1_error_reported_once(dw1000_t *dw, struct fx *f, bool spank)
{
    const char *why = fm1_run(dw, f, spank);

    fm_policy(f, 0, -1, false);
    g_config->cb.rx_bad_frame = NULL;
    g_config->rxauto     = 1;
    g_config->rx_keep_on = 0;
    bad_probe.active     = false;
    return why;
}



/* F-M2: double buffered, RXAUTR clear, rx_keep_on. Frame A lands and
 * stands unreported; Spank's idle and acknowledgement enable over it,
 * sampling its DRX_CAR_INT and DRX_RXPACC_NOSAT for its pass
 * (dw->rx_live_kept), and a damaged frame lands on that enable. A
 * second enable over A before its pass, a second idle and
 * acknowledgement (@p refused false) or the restore of a delayed send
 * refused as too late (@p refused true), keeps A's sample: A's pass
 * hands A its own integrator and NOSAT, not the damaged frame's.
 */
static const char *
fm2_run(dw1000_t *dw, struct fx *f, bool refused)
{
    static const struct dw1000_emulation_rx_plan pa = {
	.carrier_integrator = -1000,
	.diag = { .rxpacc = 0x101, .rxpacc_nosat = 0x101, .fp_index = 0x1103,
		  .fp_ampl1 = 0x1104, .fp_ampl2 = 0x1105, .fp_ampl3 = 0x1106,
		  .std_noise = 0x1107, .cir_pwr = 0x1108 } };
    static const struct dw1000_emulation_rx_plan pb = {
	.carrier_integrator = 2000,
	.diag = { .rxpacc = 0x201, .rxpacc_nosat = 0x2ff, .fp_index = 0x2203,
		  .fp_ampl1 = 0x2204, .fp_ampl2 = 0x2205, .fp_ampl3 = 0x2206,
		  .std_noise = 0x2207, .cir_pwr = 0x2208 } };
    uint8_t     payload[10] = { 0 };
    const char *why;
    int         rc = 0;

    g_config->rxauto     = 0;
    g_config->rx_keep_on = 1;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&held_probe, 0, sizeof(held_probe));
    dw1000_emulation_rx_next(g_emulation, &pa);
    dw1000_emulation_rx_next(g_emulation, &pb);
    if ((why = deliver(dw, f)) != NULL)         /* frame A, unreported */
	return why;

    fm_policy(f, 1, 0, false);                  /* a damaged frame next */
    dw1000_txrx_idle(dw);
    dw1000_tx_clear_status_done(dw);
    (void)frames_landed(f);

    if (refused) {
	dw1000_txrx_set_time(dw, (dw1000_get_system_time(dw) - 0x100000ull) &
			     ((1ull << DW1000_TIME_CLOCK_BITS) - 1));
	rc = dw1000_tx_send(dw, payload, sizeof(payload),
			    DW1000_TX_DELAYED_START);
	if (rc != DW1000_TX_ERR_TOO_LATE)
	    return REASON("the delayed send was not refused as too late"
			  " (%d)", rc);
    } else {
	dw1000_txrx_idle(dw);
	dw1000_tx_clear_status_done(dw);
    }

    held_probe.active = true;
    dw1000_process_events(dw);
    held_probe.active = false;
    if (held_probe.rx_ok < 1)
	return "frame A was not reported";
    if ((held_probe.got[0].cint != pa.carrier_integrator) ||
	(held_probe.got[0].diag.rxpacc_nosat != pa.diag.rxpacc_nosat))
	return REASON("frame A was handed integrator %" PRId32 " and NOSAT"
		      " 0x%x, want %d and 0x%x", held_probe.got[0].cint,
		      (unsigned)held_probe.got[0].diag.rxpacc_nosat,
		      (int)pa.carrier_integrator,
		      (unsigned)pa.diag.rxpacc_nosat);
    return NULL;
}

static const char *
step_fm2_sample_kept(dw1000_t *dw, struct fx *f, bool refused)
{
    const char *why = fm2_run(dw, f, refused);

    fm_policy(f, 0, -1, false);
    g_config->rxauto     = 1;
    g_config->rx_keep_on = 0;
    held_probe.active    = false;
    return why;
}


/* F-M1's guard, the nodes' path: double buffered, RXAUTR clear,
 * rx_keep_on. Frame A lands; its pass writes the early RXENAB, and a
 * damaged frame lands on that enable, before the pass's clear takes the
 * detect bits (DW1000.md, "With the buffer pointers aligned"). RXFCE then
 * stands with no detect bit and the pointers on one buffer (UM 4.3.2),
 * which is also how the chip's record of a reported error reads. It was
 * never reported: the next pass reports it once (rx_error,
 * rx_bad_frame), the line falls, and the receiver is up again.
 */
static const char *
fm1_guard_run(dw1000_t *dw, struct fx *f)
{
    unsigned    passes = 0;
    uint32_t    st;
    const char *why;

    g_config->rxauto          = 0;
    g_config->rx_keep_on      = 1;
    g_config->cb.rx_bad_frame = cb_rx_bad_probe;
    if ((why = restart(dw, f)) != NULL)
	return why;
    memset(&bad_probe, 0, sizeof(bad_probe));
    dw1000_txrx_off(dw);
    if ((why = deliver(dw, f)) != NULL)         /* frame A */
	return why;

    fm_policy(f, 1, 0, false);                  /* on A's early RXENAB */
    bad_probe.active = true;
    dw1000_process_events(dw);                  /* A's pass */
    if (! frames_landed(f))
	return "the damaged frame did not land in A's pass";
    st = sys_status(dw);
    if ((st & (DW1000_FLG_SYS_STATUS_RXFCE  | DW1000_FLG_SYS_STATUS_RXPRD |
	       DW1000_FLG_SYS_STATUS_RXSFDD | DW1000_FLG_SYS_STATUS_RXPHD)) !=
	DW1000_FLG_SYS_STATUS_RXFCE)
	return REASON("not RXFCE alone after A's pass (0x%08" PRIx32 ")", st);

    for (; (passes < 8) && (sys_status(dw) & DW1000_FLG_SYS_STATUS_IRQS);
	 passes++) {
	dw1000_process_events(dw);
	fx_quiet(f);
    }
    bad_probe.active = false;
    if ((bad_probe.error_count != 1) || (bad_probe.bad_count != 1))
	return REASON("one damaged frame: rx_error ran %u times,"
		      " rx_bad_frame %u, want 1 and 1",
		      bad_probe.error_count, bad_probe.bad_count);
    if (passes != 1)
	return REASON("%u passes for one error, want 1", passes);
    if (! E_IS_STATE(&g_emulation->core, RX))
	return "the receiver is down after the error's pass";
    return NULL;
}

static const char *
step_fm1_guard_spares_a_new_error(dw1000_t *dw, struct fx *f)
{
    const char *why = fm1_guard_run(dw, f);

    fm_policy(f, 0, -1, false);
    g_config->cb.rx_bad_frame = NULL;
    g_config->rxauto     = 1;
    g_config->rx_keep_on = 0;
    bad_probe.active     = false;
    dw1000_txrx_off(dw);
    fx_quiet(f);
    return why;
}

int
main(void)
{
    struct fx   *f;
    struct dw1000_emulation *emulation;
    dw1000_t     dw;
    struct fx_wire *wire;
    rsvc_t      *rsvc;
    dw1000_t     wired;
    const char  *why;

    static struct dw1000_ioline ioline_irq   = { .line = DW1000_IOLINE_IRQ   };
    static struct dw1000_ioline ioline_reset = { .line = DW1000_IOLINE_RESET };
    static dw1000_spi_driver_t spi;
    static struct dw1000_ioline wire_irq   = { .line = DW1000_IOLINE_IRQ   };
    static struct dw1000_ioline wire_reset = { .line = DW1000_IOLINE_RESET };
    static dw1000_spi_driver_t wire_spi;
    static dw1000_config_t     wire_config;

    /* Double buffered, and with the receiver re-enabling itself: UM
     * 4.3.1 recommends the pair, and without the second the burst the
     * medium sends would be one frame followed by silence.
     */
    static dw1000_config_t config = {
	.spi              = &spi,
	.irq              = &ioline_irq,
	.reset            = &ioline_reset,
	.wakeup           = NULL,
	.leds             = 0,
	.lde_loading      = 1,
	.dblbuff          = 1,
	.rxauto           = 1,
	.tx_antenna_delay = 16436,
	.rx_antenna_delay = 16436,
	/* Present but empty. Nothing here waits on a callback (the steps
	 * read registers), but dw1000_initialise() unmasks only the
	 * events it has somewhere to report, and one step needs RXFCG
	 * unmasked to have an IRQS worth checking.
	 */
	.cb.tx_done       = cb_tx_done_probe,
	.cb.rx_ok         = cb_rx_probe,
	.cb.rx_error      = cb_rx_error_probe,
	.cb.rx_timeout    = cb_nothing,
    };

    struct dw1000_radio radio = {
	.channel  = 5,
	.prf      = DW1000_PRF_64MHZ,
	.rx_pac   = DW1000_PAC8,
	.tx_plen  = DW1000_PLEN_128,
	.tx_pcode = 10,
	.rx_pcode = 10,
	.bitrate  = DW1000_BITRATE_6800KBPS,
	.tx_power = DW1000_TX_POWER_AUTO,
	.proprietary.sfd = 0,
#if DW1000_WITH_PROPRIETARY_LONG_FRAME
	.proprietary.long_frames = 1,
#endif
    };

    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGALRM, on_alarm);
    alarm(60);

    /* The air: a frame reaches the node only as part of a burst a step
     * asked for, never as the echo of a send. */
    f         = fx_create_sim(0x0000010000000ull, line_cb, NULL);
    emulation = fx_emulation(f);
    fx_lock(f)->deliver = false;
    fx_unlock(f);

    ioline_irq.emulation   = emulation;
    ioline_reset.emulation = emulation;
    spi.emulation          = emulation;

    dw1000_init(&dw, &config);
    dw1000_hardreset(&dw);
    if (dw1000_initialise(&dw) != 0) {
	fprintf(stderr, "dblbuff: dw1000_initialise failed\n");
	return 1;
    }
    if (dw1000_configure(&dw, &radio) != 0) {
	fprintf(stderr, "dblbuff: dw1000_configure failed\n");
	return 1;
    }

    /* No receive timeout: a step that waits for a burst must not have
     * the receiver switch itself off underneath it.
     */
    dw1000_rx_set_timeout(&dw, 0);
    dw1000_rx_set_timeout_preamble(&dw, 0);

    g_config    = &config;
    g_radio     = radio;
    g_emulation = emulation;
    g_fx        = f;

    /* The wire, before rsvc_open(), which sends RSVC_OPEN and waits for
     * the reply; then its node, configured as the air's.
     */
    if ((wire = fx_wire_start("dblbuff")) == NULL) {
	fprintf(stderr, "dblbuff: cannot start the wire\n");
	return 1;
    }
    if ((rsvc = rsvc_open((char *)fx_wire_path(wire), (char *)"dblbuff",
			  NULL)) == NULL) {
	fprintf(stderr, "dblbuff: rsvc_open failed\n");
	return 1;
    }
    if ((g_wire = dw1000_emulation_create(rsvc, line_cb, NULL)) == NULL) {
	fprintf(stderr, "dblbuff: dw1000_emulation_create failed\n");
	return 1;
    }
    wire_irq.emulation    = g_wire;
    wire_reset.emulation  = g_wire;
    wire_spi.emulation    = g_wire;
    wire_config           = config;
    wire_config.spi       = &wire_spi;
    wire_config.irq       = &wire_irq;
    wire_config.reset     = &wire_reset;
    g_wire_config         = &wire_config;
    dw1000_init(&wired, &wire_config);
    if ((why = restart(&wired, NULL)) != NULL) {
	fprintf(stderr, "dblbuff: the wire node: %s\n", why);
	return 1;
    }

    step("aligned at reset",        step_aligned_at_reset(&dw, f));
    step("one frame moves ICRBP",   step_one_frame_moves_ic(&dw, f));
    step("two frames, two sets",    step_two_frames_two_sets(&dw, f));
    step("second frame interrupts", step_second_frame_interrupts(&dw, f));
    step("bad crc keeps buffer",    step_bad_crc_keeps_buffer(&dw, f));
    step("three frames overrun",    step_overrun(&dw, f));
    step("an overrun is recovered in the pass, no frame to rx_ok",
                                    step_overrun_recovered_in_the_pass(&dw, f));
    step("single buffered",         step_single_buffered(&dw, f));
    step("dblbuff needs rx_error",  step_dblbuff_needs_rx_error(&dw, f));
    step("xtrim above 0x1f refused", step_xtrim_out_of_range(&dw, f));
#if DW1000_WITH_PROPRIETARY_LONG_FRAME
    step("errata RX-1 long send",   step_errata_rx1(&dw, f));
    step("errata RX-1 long send before the pass",
                                    step_errata_rx1_unreported(&dw, f));
    step("errata RX-1 in the model: octet 128 of the second buffer",
                                    step_errata_rx1_model(&dw, f));
    step("errata RX-1: a frame landed before the send's TRXOFF",
                                    step_errata_rx1_after_trxoff(&dw, f));
#endif
#if DW1000_WITH_SPI_COUNT && DW1000_WITH_EXTENDED_SEND
    step("a refused extended send writes none of its frame",
                                    step_extended_refusal_writes_nothing(&dw, f));
#endif
    step("frame held across txrx_off",
                                    step_hold_survives_txrx_off(&dw, f));
    step("a queued frame survives rx_start",
                                    step_rx_start_keeps_a_queued_frame(&dw, f));
    step("an error beside a good frame",
                                    step_error_beside_a_good_frame(&dw, f));
    step("the receiver reset waits for a frame held before rx_error",
                                    step_reset_waits_for_frame_held(&dw, f));
    step("a stale frame is told apart",
                                    step_stale_frame_told_apart(&dw, f));
    step("a cut LDE run is an error",
                                    step_lde_cut_frame_is_an_error(&dw, f));
    step("a TRXOFF cancels an LDE run already on its way",
                                    step_trxoff_cancels_lde_on_its_way(&wired, wire));
    step("a frame during an LDE run is dropped",
                                    step_frame_during_lde_dropped(&dw, f));
    step("a TRXOFF cancels a frame wait timeout already on its way",
                                    step_trxoff_cancels_rxto_on_its_way(&wired));
    step("the carrier integrator is the frame's",
                                    step_carrier_integrator_is_the_frames(&dw, f));
    step("DRX_RXPACC_NOSAT and the power estimates lost under rxauto",
                                    step_nosat_lost_under_rxauto(&dw, f));
    step("the receive diagnostics are the frame's",
                                    step_rx_diagnostics_are_the_frames(&dw, f));
    step("both held at entry, RXAUTR: the older frame's samples unknown",
                                    step_held_samples_rxauto(&dw, f));
    step("both held at entry, rx_start over a frame: samples kept",
                                    step_held_samples_start(&dw, f));
    step("an enable over a frame not reported: its samples kept",
                                    step_enable_over_frame_samples(&dw, f));
    step("the re-arm stamp, for the probe",
                                    step_rx_rearm_stamp(&dw, f));
    step("a lost receiver enable is started again",
                                    step_lost_rx_enable(&dw, f));
    step("a frame landed in the pass is not wiped by its clear",
                                    step_frame_in_the_pass(&dw, f));

    step("a bad frame reaches rx_bad_frame before rx_error",
                                    step_rx_bad_frame(&dw, f));
    step("double buffered, a bad frame's diagnostics are the frame's",
                                    step_bad_frame_diagnostics_are_the_frames(&dw, f));
    step("W2: a frame landed after a timeout's read survives its clear",
                                    step_w2_clear_spares_frame(&dw, f));
    step("W3: a frame landed at a start's status read is left to its pass",
                                    step_w3_start_leaves_frame(&dw, f));
    step("D1: a start with both buffers held is recorded",
                                    step_d1_start_both_held(&dw, f));
    step("O1: an off with both buffers held leaves no frame standing",
                                    step_o1_off_both_held(&dw, f));
    step("RC: an error's pass leaves no line up over the chip's record",
                                    step_rc_error_pass_holds(&dw, f));
    step("RD: an error's pass leaves the receiver unexposed",
                                    step_rd_error_pass_unexposed(&dw, f));
    step("E1: a restore over a timeout not reported records the start",
                                    step_e1_restore_leaves_timeout(&dw, f));
    step("a configure drops a frame not reported",
                                    step_cfg_drops_frame(&dw, f));
    step("E2: single buffered, a frame landed in an error's pass is reported",
                                    step_e2_pass_spares_frame(&dw, f));
    step("V1: no frame is reported after an overrun's recovery",
                                    step_v1_overrun_reports_no_frame(&dw, f));
    step("B1: one toggle per frame reported, both buffers held in the pass",
                                    step_b1_one_toggle_per_frame(&dw, f));
    step("W1a: under RXAUTR the pass writes no enable over a frame landed"
	 " after its read", step_w1a_no_enable_under_rxauto(&dw, f));
    step("W1a: single buffered under RXAUTR the receiver comes back as"
	 " asked", step_w1a_single_rxauto_comes_back(&dw, f));
    step("W1a: under RXAUTR the receiver is up after an error's pass",
                                    step_w1a_error_rxauto_up(&dw, f));
    step("W1a: under RXAUTR the receiver is up after an overrun's recovery",
                                    step_w1a_overrun_rxauto_up(&dw, f));
    step("F-M1: a CRC error standing over Spank's idle and acknowledgement"
	 " is reported once", step_fm1_error_reported_once(&dw, f, true));
    step("F-M1: a CRC error handed over a send is reported once, not again"
	 " from the chip's record", step_fm1_error_reported_once(&dw, f, false));
    step("F-M2: a second enable over a frame kept keeps its sample",
                                    step_fm2_sample_kept(&dw, f, false));
    step("F-M2: a refused delayed send's restore keeps the sample",
                                    step_fm2_sample_kept(&dw, f, true));
    step("F-M1: a CRC error landed on a pass's early enable is reported"
	 " once", step_fm1_guard_spares_a_new_error(&dw, f));

    dw1000_txrx_off(&dw);
    dw1000_txrx_off(&wired);
    fx_quiet(f);
    if (!dw1000_emulation_irq_drain(g_wire, EVENT_TIMEOUT_MS))
	fprintf(stderr, "dblbuff: the wire node's edges did not drain in"
		" %d ms\n", EVENT_TIMEOUT_MS);
    fx_destroy(f);
    dw1000_emulation_destroy(g_wire);
    rsvc_free(rsvc);
    fx_wire_stop(wire);

    return failures == 0 ? 0 : 1;
}

// Local Variables:
// mode: c
// c-basic-offset: 4
// End:
