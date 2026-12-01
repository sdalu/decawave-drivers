/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The emulation, seen from outside: how to build one, and what it says
 * on the socket.
 *
 * The register model is driven by the port (the SPI and IO line calls of
 * dw1000/osal.h); what it cannot answer on its own, the air, it asks
 * a medium server over the rsvc unix socket, as `struct
 * dw1000_driver_iopkt` messages of type DW1000_RSVC_TX, RX, TX_DONE and
 * RX_CONFIG.
 *
 * The struct is the contract with that server, which is a separate
 * program and need not be written in C: the layout below is packed and
 * little-endian-on-the-wire by virtue of both ends being the same host,
 * and its fields and numeric constants must not move. Anything a server
 * implementer needs is in this one header.
 */

#ifndef __DW1000_EMULATION_H__
#define __DW1000_EMULATION_H__

#include <pthread.h>
#include <stdint.h>
#include <stddef.h>

#include "dw1000/dw1000.h"
#include "rsvc.h"


/*----------------------------------------------------------------------*/
/* Lifecycle                                                            */
/*----------------------------------------------------------------------*/

struct dw1000_emulation;

/**
 * Create a DW1000 register model attached to a remote service.
 *
 * @param rsvc		connection to the medium server
 * @param line_cb	called with DW1000_IOLINE_IRQ once for each rising
 *			edge of the model's interrupt line, in order, on
 *			the model's own IRQ thread and never concurrently
 *			with itself; it may call the driver
 * @param line_args	opaque argument for @p line_cb
 *
 * @return the emulation, to be stored in the `emulation` field of the
 *         ioline and SPI driver structures of dw1000/osal.h
 */
struct dw1000_emulation *
dw1000_emulation_create(rsvc_t *rsvc, void (*line_cb)(int line, void *args), void *line_args);

/**
 * Reset the register model to its power-on content.
 *
 * @param e		the emulation
 */
void dw1000_emulation_reset(struct dw1000_emulation *e);

/**
 * Drop the next transmit start, as the chip does under Errata 1.4 3.1
 * (TX-1) and when a start is written into an active receiver: the
 * TXSTRT is taken and nothing follows, no transmit flag, no completion,
 * the state unchanged. One start only; the one after goes out as usual.
 * For a test of what a host and the driver make of a send that never
 * began.
 */
void dw1000_emulation_drop_next_start(struct dw1000_emulation *e);

/**
 * Count the host writes to RF_CONF (0x28), any part of it, and to
 * TX_CAL's TC_SARC made while the model's transmitter is waiting for
 * DX_TIME or on the air: the writes of a temperature and voltage read,
 * which UM 3.1 has the host make in IDLE only. The model takes them as
 * any other write and only counts them. The count starts at 0 when the
 * model is created and only grows; a reset does not clear it, so that a
 * write made before one is still counted after it. For a test of a host
 * that never reads the temperature beside a send.
 *
 * @param e		the emulation
 *
 * @return the number of such writes since the model was created
 */
unsigned dw1000_emulation_rf_writes_in_send(struct dw1000_emulation *e);

/**
 * Fail the next frame delivered to the model in its PHY header, as the
 * chip does when the header does not decode (UM 4.3.2, 4.3.3, 7.2.17):
 * RXPRD, RXSFDD, RXPHD and RXPHE are raised and none of RXDFR, RXFCG
 * and RXFCE, ICRBP stays where it is and the receive buffer keeps what
 * it held; with RXAUTR set the receiver goes back to hunting preamble,
 * with it clear it goes idle. One frame only; the one after it is
 * received as usual.
 *
 * None of those four bits is part of the double buffered swinging set,
 * so the error stands in the status word whichever buffer the host is
 * on. For a test of a receive error read in the same word as a good
 * frame's RXFCG, which the model's own bad-FCS error cannot produce,
 * RXFCE swinging with RXFCG.
 */
void dw1000_emulation_fail_next_frame(struct dw1000_emulation *e);

/**
 * Set the carrier recovery integrator the model reports for the frames
 * it receives from now on (`DRX_CAR_INT`, UM 7.2.40.11), as the raw
 * register: 21 bits signed, positive for a local clock faster than the
 * sender's. The model has no clocks to derive it from, so it is a given.
 *
 * Written with each frame as it is demodulated, and once only: like the
 * chip's, the register is not in the double buffered swinging set, so
 * the next frame overwrites it whichever buffer the host is on. For a
 * test of a host reading the frame's integrator rather than the next
 * one's.
 *
 * Like the LDE knob below it stands until changed or the model is reset,
 * which sets it back to 0.
 *
 * @param e		the emulation
 * @param value		the integrator, sign-extended to 32 bits
 */
void dw1000_emulation_carrier_integrator(struct dw1000_emulation *e,
					 int32_t value);

/**
 * The receive diagnostics the model reports for a frame: the raw
 * register values, each in the field and section the driver's
 * `dw1000_rxdiag_t` names.
 */
struct dw1000_emulation_rx_diagnostics {
    uint16_t rxpacc;            /* RX_FINFO.RXPACC, 12 bits (UM 7.2.18) */
    uint16_t rxpacc_nosat;      /* DRX_RXPACC_NOSAT (DRX_CONF 0x27:2C)  */
    uint16_t fp_index;          /* RX_TIME.FP_INDEX (UM 7.2.23)         */
    uint16_t fp_ampl1;          /* RX_TIME.FP_AMPL1 (UM 7.2.23)         */
    uint16_t fp_ampl2;          /* RX_FQUAL.FP_AMPL2 (UM 7.2.20)        */
    uint16_t fp_ampl3;          /* RX_FQUAL.FP_AMPL3 (UM 7.2.20)        */
    uint16_t std_noise;         /* RX_FQUAL.STD_NOISE (UM 7.2.20)       */
    uint16_t cir_pwr;           /* RX_FQUAL.CIR_PWR (UM 7.2.20)         */
};

/**
 * Set the receive diagnostics the model reports for the frames it
 * receives from now on. The model has no signal to derive them from, so
 * they are a given, and the same for every frame until changed.
 *
 * The model writes them with each frame: `RXPACC` with the rest of
 * `RX_FINFO` and `DRX_RXPACC_NOSAT` beside `DRX_CAR_INT`, as the frame
 * is demodulated; `FP_INDEX`, `FP_AMPL1` and `RX_FQUAL` where it writes
 * the rest of `RX_TIME`, so after the LDE length
 * dw1000_emulation_lde_delay() gives. Every register but
 * `DRX_RXPACC_NOSAT` is in the double buffered swinging set; that one
 * is a single register the next frame overwrites whichever buffer the
 * host is on. For a test of a host reading the frame's values rather
 * than the next one's.
 *
 * Like the knobs above it stands until changed or the model is reset,
 * which sets every value back to 0.
 *
 * @param e		the emulation
 * @param diag		the values, or NULL to set every one to 0
 */
void dw1000_emulation_rx_diagnostics(
    struct dw1000_emulation *e,
    const struct dw1000_emulation_rx_diagnostics *diag);

/**
 * Give the LDE a run of its own, @p ticks device clock ticks long.
 *
 * Zero, the default and the value a reset restores, keeps a reception
 * atomic: everything the chip writes for a frame is written at once,
 * which is what the model always did. Otherwise every reception
 * completes in two steps.
 *
 * At the first the frame is in: the payload reaches `RX_BUFFER`,
 * `RX_FINFO` is written, `RXPRD`, `RXSFDD`, `RXPHD` and `RXDFR` are
 * raised with `RXFCG` or `RXFCE`, and the chip's record of its last
 * reception is set. `LDEDONE` stays clear, `RX_TIME` keeps the stamp it
 * held for the previous frame into that buffer, `RX_TTCKI` and
 * `RX_TTCKO` keep theirs, and `ICRBP` does not move.
 *
 * At the second, @p ticks later, the run finishes: the three timestamp
 * registers are written, `LDEDONE` is set in the buffer's set and in
 * the record, and a frame with a good CRC moves `ICRBP` on (UM 4.3.2).
 *
 * A `TRXOFF` between the two cancels the second, as it cancels every
 * other deadline the model holds: `LDEDONE` never comes, `RX_TIME`
 * keeps the previous frame's stamp and `ICRBP` stays where it was. That
 * is the cut of `DW1000.md`, "A TRXOFF between RXFCG and LDEDONE leaves
 * the frame without its timestamp, and the IC pointer where it was",
 * and the reason the knob exists: a host cannot otherwise be shown a
 * good frame whose timestamp is not its own.
 *
 * What the bench measured is the cut and only the cut (5 of 4482 and
 * 11 of 4415 deliveries over two duplex soaks): a reception a
 * `TRXOFF` terminates after its payload and CRC are in posts `RXFCG`
 * and never posts `LDEDONE`, whatever the host does next. Whether an
 * untouched run ends before or after `RXFCG` was not measured, and the
 * two steps of the model are not a claim that it ends after: the knob
 * gives the run a length only so that a `TRXOFF` has somewhere to fall
 * inside it.
 *
 * Unlike the two knobs above it is not a one-shot: it stands until it
 * is set back to 0 or the model is reset.
 *
 * @param e		the emulation
 * @param ticks		length of the run, in units of
 *			@p DW1000_TIME_CLOCK_HZ; 0 for an atomic reception
 */
void dw1000_emulation_lde_delay(struct dw1000_emulation *e, uint32_t ticks);

#if defined(DW1000_EMULATION_TEST_HOOKS)
/**
 * Set the channel impulse response the model gives the frames it
 * receives from now on: the content each one leaves in the accumulator
 * (ACC_MEM, register 0x25, UM 7.2.38). The model has no signal to
 * derive one from, so it is a given, the same for every frame until
 * changed.
 *
 * A frame copies it in as it is demodulated; setting it changes nothing
 * the accumulator already holds. A host read follows the chip as the
 * bench measured it (DW1000.md, "The accumulator reads as zeros while
 * the receiver is on"): zeros while the receiver is on, the last frame's
 * content once it is off, a receiver enabled and turned off again with
 * nothing received leaving that content in place. Every read starts
 * with the chip's dummy octet, which reads 0.
 *
 * Compiled only when DW1000_EMULATION_TEST_HOOKS is defined. Not touched
 * by a reset, which clears the accumulator itself.
 *
 * @param e		the emulation
 * @param cir		@p DW1000_LEN_ACC_MEM octets, or NULL for zeros
 * @param len		the length of @p cir: anything but
 *			@p DW1000_LEN_ACC_MEM is a fatal error
 */
void dw1000_emulation_accumulator(struct dw1000_emulation *e,
				  const uint8_t *cir, size_t len);

/**
 * Hold the model's thread in the gap between taking a due deadline off
 * its slot and running its action.
 *
 * The thread runs every action with the mutex dropped, so a host can
 * cancel an operation whose action is already on its way, and the
 * action has to find out for itself that it no longer applies. That gap
 * is a few instructions wide and no test could otherwise land a TRXOFF
 * in it. With @p hold set, the next deadline that comes due is taken
 * and then waits, with the mutex released, until the hold is cleared;
 * the host can do anything meanwhile. Clearing the hold lets the action
 * run, and dw1000_emulation_stop() lets it go as well.
 *
 * Compiled only when DW1000_EMULATION_TEST_HOOKS is defined, which the
 * suite does and no consumer should; off until set, and not touched by
 * a reset.
 *
 * @param e		the emulation
 * @param hold		true to hold the next due deadline, false to
 *			release it
 */
void dw1000_emulation_timer_hold(struct dw1000_emulation *e, bool hold);

/**
 * Wait for the model's thread to be holding a deadline it has taken
 * (dw1000_emulation_timer_hold()).
 *
 * @param e		the emulation
 * @param timeout_ms	how long to wait at most
 *
 * @return true once a deadline is held, false if none was within
 *         @p timeout_ms
 */
bool dw1000_emulation_timer_wait_held(struct dw1000_emulation *e,
				      uint32_t timeout_ms);

/**
 * How many deadline actions the model's thread has run to their end
 * since the model was created.
 *
 * Releasing a held deadline (dw1000_emulation_timer_hold()) lets its
 * action run, and the action then decides for itself whether it still
 * applies. A test that judges what it did reads this count before the
 * release and waits for it to move on
 * (dw1000_emulation_timer_wait_actions()), rather than sleeping and
 * hoping the thread was scheduled meanwhile. Not touched by a reset.
 *
 * @param e		the emulation
 *
 * @return the count
 */
unsigned dw1000_emulation_timer_actions(struct dw1000_emulation *e);

/**
 * Wait for the model's thread to have run @p count deadline actions in
 * all (dw1000_emulation_timer_actions()).
 *
 * @param e		the emulation
 * @param count		the count to reach
 * @param timeout_ms	how long to wait at most
 *
 * @return true once the count is reached, false if it was not within
 *         @p timeout_ms
 */
bool dw1000_emulation_timer_wait_actions(struct dw1000_emulation *e,
					 unsigned count,
					 uint32_t timeout_ms);
#endif

/**
 * Wait for every edge of the interrupt line raised so far to have been
 * delivered: the IRQ thread idle, no line callback running and none
 * owed.
 *
 * Test-facing. Edges are delivered on the IRQ thread, after the call
 * that raised them has returned; a test that clears what its line
 * callback recorded calls this first, so that an edge its previous
 * action raised does not land after the clear. An edge raised while
 * this waits (a frame the medium delivers meanwhile) is waited for too.
 * Returns at once once dw1000_emulation_stop() has run.
 *
 * Must not be called from the line callback, which would wait for
 * itself until the bound runs out.
 *
 * @param e		the emulation
 * @param timeout_ms	the bound on the wait, in milliseconds
 *
 * @return true once drained, false if still delivering at the bound
 */
bool dw1000_emulation_irq_drain(struct dw1000_emulation *e,
				uint32_t timeout_ms);

/**
 * Stop the model's own threads.
 *
 * The model runs a thread to meet the times a host programs into DX_TIME
 * and to expire the receive timeouts, and that thread talks to the
 * medium server; and an IRQ thread, the only caller of the line
 * callback. Joining them is therefore the first of the three steps a
 * clean shutdown takes, and it has to come before the connection is
 * closed: a deadline that fired into a closed connection would wait for
 * a reply nobody is left to deliver. Once this returns no line callback
 * runs again; edges raised and not yet delivered are dropped.
 *
 * Idempotent. Must not be called from the line callback: that would be
 * the IRQ thread waiting for itself to return.
 *
 * @param e		the emulation, or NULL
 */
void dw1000_emulation_stop(struct dw1000_emulation *e);

/**
 * Release the model.
 *
 * Shutting down has an order, and it is not negotiable, because the
 * model and the rsvc connection each hold a thread that calls into the
 * other:
 *
 *   1. @p dw1000_emulation_stop(e)  : after this the model makes no
 *                                      further calls on the connection;
 *   2. @p rsvc_close(rsvc)          : after this the reader thread has
 *                                      been joined, so no frame can
 *                                      arrive in the model;
 *   3. @p dw1000_emulation_destroy(e).
 *
 * Step 1 is done for you if it has not been done already, which is safe
 * whenever nothing is arriving. Step 2 is not: destroying the model
 * while the connection is open leaves the reader thread able to deliver
 * a frame into freed memory.
 *
 * @param e		the emulation, or NULL
 */
void dw1000_emulation_destroy(struct dw1000_emulation *e);


/*----------------------------------------------------------------------*/
/* The clock                                                            */
/*----------------------------------------------------------------------*/

/**
 * The device time, now, as SYS_TIME would read it.
 *
 * The model has no oscillator to count, so it derives the device clock
 * from the host's CLOCK_REALTIME by the same formula the reference
 * medium server uses: seconds since the epoch times
 * @p DW1000_TIME_CLOCK_HZ, truncated, kept to 40 bits. That is what puts
 * a node's SYS_TIME on the same timeline as the RX and TX timestamps the
 * server hands it, which is the whole point: a delayed send is programmed
 * as "this many ticks after the timestamp of the frame I just received",
 * and the two have to be comparable.
 *
 * A medium server sharing the host should stamp with this same clock. It
 * is exported so that a medium living in the same process (as
 * tests/emulation does) can call it rather than reimplement it.
 *
 * @note Not the drifted clock. The reference server applies a per-node
 *       clock drift it is told about by its controller, which the node
 *       is never told; a node whose drift is non-zero therefore has a
 *       SYS_TIME that runs at a slightly different rate from the
 *       timestamps it is given. See port/emulation/README.md.
 *
 * @return device time in units of @p DW1000_TIME_CLOCK_HZ, 40 bits
 */
uint64_t dw1000_emulation_clock(void);

/**
 * A clock the model can run on, in place of real time.
 *
 * The model reads the time through now() and sleeps until a deadline
 * through wait_until(); both count device ticks on the same timeline, as
 * 64-bit values that are not masked to 40 bits.
 */
struct dw1000_emulation_clock {
    /** The device time, in units of @p DW1000_TIME_CLOCK_HZ, unmasked. */
    uint64_t (*now)(void *arg);

    /**
     * Waits on @p cond, with @p mutex held as pthread_cond_timedwait()
     * requires, until @p cond is signalled or the clock reaches @p at
     * (device ticks, as now() counts them). Returns 0 when signalled,
     * ETIMEDOUT when @p at was reached or already passed. A clock that
     * is stopped must not let a real-time timeout end the wait: only its
     * advance, or a signal, does.
     */
    int (*wait_until)(void *arg, pthread_cond_t *cond,
		      pthread_mutex_t *mutex, uint64_t at);

    void *arg;				/**< passed to both functions */
};

/**
 * Installs the clock the model runs on, for the whole process.
 *
 * The default is CLOCK_REALTIME scaled as dw1000_emulation_clock()
 * describes, which is what a medium server stamps its frames with. The
 * clock is read by the model's threads without a lock, so it is replaced
 * only while no model exists: a call while one does is a fatal error.
 * dw1000_emulation_clock() follows it; dw1000_now(), the host clock, does
 * not. @p clock must outlive every model created after the call.
 *
 * @param clock		the clock, or NULL for real time
 */
void dw1000_emulation_clock_set(const struct dw1000_emulation_clock *clock);

#if defined(DW1000_EMULATION_TEST_HOOKS)
/**
 * The test clock, to install with dw1000_emulation_clock_set().
 *
 * It counts as the default clock does until it is frozen
 * (dw1000_emulation_clock_freeze()); frozen, time moves only by
 * dw1000_emulation_clock_advance(); thawed, it runs on from the value it
 * stood at, so it then stays behind real time. It is one clock for the
 * process, as the installed clock is.
 *
 * Compiled only when DW1000_EMULATION_TEST_HOOKS is defined.
 *
 * @return the clock, which lives as long as the process
 */
const struct dw1000_emulation_clock *dw1000_emulation_clock_test(void);

/**
 * Stops the test clock at its current value. A model waiting for a
 * deadline then waits until an advance or thaw reaches it, whatever real
 * time does.
 *
 * Fatal unless the test clock is installed and running.
 */
void dw1000_emulation_clock_freeze(void);

/**
 * Moves the frozen test clock on by @p ticks, and wakes every model
 * waiting on it so that each finds its deadlines due, if they are. What
 * those deadlines then do happens on the model's threads, after this
 * returns: dw1000_emulation_settle() waits for it.
 *
 * Fatal unless the test clock is installed and frozen. Must not be
 * called while a model is being destroyed.
 *
 * @param ticks		device ticks, at DW1000_TIME_CLOCK_HZ
 */
void dw1000_emulation_clock_advance(uint64_t ticks);

/**
 * Lets the frozen test clock run again from the value it stands at, with
 * no jump.
 *
 * Fatal unless the test clock is installed and frozen.
 */
void dw1000_emulation_clock_thaw(void);

/**
 * Waits, bounded in real time, until the model is quiescent: its
 * deadline thread parked with no deadline at or before now and no
 * deadline action in flight (so not inside a call to the medium), and
 * every edge of the interrupt line delivered, as
 * dw1000_emulation_irq_drain() waits for.
 *
 * A datagram the medium has sent and the model not yet taken is not
 * covered: nothing in the model knows of it. A test that expects one
 * waits for its medium to have sent it, and for the effect it has.
 *
 * Compiled only when DW1000_EMULATION_TEST_HOOKS is defined. Must not be
 * called from the line callback.
 *
 * @param e		the emulation
 * @param timeout_ms	the bound on the wait, in milliseconds
 *
 * @return true once quiescent, false if not at the bound
 */
bool dw1000_emulation_settle(struct dw1000_emulation *e,
			     uint32_t timeout_ms);
#endif


/*-- IO Packet definition and helpers ----------------------------------*/

/* Structure used for communication with the uwb process
 */
// 01005b4000
// 5b40 01 0004
struct  __attribute__((packed,aligned(1))) dw1000_driver_iopkt {
    uintptr_t drvid;
    uint8_t type;
    union {
	struct  {
	    uint8_t  flags;
	    uint16_t antenna_delay;
	    uint32_t seq;		/* echoed in TX_DONE */
	    uint8_t  frame[DW1000_FRAME_MAXSIZE];
	} __attribute__((packed)) tx ;
	struct {
	    uint64_t timestamp;
	    uint32_t seq;		/* the TX's, echoed */
	} __attribute__((packed)) tx_done;
	struct {
	    uint8_t  flags;
	    uint64_t timestamp;
	    uint8_t  frame[DW1000_FRAME_MAXSIZE];
	} __attribute__((packed)) rx;
	struct {
	    uint8_t  flags;
	} __attribute__((packed)) rx_config;
    } __attribute__((packed));
};




/* The length actually put on the wire, for each message the port sends.
 * A `frame` array is declared at its maximum and sent at its true
 * length, so a TX packet stops after the frame's last byte.
 */
#define DW1000_DRIVER_PKT_HDRLEN						\
    (sizeof(uintptr_t) + sizeof(uint8_t))
#define DW1000_DRIVER_PKT_DATALEN(field)					\
    sizeof(((struct dw1000_driver_iopkt*)NULL)->field)

#define DW1000_DRIVER_PKTMAXLEN_TX						\
    (DW1000_DRIVER_PKT_HDRLEN + DW1000_DRIVER_PKT_DATALEN(tx))

#define DW1000_DRIVER_PKTMAXLEN_RX_CONFIG					\
    (DW1000_DRIVER_PKT_HDRLEN + DW1000_DRIVER_PKT_DATALEN(rx_config))


#define DW1000_DRIVER_PKTLEN_TX(framelen)					\
    (DW1000_DRIVER_PKTMAXLEN_TX - DW1000_FRAME_MAXSIZE + (framelen))

#define DW1000_DRIVER_PKTLEN_RX_CONFIG()					\
    DW1000_DRIVER_PKTMAXLEN_RX_CONFIG




#define DW1000_RSVC_TX			0x03
#define DW1000_RSVC_RX			0x04
#define DW1000_RSVC_TX_DONE     	0x05
#define DW1000_RSVC_RX_CONFIG     	0x06

#define DW1000_RSVC_FLG_RANGING  	0x02

#endif
