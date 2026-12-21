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

#ifndef DW1000_EMULATION_H
#define DW1000_EMULATION_H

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
 * Drop the next receiver enable: the RXENAB is taken and nothing
 * follows, the receiver left as it was. One enable only; the one after
 * is honoured. For a test of a driver that believes the receiver on
 * after an enable the chip did not take, a lost SPI write or an enable
 * the chip ignored, which no register reports.
 */
void dw1000_emulation_drop_next_rx_enable(struct dw1000_emulation *e);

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

/*----------------------------------------------------------------------*/
/* Receive plans                                                        */
/*----------------------------------------------------------------------*/

/*
 * The model has no signal, no clocks and no leading-edge algorithm to
 * derive what a frame reports from, so a test gives it: as a receive
 * plan, one per frame. The plan is taken when the frame arrives with the
 * receiver on, under the node's lock, and everything that frame
 * reports comes from it: a PHY header failure, DRX_CAR_INT, the
 * diagnostics, the LDE phase and the accumulator. A frame arriving with
 * the receiver off takes none.
 *
 * The one lifetime rule: a frame takes the head of the queue if there is
 * one, else the default.
 *
 *     rx_next(a)  rx_next(b)               rx_default(d)
 *          |           |                         |
 *          v           v                         v
 *   queue [ a ]-----[ b ]               default [ d ]
 *          |           |                         |
 *       frame 1     frame 2              frame 3, frame 4, ...
 *
 * A plan filled with zeros is the chip's default behaviour, and the
 * default after dw1000_emulation_create() and dw1000_emulation_reset(),
 * which also empties the queue.
 */

/**
 * The receive diagnostics a frame reports: the raw register values,
 * each in the field and section the driver's `dw1000_rxdiag_t` names.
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
    uint16_t lde_thresh;        /* LDE_THRESH (UM 7.2.47.1), outside the
                                   swinging set, as rxpacc_nosat       */
    int32_t  rxtofs;            /* RX_TTCKO.RXTOFS (UM 7.2.22), signed,
                                   19 bits; RX_TTCKI stays 0x1000      */
};

/**
 * What one frame reports.
 */
struct dw1000_emulation_rx_plan {
    /**
     * Fail the frame in its PHY header, as the chip does when the header
     * does not decode (UM 4.3.2, 4.3.3, 7.2.17): RXPRD, RXSFDD, RXPHD and
     * RXPHE are raised and none of RXDFR, RXFCG and RXFCE, ICRBP stays
     * where it is and the receive buffer keeps what it held; with RXAUTR
     * set the receiver goes back to hunting preamble, with it clear it
     * goes idle. None of the four bits is in the double buffered swinging
     * set, so the error stands in the status word whichever buffer the
     * host is on: a receive error read in the same word as a good
     * frame's RXFCG, which the model's own bad-FCS error cannot produce.
     * Nothing else of the plan is used.
     */
    bool phy_fail;

    /**
     * DRX_CAR_INT (UM 7.2.40.11), the raw register sign-extended: 21
     * bits, positive for a local clock faster than the sender's. Written
     * as the frame is demodulated; outside the swinging set, so the next
     * frame overwrites it whichever buffer the host is on.
     */
    int32_t carrier_integrator;

    /**
     * The receive diagnostics. RXPACC is written with the rest of
     * RX_FINFO and DRX_RXPACC_NOSAT beside DRX_CAR_INT, as the frame is
     * demodulated; FP_INDEX, FP_AMPL1 and RX_FQUAL where the rest of
     * RX_TIME is, so at the end of the LDE phase. All but
     * DRX_RXPACC_NOSAT are in the swinging set.
     */
    struct dw1000_emulation_rx_diagnostics diag;

    /**
     * The length of the LDE run, in units of @p DW1000_TIME_CLOCK_HZ;
     * 0 keeps the reception atomic, everything written at once.
     *
     * Otherwise the reception completes in two steps. At the first the
     * frame is in: the payload reaches `RX_BUFFER`, `RX_FINFO` is
     * written, `RXPRD`, `RXSFDD`, `RXPHD` and `RXDFR` are raised with
     * `RXFCG` or `RXFCE`, and the chip's record of its last reception is
     * set; `LDEDONE` stays clear, `RX_TIME`, `RX_TTCKI` and `RX_TTCKO`
     * keep what they held for the previous frame into that buffer, and
     * `ICRBP` does not move. At the second, @p lde_delay later, the three
     * timestamp registers are written, `LDEDONE` is set in the buffer's
     * set and in the record, and a frame with a good CRC moves `ICRBP`
     * on (UM 4.3.2).
     *
     * A `TRXOFF` between the two cancels the second, as it cancels every
     * other deadline the model holds: `LDEDONE` never comes, `RX_TIME`
     * keeps the previous frame's stamp and `ICRBP` stays where it was.
     * That is the cut of `DW1000.md`, "A TRXOFF between RXFCG and LDEDONE
     * leaves the frame without its timestamp, and the IC pointer where it
     * was", and what the field is for: the bench measured the cut and
     * only the cut, not whether an untouched run ends after `RXFCG`, so
     * the length is not a claim that it does; it gives a `TRXOFF`
     * somewhere to fall.
     */
    uint32_t lde_delay;

    /**
     * Receive the frame over its airtime instead of at once. The frame's
     * arrival is its preamble detection (RXPRD); RXSFDD follows the
     * preamble and SFD, RXPHD the PHY header, and RXDFR with the rest at
     * the end of the data, each a deadline of the model, the lengths
     * worked out from the model's TX_FCTRL (preamble length, data rate),
     * CHAN_CTRL.RXPRF and the frame's length. A TRXOFF, a soft reset, a
     * receiver enable or a frame wait timeout between the detection and
     * the end cuts the frame: the detect bits raised stay, no RXDFR. With
     * @p phy_fail the frame ends at its PHY header. false keeps the
     * reception instantaneous, as the clock-frozen tests need.
     */
    bool airtime;

#if defined(DW1000_EMULATION_TEST_HOOKS)
    /**
     * The channel impulse response the frame leaves in the accumulator
     * (ACC_MEM, register 0x25, UM 7.2.38): @p DW1000_LEN_ACC_MEM octets,
     * or NULL for zeros. Copied by the model when the plan is given;
     * anything but @p DW1000_LEN_ACC_MEM in @p accumulator_len is a
     * fatal error.
     *
     * A host read follows the chip as the bench measured it (DW1000.md,
     * "The accumulator reads as zeros while the receiver is on"): zeros
     * while the receiver is on, the last frame's content once it is off,
     * a receiver enabled and turned off again with nothing received
     * leaving that content in place. Every read starts with the chip's
     * dummy octet, which reads 0.
     */
    const uint8_t *accumulator;
    size_t         accumulator_len;
#endif
};

/**
 * Set the plan every frame without a queued one takes, until changed.
 * The plan is copied.
 *
 * @param e		the emulation
 * @param plan		the plan, or NULL for the zero plan
 */
void dw1000_emulation_rx_default(struct dw1000_emulation *e,
				 const struct dw1000_emulation_rx_plan *plan);

/**
 * Queue a plan for one frame: the next frame takes the oldest plan
 * queued. The plan is copied. More than 8 plans waiting is a fatal
 * error.
 *
 * @param e		the emulation
 * @param plan		the plan, or NULL for the zero plan
 */
void dw1000_emulation_rx_next(struct dw1000_emulation *e,
			      const struct dw1000_emulation_rx_plan *plan);

/**
 * Whether the model's receiver is up (RX or RX WAIT), how long ago it
 * last turned on (a host enable, a delayed receive coming due, the
 * WAIT4RESP receiver, an automatic re-enable), and how long ago it last
 * stopped: left RX or RX WAIT for any other state, by a TRXOFF, a frame,
 * an error, a timeout, a send or a reset.
 *
 * Test-facing, and read-only: a test asserts with it that a host read
 * the die with the receiver down long enough, or how long the receiver
 * listened before a send.
 *
 * @param e		the emulation
 * @param[out] on_ago	device ticks since the last turn-on, UINT64_MAX
 *			before the receiver has ever turned on
 * @param[out] off_ago	device ticks since the last stop, UINT64_MAX
 *			before the receiver has ever stopped
 *
 * @return true while the receiver is up
 */
bool dw1000_emulation_rx_state(struct dw1000_emulation *e,
			       uint64_t *on_ago, uint64_t *off_ago);

#if defined(DW1000_EMULATION_TEST_HOOKS)

/**
 * Hold the model's thread in the gap between finding a deadline due and
 * running it.
 *
 * The thread fires a due deadline in the same hold of the lock that
 * finds it due, so without this no test could land a TRXOFF between the
 * two. With @p hold set, the thread stops at the next deadline that
 * comes due, with the lock released and the slot still armed, until
 * the hold is cleared; the host can do anything meanwhile, and a TRXOFF
 * disarms the slot. Clearing the hold lets the thread fire whatever is
 * then due, nothing if the slot was disarmed, and
 * dw1000_emulation_stop() lets it go as well.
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
 * Hold back the interrupt line's edges. With @p hold set, an edge is
 * still counted when SYS_STATUS raises IRQS (the bits stand, a host read
 * sees them), but the line callback is not called for it; clearing the
 * hold delivers every edge counted meanwhile, in order. For a test that
 * needs a frame complete in the registers before the host learns of it.
 *
 * While held, dw1000_emulation_irq_drain() counts held edges as
 * undelivered and returns false at its bound.
 * dw1000_emulation_stop() drops held edges with the others. Compiled only
 * with DW1000_EMULATION_TEST_HOOKS; off until set, not touched by a
 * reset.
 *
 * @param e		the emulation
 * @param hold		true to hold edges, false to deliver them
 */
void dw1000_emulation_irq_hold(struct dw1000_emulation *e, bool hold);

/**
 * Make the model ignore RSTn held low: SPI reads and writes are served
 * as if the line were released. For a test of a host that finds the
 * chip answering while it holds the reset (a reset line not wired).
 * Release still resets the model. Compiled only with
 * DW1000_EMULATION_TEST_HOOKS; off until set, not touched by a reset.
 *
 * @param e		the emulation
 * @param ignore	true to ignore the hold, false to honour it
 */
void dw1000_emulation_reset_ignore_hold(struct dw1000_emulation *e,
					bool ignore);

/**
 * When a damage to the host's SPI reads applies: the model's state at
 * the read. The zero value, always, is the default.
 */
enum dw1000_emulation_spi_fault_when {
    DW1000_EMULATION_SPI_FAULT_ALWAYS = 0, /**< whatever the state        */
    DW1000_EMULATION_SPI_FAULT_RX,         /**< the receiver on (RX); not
                                                a delayed receive waiting
                                                for DX_TIME              */
    DW1000_EMULATION_SPI_FAULT_TX,         /**< the transmitter on (TX),
                                                from the start to the
                                                completion; not a delayed
                                                send waiting for DX_TIME */
};

/**
 * A damage to the host's SPI reads (dw1000_emulation_spi_fault()): in
 * the damaged reads, every octet has the bits of @p set forced to 1 and
 * those of @p clear forced to 0. @p set 0xff is a bus reading all ones,
 * @p clear 0xff all zeros, one bit in either a stuck data line.
 */
struct dw1000_emulation_spi_fault {
    int      reg;    /**< the register file whose reads are damaged, or
                          -1 for every one                              */
    uint8_t  set;    /**< bits forced to 1 in each octet               */
    uint8_t  clear;  /**< bits forced to 0 in each octet               */
    uint32_t octets; /**< the octets damaged, bit i the read's i-th
                          octet; 0: every one                          */
    unsigned every;  /**< the first read of @p reg and one in every
                          @p every after it; 0 or 1: every read         */
    enum dw1000_emulation_spi_fault_when
             when;   /**< in which state a read is damaged; a read in
                          another is neither counted nor damaged       */
};

/**
 * Damage the host's SPI reads, as a faulty bus would: the model is
 * read as usual, and the octets the host gets are then changed as @p f
 * says. The model's registers are untouched, and writes are not
 * damaged. A read that a held reset silences (0xff octets) is not
 * counted or damaged, nor one made outside the state @p f's `when`
 * names: a bus that fails only beside the radio's activity. For a test of a host that checks its bus.
 * Compiled only with DW1000_EMULATION_TEST_HOOKS; off until set, not
 * touched by a reset.
 *
 * @param e		the emulation
 * @param f		the damage, copied; NULL for none
 */
void dw1000_emulation_spi_fault(struct dw1000_emulation *e,
				const struct dw1000_emulation_spi_fault *f);

/**
 * Hold the IRQ line, as the host reads it (_dw1000_ioline_get()), at
 * @p level, as a pin stuck low or high would: 0 or 1, or -1 to follow
 * the model again. Only the read is held: the model's IRQS, its edges
 * and the line callback go on as before. Compiled only with
 * DW1000_EMULATION_TEST_HOOKS; off until set, not touched by a reset.
 *
 * @param e		the emulation
 * @param level		0, 1, or -1 for none
 */
void dw1000_emulation_irq_stuck(struct dw1000_emulation *e, int level);

/**
 * Count the receiver resets of UM 4.1.6 (PMSC_CTRL0 bit 28 pulsed low,
 * 0xE0 written to its SOFTRESET octet) the host writes while a receive
 * buffer holds a frame it has not released (double buffered, a buffer
 * pending HRBPT; single buffered, RXFCG standing) or while the receiver
 * is enabled. The model takes the write as any other: what the chip
 * does with such a reset is not documented, and the count claims
 * nothing of it, only lets a test say the host never asks. Compiled
 * only with DW1000_EMULATION_TEST_HOOKS; starts at 0 when the model is
 * created and only grows, a reset not clearing it.
 *
 * @param e		the emulation
 *
 * @return the number of such writes since the model was created
 */
unsigned dw1000_emulation_rx_resets_exposed(struct dw1000_emulation *e);

/**
 * Wait for the model's thread to be holding at a deadline it found due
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
 * How many times the model's thread has found a deadline due and run
 * to the end of what that made it do, since the model was created. One
 * count covers every deadline due at that instant; a held deadline
 * cancelled before its release counts one as well.
 *
 * Releasing a held deadline (dw1000_emulation_timer_hold()) lets the
 * thread run what is then due. A test that judges what it did reads
 * this count before the release and waits for it to move on
 * (dw1000_emulation_timer_wait_actions()), rather than sleeping and
 * hoping the thread was scheduled meanwhile. Not touched by a reset.
 *
 * @param e		the emulation
 *
 * @return the count
 */
unsigned dw1000_emulation_timer_actions(struct dw1000_emulation *e);

/**
 * Wait for the model's thread to have run @p count times in all
 * (dw1000_emulation_timer_actions()).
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

/**
 * Call @p fn(@p arg, frame) in the gap of every input of the model that
 * runs a transition (an SPI write, a reset, a frame or a completion from
 * the medium, a pass of the deadline thread): on that input's thread,
 * after the node's lock is released and before what the input took goes
 * to the medium. @p frame is true when this call is about to send a
 * frame. For a test that parks one thread in its gap and lands another
 * thread's input there. @p fn runs with no lock held and may not call
 * into this node's driver. An input that read the hook before it was
 * cleared may still call it after, so @p arg outlives the clear.
 * Compiled only with DW1000_EMULATION_TEST_HOOKS; set until cleared, not
 * touched by a reset.
 *
 * @param e		the emulation
 * @param fn		the function, or NULL for none
 * @param arg		opaque argument for @p fn
 */
void dw1000_emulation_gap_hook(struct dw1000_emulation *e,
			       void (*fn)(void *arg, bool frame), void *arg);

/**
 * Call @p fn(@p arg, reg) after every host SPI read of the model, @p reg
 * the register file read: on the host's thread, after the node's lock
 * is released and before the read returns to the driver. The gap hook
 * above runs after writes only; this one lets a test land an input
 * between a status read and the write that acts on it. @p fn runs with
 * no lock held and may not call into this node's driver. A read that
 * took the hook before it was cleared may still call it after, so
 * @p arg outlives the clear. Compiled only with
 * DW1000_EMULATION_TEST_HOOKS; set until cleared, not touched by a
 * reset.
 *
 * @param e		the emulation
 * @param fn		the function, or NULL for none
 * @param arg		opaque argument for @p fn
 */
void dw1000_emulation_read_hook(struct dw1000_emulation *e,
				void (*fn)(void *arg, uint8_t reg), void *arg);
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
 * The model and the rsvc connection each hold a thread that calls into
 * the other. Destroying the model first stops it (dw1000_emulation_stop()
 * if not done already) and unregisters its handler, waiting for one the
 * reader is running, so no frame reaches freed memory; rsvc_close() may
 * then come before or after it. Not safe: destroying and closing from
 * two threads at once, or either from the line callback.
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
