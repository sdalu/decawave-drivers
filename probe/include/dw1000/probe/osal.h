/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_PROBE_OSAL_H
#define DW1000_PROBE_OSAL_H

/**
 * @file    osal.h
 * @brief   What a host must supply for the probe to run.
 *
 * The driver's own OSAL (<dw1000/osal.h>) offers delays, the host clock
 * (dw1000_now(), see <dw1000/dw1000_time.h>), the io lines, SPI and an
 * assert, and deliberately nothing else: it is what a
 * driver needs, not what a measurement needs. A probe additionally needs
 * to sleep, to wait for a frame with a deadline, and to put a line
 * somewhere. Every existing consumer of this driver has hand-rolled those
 * (tests/emulation/smoke.c and the Raspberry Pi application each grew
 * their own condition variable and clock loop), which is the duplication
 * this header exists to stop. The clock is the driver's, so a probe runs
 * only on a port that provides one.
 *
 * Nothing here knows anything about a measurement. The probe's OSAL is
 * chosen at build time, the way the driver's is, and carries no policy: no
 * timeouts, no counts, no thresholds. Those are parameters, and their
 * values come from the application.
 *
 * Its calls share the driver's namespace, dw1000_*, on purpose: they
 * extend the same OS abstraction. A call that would take a name the
 * driver's OSAL already has is one the driver needs too, and belongs in
 * the driver's OSAL (port/<os>/dw/osal) rather than here under another
 * name.
 *
 * @addtogroup PROBE
 * @{
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dw1000/dw1000_time.h"

/*===========================================================================*/
/* Time                                                                      */
/*===========================================================================*/

/* dw1000_time_t and dw1000_now() are the driver's, from a header that
 * includes nothing of the port, so this layer stays free of
 * <dw1000/dw1000.h>. The definition is the driver port's: a probe linked
 * with a port that has no host clock fails at link time. The settle
 * windows are tens of seconds, so the resolution that matters is the
 * frame deadline, which is sub-millisecond.
 */

/**
 * @brief Sleep for at least @p us microseconds.
 *
 * Distinct from the driver's _dw1000_delay_usec(), which takes a uint16_t
 * and busy-waits for register timing. This one may yield, and is used
 * where no radio event is awaited (the tx role's stress thread); a role
 * waits on dw1000_wait() instead, so that its events are taken.
 */
void dw1000_sleep(uint32_t us);

/*===========================================================================*/
/* Waiting for the radio                                                     */
/*===========================================================================*/

/**
 * @brief Wait until a radio event is pending, or @p timeout_us elapses.
 *
 * Binary-semaphore semantics, so that a wake-up cannot be lost:
 *
 *  - a dw1000_wake() arriving BEFORE the wait is remembered, and the
 *    next wait returns true at once. This is not a detail: the event
 *    routinely lands between the transmit call returning and the wait
 *    being entered, and an OSAL implementing this as a bare condition
 *    variable signal would drop exactly those;
 *  - a wait returning true consumes exactly one pending wake-up;
 *  - wake-ups arriving before a wait collapse into one. This is not
 *    merely tolerated, it is required: with the receiver set to
 *    re-enable itself the radio can take several frames back to back
 *    without the host in between, so wakes genuinely do arrive in
 *    bursts. One pending wake, with dw1000_process_events() then
 *    draining whatever it finds, is the shape that fits; counting them
 *    would only promise a correspondence the probe cannot use.
 *
 * A @p timeout_us of 0 polls. The probe loops against its own deadline
 * using dw1000_now(), so a stale wake-up (a frame that turns
 * out to fail the peer filter) costs one iteration, and an OSAL tracks
 * nothing.
 *
 * Neither this nor dw1000_wake() touches the chip.
 * dw1000_process_events() is called by the PROBE, on the thread that
 * called this, once it returns (true, or false at its timeout: the
 * probe runs the pass either way); never by the OSAL, and never from
 * the context that calls dw1000_wake(). That thread is the role's, the
 * one thread that owns the chip, so the probe needs no lock around the
 * bus and this header offers none.
 *
 * The permanent reason is the RTOS ones: there the wake context is an
 * interrupt handler, and a blocking SPI transaction is not something an
 * interrupt handler may start. That holds for every such OSAL and will
 * not change. A host OSAL may well allow a driver call from its wake
 * context (the emulation's line callback runs on a thread of its own,
 * with no lock held), and the rule holds there all the same: it rests on
 * the probe's design, one thread owning the chip, not on any OSAL's
 * internals, so it is stated once rather than per platform.
 * This one does not vary per OSAL, and the probe is written once against
 * it.
 *
 * A wake-up may arrive from MORE THAN ONE context: a host OSAL can have
 * several sources (a reader thread and a deadline thread, say) and a
 * bare-metal one several interrupt sources. The latch must tolerate
 * concurrent wakes from different threads, which is why it is a latch
 * and not a flag.
 *
 * @param[in] timeout_us  how long to wait at most, in microseconds
 * @return    true if a wake-up was pending or arrived in time;
 *            false on timeout
 */
bool dw1000_wait(uint32_t timeout_us);

/**
 * @brief Note that a radio event is pending.
 *
 * The APPLICATION attaches the DW1000 interrupt line and calls this from
 * its handler. Attaching needs the pin, and a pin is a wiring fact that
 * belongs to the application (a devicetree node on one platform, a
 * GPIO number on another), so the OSAL supplies the primitive and the
 * application wires it. An OSAL that looked the pin up itself would
 * be one that knows a board.
 *
 * Must be callable from interrupt context on every OSAL; one where it
 * is not defers, and says so in its own header.
 */
void dw1000_wake(void);

/*===========================================================================*/
/* Threads and processors                                                    */
/*===========================================================================*/

/**
 * @brief A thread, as the OSAL keeps it; opaque to the probe.
 */
typedef struct dw1000_thread dw1000_thread_t;

/**
 * @brief Run @p fn(@p arg) on a thread @p above priority levels above the
 *        caller's.
 *
 * @p above 0 is the caller's own priority, which any host can give. The
 * thread takes the processors the caller may run on, so that a caller
 * pinned (dw1000_pin()) has it beside it.
 *
 * @return the thread, or NULL when none can be had: the OSAL's threads
 *         all taken, a caller that is cooperative (never preempted, so
 *         no thread would run beside it), no priority that far above
 *         the caller's, one at
 *         or above the host's threaded interrupt handlers (SCHED_FIFO
 *         50 on Linux), or none the caller is allowed to give (a
 *         real-time priority wants privilege on a POSIX host). @p fn is
 *         not called then.
 */
dw1000_thread_t *
dw1000_thread_start(void (*fn)(void *arg), void *arg, unsigned above);

/**
 * @brief Wait for the thread's function to return, and free the thread.
 *
 * Making it return is the caller's business.
 */
void dw1000_thread_join(dw1000_thread_t *t);

/**
 * @brief Keep the caller on the processor it is running on.
 *
 * Until dw1000_unpin(). An OSAL with one processor has nothing to do.
 *
 * @return false when the caller cannot be pinned (a host with no way to
 *         say so); nothing changed then.
 */
bool dw1000_pin(void);

/**
 * @brief Give the caller back the processors it had before
 *        dw1000_pin().
 */
void dw1000_unpin(void);

/*===========================================================================*/
/* Hardware counters                                                         */
/*===========================================================================*/

/**
 * @brief Start counting the calling thread's instructions and cycles.
 *
 * Optional: a host without the counters, or one that refuses them (no
 * PMU, no permission), says false and holds nothing. Linux counts the
 * thread's instructions and CPU cycles, user and kernel both
 * (perf_event_open(2)); Zephyr its CPU cycles alone, from the timing
 * API, which on a Cortex-M is the DWT, stopped in WFI. Every other host
 * says false.
 *
 * Reading them perturbs what they count (a system call on Linux), so a
 * caller reads them outside what it times.
 *
 * @return true when this host counts the caller's instructions or
 *         cycles, until dw1000_counters_close()
 */
bool dw1000_counters_open(void);

/**
 * @brief The counts so far, since an arbitrary origin.
 *
 * What a span cost is the difference of two readings around it. A count
 * the host lacks, or every count when dw1000_counters_open() said false,
 * reads UINT64_MAX.
 *
 * @param[out] instructions  instructions retired
 * @param[out] cycles        CPU cycles
 */
void dw1000_counters_read(uint64_t *instructions, uint64_t *cycles);

/**
 * @brief Stop counting, and free what dw1000_counters_open() held.
 *
 * Harmless when the open said false.
 */
void dw1000_counters_close(void);

/*===========================================================================*/
/* Output                                                                    */
/*===========================================================================*/

/**
 * @brief Emit one finished line.
 *
 * The probe formats; the OSAL transports. @p line is NUL-terminated and
 * carries no newline of its own; appending whatever the host's notion
 * of one is belongs here, since that is the part that differs between a
 * UART and a pipe.
 *
 * Never called inside an exchange, between its frames: a write that
 * blocked there would land in the measurement. The probe enforces that
 * by buffering a run's lines until it ends, but for the CIR lines of a
 * run in CIR mode (dw1000_probe_twr_params::cir in
 * <dw1000/probe/exchange.h>), some 5.4 KB each, which are written
 * between two exchanges, in the gap the run leaves for them. An OSAL
 * must not add buffering of its own that outlives the call.
 */
void dw1000_emit(const char *line);

/** @} */

#endif
