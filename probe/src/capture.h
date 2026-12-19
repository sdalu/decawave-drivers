/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Private to probe/src: the capture's ring and counters, owned by
 * capture.c (whose dw1000_probe_cb_*() radio callbacks are the only
 * writers) and read by exchange.c's and solo.c's roles, the dsend role's
 * switch for the callbacks' re-arm, and the event pass every role runs. Not under
 * include/ because no application has any business reading them: what a
 * run counted is in its result.
 *
 * Every count is monotonic, never reset: a role takes a snapshot when it
 * starts and a difference when it ends. Read on the role's thread, the
 * only one that runs the pass, and so the only one the writers run on.
 */

#ifndef DW1000_PROBE_CAPTURE_H
#define DW1000_PROBE_CAPTURE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <dw1000/dw1000.h>
#include <dw1000/probe/record.h>

/* Room for the widest frame this instrument sends, REPORT (a 12-byte
 * header, a 46-byte payload and the 2-byte CRC the chip appends: 60
 * octets on the air), with space for that payload to grow; under the
 * 127 octets of a standard frame. A capture slot is this size, so a
 * REPORT that outgrew it would be cut short: the build refuses it
 * instead. A longer frame, padded (dw1000_probe_twr_params::payload),
 * is captured as its first FRAME_MAX octets with its whole length:
 * what is cut is pad, which nothing reads. */
#define FRAME_MAX 96

struct rx_capture {
    uint8_t  data[FRAME_MAX];
    size_t   length;             /* as reported by the driver, CRC included */
    uint64_t rx_time;            /* dw1000_rx_get_rmarker_time(), at capture */
    double   power_signal_dbm;   /* dw1000_rx_get_power_estimate() signal    */
    double   power_firstpath_dbm;/* ... and first-path, both at capture      */
    int32_t  ttck_offset;        /* dw1000_rx_get_time_tracking(), RXTOFS     */
    uint32_t ttck_interval;      /* ... and RXTTCKI, 0 when there is none     */
    double   carrier_drift;      /* dw1000_rx_get_carrier_drift()             */
    int32_t  carrier_integrator; /* dw1000_rx_get_carrier_integrator(), raw,
                                  * DRX_CAR_INT; read only while the switch
                                  * below is on, stale otherwise             */
    dw1000_rxdiag_t diag;        /* dw1000_rx_get_diagnostics(), raw          */
    uint16_t max_noise;          /* dw1000_rx_get_lde_threshold(), raw
                                  * LDE_THRESH; read only while its switch
                                  * below is on, stale otherwise             */
    dw1000_time_t host_at;       /* dw1000_now() as rx_ok took the frame,
                                  * before its first read: a host clock,
                                  * no SPI                                   */
    bool     unwatched;          /* taken by a listen, no wait's to examine:
                                  * _dw1000_probe_rx_mark_unwatched()        */
};

uint32_t _dw1000_probe_rx_count(void);         /* frames delivered      */
uint32_t _dw1000_probe_tx_count(void);         /* transmits completed   */
uint32_t _dw1000_probe_rx_error_count(void);   /* frames rejected       */
uint32_t _dw1000_probe_rx_reject_count(dw1000_probe_reject_t reason);
                                               /* ... by first reason   */
uint32_t _dw1000_probe_rx_ovrr_count(void);    /* receiver overruns
                                                * (RXOVRR), not the
                                                * ring's: see below     */
uint32_t _dw1000_probe_rx_timeout_count(void); /* receive timeouts      */

/* The callbacks re-arm the receiver as dsend --io=rearm wants while @p
 * on: set by the dsend role from its own io when it starts, cleared
 * when it ends, on every path. */
void _dw1000_probe_rearm_set(bool on);

/* While @p hold, rx_timeout and rx_error count and leave the receiver
 * down: for a radio idled on purpose (exchange.c's listen_before()),
 * whose idle keeps an error or a timeout for a later pass. */
void _dw1000_probe_rx_rearm_hold(bool hold);

/* Mark the captured frames with sequence numbers @p from to @p to - 1
 * as taken by a listen (struct rx_capture's unwatched): a wait counts
 * them unwatched rather than examine them. */
void _dw1000_probe_rx_mark_unwatched(uint32_t from, uint32_t to);

/* spitime's, for its pass operations, and NULL or false otherwise:
 * @p hook is called as rx_ok (or tx_done) begins (true) and as it ends
 * (false),
 * around the read-out; with @p minimal, rx_ok reads the frame and its
 * RMARKER time only, what a ranging stack needs of it. */
void _dw1000_probe_rx_ok_hook_set(void (*hook)(bool begin));
void _dw1000_probe_tx_done_hook_set(void (*hook)(bool begin));
void _dw1000_probe_capture_minimal_set(bool minimal);

/* seq's receiver, for its run alone: while @p on, rx_ok reads the
 * raw carrier integrator into each slot. Single buffered that is one
 * register read more per frame (DRX_CAR_INT, 3 octets); double buffered
 * the driver's own sample, no read. */
void _dw1000_probe_capture_carrier_integrator_set(bool on);

/* The twr roles, for their runs alone: while @p on, rx_ok reads the
 * LDE threshold into each slot. Single buffered that is one register
 * read more per frame (LDE_THRESH, 2 octets); double buffered the
 * driver's own sample, no read. */
void _dw1000_probe_capture_max_noise_set(bool on);

/* How many of the frames delivered after sequence number @p upto the
 * ring has already overwritten, for a reader that has examined
 * everything before @p upto. */
uint32_t _dw1000_probe_rx_overrun(uint32_t upto);

/* The captured frame with sequence number @p seq (the n-th delivered, as
 * _dw1000_probe_rx_count() counts), copied to @p out; valid only while
 * the ring has not wrapped past it. */
void _dw1000_probe_rx_frame_at(uint32_t seq, struct rx_capture *out);

/* The re-arm times rx_ok takes when the driver stamps them
 * (dw1000_config_t::rx_rearm_stamp): cleared, then summed up. */
void _dw1000_probe_rearm_reset(void);
void _dw1000_probe_rearm_get(struct dw1000_probe_rearm *out);

/* Read back the interrupt mask the chip holds, for the pass: once, when
 * a role starts, before its first pass. */
void _dw1000_probe_events_start(dw1000_t *dw);

/* One pass: dw1000_process_events() with the interrupts masked around
 * it, the probe's callbacks running inside, on the caller's thread. */
void _dw1000_probe_events_pass(dw1000_t *dw);

/* Wait on the interrupt latch until @p deadline, running no pass.
 * True when woken. */
bool _dw1000_probe_latch_wait(dw1000_time_t deadline);

/* Wait on the interrupt latch until @p deadline, then run the pass,
 * woken or not. True when woken. */
bool _dw1000_probe_events_wait(dw1000_t *dw, dw1000_time_t deadline);

/* The pass, if a wake-up is latched; never waits. */
void _dw1000_probe_events_poll(dw1000_t *dw);

/* Until @p until, taking every event as it comes. */
void _dw1000_probe_events_sleep(dw1000_t *dw, dw1000_time_t until);

/* PMSC_STATE, SYS_STATE bits 16..20 (APS022 v1.4 §4.3-4.4, UM 2.18
 * §7.2.27): 1 IDLE, 2 TX WAIT, 3 RX WAIT, 4 TX, 5 RX. Read just before
 * a die read, so that a line says whether the receiver was on: a
 * reading taken then is not one of the die or the supply. */
uint8_t _dw1000_probe_die_pmsc(dw1000_t *dw);

/* How long after the receiver stops a die read holds: sooner, VBAT
 * reads low on some chips, by hundreds of mV a few microseconds after
 * the stop (DW1000.md, "VBAT reads low for a while after the receiver
 * stops, on some chips"). */
#define DW1000_PROBE_DIE_RXOFF_US 1000u

/* The receiver's stop, for _dw1000_probe_die_read(): not known, taken
 * as the time of the call. */
#define DW1000_PROBE_DIE_DOWN_UNKNOWN UINT64_MAX

/* A die reading, as _dw1000_probe_die_read() takes it. */
struct dw1000_probe_die {
    bool     read;   /* the rest holds a reading                      */
    uint8_t  pmsc;   /* PMSC_STATE just before the read: IDLE when read */
    int16_t  temp;   /* 1/100 C                                       */
    uint16_t vbat;   /* mV                                            */
};

/* The one way the probe reads the die for a value it prints or feeds a
 * rule: with the chip IDLE, at least DW1000_PROBE_DIE_RXOFF_US after
 * the receiver stopped. The events pass first; a receiver up (RX or RX
 * WAIT) is taken down (its events with it), its stop then this call;
 * a send pending refuses. @p down_since is when the receiver is known
 * down since, if it is down: 0 for the whole run so far, or
 * DW1000_PROBE_DIE_DOWN_UNKNOWN. Waits, taking the events, until the
 * stop plus DW1000_PROBE_DIE_RXOFF_US, then reads if the chip is still
 * IDLE. A receiver this call took down is started again (IMMEDIATE)
 * when @p restart, and left down otherwise. Returns @p die->read. */
bool _dw1000_probe_die_read(dw1000_t *dw, dw1000_time_t down_since,
                            bool restart, struct dw1000_probe_die *die);

#if DW1000_WITH_ACCUMULATOR
/* CIR mode: the channel impulse response of each frame an exchange role
 * accepts, read in rx_ok (capture.c says how) and held until the role
 * takes it between two exchanges. Two per exchange are what a node
 * receives (RESPONSE and REPORT, or POLL and FINAL), so two are held
 * whole; a frame accepted past them is held without its CIR, a lost
 * CIR the role still prints, and past CIR_KEPT frames only counted. */
#define CIR_HELD 2
#define CIR_KEPT 8

/* Whether a captured frame is one whose CIR is wanted, and if so which
 * exchange and which frame it is. The role's: it alone knows its
 * address and the frames it waits for. */
typedef bool (*cir_accept_fn)(const uint8_t *frame, size_t length,
                              uint32_t *xseq,
                              dw1000_probe_cir_frame_t *kind);

/* CIR mode on for a role's run with @p accept, off with NULL; either
 * way what was held is dropped, so call it on with nothing held (and
 * off after the last _dw1000_probe_cir_get()). */
void _dw1000_probe_cir_set(cir_accept_fn accept);

/* How many frames were accepted since the last clear: the first
 * CIR_KEPT are had through _dw1000_probe_cir_get(), the rest are the
 * count less CIR_KEPT, known by nothing but their number. */
uint32_t _dw1000_probe_cir_count(void);

/* The @p i-th accepted frame, i below CIR_KEPT and the count: its data
 * NULL when its CIR was not read. Valid until the clear. */
void _dw1000_probe_cir_get(uint32_t i, struct dw1000_probe_cir *out);

/* Drop what is held, for the next exchange. */
void _dw1000_probe_cir_clear(void);
#endif

#endif
