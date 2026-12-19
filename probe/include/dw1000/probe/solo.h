/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_PROBE_SOLO_H
#define DW1000_PROBE_SOLO_H

/**
 * @file    solo.h
 * @brief   What one node does on its own: the tx, dsend, rx and
 *          temperature roles, and what it reports about itself.
 *
 * The roles of probe/DESIGN.md's "What it does", items 4 to 6: transmit
 * only, receive only, idle temperature sampling, and dsend, every frame
 * a delayed send under a chosen load. The first two are what
 * separated transmit heating from receive heating, and the rx role is
 * also where the settle rule (<dw1000/probe/settle.h>) runs, since a die
 * settles with its receiver on and no peer at all.
 *
 * Chip mechanism like <dw1000/probe/exchange.h>, and under the same
 * contract: driven through <dw1000/dw1000.h> and <dw1000/probe/osal.h>,
 * fed by the probe's radio callbacks (<dw1000/probe/callbacks.h>),
 * and every line handed to the
 * caller's @p emit_line during the run, never to dw1000_emit()
 * (see dw1000_probe_twr_resp_run() for why a run's lines are buffered).
 * The roles themselves print nothing; what they counted is returned, and
 * the application reports it.
 *
 * THE LINES. Every role first emits its `SETUP` and `PARAMS` lines,
 * directly (dw1000_probe_setup_emit(): nothing is in flight yet), so
 * that each run says which radio, which build and which values produced
 * it, and ends with its `END` line (<dw1000/probe/run.h>). Between
 * them every role samples the die: a
 * `TEMP` line
 * (dw1000_probe_temp_format()) when it starts, one every @p interval_ms
 * while it runs, and one when it ends. A sample that falls due while the
 * role is busy is taken late rather than twice, so the elapsed times say
 * when each reading was taken, never when it was owed. The rx role under
 * the settle rule emits a `SETTLE` line per window in place of the
 * per-interval `TEMP` lines, which bounds its line count by the give-up
 * time rather than by the readings (dw1000_probe_settle_lines()).
 *
 * WHICH STATE THE READS TAKE. Every `TEMP` line is read with the chip
 * IDLE, at least a millisecond after the receiver stopped: a read with
 * the receiver on, or just after it stops, is not one of the die or the
 * supply (dw1000_read_temp_vbat(), which refuses one with the receiver
 * up). The rx role, and the dsend role under @c io, take the receiver
 * down for each read and start it again; dsend under @c io reads after a
 * send alone, when the read ends clear of the next slot. The temperature
 * role reads with the radio stopped (under `--rxoff`, on purpose sooner:
 * after each of a set of delays since the receiver was stopped, which is
 * what measures how soon a read is valid), and the tx role, and dsend
 * without @c io, between their sends, with the receiver off (a read waits
 * while a send is pending). A run whose receiver does not start emits no
 * `TEMP` line.
 *
 * @addtogroup PROBE
 * @{
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <dw1000/dw1000.h>
/* DW1000_WITH_EXTENDED_SEND, which guards dw1000_probe_dsend_run():
 * left undefined, the guard reads 0 and the declaration is dropped. */
#include <dw1000/dw1000_send.h>
#include <dw1000/probe/settle.h>

/*===========================================================================*/
/* Defaults                                                                  */
/*===========================================================================*/

/** @brief Between two TEMP samples: 1 Hz, the rate at which the readings
 *         dither enough for a window mean to resolve (settle.h). */
#define DW1000_PROBE_SAMPLE_INTERVAL_MS 1000u

/** @brief The longest interval between two TEMP samples a role takes:
 *         the most whose microseconds fit 32 bits. Every role refuses a
 *         longer one, and one of 0, before its SETUP line. */
#define DW1000_PROBE_SAMPLE_INTERVAL_MAX_MS (UINT32_MAX / 1000u)

/** @brief Between two frames of the tx role. */
#define DW1000_PROBE_TX_GAP_US          10000u

/** @brief The longest lead of the dsend role: its retry, half as long
 *         again, stays inside the 32-bit lead the driver takes (2^32
 *         ticks, 67 ms). */
#define DW1000_PROBE_DSEND_LEAD_MAX_US  40000u

/**
 * @brief The most lines a sampled run of @p seconds emits: the opening
 *        sample, one per interval, and the closing one.
 *
 * An upper bound for the rx and temperature roles, whose duration is
 * given: a run whose duration is a whole number of intervals emits one
 * line fewer, the closing sample standing in for the one due at the end.
 * The tx role runs as long as its frames take, so for it this is a
 * floor. 0 for an @p interval_ms the roles refuse (0, or above
 * DW1000_PROBE_SAMPLE_INTERVAL_MAX_MS): a refused run emits no line.
 * SIZE_MAX when the count does not fit a size_t: no buffer holds it.
 */
size_t dw1000_probe_sampled_lines(uint32_t seconds, uint32_t interval_ms);

/*===========================================================================*/
/* tx                                                                        */
/*===========================================================================*/

/**
 * @brief Why a tx or dsend run was refused, @p failed set and nothing
 *        sent.
 */
enum dw1000_probe_tx_refusal {
    DW1000_PROBE_TX_REFUSED_NONE = 0,   /**< not refused                */
    DW1000_PROBE_TX_REFUSED_JITTER,     /**< a jitter above
                                             dw1000_probe_tx_jitter_max_us() */
    DW1000_PROBE_TX_REFUSED_IO_KEEP,    /**< io keep on a configuration
                                             without rx_keep_on         */
    DW1000_PROBE_TX_REFUSED_IO_REARM,   /**< io rearm on a configuration
                                             with rx_keep_on            */
    DW1000_PROBE_TX_REFUSED_STRESS_DUTY, /**< a busy time of 0, or not
                                             below the period           */
    DW1000_PROBE_TX_REFUSED_STRESS_PIN, /**< the sender could not be
                                             pinned beside the stress   */
    DW1000_PROBE_TX_REFUSED_STRESS_THREAD, /**< the stress thread could
                                             not be started at its
                                             priority                   */
    DW1000_PROBE_TX_REFUSED_IO_START,   /**< the receiver the io load
                                             listens with did not start */
    DW1000_PROBE_TX_REFUSED_STRESS_CLOCK, /**< a stress period below two
                                             steps of the host clock
                                             (@p stress_step_us), or a
                                             clock that did not move    */
    DW1000_PROBE_TX_REFUSED_INTERVAL,   /**< a sampling interval of 0, or
                                             above
                                             DW1000_PROBE_SAMPLE_INTERVAL_MAX_MS */
};

/**
 * @brief What one tx or dsend run produced.
 */
struct dw1000_probe_tx_result {
    uint32_t attempted;     /**< frames asked for                          */
    uint32_t started;       /**< of those, transmits the driver accepted   */
    uint32_t late;          /**< of the rest, delayed sends refused as too
                                 late, their retry included; 0 when the
                                 frames are immediate                      */
    uint32_t busy;          /**< refused because the previous frame was
                                 still waiting or on the air               */
    uint32_t refused;       /**< refused for any other reason; started,
                                 late, busy and refused add up to
                                 attempted                                 */
    uint32_t received;      /**< frames heard between the sends: with
                                 dw1000_probe_dsend_params::io only         */
    bool     failed;        /**< the load asked for could not be applied
                                 (a stress the host cannot give, io on
                                 a configuration without rx_keep_on or
                                 a receiver that did not start,
                                 a jitter above
                                 dw1000_probe_tx_jitter_max_us(), or a
                                 sampling interval out of range);
                                 nothing was sent, and nothing else here
                                 means anything but @p refusal              */
    enum dw1000_probe_tx_refusal refusal; /**< why, when @p failed      */
    uint32_t completed;     /**< completions reported by the end of the run;
                                 with @p consumed, short of @p started
                                 means a completion never came, not that
                                 a frame was lost                          */
    uint32_t consumed;      /**< completions the next send took over before
                                 they were reported (no tx_done for them,
                                 dw1000_tx_get_consumed()): with
                                 @p completed, the frames that went out    */
    uint32_t consumed_in_send; /**< of @p consumed, those a send itself
                                 took over (a completion standing
                                 unreported at the send); the rest
                                 were taken over by a receiver started
                                 while one stood (dw1000_rx_start(),
                                 the re-arm of
                                 DW1000_PROBE_IO_REARM)                  */
    uint32_t behind;        /**< frames that came to their send more
                                 than @p behind_slack_us after their
                                 slot: late enough that the next frame,
                                 kept to its own slot, may find this one
                                 still pending and be refused as busy;
                                 with a jitter, an indication rather than
                                 a count of collisions                     */
    uint32_t behind_slack_us; /**< the gap less the lead and the frame's
                                 airtime, 0 when the two fill the gap: a
                                 fixed threshold, the same under a
                                 jitter                                    */
    uint32_t behind_max_us; /**< the furthest any frame came to its send
                                 after its slot                            */
    uint32_t stress_missed; /**< stress periods whose start had passed
                                 when the busy spell before them ended
                                 (the host held the stress off), each
                                 restarting the schedule from then; 0
                                 without a stress                          */
    uint32_t stress_step_us; /**< the host clock's step, microseconds,
                                 when @p refusal is
                                 DW1000_PROBE_TX_REFUSED_STRESS_CLOCK; 0
                                 there when the clock did not move         */
};

/**
 * @brief Transmit-only role: send @p count frames, @p gap_us apart.
 *
 * The frames carry no exchange and expect no answer; what this heats is
 * the far end, whose receiver is on. The receiver here stays off. Frame
 * i leaves at the start plus i times @p gap_us, an absolute schedule, so
 * that two transmitters do not drift into each other. A frame started
 * while the previous one is still on the air is refused by the driver,
 * and is counted as not started rather than retried.
 *
 * With @p jitter_us, frame i leaves at its slot plus an offset drawn
 * afresh for each frame, uniformly in [0, @p jitter_us): the mean rate
 * stays the one asked, but the frames no longer keep one phase against
 * a receiver that has its own fixed schedule. A sender on one is deaf
 * for the same part of each of its periods, and a strict flood then
 * lands in that part for the whole run or never, so that what it hears
 * depends on how the two runs started (DW1000.md, "A node sending on a
 * schedule is deaf to the peer frames that land on its own sends"). A
 * @p jitter_us above dw1000_probe_tx_jitter_max_us() fails the run
 * before anything is sent.
 *
 * The frame is eight octets and the CRC, ten on the air; with @p len,
 * DW1000_PROBE_LEN_MIN to DW1000_PROBE_LEN_MAX (`--len`), it is padded
 * with zeros to that PSDU length, the CRC included; 0 sends it as it
 * is. The SETUP line then says `len=`.
 */
struct dw1000_probe_tx_result
dw1000_probe_tx_run(dw1000_t *dw, long count, uint32_t gap_us,
                    uint32_t jitter_us, uint8_t len,
                    uint32_t interval_ms, const char *node_name,
                    void (*emit_line)(const char *line));

/**
 * @brief The largest jitter the tx role takes at @p gap_us, its frame
 *        padded to @p len (0: its own length).
 *
 * The gap less the airtime of the role's frame
 * (dw1000_tx_get_frame_airtime(), rounded up to the microsecond), so
 * that two frames, the first as late in its slot as the jitter allows
 * and the next as early, never overlap: a frame started while the one
 * before is on the air is refused. 0 when the gap is not above the
 * airtime, which no jitter fits. Valid once the radio is configured.
 */
uint32_t
dw1000_probe_tx_jitter_max_us(dw1000_t *dw, uint32_t gap_us, uint8_t len);

/*===========================================================================*/
/* dsend                                                                     */
/*===========================================================================*/

/**
 * @brief How the receiver is kept up for the io load.
 *
 * KEEP is the driver's keep-on (dw1000_config_t::rx_keep_on): the driver
 * puts it back after every frame and completion. REARM is what the
 * radio stacks do instead: no keep-on, and the probe's callbacks
 * (<dw1000/probe/callbacks.h>) start the receiver again after a
 * completion that came without a frame, after an error or a timeout,
 * and after a frame when single buffered; the run has them do so for
 * its own duration. The run checks the configuration matches.
 */
enum dw1000_probe_io {
    DW1000_PROBE_IO_NONE = 0,   /**< the receiver off for the run          */
    DW1000_PROBE_IO_KEEP,       /**< kept up by the driver                 */
    DW1000_PROBE_IO_REARM,      /**< re-armed by the probe's callbacks,
                                     as the stacks do                      */
};

/**
 * @brief How the dsend role sends, and the load it runs under.
 *
 * The load comes in two parts, added to the baseline (neither): @p io, a
 * receiver kept on between the sends, so that whatever a peer sends
 * (a flood from its own tx role) arrives as interrupts and read-outs
 * while this node sends; and the preemption stress, busy @p cpu_busy_us
 * of every @p cpu_period_us on a thread one level above the sender and
 * on its processor (dw1000_thread_start(), dw1000_pin()),
 * @p cpu_busy_us 0 meaning none.
 */
struct dw1000_probe_dsend_params {
    uint32_t lead_us;       /**< each frame this far after the read that
                                 dates it                                  */
    enum dw1000_probe_io io; /**< listen between the sends, and how      */
    uint32_t cpu_busy_us;   /**< the stress's busy time, 0 for none        */
    uint32_t cpu_period_us; /**< and its period                            */
};

#if DW1000_WITH_EXTENDED_SEND
/**
 * @brief The dsend role: what delayed-send lead can this host afford
 *        under a chosen load? Every frame a delayed send carrying its
 *        timestamp.
 *
 * The tx role's schedule (dw1000_probe_tx_run()), no jitter, each
 * frame sent through dw1000_tx_extended_send() @p p->lead_us after the
 * read that dates it, its transmit timestamp embedded, and a frame the
 * chip finds too late retried once at dw1000_tx_retry_lead() of the
 * lead. The driver's too-late counters are zeroed when the role starts,
 * so that what they hold at its end (and, with DW1000_WITH_PROFILING,
 * the latency histogram they are zeroed with) is this run's: its END
 * line carries them, `sends late_first late_retry`, and the histogram's
 * figures, `lat_*` and `txstrt_*` (probe/README.md, "Delayed sends"),
 * `-` in a build without them. A @p gap_us
 * not above the lead and the frame's airtime leaves the previous frame
 * still waiting or on the air, and the next is refused, not started.
 *
 * With @p p->io the receiver is on for the whole run, kept up as
 * dw1000_probe_io says: DW1000_PROBE_IO_KEEP needs the driver's keep-on
 * (dw1000_config_t::rx_keep_on) and DW1000_PROBE_IO_REARM its absence,
 * the run refused otherwise. Each send idles the receiver before the
 * part the latency measures; what it heard is counted. The stress's busy spells come
 * with a jittered idle time between them, its mean the period asked, so
 * that they do not lock to the sends' schedule.
 *
 * @pre @p p->lead_us is above the preamble airtime
 *      (dw1000_tx_get_preamble_airtime()), which the driver would refuse
 *      every send for, and at most DW1000_PROBE_DSEND_LEAD_MAX_US.
 */
struct dw1000_probe_tx_result
dw1000_probe_dsend_run(dw1000_t *dw, long count, uint32_t gap_us,
                       const struct dw1000_probe_dsend_params *p,
                       uint32_t interval_ms, const char *node_name,
                       void (*emit_line)(const char *line));
#endif

/*===========================================================================*/
/* rx                                                                        */
/*===========================================================================*/

/**
 * @brief What one rx run produced.
 */
struct dw1000_probe_rx_result {
    bool     failed;        /**< the receiver could not be started, or
                                 the sampling interval is out of range
                                 (refused before the SETUP line, nothing
                                 emitted); the run ended at once, and
                                 nothing below means anything              */
    uint32_t elapsed_ds;    /**< how long it listened, tenths of a second  */
    uint32_t received;      /**< frames the chip delivered                 */
    uint32_t rejected;      /**< frames the chip rejected: bad CRC, bad
                                 PHR, SFD timeout (not receiver overruns,
                                 counted apart below)                      */
    uint32_t overruns;      /**< receiver overruns (rx_error with RXOVRR:
                                 both buffers held, good frames lost).
                                 The chip overruns only when RXAUTR
                                 re-enables the receiver into a full
                                 pair, so with rxauto clear this
                                 stays 0                                   */
    dw1000_probe_settle_state_t settle; /**< the verdict; SAMPLING when no
                                 settle rule ran                           */
};

/**
 * @brief Receive-only role: listen for @p seconds, counting what arrives.
 *
 * Every frame counts, whoever sent it: the frames are not the
 * measurement, the receiver being on is.
 *
 * KEEPING THE RECEIVER ON is the driver's job double buffered (it
 * re-enables before the rx_ok callback runs) and nobody's single
 * buffered, where the probe's rx_ok does not re-arm outside the dsend
 * role's io=rearm (<dw1000/probe/callbacks.h>). So single buffered this
 * role re-arms from its own loop after the pass that took a frame,
 * which leaves the receiver
 * off for that pass per frame: the count is then a floor, and the
 * heating a little less than continuous. The bench runs it double
 * buffered.
 */
struct dw1000_probe_rx_result
dw1000_probe_rx_run(dw1000_t *dw, uint32_t seconds, uint32_t interval_ms,
                    const char *node_name,
                    void (*emit_line)(const char *line));

/**
 * @brief Receive-only role under the settle rule: listen until the die
 *        has settled, or the rule gives up.
 *
 * The same role as dw1000_probe_rx_run(), with its end decided by
 * @p params (which must be valid, dw1000_probe_settle_params_valid())
 * rather than by a duration, and its readings taken every
 * @p params->interval_ms. Emits `TEMP` at the start, `SETTLE` per window,
 * `TEMP` at the end.
 */
struct dw1000_probe_rx_result
dw1000_probe_rx_settle_run(dw1000_t *dw,
                           const struct dw1000_probe_settle_params *params,
                           const char *node_name,
                           void (*emit_line)(const char *line));

/*===========================================================================*/
/* temperature                                                               */
/*===========================================================================*/

/**
 * @brief What one temperature run produced.
 */
struct dw1000_probe_temperature_result {
    uint32_t samples;       /**< TEMP lines emitted                        */
    uint32_t rxoff;         /**< RXOFF lines emitted, under `--rxoff`      */
    bool     failed;        /**< the sampling interval, or under
                                 `--rxoff` the repetitions, out of range:
                                 refused before the SETUP line, nothing
                                 emitted                                   */
    dw1000_probe_settle_state_t settle; /**< the verdict; SAMPLING when no
                                 settle rule ran                           */
};

/**
 * @brief Idle temperature role: radio stopped, sample the die for
 *        @p seconds.
 *
 * The baseline, and the cooling curve. @p seconds of 0 takes one reading
 * and emits one line, which is the "what is it now" a shell asks between
 * runs.
 */
struct dw1000_probe_temperature_result
dw1000_probe_temperature_run(dw1000_t *dw, uint32_t seconds,
                             uint32_t interval_ms, const char *node_name,
                             void (*emit_line)(const char *line));

/**
 * @brief Idle temperature role under the settle rule: radio stopped,
 *        sample the die until it has settled, or the rule gives up.
 *
 * The same role as dw1000_probe_temperature_run(), with its end decided
 * by @p params (which must be valid, dw1000_probe_settle_params_valid())
 * rather than by a duration, and its readings taken every
 * @p params->interval_ms, as dw1000_probe_rx_settle_run() does with the
 * receiver on. Emits `TEMP` at the start, `SETTLE` per window, `TEMP` at
 * the end; END carries `settle=`.
 */
struct dw1000_probe_temperature_result
dw1000_probe_temperature_settle_run(
    dw1000_t *dw, const struct dw1000_probe_settle_params *params,
    const char *node_name, void (*emit_line)(const char *line));

/** @brief The most repetitions `--rxoff` takes. */
#define DW1000_PROBE_RXOFF_REPS_MAX 100000u

/** @brief How long each cycle of `--rxoff` keeps the receiver on before
 *         stopping it: long against a die read, so the receiver is in its
 *         steady state when it stops. */
#define DW1000_PROBE_RXOFF_ON_US    20000u

/**
 * @brief Idle temperature role under `--rxoff`: how soon after the
 *        receiver stops is a die read valid?
 *
 * @p reps repetitions, each one `RXOFF` line
 * (dw1000_probe_rxoff_format()). A repetition is one cycle per delay of
 * DW1000_PROBE_RXOFF_DELAYS_US, in its order, the 200 ms reference last.
 * Every cycle is the same:
 *
 *     rx start ─ 20 ms on ─ read ─ pass ─ TRXOFF ─ delay ─ read
 *                           (on)                          (off)
 *
 * the receiver started from idle with no chip timeout and kept on
 * DW1000_PROBE_RXOFF_ON_US, frames taken as they come; a read with it
 * on; the event pass and dw1000_txrx_off(), as the initiator does
 * before its own die read; then a read once the delay has passed. Each
 * off read thus follows the same history, and the reference reads the
 * die as the temperature role does. The line carries the first cycle's
 * on read, and every cycle's off read. Each read records PMSC_STATE just
 * before it, and the time the host clock measured from the receiver's
 * start (on) or stop (off) to the read, the PMSC read in between: the
 * 0 delay is then the initiator's case, one SPI access after the stop.
 * A delay below 2 ms is waited on the clock, a longer one asleep, so
 * the times say how close to each delay a host came.
 *
 * Single buffered, a frame the receiver takes leaves it off until the
 * cycle's stop; the on read's PMSC_STATE then says so. A receiver that
 * does not start ends the run, its repetition not emitted.
 *
 * Emits `SETUP`, `PARAMS`, the `RXOFF` lines and `END`, whose
 * `rxoff=` counts them; no `TEMP` line. @p reps 0 or above
 * DW1000_PROBE_RXOFF_REPS_MAX: @p failed, nothing emitted.
 */
struct dw1000_probe_temperature_result
dw1000_probe_temperature_rxoff_run(dw1000_t *dw, uint32_t reps,
                                   const char *node_name,
                                   void (*emit_line)(const char *line));

/*===========================================================================*/
/* What the node is                                                          */
/*===========================================================================*/

/**
 * @brief Write who the chip is: its ids, its OTP calibration references,
 *        and the driver.
 *
 * Several lines, separated by '\n' with none after the last, the shape
 * dw1000_radio_state_format() has, so that a shell prints it one line at
 * a time and the two platforms' outputs diff. Reads only what
 * dw1000_initialise() already read; no bus traffic.
 *
 * @return as snprintf(): the length the text would have had
 */
size_t dw1000_probe_info_format(char *buf, size_t len, const dw1000_t *dw);

/** @brief Enough for dw1000_probe_info_format(). */
#define DW1000_PROBE_INFO_MAX 384

/**
 * @brief Write the transmit power the chip holds, read back off it.
 *
 * One line: `TX power: 7.5 dB (applied, read back from chip;
 * TX_POWER=0x...)`, or `TX power: off (...)` when the output is off. One SPI read, on the thread that owns the chip;
 * see probe/DESIGN.md, "What a transmit power read-back is worth".
 *
 * @return as snprintf()
 */
size_t dw1000_probe_power_format(char *buf, size_t len, dw1000_t *dw);

/** @} */

#endif
