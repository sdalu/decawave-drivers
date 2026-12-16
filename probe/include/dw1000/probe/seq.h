/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_PROBE_SEQ_H
#define DW1000_PROBE_SEQ_H

/**
 * @file    seq.h
 * @brief   The seq role: how does a frame sent after a given radio
 *          history look to another chip, its stamp, and does it decode?
 *
 * Two ends, one node each: `seq send` and `seq receive` (`role=seq
 * end=send`, `end=receive`). The sender runs a fixed cycle of frames,
 * immediate and delayed, each after its own history (receiver off or
 * on, idle, a send armed and taken back), and emits one `SEQTX` line
 * per frame with the chip's TX_STAMP. The receiver listens and emits one
 * `SEQRX` line per frame of the cycle it hears, with its RX_STAMP, and
 * counts the receptions its chip rejected, by reason. Each frame
 * carries its kind, its number in the run, its cycle and its place in
 * the cycle, so that a host-side script (probe/tools/seq-analyse.rb)
 * pairs the two logs. The advance of the sender's counter across an
 * event is
 *
 *     advance = (tx_b - tx_a) - (rx_b - rx_a) / (1 + rho)
 *
 * for the two immediate frames a and b around it, rho being the drift of
 * the two clocks, taken from pairs of immediate frames with nothing
 * between them. A frame of the cycle the receiver does not hear, or
 * hears rejected (`rej_` on its END line), is the other answer: whether
 * the history leaves the frame decodable. The cycle and the method are
 * in probe/DESIGN.md, "The seq role".
 *
 * Chip mechanism, under the contract of <dw1000/probe/solo.h>: driven
 * through <dw1000/dw1000.h> and <dw1000/probe/osal.h>, fed by the
 * probe's radio callbacks, every line but `SETUP` and `PARAMS` handed to
 * the caller's @p emit_line. The sender drives the transmitter by hand
 * (dw1000_tx_write_frame_data(), dw1000_tx_fctrl(), dw1000_txrx_set_time(),
 * dw1000_tx_start()), never through dw1000_tx_send(): a send armed and
 * taken back by TRXOFF is part of the cycle, and the driver's send has
 * no way to take one back.
 *
 * @addtogroup PROBE
 * @{
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <dw1000/dw1000.h>
#include <dw1000/probe/listen.h>
#include <dw1000/probe/radio.h>
#include <dw1000/probe/record.h>

/*===========================================================================*/
/* Defaults and bounds                                                       */
/*===========================================================================*/

/** @brief The long lead, the span of every receiver-off event: D at it,
 *         X armed at it, W and V idle for it, X and Y off for it in all
 *         (the short lead included). */
#define DW1000_PROBE_SEQ_FIRST_US   17000u

/** @brief The short lead: D at it, X and Y re-armed at it. */
#define DW1000_PROBE_SEQ_FIRED_US    2000u

/** @brief After each frame's completion, before the next frame. */
#define DW1000_PROBE_SEQ_GAP_US     10000u

/** @brief The longest lead, sweep, on time, listen or idle: a frame's
 *         completion is waited for its lead and DW1000_PROBE_SEQ_DONE_US
 *         more. */
#define DW1000_PROBE_SEQ_LEAD_MAX_US 40000u

/** @brief How long past its lead a frame's completion is waited for. */
#define DW1000_PROBE_SEQ_DONE_US    50000u

/** @brief The least margin ahead of its first instant at which the X
 *         send is taken back. X is taken back the short lead ahead of
 *         it, so the short lead must be at least this. */
#define DW1000_PROBE_SEQ_CANCEL_US   1000u

/** @brief The most values a sweep takes. */
#define DW1000_PROBE_SEQ_SWEEP_MAX  8u

/** @name The blocks `--force` holds on for a sender run
 *  The bits of DW1000_TEST_FORCE_* (<dw1000/dw1000.h>), which only a
 *  driver built with DW1000_WITH_TEST_FORCE defines.
 *  @{ */
#define DW1000_PROBE_SEQ_FORCE_SYS  0x01u /**< the system clock, `sys`   */
#define DW1000_PROBE_SEQ_FORCE_RX   0x02u /**< the receive clock, `rx`   */
#define DW1000_PROBE_SEQ_FORCE_PLL  0x04u /**< the PLLs, `pll`           */
#define DW1000_PROBE_SEQ_FORCE_LDO  0x08u /**< the regulators, `ldo`     */
#define DW1000_PROBE_SEQ_FORCE_ALL  0x0Fu /**< the four                  */
/** @} */

/** @brief The blocks' names, `--force`'s words, in the bits' order,
 *         NULL-terminated: `sys`, `rx`, `pll`, `ldo`. */
extern const char *const dw1000_probe_seq_force_words[];

/**
 * @brief @p force's blocks by name, joined by `,` (`sys,ldo`), into
 *        @p buf; `-` for none.
 * @return @p buf, or the string `-`
 */
const char *dw1000_probe_seq_force_format(char *buf, size_t len,
                                          uint8_t force);

/** @brief The octets of the role's frame, the CRC the chip appends not
 *         included: `adv`, the kind, the frame number (u32), the cycle
 *         (u32), the place in the cycle (u8), the lead in us (u32),
 *         little-endian. */
#define DW1000_PROBE_SEQ_FRAME_LEN  17u

/*===========================================================================*/
/* Parameters                                                                */
/*===========================================================================*/

/**
 * @brief What the sender's cycle holds, and what the banner says.
 *
 * Every cycle sends, each between two immediate frames (kind I): a
 * delayed frame at @p fired_us (D), a send armed at @p first_us, taken
 * back by TRXOFF @p fired_us short of its instant and re-armed at
 * @p fired_us (X), and a delayed frame at @p first_us (D). With
 * @p idleoff, @p first_us less @p fired_us of idle then a delayed send
 * at @p fired_us (Y), and @p first_us of idle then an immediate send
 * (W). So X, Y, W and the long D all spend @p first_us with the
 * receiver off before the frame. With @p cancel, a send armed at
 * @p first_us and taken back by TRXOFF @p fired_us short of its instant,
 * as X, but not re-armed: nothing goes on the air (C). With
 * @p listen, the receiver on for its @p listen_us, then off and the
 * radio idle for its @p idle_us, then the frame written and sent at once
 * (L). Per @p dsweep_us value t, a delayed frame at t (D), so one run
 * holds D at every lead. Per @p sweep_us value t, t of idle then an
 * immediate send (W). Per @p onsweep_us value t, @p first_us of idle,
 * the receiver on for t, then off and an immediate send (V). The cycle
 * ends on an immediate frame, which with the next cycle's first is a
 * pair with nothing between.
 *
 *     I D I X I D I [Y I W I] [C I] [L I] [D I]... [W I]... [V I]... I
 *
 * With @p rxon the receiver is turned on after every completed send and
 * off before the next; without, it is never turned on but by V and L.
 */
struct dw1000_probe_seq_params {
    uint32_t cycles;        /**< cycles to send (sender)                   */
    uint32_t first_us;      /**< the long lead                             */
    uint32_t fired_us;      /**< the short lead                            */
    uint32_t gap_us;        /**< after each frame's completion             */
    bool     rxon;          /**< the receiver on between the sends         */
    bool     idleoff;       /**< the Y and W frames                        */
    bool     cancel;        /**< the C send, taken back                    */
    uint8_t  len;           /**< every frame padded with zeros to this
                                 PSDU length, CRC included, when it is
                                 shorter: 0 for none, otherwise
                                 DW1000_PROBE_LEN_MIN to
                                 DW1000_PROBE_LEN_MAX (`--len`); the role's
                                 own fields first, so the receiver reads
                                 a padded frame as any other             */
    struct dw1000_probe_listen listen;
                            /**< the L frame's history; none when its
                                 listen_us is 0                            */
    uint8_t  sweeps;        /**< values in @p sweep_us                     */
    uint8_t  onsweeps;      /**< values in @p onsweep_us                   */
    uint8_t  dsweeps;       /**< values in @p dsweep_us                    */
    uint32_t sweep_us[DW1000_PROBE_SEQ_SWEEP_MAX];
                            /**< idle before a W, one W each               */
    uint32_t onsweep_us[DW1000_PROBE_SEQ_SWEEP_MAX];
                            /**< the receiver on before a V, one V each    */
    uint32_t dsweep_us[DW1000_PROBE_SEQ_SWEEP_MAX];
                            /**< the lead of a D, one D each               */
    uint8_t  force;         /**< DW1000_PROBE_SEQ_FORCE_* held on from
                                 before the first frame to after the
                                 last (`--force`), 0 for none           */
    const char *app;        /**< the application's build identity, one
                                 word (`probe-unix`); NULL prints `-`      */
    const char *firmware;   /**< the firmware's commit, one word, when the
                                 application has one; NULL prints `-`      */
};

/** @brief The defaults: 17 and 2 ms, 10 ms after each frame, the
 *         receiver never on, no Y, C, L, swept D, W or V. */
#define DW1000_PROBE_SEQ_PARAMS_DEFAULT {                       \
        .cycles   = 0,                                          \
        .first_us = DW1000_PROBE_SEQ_FIRST_US,                  \
        .fired_us = DW1000_PROBE_SEQ_FIRED_US,                  \
        .gap_us   = DW1000_PROBE_SEQ_GAP_US,                    \
    }

/**
 * @brief The frames one cycle of @p p sends, C included: one SEQTX line
 *        each.
 */
uint32_t dw1000_probe_seq_cycle_frames(
    const struct dw1000_probe_seq_params *p);

/**
 * @brief The most cycles dw1000_probe_seq_params_valid() takes for
 *        @p p's cycle: UINT32_MAX / dw1000_probe_seq_cycle_frames(), so
 *        that the frame numbers do not wrap.
 */
uint32_t dw1000_probe_seq_cycles_max(const struct dw1000_probe_seq_params *p);

/**
 * @brief Whether a sender can run @p p.
 *
 * At least one cycle; both leads, every sweep and on time, and the
 * listen when there is one, from 1 us to DW1000_PROBE_SEQ_LEAD_MAX_US;
 * the idle after it at most that, and 0 without a listen; a @p len of 0
 * or DW1000_PROBE_LEN_MIN to DW1000_PROBE_LEN_MAX; the short lead
 * at least
 * DW1000_PROBE_SEQ_CANCEL_US and below the long lead; a gap from
 * 1 us to DW1000_PROBE_SEQ_LEAD_MAX_US; at most
 * DW1000_PROBE_SEQ_SWEEP_MAX values per sweep; no more cycles than
 * keep the run's frame numbers within 32 bits; forced blocks within
 * DW1000_PROBE_SEQ_FORCE_ALL, and none from a driver built without
 * DW1000_WITH_TEST_FORCE. The leads against
 * the preamble airtime are the run's to check, once the radio is known.
 *
 * @param[out] why  the reason when false, NULL to ignore
 */
bool dw1000_probe_seq_params_valid(
    const struct dw1000_probe_seq_params *p, const char **why);

/**
 * @brief Parse a list of milliseconds, `16,2` or `0.1,0.25,5`.
 *
 * Each value a decimal number of milliseconds with up to three decimals,
 * stored in microseconds; at most @p max values, each from 1 us to
 * DW1000_PROBE_SEQ_LEAD_MAX_US. The shells spell the role's lead and
 * sweep options with it, so that the two platforms take the same values.
 *
 * @return the count of values, 0 when @p s is refused (@p out may then
 *         be partly written)
 */
size_t dw1000_probe_seq_parse_ms(const char *s, uint32_t *out, size_t max);

/*===========================================================================*/
/* The sender                                                                */
/*===========================================================================*/

/** @brief Why a sender run was refused, nothing emitted and nothing sent. */
enum dw1000_probe_seq_refusal {
    DW1000_PROBE_SEQ_REFUSED_NONE = 0, /**< not refused                  */
    DW1000_PROBE_SEQ_REFUSED_PARAMS,   /**< dw1000_probe_seq_params_valid()
                                            said no                      */
    DW1000_PROBE_SEQ_REFUSED_LEAD,     /**< a lead not above the
                                            preamble airtime             */
    DW1000_PROBE_SEQ_REFUSED_FORCE,    /**< dw1000_test_force() refused
                                            the blocks                   */
};

/** @brief What one sender run produced. */
struct dw1000_probe_seq_send_result {
    bool     failed;        /**< refused: nothing else here means anything */
    enum dw1000_probe_seq_refusal refusal;
    uint32_t frames;        /**< frames attempted, one SEQTX line each     */
    uint32_t sent;          /**< reported out, their TX_STAMP read         */
    uint32_t late;          /**< refused by the chip as too late           */
    uint32_t refused;       /**< refused otherwise by dw1000_tx_start()    */
    uint32_t lost;          /**< started, no completion within the lead and
                                 DW1000_PROBE_SEQ_DONE_US                  */
    uint32_t cancelled;     /**< C: armed and taken back, never on the air */
    uint32_t aired;         /**< X or C: on the air at its first instant,
                                 before the TRXOFF that was to take it back */
};

/**
 * @brief seq send: @p p->cycles cycles of the sequence.
 *
 * Emits `SETUP` and `PARAMS`, then a `SEQ` banner (the cycle's
 * parameters, the driver's version, @p p->app and
 * @p p->firmware), then per cycle a `TEMP` line and one `SEQTX` line
 * per frame, in send order, then `END`. With @p p->force, the blocks
 * are forced before `SETUP` and given back after `END`; the banner and
 * `END` carry PMSC_CTRL0's octet 0 and RF_CONF as read back then
 * (`pmsc_ctrl0=`, `rf_conf=`), `-` without.
 */
struct dw1000_probe_seq_send_result
dw1000_probe_seq_send_run(dw1000_t *dw,
                          const struct dw1000_probe_seq_params *p,
                          const char *node_name,
                          void (*emit_line)(const char *line));

/*===========================================================================*/
/* The receiver                                                              */
/*===========================================================================*/

/** @brief What one receiver run produced. */
struct dw1000_probe_seq_receive_result {
    bool     failed;        /**< the receiver did not start: nothing else
                                 here means anything                       */
    uint32_t elapsed_ds;    /**< how long it listened, tenths of a second  */
    uint32_t received;      /**< frames of the role's, one SEQRX line each */
    uint32_t foreign;       /**< other frames, not logged                  */
    uint32_t rejected;      /**< receptions the chip rejected              */
    uint32_t rejected_by[DW1000_PROBE_REJECT__COUNT];
                            /**< the same, by the first reason the chip
                                 gave (dw1000_probe_reject_t): they sum
                                 to @p rejected                            */
    uint32_t overrun;       /**< frames the capture ring lost before they
                                 were read                                 */
};

/**
 * @brief seq receive: listen @p seconds for the sender's frames.
 *
 * Emits `SETUP`, `PARAMS`, a `SEQ` banner (the driver's version,
 * @p p->app and @p p->firmware; the rest of @p p is the sender's and
 * unused here), one `SEQRX` line per frame of the role's heard, with
 * its RX_STAMP and its raw DRX_CAR_INT (`carint`, `-` when the driver
 * reports it lost), then `END`, the rejections by reason among its
 * keys (`rej_sfdto` to `rej_cut`, the STATS line's). Single buffered,
 * the receiver is re-armed after each frame from the role's loop, as the
 * rx role does.
 */
struct dw1000_probe_seq_receive_result
dw1000_probe_seq_receive_run(dw1000_t *dw, uint32_t seconds,
                             const struct dw1000_probe_seq_params *p,
                             const char *node_name,
                             void (*emit_line)(const char *line));

/** @} */

#endif
