/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_PROBE_RUN_H
#define DW1000_PROBE_RUN_H

/**
 * @file    run.h
 * @brief   What a run was given, and the records that let its log alone
 *          reproduce it.
 *
 * Every role writes three records besides its measurements:
 *
 *     SETUP   the radio read back off the chip, and which build ran on
 *             which host, scheduled how (dw1000_probe_radio_format())
 *     PARAMS  every value the run was given, defaults filled in
 *             (dw1000_probe_params_format()), then the command as typed
 *             on PARAMS lines of its own (dw1000_probe_cmd_format())
 *     ...     the role's own lines
 *     END     what the run amounted to, the role's results as keys
 *
 * SETUP and PARAMS go to dw1000_emit() when the role starts, nothing
 * being in flight yet (dw1000_probe_setup_emit()); END is the last line
 * the role hands its @p emit_line.
 *
 * WHERE THE VALUES COME FROM. The application describes the run once,
 * with dw1000_probe_run_set(): its id, the command as typed, its build
 * and host (struct dw1000_probe_identity), and the values it parsed
 * (struct dw1000_probe_params). Each role then prints, in PARAMS, the
 * values it was itself called with in place of the application's, and
 * the driver's configuration (`dblbuff`, `rxauto`, `rearm_stamp`) as
 * dw1000_init() was given it: what a PARAMS line says is what ran. The
 * values only the application holds (the radio as asked, the requested
 * power, `rt`, check's `force`) print `-` when it set no params.
 *
 * @addtogroup PROBE
 * @{
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <dw1000/dw1000.h>
#include <dw1000/dw1000_send.h>
#include <dw1000/probe/check.h>
#include <dw1000/probe/exchange.h>
#include <dw1000/probe/radio.h>
#include <dw1000/probe/record.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/seq.h>
#include <dw1000/probe/settle.h>
#include <dw1000/probe/solo.h>
#include <dw1000/probe/spitime.h>

/*===========================================================================*/
/* The values                                                                */
/*===========================================================================*/

/**
 * @brief Every value a run can be given, whichever role it is.
 *
 * One struct for every role, so that one parser fills it on every
 * platform; a role reads the fields that are its own (the PARAMS keys
 * below). Units are the fields' own: microseconds, seconds, device
 * ticks.
 */
struct dw1000_probe_params {
    dw1000_probe_role_t role;

    /* Every role */
    struct dw1000_probe_radio radio;   /**< the radio as asked              */
    uint8_t  power;                    /**< DW1000_TX_POWER_AUTO or
                                            DW1000_TX_POWER_05DB()          */
    bool     dblbuff;                  /**< dw1000_config_t::dblbuff        */
    bool     rxauto;                   /**< dw1000_config_t::rxauto         */
    bool     rearm_stamp;              /**< dw1000_config_t::rx_rearm_stamp */
    bool     rt;                       /**< the host's real-time scheduling,
                                            asked for                       */

    /* twr init, twr resp */
    struct dw1000_probe_twr_params twr;

    /* tx, dsend */
    long     count;                    /**< frames                          */
    uint32_t gap_us;                   /**< between two frames' slots       */
    uint32_t jitter_us;                /**< each frame's offset, at most:
                                            tx                              */
    uint8_t  len;                      /**< each frame padded to this
                                            PSDU length, 0 for none: tx    */
    struct dw1000_probe_dsend_params dsend;

    /* tx, dsend, rx, temperature, seq receive */
    uint32_t seconds;                  /**< rx, temperature, seq receive    */
    uint32_t interval_ms;              /**< between two TEMP samples        */

    /* rx, temperature */
    bool     settle;                   /**< until the die settles           */
    struct dw1000_probe_settle_params settle_params;

    /* temperature */
    uint32_t rxoff;                    /**< repetitions of the receiver-off
                                            reads, 0 for none (solo.h)      */

    /* seq send */
    struct dw1000_probe_seq_params seq;

    /* spitime */
    struct dw1000_probe_spitime_params spitime;

    /* check */
    struct dw1000_probe_check_params check;
    bool     force;                    /**< run on past a failed bring-up   */
};

/**
 * @brief The library's defaults for every field, with @p role and the
 *        platform's antenna delays.
 *
 * The radio is dw1000_probe_radio_default()'s, the power automatic,
 * each role's values its header's defaults (DW1000_PROBE_TWR_PARAMS_DEFAULT,
 * DW1000_PROBE_TX_GAP_US, DW1000_PROBE_SAMPLE_INTERVAL_MS, ...). The
 * driver's three switches and `rt` are false: their defaults are the
 * application's.
 */
void dw1000_probe_params_default(struct dw1000_probe_params *p,
                                 dw1000_probe_role_t role,
                                 uint16_t tx_antenna_delay,
                                 uint16_t rx_antenna_delay);

/*===========================================================================*/
/* The run                                                                   */
/*===========================================================================*/

/** @brief The longest command PARAMS carries, in octets, as the
 *         application passes it (dw1000_probe_run::cmd). */
#define DW1000_PROBE_CMD_MAX 1024

/**
 * @brief A run, as the application describes it to the roles.
 */
struct dw1000_probe_run {
    const char *run;              /**< the run's id, `run=` on every line;
                                       one word, at most 64 bytes; NULL
                                       prints `-`                         */
    const char *cmd;              /**< the command as typed: the words
                                       joined by one space, each quoted
                                       for a POSIX shell where it needs
                                       it, at most DW1000_PROBE_CMD_MAX
                                       octets; NULL prints `cmd=-`        */
    struct dw1000_probe_identity id; /**< printed on SETUP               */
    const struct dw1000_probe_params *params;
                                  /**< the values the application parsed;
                                       NULL when it has none             */
};

/**
 * @brief Describe the run the next roles belong to.
 *
 * Kept by pointer, not copied: @p run, its strings and its params must
 * outlive every role called after it. NULL forgets it: the roles then
 * print `run=-`, `cmd=-`, `-` for every identity key and for the values
 * only the application holds.
 */
void dw1000_probe_run_set(const struct dw1000_probe_run *run);

/**
 * @brief The run last set: never NULL, an empty one when none is.
 */
const struct dw1000_probe_run *dw1000_probe_run_get(void);

/*===========================================================================*/
/* The lines                                                                 */
/*===========================================================================*/

/**
 * @brief Write the `PARAMS` line of @p p, for its role.
 *
 * The role's own keys first, then the keys of every role, then the
 * origin; the command follows on lines of its own
 * (dw1000_probe_cmd_format()):
 *
 *     twr init     count warmup ss cir len own_addr peer_addr gap_us
 *                  listen listen_us listen_idle_us frame_timeout_us
 *                  report_delay_us report_delay_cir_us
 *     twr resp     count ss cir len own_addr reply reply_us listen
 *                  listen_us listen_idle_us frame_timeout_us
 *                  first_poll_timeout_us poll_timeout_us report_delay_us
 *                  report_delay_cir_us
 *     tx           count gap_us jitter_us len interval_ms
 *     dsend        count gap_us lead_us io cpu_busy_us cpu_period_us
 *                  interval_ms
 *     rx           seconds settle interval_ms settle_window_s
 *                  settle_windows settle_threshold_cdeg settle_give_up_s
 *     temperature  seconds settle interval_ms settle_window_s
 *                  settle_windows settle_threshold_cdeg settle_give_up_s
 *     seq send     cycles first_us fired_us gap_us rxon idleoff cancel len
 *                  listen_us listen_idle_us dsweep_us sweep_us onsweep_us
 *     seq receive  seconds
 *     spitime      side=calls|events count frame_wait_us event_wait_us
 *     check        reads air force
 *     rxclear      (none)
 *
 *     every role   channel bitrate prf preamble pac tx_code rx_code sfd
 *                  tx_antd rx_antd tx_power_req_db dblbuff rxauto
 *                  rearm_stamp rt
 *
 * The units are in the key names; a switch is 0 or 1; `len` 0 sends
 * each frame at its own length; `own_addr` and
 * `peer_addr` are hexadecimal (`0xc939`); `reply_us` is `-` for
 * `immediate`, the `settle_` keys `-` without `settle`, `listen` the
 * frame a twr listen comes before (`poll`, `report`) and the `listen`
 * keys `-` without a listen, a sweep `-` when empty and its values
 * joined by `,` otherwise; `io` is `none`,
 * `keep` or `rearm`; `tx_power_req_db` is `auto` or dB with one
 * decimal. The radio keys, `tx_power_req_db`, `rt` and `force` are
 * `-` when @p run has no params.
 *
 * Same return contract as dw1000_probe_record_format(), and
 * DW1000_PROBE_RECORD_MAX holds it.
 */
size_t dw1000_probe_params_format(char *buf, size_t len,
                                  const struct dw1000_probe_params *p,
                                  const struct dw1000_probe_run *run,
                                  const struct dw1000_probe_origin *origin);

/** @brief The octets of the command one `PARAMS cmd_part=` line
 *         carries: four times this, every octet a quote, and the rest
 *         of the line fit DW1000_PROBE_RECORD_MAX. */
#define DW1000_PROBE_CMD_PART 160u

/**
 * @brief How many `PARAMS cmd_part=` lines @p run's command takes: its
 *        octets over DW1000_PROBE_CMD_PART, rounded up; 1 for none.
 */
unsigned dw1000_probe_cmd_parts(const struct dw1000_probe_run *run);

/**
 * @brief Write `PARAMS cmd_part=I/N cmd='…'` and the origin: part @p part
 *        (from 1) of @p run's command.
 *
 * The command is cut every DW1000_PROBE_CMD_PART octets, so that a line
 * is never longer than the others whatever the command, and each part
 * goes between single quotes, a single quote in it written `'\''`: a
 * POSIX shell reading each value gives its octets, and the parts joined
 * in order give the command. No command prints `cmd_part=1/1 cmd=-`.
 * Same return contract as dw1000_probe_record_format().
 */
size_t dw1000_probe_cmd_format(char *buf, size_t len,
                               const struct dw1000_probe_run *run,
                               unsigned part,
                               const struct dw1000_probe_origin *origin);

/**
 * THE END LINE. Each role's last line, `END`, its results as keys, then
 * the origin; what the role returns, so that the log says it without
 * the application:
 *
 *     twr init     attempted ok settle_init settle_resp
 *                  settle_exchanges uncounted uncounted_ok
 *                  uncounted_no_response
 *     twr resp     polled answered report_failed reply_late uncounted
 *                  response_failed no_final uncounted_answered
 *     tx           failed attempted started busy refused completed
 *                  consumed consumed_in_send behind behind_slack_us
 *                  behind_max_us
 *     dsend        tx's, then late received stress_missed sends
 *                  late_first late_retry lat_n lat_over lat_p50_us
 *                  lat_p95_us lat_p99_us lat_max_us txstrt_p50_us
 *                  txstrt_p95_us txstrt_p99_us txstrt_max_us
 *     rx           failed elapsed_s received rejected overruns settle
 *     temperature  samples settle
 *     seq send     frames sent late refused lost cancelled aired
 *     seq receive  failed elapsed_s received foreign rejected rej_sfdto
 *                  rej_phe rej_rfsl rej_fce rej_lde rej_filtered rej_cut
 *                  overrun
 *     spitime      framed ops kept dropped gave_up
 *     check        result checks ok failed skipped
 *     rxclear      result reason parts landed
 *
 * The fields of the role's result struct, under their names. `failed=1`
 * is a run whose receiver did not start after its SETUP line (dsend
 * under io, rx, seq receive); `settle=` is the settle rule's
 * verdict, `-` without the rule; `elapsed_s=` has one decimal; dsend's
 * `lat_*` keys are the driver's latency histogram (DW1000_WITH_PROFILING),
 * `txstrt_*` its histogram to TXSTRT (DW1000_WITH_PROFILING_TXSTRT), each
 * `-` in a build without it or with no sample. A run refused
 * before its SETUP line writes no line at all, END included.
 */

/**
 * @brief Emit a starting role's `SETUP` line, then its `PARAMS` line,
 *        straight to dw1000_emit().
 *
 * The role's first act, nothing being in flight yet. SETUP is
 * dw1000_probe_radio_format()'s with @p send, @p cir and @p frame_len
 * (0 but for a padded run, `--len`) and the run's identity; PARAMS is
 * dw1000_probe_params_format()'s of @p p, then the command's
 * dw1000_probe_cmd_format() lines. Each carries the origin (@p
 * node_name, @p p's role, the run's id), and each is made in the one
 * stack buffer, DW1000_PROBE_RECORD_MAX bytes, after the one before it
 * is written.
 */
void dw1000_probe_setup_emit(dw1000_t *dw,
                             const struct dw1000_probe_params *p,
                             const char *node_name,
                             dw1000_probe_send_t send, bool cir,
                             uint8_t frame_len);

/** @} */

#endif
