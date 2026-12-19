/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_PROBE_RECORD_H
#define DW1000_PROBE_RECORD_H

/**
 * @file    record.h
 * @brief   What one exchange produced, and how it is written down.
 *
 * Deliberately free of <dw1000/dw1000.h>: a record is numbers and a
 * format, and keeping the driver out of this header is what lets the
 * format be proved with no chip, no port and no radio. Every driver type
 * mirrored here is a fixed-width integer, so that stays true.
 *
 * The field set, order and units are the reference instrument's, so that
 * one parser serves both. The order is kept even though the format is
 * key=value, so that a positional reader still works; fields this
 * instrument adds are appended, never interleaved.
 *
 * @addtogroup PROBE
 * @{
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <dw1000/probe/role.h>

/*===========================================================================*/
/* Status                                                                    */
/*===========================================================================*/

/**
 * @brief How an exchange attempt ended, FROM THE INITIATOR'S SIDE.
 *
 * The initiator is the only end that emits a record: it is the one
 * holding both ends' numbers, because the responder's arrived in REPORT,
 * so these name the first link that failed in the chain POLL, RESPONSE,
 * FINAL, REPORT, the instants, the arithmetic; OK means none did. A
 * `no-` value says a frame or an instant did not leave or arrive, a
 * `bad-` one that everything arrived and the arithmetic failed. The enum
 * is in that order, which is the order of precedence: the first that
 * applies is the status.
 *
 * A status never says which values a record carries: the `-` marks do.
 * The one exception is OK, which implies every distance the exchange
 * yields is printed: `ss_mm` single-sided, all three double-sided.
 *
 * The reference instrument emits nothing at all for an attempt that did
 * not resolve. This one emits a line regardless, because the count of
 * attempts that resolved is the one statistic a board could already
 * produce, and losing it would be a regression.
 *
 * NO_RESPONSE does not say which way the loss went: a POLL the responder
 * never heard and a RESPONSE the initiator never heard look the same from
 * here. The responder's TWRR line (struct dw1000_probe_twrr), one per
 * POLL it heard and joined to this record by `xseq`, tells them apart:
 * a POLL it heard has a line, one it did not has none.
 */
typedef enum {
    DW1000_PROBE_STATUS_NO_POLL = 0,   /**< the POLL could not be sent: no
                                     transmit completion, t_sp absent      */
    DW1000_PROBE_STATUS_NO_RESPONSE,   /**< POLL sent, no RESPONSE by deadline    */
    DW1000_PROBE_STATUS_NO_FINAL,      /**< RESPONSE received, FINAL could not be
                                     sent: t_sf absent                     */
    DW1000_PROBE_STATUS_NO_REPORT,     /**< FINAL sent (or, single-sided,
                                     RESPONSE received), no REPORT: no
                                     distance, every estimate needing t_sr */
    DW1000_PROBE_STATUS_NO_T_RF,       /**< double-sided, the REPORT carried no
                                     t_rf: the responder ran single-sided
                                     facing a double-sided initiator. Set
                                     whatever ss is: ss is judged on its
                                     own, printed if it was computed       */
    DW1000_PROBE_STATUS_BAD_DISTANCE,  /**< every instant the exchange needs
                                     is there, and at least one distance it
                                     yields is not: past int32_t, or (sym
                                     and asym) four intervals summing to
                                     zero or a Neirynck product past
                                     int64_t                               */
    DW1000_PROBE_STATUS_OK,            /**< none of the above: every distance
                                     the exchange yields is present        */
    DW1000_PROBE_STATUS__COUNT
} dw1000_probe_status_t;

/**
 * @brief The canonical spelling of a status, as printed in `status=`.
 *
 * Canonical for the same reason role names are: printed by every host,
 * read by one parser. Never returns NULL; out of range gives "invalid".
 */
const char *dw1000_probe_status_name(dw1000_probe_status_t status);

/*===========================================================================*/
/* Which exchange                                                            */
/*===========================================================================*/

/**
 * @brief Which exchange produced a record.
 *
 * Single-sided or double-sided: three frames or four. They are not
 * interchangeable and the record says which, because the estimates it
 * carries differ: a single-sided exchange has four instants, and they
 * can only be estimated one way.
 */
typedef enum {
    DW1000_PROBE_EXCHANGE_SS = 0,   /**< POLL, RESPONSE, REPORT            */
    DW1000_PROBE_EXCHANGE_DS,       /**< POLL, RESPONSE, FINAL, REPORT     */
    DW1000_PROBE_EXCHANGE__COUNT
} dw1000_probe_exchange_t;

/**
 * @brief "ss" or "ds", as printed in `exchange=`. Never NULL.
 */
const char *dw1000_probe_exchange_name(dw1000_probe_exchange_t exchange);

/*===========================================================================*/
/* How the responder timed its RESPONSE                                      */
/*===========================================================================*/

/**
 * @brief How the responder timed its RESPONSE to a POLL.
 *
 * `immediate` sends RESPONSE as soon as the host gets to it. `lead` and
 * `wait` both aim at one reply time, the run's `reply_us` after POLL's
 * reception: `lead` programs it on the chip, a delayed send whose
 * DX_TIME is POLL's RX timestamp plus `reply_us`; `wait` has the host
 * wait `reply_us` from the rx_ok that took POLL, then send at once. The
 * initiator learns the mode and the value from REPORT.
 */
typedef enum {
    DW1000_PROBE_REPLY_IMMEDIATE = 0,  /**< at once: `immediate`          */
    DW1000_PROBE_REPLY_LEAD,           /**< a delayed send: `lead`        */
    DW1000_PROBE_REPLY_WAIT,           /**< a host wait, then at once:
                                            `wait`                        */
    DW1000_PROBE_REPLY__COUNT
} dw1000_probe_reply_t;

/**
 * @brief "immediate", "lead" or "wait", as printed in `reply=`. Never
 *        NULL; out of range gives "invalid".
 */
const char *dw1000_probe_reply_name(dw1000_probe_reply_t reply);

/*===========================================================================*/
/* Presence                                                                  */
/*===========================================================================*/

/**
 * @brief Which of the optional fields this record actually carries.
 *
 * A missing value is printed `-`. A sentinel inside the value would not
 * do: 0 is a legal device timestamp and 0 mV is a legal (if alarming)
 * battery reading, so absence is tracked beside the numbers rather than
 * inside them.
 *
 * A field is absent for one of three reasons, and a reader need not tell
 * them apart: `-` is `-`:
 *
 *  - it never travelled. The responder's readings and instants ride in
 *    REPORT, so an attempt that ended earlier has the initiator's and
 *    not the responder's;
 *  - it could not be computed: both double-sided distances, when the
 *    four intervals sum to zero, or when two of them are too long for
 *    their Neirynck product to fit int64_t; and any one distance whose
 *    tenths of a millimetre do not fit int32_t. With every instant
 *    there, each of these makes the record
 *    DW1000_PROBE_STATUS_BAD_DISTANCE;
 *  - there was no estimate: dw1000_rx_get_power_estimate() yields
 *    -INFINITY when the preamble accumulation count came out 0: a frame
 *    shorter than the SFD adjustment, or a failed read of RX_FINFO. The
 *    reference instrument carries that case as 0, an in-band sentinel of
 *    exactly the kind this header refuses; the probe clears the bit and
 *    prints `-`. That is a deliberate departure, and the only one a
 *    reader could notice without being told.
 *
 * Temperature and voltage are absent when the driver refuses the read
 * (dw1000_read_temp_vbat() returns false while a send is pending or the
 * receiver is up); each end reads its die once per exchange, the chip
 * IDLE a millisecond after its receiver stopped, and does not retry.
 * The responder's is read after the previous exchange's REPORT and
 * travels in this one's: one exchange old, absent from a run's first
 * record. The chip's PMSC_STATE just before the read (resp_die_pmsc,
 * init_die_pmsc) is present exactly when that end's temperature is.
 *
 * The sixteen receive diagnostics have no failure path (the read is a
 * void function), so one is absent only for the first reason:
 * it never travelled. Each has its own bit all the same, so that a
 * field is absent in the one way every other field is.
 */
#define DW1000_PROBE_F_T_SP              (UINT64_C(1) <<  0)
#define DW1000_PROBE_F_T_RP              (UINT64_C(1) <<  1)
#define DW1000_PROBE_F_T_SR              (UINT64_C(1) <<  2)
#define DW1000_PROBE_F_T_RR              (UINT64_C(1) <<  3)
#define DW1000_PROBE_F_T_SF              (UINT64_C(1) <<  4)
#define DW1000_PROBE_F_T_RF              (UINT64_C(1) <<  5)
#define DW1000_PROBE_F_SYM               (UINT64_C(1) <<  6)
#define DW1000_PROBE_F_ASYM              (UINT64_C(1) <<  7)
#define DW1000_PROBE_F_RESP_TEMP         (UINT64_C(1) <<  8)
#define DW1000_PROBE_F_RESP_VBAT         (UINT64_C(1) <<  9)
#define DW1000_PROBE_F_INIT_TEMP         (UINT64_C(1) << 10)
#define DW1000_PROBE_F_INIT_VBAT         (UINT64_C(1) << 11)
#define DW1000_PROBE_F_RESP_RX           (UINT64_C(1) << 12)
#define DW1000_PROBE_F_RESP_FP           (UINT64_C(1) << 13)
#define DW1000_PROBE_F_INIT_RX           (UINT64_C(1) << 14)
#define DW1000_PROBE_F_INIT_FP           (UINT64_C(1) << 15)
#define DW1000_PROBE_F_SS                (UINT64_C(1) << 16)
#define DW1000_PROBE_F_INIT_TTCK         (UINT64_C(1) << 17)
#define DW1000_PROBE_F_INIT_CARINT       (UINT64_C(1) << 18)
#define DW1000_PROBE_F_RESP_RXPACC       (UINT64_C(1) << 19)
#define DW1000_PROBE_F_RESP_RXPACC_NOSAT (UINT64_C(1) << 20)
#define DW1000_PROBE_F_RESP_FP_INDEX     (UINT64_C(1) << 21)
#define DW1000_PROBE_F_RESP_FP_AMPL1     (UINT64_C(1) << 22)
#define DW1000_PROBE_F_RESP_FP_AMPL2     (UINT64_C(1) << 23)
#define DW1000_PROBE_F_RESP_FP_AMPL3     (UINT64_C(1) << 24)
#define DW1000_PROBE_F_RESP_STD_NOISE    (UINT64_C(1) << 25)
#define DW1000_PROBE_F_RESP_CIR_PWR      (UINT64_C(1) << 26)
#define DW1000_PROBE_F_INIT_RXPACC       (UINT64_C(1) << 27)
#define DW1000_PROBE_F_INIT_RXPACC_NOSAT (UINT64_C(1) << 28)
#define DW1000_PROBE_F_INIT_FP_INDEX     (UINT64_C(1) << 29)
#define DW1000_PROBE_F_INIT_FP_AMPL1     (UINT64_C(1) << 30)
#define DW1000_PROBE_F_INIT_FP_AMPL2     (UINT64_C(1) << 31)
#define DW1000_PROBE_F_INIT_FP_AMPL3     (UINT64_C(1) << 32)
#define DW1000_PROBE_F_INIT_STD_NOISE    (UINT64_C(1) << 33)
#define DW1000_PROBE_F_INIT_CIR_PWR      (UINT64_C(1) << 34)
#define DW1000_PROBE_F_INIT_IVL          (UINT64_C(1) << 35)
#define DW1000_PROBE_F_INIT_RXTOFS       (UINT64_C(1) << 36)
#define DW1000_PROBE_F_INIT_RXTTCKI      (UINT64_C(1) << 37)
#define DW1000_PROBE_F_REPLY             (UINT64_C(1) << 38)
#define DW1000_PROBE_F_RESP_MAX_NOISE    (UINT64_C(1) << 39)
#define DW1000_PROBE_F_INIT_MAX_NOISE    (UINT64_C(1) << 40)
#define DW1000_PROBE_F_RESP_DIE_PMSC     (UINT64_C(1) << 41)
#define DW1000_PROBE_F_INIT_DIE_PMSC     (UINT64_C(1) << 42)

/** @brief The four instants a single-sided exchange yields: t_sp, t_rp,
 *         t_sr, t_rr. */
#define DW1000_PROBE_F_INSTANTS_SS                                       \
    (DW1000_PROBE_F_T_SP | DW1000_PROBE_F_T_RP |                         \
     DW1000_PROBE_F_T_SR | DW1000_PROBE_F_T_RR)
/** @brief All six a four-frame exchange yields. */
#define DW1000_PROBE_F_INSTANTS                                          \
    (DW1000_PROBE_F_INSTANTS_SS |                                        \
     DW1000_PROBE_F_T_SF | DW1000_PROBE_F_T_RF)
/** @brief Every estimate. */
#define DW1000_PROBE_F_DISTANCES                                         \
    (DW1000_PROBE_F_SS | DW1000_PROBE_F_SYM | DW1000_PROBE_F_ASYM)
/** @brief The responder's eight receive diagnostics, resp_rxpacc to
 *         resp_cir_pwr. */
#define DW1000_PROBE_F_RESP_DIAG                                         \
    (DW1000_PROBE_F_RESP_RXPACC    | DW1000_PROBE_F_RESP_RXPACC_NOSAT |  \
     DW1000_PROBE_F_RESP_FP_INDEX  | DW1000_PROBE_F_RESP_FP_AMPL1     |  \
     DW1000_PROBE_F_RESP_FP_AMPL2  | DW1000_PROBE_F_RESP_FP_AMPL3     |  \
     DW1000_PROBE_F_RESP_STD_NOISE | DW1000_PROBE_F_RESP_CIR_PWR)
/** @brief The initiator's eight, init_rxpacc to init_cir_pwr. */
#define DW1000_PROBE_F_INIT_DIAG                                         \
    (DW1000_PROBE_F_INIT_RXPACC    | DW1000_PROBE_F_INIT_RXPACC_NOSAT |  \
     DW1000_PROBE_F_INIT_FP_INDEX  | DW1000_PROBE_F_INIT_FP_AMPL1     |  \
     DW1000_PROBE_F_INIT_FP_AMPL2  | DW1000_PROBE_F_INIT_FP_AMPL3     |  \
     DW1000_PROBE_F_INIT_STD_NOISE | DW1000_PROBE_F_INIT_CIR_PWR)
/** @brief Everything a complete four-frame exchange yields. */
#define DW1000_PROBE_F_ALL                                               \
    (DW1000_PROBE_F_INSTANTS | DW1000_PROBE_F_DISTANCES |                \
     DW1000_PROBE_F_RESP_TEMP | DW1000_PROBE_F_RESP_VBAT |               \
     DW1000_PROBE_F_INIT_TEMP | DW1000_PROBE_F_INIT_VBAT |               \
     DW1000_PROBE_F_RESP_RX | DW1000_PROBE_F_RESP_FP |                   \
     DW1000_PROBE_F_INIT_RX | DW1000_PROBE_F_INIT_FP |                   \
     DW1000_PROBE_F_INIT_TTCK | DW1000_PROBE_F_INIT_CARINT |             \
     DW1000_PROBE_F_INIT_IVL |                                           \
     DW1000_PROBE_F_INIT_RXTOFS | DW1000_PROBE_F_INIT_RXTTCKI |          \
     DW1000_PROBE_F_RESP_DIAG | DW1000_PROBE_F_INIT_DIAG |               \
     DW1000_PROBE_F_RESP_MAX_NOISE | DW1000_PROBE_F_INIT_MAX_NOISE |     \
     DW1000_PROBE_F_RESP_DIE_PMSC | DW1000_PROBE_F_INIT_DIE_PMSC |       \
     DW1000_PROBE_F_REPLY)

/*===========================================================================*/
/* The record                                                                */
/*===========================================================================*/

/**
 * @brief One exchange attempt.
 *
 * Units are the reference instrument's, unconverted, so that the two
 * sets of numbers are comparable without anybody remembering a scale
 * factor:
 *
 *  - instants        device clock ticks (40 bits used of 64)
 *  - distances       TENTHS of a millimetre, signed, printed with one
 *                    decimal as `sym_mm=362.5`. Tenths because the
 *                    reference prints one decimal and the format is the
 *                    contract; signed because a negative distance is a
 *                    real result and means the antenna delay is too large
 *  - temperature     hundredths of a degree Celsius, signed
 *  - voltage         millivolts
 *  - receive power   hundredths of a dBm, NEGATED: 8825 is -88.25 dBm
 *  - clock offset    parts per BILLION, signed, printed as ppm with
 *                    three decimals as `init_ttck_ppm=-1.234`; positive
 *                    when the responder's clock runs faster than the
 *                    initiator's
 *
 * `init_` is the initiator, the node that emits the record; `resp_` is
 * the responder, whose readings arrived in REPORT. `resp_rx` and
 * `resp_fp` are what the responder made of the POLL, `init_rx` and
 * `init_fp` what the initiator made of the RESPONSE.
 *
 * `init_ttck` and `init_carint` are the initiator receiver's two
 * estimates of the responder's clock offset, taken on the RESPONSE:
 * the one dw1000_rx_get_clock_drift() reports, from the timing tracking
 * (RXTOFS over RXTTCKI, UM 7.2.22), and the one
 * dw1000_rx_get_carrier_drift() reports, from the carrier recovery
 * integrator (DRX_CAR_INT, UM 7.2.40.11). The RESPONSE because it is the
 * frame that closes round1, so its offset is the one a single-sided
 * estimate would be corrected by. Neither is the reference instrument's;
 * both are appended. `init_ttck` is absent when RXTTCKI read 0, which
 * the chip shows before it has demodulated a frame and a failed read
 * shows too. `init_carint` is absent when the receiver runs double
 * buffered with rxauto set, which clears the integrator before it can
 * be read (dw1000_rx_get_carrier_drift() is NAN then); otherwise it is
 * present whenever the RESPONSE was.
 *
 * `init_rxtofs` and `init_rxttcki` are the two registers `init_ttck` is
 * computed from, raw, as the initiator read them on the RESPONSE:
 * RXTOFS (UM 7.2.22), a 19-bit two's complement value the driver
 * sign-extends, so signed and positive when the INITIATOR's clock runs
 * fast (the opposite sign to `init_ttck`, which is
 * -RXTOFS / RXTTCKI); and RXTTCKI (UM 7.2.21), unsigned, the interval
 * it was counted over. Both are counts with no unit of their own; only
 * their ratio means something. Both are present whenever the RESPONSE
 * was, RXTTCKI 0 included, which is exactly when `init_ttck` is absent.
 *
 * `init_ivl` is the same offset from timestamps alone, the interval
 * method, over the POLL-to-FINAL interval of the exchange:
 * (t_rf - t_rp) / (t_sf - t_sp) - 1, the responder's interval over the
 * initiator's, so positive when the responder's clock runs fast, as the
 * other two. dw1000_probe_interval_offset() computes it; it is present
 * when the four instants are. The initiator's receiver is on from the
 * end of the POLL until the RESPONSE arrives and off from then until the
 * FINAL leaves, and its clock runs at a different rate in each state,
 * so the interval mixes both.
 *
 * The sixteen receive diagnostics are raw register values, printed as
 * the integers the chip reported, in the User Manual's units; the
 * driver's dw1000_rx_get_diagnostics() reads them and
 * <dw1000/dw1000.h>'s dw1000_rxdiag_t names each field's register and
 * section. `resp_` are the responder's, read on the POLL, `init_` the
 * initiator's, read on the RESPONSE, both in the capture the frame's
 * timestamp is taken in:
 *
 *  - `X_rxpacc`        RX_FINFO.RXPACC (UM 7.2.18), without the SFD
 *                      adjustment the power estimate applies
 *  - `X_rxpacc_nosat`  DRX_RXPACC_NOSAT
 *  - `X_fp_index`      RX_TIME.FP_INDEX (UM 7.2.23)
 *  - `X_fp_ampl1`      RX_TIME.FP_AMPL1 (UM 7.2.23)
 *  - `X_fp_ampl2`, `X_fp_ampl3`, `X_std_noise`, `X_cir_pwr`
 *                      RX_FQUAL (UM 7.2.20)
 *
 * They are what `X_rx` and `X_fp` are computed from (all but
 * `X_fp_index` and `X_std_noise`), kept beside them so that a reader can
 * redo the estimate, or another one. Neither side's is the reference
 * instrument's; all sixteen are appended.
 *
 * After them, `resp_max_noise` and `init_max_noise`: LDE_THRESH (UM
 * 7.2.47.1), raw, on the same two frames, from
 * dw1000_rx_get_lde_threshold(), the driver's `max_noise`. Like
 * `X_rxpacc_nosat`, it is outside the double buffered swinging set: the
 * driver's sample for the frame, 0 when it reports it lost.
 *
 * @p xseq is the exchange number the frames carried: the initiator's
 * attempt count, warm-up attempts included, 32 bits, where @p seq counts
 * the recorded attempts alone. It joins this record to a line the
 * responder emits for the same exchange. Always present, like @p seq;
 * appended after the diagnostics.
 *
 * @p reply and @p reply_us are how the responder timed its RESPONSE
 * (dw1000_probe_reply_t), as REPORT brought them, both under
 * DW1000_PROBE_F_REPLY; printed `reply=` and `reply_us=` after `xseq`,
 * `reply_us=-` for `immediate`, which has no value.
 *
 * Two places where the wire is narrower than the field, both of them the
 * reference instrument's doing and neither worth copying:
 *
 *  - @p seq is a single byte on the reference's wire and wraps at 256;
 *    it is widened here to 32 bits so a run longer than that still
 *    counts up, and this instrument's header carries 32 (@p xseq);
 *  - the far end's temperature travels masked to 16 bits unsigned and
 *    is read back unsigned, so the reference prints a sub-zero far-end
 *    temperature as 65xxx. It is signed here, and the probe
 *    sign-extends on receipt.
 */
struct dw1000_probe_record {
    uint32_t       seq;         /**< exchange number within the run      */
    dw1000_probe_status_t status;      /**< how it ended                        */
    uint64_t       present;     /**< DW1000_PROBE_F_* for the fields below      */

    uint64_t t_sp;              /**< initiator sent POLL       (local)     */
    uint64_t t_rp;              /**< responder received POLL   (in REPORT) */
    uint64_t t_sr;              /**< responder sent RESPONSE   (in REPORT) */
    uint64_t t_rr;              /**< initiator recvd RESPONSE  (local)     */
    uint64_t t_sf;              /**< initiator sent FINAL      (local)     */
    uint64_t t_rf;              /**< responder received FINAL  (in REPORT) */

    dw1000_probe_exchange_t exchange; /**< single- or double-sided        */

    int32_t  ss_dmm;            /**< single-sided, tenths of a mm        */
    int32_t  sym_dmm;           /**< symmetric / classic, tenths of a mm */
    int32_t  asym_dmm;          /**< asymmetric / Neirynck, tenths of mm */

    int16_t  resp_temp;
    uint16_t resp_vbat;
    int16_t  init_temp;
    uint16_t init_vbat;
    uint16_t resp_rx;
    uint16_t resp_fp;
    uint16_t init_rx;
    uint16_t init_fp;
    int32_t  init_ttck_ppb;     /**< responder's clock offset, timing
                                     tracking, parts per billion          */
    int32_t  init_carint_ppb;   /**< ... and carrier integrator, likewise */
    int32_t  init_ivl_ppb;      /**< ... and POLL-to-FINAL interval       */
    int32_t  init_rxtofs;       /**< RXTOFS on the RESPONSE, raw, signed  */
    uint32_t init_rxttcki;      /**< RXTTCKI on the RESPONSE, raw         */

    /* The receive diagnostics, raw: the responder's on the POLL, the
     * initiator's on the RESPONSE. */
    uint16_t resp_rxpacc;
    uint16_t resp_rxpacc_nosat;
    uint16_t resp_fp_index;
    uint16_t resp_fp_ampl1;
    uint16_t resp_fp_ampl2;
    uint16_t resp_fp_ampl3;
    uint16_t resp_std_noise;
    uint16_t resp_cir_pwr;
    uint16_t init_rxpacc;
    uint16_t init_rxpacc_nosat;
    uint16_t init_fp_index;
    uint16_t init_fp_ampl1;
    uint16_t init_fp_ampl2;
    uint16_t init_fp_ampl3;
    uint16_t init_std_noise;
    uint16_t init_cir_pwr;
    uint16_t resp_max_noise;    /**< LDE_THRESH on the POLL, raw        */
    uint16_t init_max_noise;    /**< LDE_THRESH on the RESPONSE, raw    */
    uint8_t  resp_die_pmsc;     /**< PMSC_STATE at the responder's die
                                     read (SYS_STATE bits 16..20)      */
    uint8_t  init_die_pmsc;     /**< ... and at the initiator's         */

    uint32_t xseq;              /**< exchange number on the wire         */

    dw1000_probe_reply_t reply; /**< the responder's RESPONSE timing     */
    uint32_t reply_us;          /**< ... its reply time, us; 0 for
                                     immediate                           */
};

/**
 * @brief Compute every estimate the record's instants allow.
 *
 * Fills `ss_dmm`, and for a four-frame exchange `sym_dmm` and
 * `asym_dmm` too, setting the matching presence bits. A distance whose
 * tenths of a millimetre do not fit int32_t, which a peer's REPORT can
 * make, is left absent, its bit clear, the others judged on their own.
 * The three are kept side by side rather than one being chosen, because
 * they disagree in a way that is itself the measurement:
 *
 *   round1 = t_rr - t_sp   reply1 = t_sr - t_rp
 *   round2 = t_rf - t_sr   reply2 = t_sf - t_rr
 *
 *   single-sided  (round1 - reply1) / 2
 *   symmetric     ((round1 - reply1) + (round2 - reply2)) / 4
 *   Neirynck      (round1*round2 - reply1*reply2) / (sum of all four)
 *
 * round1 and reply2 are measured on the initiator's clock, reply1 and
 * round2 on the responder's, so a crystal offset between the two nodes
 * biases them differently. On a true 1032.0 mm link with the responder
 * 20 ppm fast (an ordinary part-to-part offset), single-sided reports
 * -140.8 mm, symmetric 1172.9 mm, and Neirynck 1032.2 mm. That is why
 * the distances are signed, and why an instrument reports all three
 * rather than picking one.
 *
 * Every interval is a wrapping 40-bit subtraction taken signed: the
 * counter wraps, and the symmetric formula subtracts intervals that can
 * legitimately come out the other way round.
 *
 * @return false only when not even the single-sided estimate could be
 *         computed, which means one of its four instants (t_sp, t_rp,
 *         t_sr, t_rr) was missing. A four-interval sum of zero is NOT
 *         that case, nor is a pair of intervals whose Neirynck product
 *         (round1*round2 or reply1*reply2) passes half of INT64_MAX,
 *         which a peer's REPORT can carry: either costs `sym` and
 *         `asym` alone (their bits stay clear), while the single-sided
 *         estimate still stands, so the answer is still true. Nor is a
 *         distance past int32_t, the single-sided one included: its
 *         bit stays clear and the answer is true. Any of these, with
 *         every instant there, makes the record
 *         DW1000_PROBE_STATUS_BAD_DISTANCE
 *         (dw1000_probe_report_status()).
 */
bool dw1000_probe_distances(struct dw1000_probe_record *record);

/**
 * @brief Compute `init_ivl`, the responder's clock offset by the
 *        interval method, from the POLL and the FINAL.
 *
 *   init_ivl = (t_rf - t_rp) / (t_sf - t_sp) - 1
 *
 * The numerator interval is counted on the responder's clock, the
 * denominator on the initiator's, both between the same two frames: a
 * responder counting more ticks runs fast, and the value is positive,
 * as `init_ttck` and `init_carint` are. Parts per billion, rounded.
 *
 * Sets DW1000_PROBE_F_INIT_IVL when the four instants are present, both
 * intervals (wrapping 40-bit subtractions taken signed) are positive and
 * the result fits int32_t; clears it otherwise.
 */
void dw1000_probe_interval_offset(struct dw1000_probe_record *record);

/**
 * @brief The run's POLL-to-POLL intervals, summed on both clocks, for
 *        the cross-exchange offset on the STATS line.
 *
 * Zero-initialised before the first record; fed one pair of
 * consecutive records at a time by dw1000_probe_poll_ivl_add().
 */
struct dw1000_probe_poll_ivl {
    int64_t  init_ticks;  /**< initiator's POLL TX intervals, summed      */
    int64_t  resp_ticks;  /**< responder's POLL RX intervals, summed      */
    uint32_t pairs;       /**< pairs of consecutive POLLs taken           */
};

/**
 * @brief The longest host time between two POLLs that may form a pair.
 *
 * Half the 40-bit counter's period (2^39 ticks, 8.6 s) is the longest
 * interval a wrapping subtraction recovers; past it the interval
 * aliases. The caller measures the host time, which does not wrap, and
 * refuses a pair at or beyond this bound, with margin for the jitter
 * between a host reading and the transmit instant.
 */
#define DW1000_PROBE_POLL_IVL_MAX_US 8000000u

/**
 * @brief Add the POLL-to-POLL interval of two consecutive records.
 *
 * Taken only when @p next's `xseq` is @p prev's plus one, both records
 * hold t_sp and t_rp, both intervals are positive, and neither sum nor
 * the pair count would overflow; otherwise @p acc is left as it was.
 * The caller adds the host-time bound, DW1000_PROBE_POLL_IVL_MAX_US.
 *
 * @return whether the pair was taken
 */
bool dw1000_probe_poll_ivl_add(struct dw1000_probe_poll_ivl *acc,
                               const struct dw1000_probe_record *prev,
                               const struct dw1000_probe_record *next);

/**
 * @brief The cross-exchange offset: the responder's summed interval over
 *        the initiator's, less one, in parts per billion, positive when
 *        the responder's clock runs fast.
 *
 * @param[out] ppb  set only when true is returned
 * @return false when no pair was taken, or the value does not fit int32_t
 */
bool dw1000_probe_poll_ivl_ppb(const struct dw1000_probe_poll_ivl *acc,
                               int32_t *ppb);

/**
 * @brief The status of an exchange whose REPORT arrived: the last links
 *        of the chain, in their order of precedence.
 *
 * DW1000_PROBE_STATUS_NO_T_RF for a double-sided record without t_rf,
 * whatever ss is; else DW1000_PROBE_STATUS_BAD_DISTANCE when a distance
 * the exchange yields is absent (single-sided: ss; double-sided: ss,
 * sym and asym); else DW1000_PROBE_STATUS_OK. Pure: the exchange calls
 * it, and the rule is proved here, with no radio.
 *
 * @param record its `exchange` and `present` are read, once
 *               dw1000_probe_distances() has returned true for it, so
 *               every instant but t_rf is there
 */
dw1000_probe_status_t
dw1000_probe_report_status(const struct dw1000_probe_record *record);

/**
 * @brief The reference instrument's power packing, for one value.
 *
 * dBm to negated hundredths, saturating. The one piece of the record's
 * arithmetic that is not a plain copy, and the place the -INFINITY case
 * is decided, so it is here where the format is proved rather than in an
 * exchange nobody can run without a radio.
 *
 * @param[in]  dbm  an estimate from dw1000_rx_get_power_estimate()
 * @param[out] out  set only when true is returned
 * @return     false if @p dbm is not finite, in which case the field is
 *             absent and its DW1000_PROBE_F_* bit must be left clear
 */
bool dw1000_probe_pack_power(double dbm, uint16_t *out);

/**
 * @brief Where a record came from.
 *
 * The reference instrument's line carries none of this: one process on
 * one host measured one pair, and the harness knew which. An instrument
 * that runs on every node cannot assume that. The slots are here because
 * the record is here; the values mean nothing to this library.
 *
 * The role is carried as the enum, not as a string, so that it can only
 * ever be spelled by dw1000_probe_role_name(); an application filling in a
 * string by hand is precisely how `resp` and `twr end=resp` come to coexist.
 *
 * A NULL or empty @p node or @p run is printed `-`, like any other absent
 * value. Both should be short: see DW1000_PROBE_RECORD_MAX.
 *
 * Every line ends with the origin, in one order: `node=` `role=`, `end=`
 * for the two ends of the exchange, `run=`. The roles take @p run from
 * the run the application set (dw1000_probe_run_set() in
 * <dw1000/probe/run.h>).
 */
struct dw1000_probe_origin {
    const char  *node;          /**< which node emitted this             */
    dw1000_probe_role_t role;          /**< spelled by dw1000_probe_role_name()        */
    const char  *run;           /**< which run it belongs to             */
};

/**
 * @brief Which build ran, on which host, scheduled how: what only the
 *        application knows of a run, printed on its `SETUP` line.
 *
 * One word each, no whitespace; NULL or empty prints `-`, which is what
 * a field the platform does not have prints (a board has no governor, a
 * Linux host no firmware commit).
 */
struct dw1000_probe_identity {
    const char  *app;           /**< the application, `probe-unix`        */
    const char  *bitters;       /**< the bitters library the application
                                     runs on, its version (a Pi); a board
                                     has none, its `firmware` stands for
                                     what it runs on                       */
    const char  *firmware;      /**< the firmware's commit (a board)      */
    const char  *host;          /**< the host's kernel, `Linux-6.6.31`    */
    const char  *sched;         /**< policy/priority, `fifo/49`, `other`  */
    const char  *governor;      /**< the CPU frequency governor (a Pi)    */
};

/*===========================================================================*/
/* The lines                                                                 */
/*===========================================================================*/

/**
 * @brief Write the `TWR seq=...` line for one record.
 *
 * Formatting lives here, not in an application, for two reasons: the line
 * must be byte-identical on every platform or the single parser stops
 * being single, and it must be provable with no chip.
 *
 * Writes at most @p len bytes including the NUL, and never a newline nor
 * a trailer: those are dw1000_emit()'s.
 *
 * @return the length the line would have had, excluding the NUL, the way
 *         snprintf() reports it: a value >= @p len means it was truncated.
 */
size_t dw1000_probe_record_format(char *buf, size_t len,
                           const struct dw1000_probe_record *record,
                           const struct dw1000_probe_origin *origin);

/**
 * @brief Enough for any line these formatters produce, PROVIDED the
 *        origin's `node` and `run` are each at most 64 bytes.
 *
 * Every numeric field at its widest plus slack: the widest line is a
 * TWR one, 1085 bytes with its NUL left out, under the role, status and
 * reply names at their longest. The origin strings are
 * the application's and cannot be bounded from here, which is why the
 * bound is stated rather than assumed: a longer one truncates, and
 * truncation is visible in the return value.
 */
#define DW1000_PROBE_RECORD_MAX 1099

/**
 * @brief The most a line's trailer takes, its NUL included: `*`, the line
 *        number (at most 10 digits), `:` and 8 hex digits.
 *
 * Every line on the console ends in its trailer, `*N:CRC`, which
 * dw1000_emit() adds as it writes the line (dw1000_probe_trailer_format()):
 * N counts the run's lines from 1 at its SETUP line, CRC is the CRC-32 of
 * every octet before the `*`. A line is formatted and held without it, so
 * DW1000_PROBE_RECORD_MAX bounds a held line; one on the console is up to
 * DW1000_PROBE_TRAILER_MAX - 1 octets longer. No line holds a `*` but the
 * trailer's: a reader splits on the last one.
 */
#define DW1000_PROBE_TRAILER_MAX 21

/**
 * @brief The CRC-32 of IEEE 802.3, as zlib's crc32() computes it
 *        (reflected, polynomial 0xEDB88320, initial and final XOR
 *        0xFFFFFFFF), over @p len octets at @p data: "123456789" gives
 *        0xCBF43926. Bitwise, with no table.
 */
uint32_t dw1000_probe_crc32(const void *data, size_t len);

/**
 * @brief Write @p line's trailer, `*N:CRC` with N = @p ln in decimal and
 *        CRC the CRC-32 of @p line in eight lower-case hex digits.
 *
 * @return the length written, excluding the NUL, as snprintf() reports it
 */
size_t dw1000_probe_trailer_format(char *buf, size_t len, uint32_t ln,
                                   const char *line);

/*===========================================================================*/
/* The responder's per-exchange line                                         */
/*===========================================================================*/

/**
 * @brief What the responder heard of an exchange: the POLL alone, or the
 *        FINAL too. Single-sided there is no FINAL, so POLL always.
 */
typedef enum {
    DW1000_PROBE_TWRR_HEARD_POLL = 0,  /**< printed `p`                       */
    DW1000_PROBE_TWRR_HEARD_FINAL,     /**< the POLL and the FINAL: `pf`      */
    DW1000_PROBE_TWRR_HEARD__COUNT
} dw1000_probe_twrr_heard_t;

/** @brief What the responder sent of an exchange. */
typedef enum {
    DW1000_PROBE_TWRR_SENT_NONE = 0,   /**< nothing left: `none`              */
    DW1000_PROBE_TWRR_SENT_RESPONSE,   /**< the RESPONSE alone: `r`           */
    DW1000_PROBE_TWRR_SENT_REPORT,     /**< the RESPONSE and the REPORT: `rt` */
    DW1000_PROBE_TWRR_SENT__COUNT
} dw1000_probe_twrr_sent_t;

/** @brief `p` or `pf`, as printed in `heard=`. Never NULL; out of range
 *         gives "invalid". */
const char *dw1000_probe_twrr_heard_name(dw1000_probe_twrr_heard_t heard);

/** @brief `none`, `r` or `rt`, as printed in `sent=`. Never NULL; out of
 *         range gives "invalid". */
const char *dw1000_probe_twrr_sent_name(dw1000_probe_twrr_sent_t sent);

/**
 * @brief Which of a TWRR line's FINAL values were heard: one bit per
 *        field, a clear bit printing `-`. All nine are absent together
 *        when no FINAL came, and each has its own bit all the same, so
 *        that a field is absent in the one way every other field is.
 */
#define DW1000_PROBE_TWRR_F_RXPACC        UINT32_C(0x01)
#define DW1000_PROBE_TWRR_F_RXPACC_NOSAT  UINT32_C(0x02)
#define DW1000_PROBE_TWRR_F_FP_INDEX      UINT32_C(0x04)
#define DW1000_PROBE_TWRR_F_FP_AMPL1      UINT32_C(0x08)
#define DW1000_PROBE_TWRR_F_FP_AMPL2      UINT32_C(0x10)
#define DW1000_PROBE_TWRR_F_FP_AMPL3      UINT32_C(0x20)
#define DW1000_PROBE_TWRR_F_STD_NOISE     UINT32_C(0x40)
#define DW1000_PROBE_TWRR_F_CIR_PWR       UINT32_C(0x80)
#define DW1000_PROBE_TWRR_F_MAX_NOISE     UINT32_C(0x100)
/** @brief All nine. */
#define DW1000_PROBE_TWRR_F_ALL           UINT32_C(0x1ff)

/**
 * @brief One exchange as the responder saw it: a POLL it heard.
 *
 * The responder emits one line per POLL, so that a reader holding both
 * ends' logs can tell which way a loss went (see
 * #DW1000_PROBE_STATUS_NO_RESPONSE): the initiator's record joined to
 * this line by @p xseq, the exchange number the frames carried. The
 * `final_` values are dw1000_rx_get_diagnostics() of the FINAL, raw, in
 * the units of the `resp_` and `init_` ones of the TWR line, and its
 * LDE_THRESH (`final_max_noise`), as `resp_max_noise` is the POLL's.
 */
struct dw1000_probe_twrr {
    uint32_t xseq;              /**< exchange number on the wire         */
    dw1000_probe_twrr_heard_t heard;
    dw1000_probe_twrr_sent_t  sent;
    uint32_t present;           /**< DW1000_PROBE_TWRR_F_* for the values */

    uint16_t final_rxpacc;
    uint16_t final_rxpacc_nosat;
    uint16_t final_fp_index;
    uint16_t final_fp_ampl1;
    uint16_t final_fp_ampl2;
    uint16_t final_fp_ampl3;
    uint16_t final_std_noise;
    uint16_t final_cir_pwr;
    uint16_t final_max_noise;   /**< LDE_THRESH, raw                     */

    dw1000_probe_reply_t reply; /**< how this responder timed RESPONSE */
    uint32_t reply_us;          /**< ... its reply time, us; 0 for
                                     immediate                          */
};

/**
 * @brief Write the `TWRR xseq=...` line for one exchange the responder
 *        heard.
 *
 * Keys, in order: `xseq=` `heard=` `sent=` the nine `final_` values,
 * `reply=` `reply_us=` (`-` for `immediate`), then `node=` `role=`
 * `run=`. Same contract as
 * dw1000_probe_record_format(), and the same reason for it living here.
 */
size_t dw1000_probe_twrr_format(char *buf, size_t len,
                                const struct dw1000_probe_twrr *twrr,
                                const struct dw1000_probe_origin *origin);

/**
 * @brief Enough for any TWRR line, PROVIDED the origin's `node` and
 *        `run` are each at most 64 bytes: every value at 65535, `xseq`
 *        at 4294967295, `reply_us` too, the longest role name, and
 *        slack: 421 bytes with its NUL left out.
 */
#define DW1000_PROBE_TWRR_MAX 440

/*===========================================================================*/
/* The channel impulse response of a frame                                   */
/*===========================================================================*/

/** @brief Which frame of the exchange a CIR line is of. */
typedef enum {
    DW1000_PROBE_CIR_FRAME_POLL = 0,   /**< printed `poll`                    */
    DW1000_PROBE_CIR_FRAME_RESPONSE,   /**< `response`                        */
    DW1000_PROBE_CIR_FRAME_FINAL,      /**< `final`                           */
    DW1000_PROBE_CIR_FRAME_REPORT,     /**< `report`                          */
    DW1000_PROBE_CIR_FRAME__COUNT
} dw1000_probe_cir_frame_t;

/** @brief `poll`, `response`, `final` or `report`, as printed in
 *         `frame=`. Never NULL; out of range gives "invalid". */
const char *dw1000_probe_cir_frame_name(dw1000_probe_cir_frame_t frame);

/**
 * @brief The accumulator's length, in octets: the whole of it, as the
 *        driver reads it (`DW1000_LEN_ACC_MEM`, which this header cannot
 *        name: it is free of <dw1000/dw1000.h>; the exchange checks the
 *        two agree).
 */
#define DW1000_PROBE_CIR_LEN 4064

/**
 * @brief One frame's channel impulse response, as a node logs it.
 *
 * Collected for analysis, never sent over the air: each node logs the
 * frames of an exchange it received, and the logs of the two ends are
 * joined by @p xseq. @p fp_index and @p rxpacc are the frame's
 * `RX_TIME.FP_INDEX` and `RX_FINFO.RXPACC`, raw, which a reader needs
 * to find the first path in the taps.
 *
 * A CIR that could not be read, the node having held as many as it
 * keeps for one exchange, is still a line: @p data NULL, printed
 * `len=0 data=-`. When even its frame could not be kept, @p known is
 * false and every value but the length prints `-`.
 */
struct dw1000_probe_cir {
    bool                     known;    /**< false: xseq, frame and the two
                                            values print `-`            */
    uint32_t                 xseq;     /**< exchange number on the wire */
    dw1000_probe_cir_frame_t frame;
    uint16_t                 fp_index; /**< RX_TIME.FP_INDEX, raw       */
    uint16_t                 rxpacc;   /**< RX_FINFO.RXPACC, raw        */
    const uint8_t           *data;     /**< the accumulator, or NULL    */
    size_t                   len;      /**< octets at @p data           */
};

/**
 * @brief The length of @p n octets in base64 with its padding (RFC 4648,
 *        section 4): 5420 for the whole accumulator.
 */
#define DW1000_PROBE_BASE64_LEN(n) (4 * (((n) + 2) / 3))

/**
 * @brief Write the `CIR xseq=...` line for one frame.
 *
 * Keys, in order: `xseq=` `frame=` `fp_index=` `rxpacc=` `len=` (the
 * octets the CIR holds) `data=` (those octets in base64, RFC 4648
 * section 4, with its padding), then `node=` `role=` `run=`. About 5.4 KB
 * for the whole accumulator, which is not meant to be read by eye. Same
 * contract as dw1000_probe_record_format().
 */
size_t dw1000_probe_cir_format(char *buf, size_t len,
                               const struct dw1000_probe_cir *cir,
                               const struct dw1000_probe_origin *origin);

/**
 * @brief Enough for a CIR line of the whole accumulator, PROVIDED the
 *        origin's `node` and `run` are each at most 64 bytes: the base64
 *        of DW1000_PROBE_CIR_LEN octets, every value at its widest, the
 *        longest role name, and slack.
 */
#define DW1000_PROBE_CIR_MAX                                            \
    (DW1000_PROBE_BASE64_LEN(DW1000_PROBE_CIR_LEN) + 288)

/**
 * @brief What a whole run amounted to.
 *
 * Transmit power lives here rather than on the record line, as the
 * reference instrument has it, because it does not change within a run.
 * One STATS line per run: a harness reading these takes the first one it
 * sees, so a sweep emits one run per setting rather than several lines
 * from one process.
 *
 * Printed keys, fixed because a parser reads them: `tx_power_db=`
 * `tx_power_req_db=` `driver=` `ok=` `of=`, then the reception account
 * below, then the origin. Both ends emit one. From the initiator, `of=` is the counted
 * attempts and `ok=` those of them whose record has status `ok`; from
 * the responder, which records no status, `of=` is the POLLs it
 * answered (warm-up included) and `ok=` the REPORTs that left.
 *
 * THE RECEPTION ACCOUNT answers a question `ok=0 of=40` cannot:
 * whether the receiver heard nothing at all, or heard frames and threw
 * every one of them away. Those are different defects with different
 * fixes, and telling them apart used to need a second run with a second
 * instrument.
 *
 * `rx_frames=` is every frame the chip delivered to the probe's rx_ok
 * callback during the run. The eight `drop_` counts and the frames that
 * matched partition it exactly, so `rx_frames` minus their sum is the
 * number of frames that were the one being waited for. Two of the eight are
 * about this instrument rather than the link, and are the more
 * interesting for that:
 *
 *  - `drop_unwatched=` arrived and was never examined by any wait,
 *    counted when the role ends: the frames taken after its last wait.
 *    A frame that lands in a gap between two waits is not one of them:
 *    the ring holds it, the next wait examines it, and it is counted
 *    there, once, as a drop or a match;
 *  - `drop_overrun=` arrived and was overwritten before being examined,
 *    the consumer having fallen more than RX_RING frames behind. This
 *    is now the only way a received frame is lost.
 *
 * The other six are the frame-matching predicate's own reasons, in the
 * order it applies them: `drop_foreign=` carried no `dwp` mark and
 * belongs to somebody else; `drop_short=` was too short to hold the
 * header (checked second) or, last of all, the payload the awaited type
 * needs; `drop_type=` was one of ours of the wrong kind; `drop_dst=` was
 * addressed elsewhere; `drop_src=` came from a node other than the one
 * the wait expects; `drop_seq=` belonged to a different exchange.
 *
 * `rx_rejected=` is outside the account: the receptions the chip itself
 * rejected (DW1000_MSK_SYS_STATUS_ALL_RX_ERR: a PHR error, a CRC error,
 * a Reed-Solomon sync loss, an SFD timeout, a leading-edge error, a
 * frame filtered out; and a frame whose timestamp was cut), which
 * rx_ok never sees and `rx_frames` does not count. A preamble timeout
 * is not one: nothing began to arrive. A receiver overrun is not one of them (see
 * dw1000_probe_cb_rx_error()). `rx_frames=0 rx_rejected=0` says nothing
 * reached the antenna; `rx_frames=0` with rejections says frames came
 * and none could be read.
 *
 * The seven `rej_` keys split `rx_rejected` by the first reason the
 * chip gave (dw1000_probe_reject_reason()), so they sum to it.
 *
 * `init_poll_ivl_ppm=` is the responder's clock offset across the run,
 * by the interval method over consecutive POLLs: the responder's summed
 * POLL-to-POLL RX intervals over the initiator's TX intervals of the
 * same POLLs, less one, positive when the responder's clock runs fast
 * (struct dw1000_probe_poll_ivl). `init_poll_pairs=` is the number of
 * pairs summed. Only the initiator holds both ends' stamps: from the
 * responder, and from an initiator with no pair, the value is `-` and
 * the count 0.
 */

/** Why the chip rejected a reception, in the order a frame meets the
 *  checks; the order of the `rej_` keys on the STATS line. */
typedef enum {
    DW1000_PROBE_REJECT_SFDTO,     /**< `rej_sfdto`: no SFD after the
                                        preamble (RXSFDTO)              */
    DW1000_PROBE_REJECT_PHE,       /**< `rej_phe`: the PHY header's
                                        SECDED check failed (RXPHE)     */
    DW1000_PROBE_REJECT_RFSL,      /**< `rej_rfsl`: the Reed-Solomon
                                        decoder lost sync (RXRFSL)      */
    DW1000_PROBE_REJECT_FCE,       /**< `rej_fce`: the payload's CRC
                                        failed (RXFCE)                  */
    DW1000_PROBE_REJECT_LDE,       /**< `rej_lde`: the leading-edge
                                        detection failed (LDEERR)       */
    DW1000_PROBE_REJECT_FILTERED,  /**< `rej_filtered`: refused by
                                        frame filtering (AFFREJ)        */
    DW1000_PROBE_REJECT_CUT,       /**< `rej_cut`: none of these, the
                                        frame whose timestamp was cut
                                        (RXFCG with LDEDONE clear)      */
    DW1000_PROBE_REJECT__COUNT
} dw1000_probe_reject_t;

/**
 * @brief The STATS key suffix of @p reason ("sfdto", "phe", ...), or
 *        "invalid".
 */
const char *dw1000_probe_reject_name(dw1000_probe_reject_t reason);

struct dw1000_probe_stats {
    int16_t     tx_power_db_x10;     /**< APPLIED power, read back from the
                                          chip, tenths of a dB: the grid is
                                          half-dB steps, so 75 is 7.5 dB;
                                          -1 for the output turned off,
                                          printed "off"                     */
    int16_t     tx_power_req_db_x10; /**< REQUESTED power, tenths of a dB;
                                          -1 for the automatic setting.
                                          Kept beside the applied value
                                          because a request-only line
                                          records an intention, and a
                                          result-only line cannot show a
                                          request that was not honoured,
                                          a clamp at the top of the range,
                                          or AUTO resolving to 7.5 dB       */
    const char *driver_version;      /**< which driver produced these
                                          numbers; the instrument and its
                                          driver must be one commit         */
    uint32_t    attempted;           /**< printed `of=`; per role, see
                                          above                             */
    uint32_t    ok;                  /**< printed `ok=`; per role, see
                                          above                             */

    /* The reception account. See the note above for what partitions
       what; all nine saturate at UINT32_MAX rather than wrap, because a
       count that has gone round is worse than useless. */
    uint32_t    rx_frames;           /**< frames delivered during the run   */
    uint32_t    drop_unwatched;      /**< examined by no wait              */
    uint32_t    drop_overrun;        /**< overwritten before it was read    */
    uint32_t    drop_foreign;        /**< no `dwp` mark                     */
    uint32_t    drop_short;          /**< too short for the awaited type    */
    uint32_t    drop_type;           /**< ours, wrong kind                  */
    uint32_t    drop_dst;            /**< addressed elsewhere               */
    uint32_t    drop_src;            /**< ours, from another node           */
    uint32_t    drop_seq;            /**< a different exchange              */

    /* Outside the account: no frame the chip rejects is delivered. */
    uint32_t    rx_rejected;         /**< receptions the chip rejected      */
    uint32_t    rx_rejected_by[DW1000_PROBE_REJECT__COUNT];
                                     /**< the same, by first reason         */

    /* The cross-exchange clock offset, the initiator's alone. */
    bool        init_poll_ivl_known; /**< false prints `-`                 */
    int32_t     init_poll_ivl_ppb;   /**< parts per billion                 */
    uint32_t    init_poll_pairs;     /**< pairs of consecutive POLLs        */
};

/**
 * @brief Write the `STATS role=...` line. Same contract as above.
 */
size_t dw1000_probe_stats_format(char *buf, size_t len,
                          const struct dw1000_probe_stats *stats,
                          const struct dw1000_probe_origin *origin);

/**
 * @brief Write the `READY node=...` line a responder prints before
 *        listening: the origin and nothing else.
 *
 * A marker in the capture, not a signal anything can wait for, and the
 * difference has cost a bench campaign already. A harness that buffers
 * its console (a Ruby one does, whenever stdout is not a terminal) holds
 * the whole log until the session ends, so a reader polling for this
 * line cannot ever see it in time: the line was printed, it was simply
 * not written yet. What a harness does instead is give the initiator a
 * fixed head start and say so, and what the responder does instead is
 * bound its own wait for the first POLL, so that a start-up that went
 * wrong shows up as no-poll records rather than as silence.
 *
 * It stays worth printing. It is how a capture says which run its lines
 * belong to, and it is how the responder reports that bring-up got as
 * far as listening.
 */
size_t dw1000_probe_ready_format(char *buf, size_t len,
                          const struct dw1000_probe_origin *origin);

/**
 * @brief Write twr resp's `READY ...` line: the READY line above with
 *        `reply=` and `reply_us=` before the origin, how this responder
 *        times its RESPONSE (`reply_us=-` for `immediate`). Same contract.
 */
size_t dw1000_probe_ready_reply_format(char *buf, size_t len,
                          const struct dw1000_probe_origin *origin,
                          dw1000_probe_reply_t reply, uint32_t reply_us);

/**
 * @brief Write the `TEMP elapsed_s= temp_cdeg= vbat_mv=` line, then the
 *        origin.
 *
 * The output of the temperature role: the die baseline, and the settle
 * phase's raw material. @p elapsed_ds is tenths of a second, printed
 * with one decimal; @p temp hundredths of a degree Celsius; @p vbat
 * millivolts.
 */
size_t dw1000_probe_temp_format(char *buf, size_t len,
                         uint32_t elapsed_ds, int16_t temp, uint16_t vbat,
                         const struct dw1000_probe_origin *origin);

/**
 * @brief Where an rx run stands when one of its TEMP lines is taken.
 */
struct dw1000_probe_rx_progress {
    uint32_t frames;     /**< frames received since the run began     */
    uint32_t rejected;   /**< frames the chip rejected since then     */
    uint32_t overruns;   /**< receive overruns since then             */
    const char *state;   /**< the driver's dw->state, by name         */
    uint32_t sys_state;  /**< SYS_STATE's low 32 bits, read at the line */
    uint32_t sys_status; /**< SYS_STATUS's low 32 bits, read at the line */
};

/**
 * @brief Write the rx role's `TEMP` line: the three values of the line
 *        above, then the run's progress, before the origin.
 *
 * `TEMP elapsed_s= temp_cdeg= vbat_mv= rx_frames=N rx_rejected=N
 * rx_overruns=N state=S sys_state=0xXXXXXXXX sys_status=0xXXXXXXXX
 * node= role= run=`, S the
 * driver's state as the caller names it (`-` for NULL or empty). The
 * counts are cumulative from the run's start, so a receiver that stops
 * shows them flat across lines; `state=` and `sys_state=` then tell
 * whether the driver still believes it is receiving and whether the
 * chip is, and `sys_status=` what the chip's event flags and buffer
 * pointers hold while it is stopped.
 */
/**
 * @brief The nearest rank of the @p pct-th percentile of @p n sorted
 *        samples, from 1: ceil(pct n / 100), 0 with no sample. The
 *        median is pct 50: the lower middle of an even count.
 */
uint32_t dw1000_probe_rank(uint32_t n, unsigned pct);

/**
 * @brief The re-arm times of a spitime events run: from a frame's end
 *        to the event pass's receiver re-enable, as the driver stamped
 *        it (dw1000_config_t::rx_rearm_stamp), over the frames of a run.
 */
struct dw1000_probe_rearm {
    uint32_t n;          /**< frames stamped                            */
    uint32_t over;       /**< of them, past the histogram's top        */
    uint32_t other;      /**< stamps before the frame's end: not counted */
    uint32_t min_us;     /**< the least, in microseconds               */
    uint32_t median_us;  /**< the median, to the histogram's bin       */
    uint32_t p99_us;     /**< the 99th percentile, the same            */
    uint32_t max_us;     /**< the most                                 */
};

/**
 * @brief Write the `REARM` line of spitime events, once at the end of a
 *        run with stamped frames.
 *
 * `REARM n=N min_us= median_us= p99_us= max_us= over=N other=N node=
 * role= run=`. The time runs from the frame's end on the air (its RMARKER and
 * the air after it) to the system time the driver read one SPI access
 * after the re-enable, so it bounds the re-arm from above.
 */
size_t dw1000_probe_rearm_format(char *buf, size_t len,
                         const struct dw1000_probe_rearm *r,
                         const struct dw1000_probe_origin *origin);

size_t dw1000_probe_temp_rx_format(char *buf, size_t len,
                         uint32_t elapsed_ds, int16_t temp, uint16_t vbat,
                         const struct dw1000_probe_rx_progress *rx,
                         const struct dw1000_probe_origin *origin);

/**
 * @brief The delays after the receiver is taken down at which the
 *        temperature role's `--rxoff` reads the die, microseconds, the
 *        reference last: 0, 50 us, 200 us, 1 ms, 20 ms, then 200 ms.
 */
#define DW1000_PROBE_RXOFF_DELAYS_US \
    { 0u, 50u, 200u, 1000u, 20000u, 200000u }

/** @brief How many: the reference included. */
#define DW1000_PROBE_RXOFF_DELAYS 6

/**
 * @brief One die read of an `RXOFF` line.
 */
struct dw1000_probe_rxoff_read {
    bool     read;       /**< the driver gave a reading; the rest of
                              this read is `-` on the line otherwise */
    uint32_t after_us;   /**< from the receiver's start (the read with
                              it on) or from its stop (the others) to
                              the read, as the host clock had it     */
    uint8_t  pmsc;       /**< PMSC_STATE (SYS_STATE bits 16..20), read
                              just before                            */
    int16_t  temp;       /**< hundredths of a degree Celsius         */
    uint16_t vbat;       /**< millivolts                             */
};

/**
 * @brief One repetition of the temperature role's `--rxoff`: the read
 *        with the receiver on, and one after each delay with it off.
 */
struct dw1000_probe_rxoff {
    uint32_t rep;        /**< 1 for the first repetition             */
    struct dw1000_probe_rxoff_read on;
    struct dw1000_probe_rxoff_read off[DW1000_PROBE_RXOFF_DELAYS];
                         /**< by DW1000_PROBE_RXOFF_DELAYS_US' order,
                              the reference last                     */
};

/**
 * @brief Write the `RXOFF rep=N ...` line of one repetition.
 *
 * `RXOFF rep=N` then, for the read with the receiver on (`on`), for each
 * delay but the last (`off0`, `off50`, `off200`, `off1000`, `off20000`,
 * named by the delay in microseconds) and for the reference (`ref`),
 * four keys: `<name>_us=` the time the host clock measured before the
 * read, `<name>_pmsc=`, `<name>_temp_cdeg=`, `<name>_vbat_mv=`, all
 * four `-` for a read the driver refused; then the origin. Same contract
 * as dw1000_probe_record_format().
 */
size_t dw1000_probe_rxoff_format(char *buf, size_t len,
                         const struct dw1000_probe_rxoff *r,
                         const struct dw1000_probe_origin *origin);

/** @} */

#endif
