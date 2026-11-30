/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file    record.c
 * @brief   The lines, and the one piece of arithmetic behind them.
 *
 * @addtogroup PROBE
 * @{
 */

#include <inttypes.h>
#include <math.h>
#include <stdio.h>

#include <dw1000/probe/record.h>
#include <dw1000/probe/role.h>

#include "fmt.h"

/*===========================================================================*/
/* Status                                                                    */
/*===========================================================================*/

const char *
dw1000_probe_status_name(dw1000_probe_status_t status)
{
    switch (status) {
    case DW1000_PROBE_STATUS_OK:           return "ok";
    case DW1000_PROBE_STATUS_NO_POLL:      return "no-poll";
    case DW1000_PROBE_STATUS_NO_RESPONSE:  return "no-response";
    case DW1000_PROBE_STATUS_NO_FINAL:     return "no-final";
    case DW1000_PROBE_STATUS_NO_REPORT:    return "no-report";
    case DW1000_PROBE_STATUS_BAD_DISTANCE: return "bad-distance";
    case DW1000_PROBE_STATUS_NO_T_RF:      return "no-t-rf";
    case DW1000_PROBE_STATUS__COUNT:       break;
    }
    return "invalid";
}

/*===========================================================================*/
/* Which exchange                                                           */
/*===========================================================================*/

const char *
dw1000_probe_exchange_name(dw1000_probe_exchange_t exchange)
{
    switch (exchange) {
    case DW1000_PROBE_EXCHANGE_SS:      return "ss";
    case DW1000_PROBE_EXCHANGE_DS:      return "ds";
    case DW1000_PROBE_EXCHANGE__COUNT:  break;
    }
    return "invalid";
}

/*===========================================================================*/
/* Distances                                                                */
/*===========================================================================*/

/* Stated here rather than taken from <dw1000/dw1000.h>: this component is
 * deliberately free of that header, and that freedom is what lets the
 * format be proved with no chip.
 */
#define SPEED_OF_LIGHT   299792458.0             /* m/s, exact            */
#define TIME_CLOCK_HZ    (499200000.0 * 128.0)   /* device ticks/s        */

static const double tenths_per_tick =
    10.0 * 1000.0 * SPEED_OF_LIGHT / TIME_CLOCK_HZ;

/* Signed wrapping delta between two 40-bit device timestamps. The
 * counter wraps, and the symmetric/Neirynck formulas subtract intervals
 * that can legitimately come out the other way round, so an unsigned
 * subtraction here is exactly the bug this helper exists to prevent.
 */
static int64_t
delta40(uint64_t later, uint64_t earlier)
{
    uint64_t d  = (later - earlier) & 0xFFFFFFFFFFull; /* 40-bit mask */
    int64_t  sd = (int64_t)d;

    if (d > 0x7FFFFFFFFFull)
	sd -= (int64_t)0x10000000000ull; /* take the short way round */
    return sd;
}

/* num/den, an exact rational up to here, converted to tenths of a
 * millimetre only at the very end, into @p dmm when it fits int32_t.
 * False, @p dmm untouched, when it does not: the intervals come from a
 * peer's REPORT words, and a conversion past the bounds is undefined
 * and would print as a plausible distance.
 */
static bool
ticks_to_dmm(int64_t num, int64_t den, int32_t *dmm)
{
    const double v = round((double)num / (double)den * tenths_per_tick);

    if (!(v >= (double)INT32_MIN && v <= (double)INT32_MAX))
	return false;
    *dmm = (int32_t)v;
    return true;
}

/* Whether a*b, and its difference with another such product, stay
 * inside int64_t. Each interval is a 40-bit delta, so the magnitudes
 * are safe to take, but a product of two of them is not: the
 * responder's instants arrive in REPORT, and a peer can put any word
 * there. */
static bool
product_fits(int64_t a, int64_t b)
{
    const int64_t ma = a < 0 ? -a : a;
    const int64_t mb = b < 0 ? -b : b;

    return mb == 0 || ma <= (INT64_MAX / 2) / mb;
}

bool
dw1000_probe_distances(struct dw1000_probe_record *record)
{
    int64_t round1, reply1, round2, reply2;
    int64_t sum;

    if ((record->present & DW1000_PROBE_F_INSTANTS_SS)
	    != DW1000_PROBE_F_INSTANTS_SS)
	return false;

    /* Derived bits are this call's to set: a record recomputed from
     * other instants must not keep a bit its new values do not earn. */
    record->present &= ~(DW1000_PROBE_F_SS | DW1000_PROBE_F_SYM |
			 DW1000_PROBE_F_ASYM);

    round1 = delta40(record->t_rr, record->t_sp);
    reply1 = delta40(record->t_sr, record->t_rp);

    if (ticks_to_dmm(round1 - reply1, 2, &record->ss_dmm))
	record->present |= DW1000_PROBE_F_SS;

    if ((record->present & DW1000_PROBE_F_INSTANTS) == DW1000_PROBE_F_INSTANTS) {
	round2 = delta40(record->t_rf, record->t_sr);
	reply2 = delta40(record->t_sf, record->t_rr);

	sum = round1 + reply1 + round2 + reply2;
	if (sum != 0 &&
	    product_fits(round1, round2) && product_fits(reply1, reply2)) {
	    /* round1*round2 and reply1*reply2 each reach ~1.6e16 for a
	     * 2 ms reply: past a double's 53-bit mantissa but well
	     * inside int64_t, so both products and their difference are
	     * taken here, in int64_t, before any float is involved.
	     */
	    int64_t asym_num = round1 * round2 - reply1 * reply2;

	    if (ticks_to_dmm((round1 - reply1) + (round2 - reply2), 4,
			     &record->sym_dmm))
		record->present |= DW1000_PROBE_F_SYM;
	    if (ticks_to_dmm(asym_num, sum, &record->asym_dmm))
		record->present |= DW1000_PROBE_F_ASYM;
	}
    }

    return true;
}

/*===========================================================================*/
/* Power packing                                                            */
/*===========================================================================*/

bool
dw1000_probe_pack_power(double dbm, uint16_t *out)
{
    double scaled;

    if (!isfinite(dbm))
	return false;

    /* Clamped before the conversion: lround() of a value outside long's
     * range is unspecified, and a finite dBm can reach one. */
    scaled = -dbm * 100.0;
    if (scaled < 0.0)
	scaled = 0.0;
    else if (scaled > 65535.0)
	scaled = 65535.0;

    *out = (uint16_t)lround(scaled);
    return true;
}

/*===========================================================================*/
/* Field formatting                                                         */
/*===========================================================================*/

/* Each helper renders one optional or origin field into the caller's
 * scratch buffer and returns the pointer to use in the final snprintf():
 * either that buffer, or a string literal for the absent/default case.
 * None of them can overflow their own scratch buffer: every field this
 * record carries is a fixed-width integer, so 24 bytes is slack for the
 * widest of them (a signed 64-bit tick count) with room to spare.
 */
#define DW1000_PROBE_FIELD_BUFSZ 24

static const char *
fmt_absent(uint64_t present, uint64_t bit)
{
    return (present & bit) ? NULL : "-";
}

static const char *
fmt_u64(char *buf, size_t len, uint64_t present, uint64_t bit, uint64_t v)
{
    const char *absent = fmt_absent(present, bit);
    if (absent != NULL)
	return absent;
    snprintf(buf, len, "%" PRIu64, v);
    return buf;
}

static const char *
fmt_u16(char *buf, size_t len, uint64_t present, uint64_t bit, uint16_t v)
{
    const char *absent = fmt_absent(present, bit);
    if (absent != NULL)
	return absent;
    snprintf(buf, len, "%u", (unsigned)v);
    return buf;
}

static const char *
fmt_i16(char *buf, size_t len, uint64_t present, uint64_t bit, int16_t v)
{
    const char *absent = fmt_absent(present, bit);
    if (absent != NULL)
	return absent;
    snprintf(buf, len, "%d", (int)v);
    return buf;
}

/* One decimal, tenths taken as a signed magnitude: the sign is taken
 * once, off the whole value, and the two digits either side of the point
 * are both magnitude: -125 is "-12.5", not "-12.-5", and -5 is "-0.5"
 * rather than rounding to "-1.5" or dropping the sign on the fraction.
 */
static void
fmt_tenths_core(char *buf, size_t len, int64_t v_x10)
{
    int64_t mag = v_x10 < 0 ? -v_x10 : v_x10;
    snprintf(buf, len, "%s%" PRId64 ".%" PRId64,
	     v_x10 < 0 ? "-" : "", mag / 10, mag % 10);
}

static const char *
fmt_tenths(char *buf, size_t len, uint64_t present, uint64_t bit, int32_t v)
{
    const char *absent = fmt_absent(present, bit);
    if (absent != NULL)
	return absent;
    fmt_tenths_core(buf, len, v);
    return buf;
}

/* Three decimals, thousandths taken as a signed magnitude, for the same
 * reason as tenths above: -1234 is "-1.234" and -5 is "-0.005".
 */
static const char *
fmt_thousandths(char *buf, size_t len, uint64_t present, uint64_t bit,
		int32_t v)
{
    const char *absent = fmt_absent(present, bit);
    if (absent != NULL)
	return absent;
    int64_t mag = v < 0 ? -(int64_t)v : (int64_t)v;
    snprintf(buf, len, "%s%" PRId64 ".%03" PRId64,
	     v < 0 ? "-" : "", mag / 1000, mag % 1000);
    return buf;
}

/* tx_power_db_x10: a read-back applied value, always present. -1 is the
 * output turned off, printed "off" rather than the "-0.1" the bit
 * pattern would otherwise give.
 */
static const char *
fmt_tx_power_applied(char *buf, size_t len, int16_t v)
{
    if (v == -1)
	return "off";
    fmt_tenths_core(buf, len, v);
    return buf;
}

/* tx_power_req_db_x10: -1 is the automatic setting, printed "auto"
 * rather than the "-0.1" the bit pattern would otherwise give.
 */
static const char *
fmt_tx_power_req(char *buf, size_t len, int16_t v)
{
    if (v == -1)
	return "auto";
    fmt_tenths_core(buf, len, v);
    return buf;
}

/*===========================================================================*/
/* The lines                                                                 */
/*===========================================================================*/

/* One receive diagnostic, a uint16_t, into a scratch buffer of its own
 * size: sixteen of them at DW1000_PROBE_FIELD_BUFSZ would be a stack
 * cost a small host feels. Uses the `p` and `record` of the function
 * below. */
#define DW1000_PROBE_U16_BUFSZ 8        /* "65535" and its NUL, with slack */
#define FMT_DIAG(b, bit, field)						\
    fmt_u16((b), sizeof(b), p, (bit), record->field)

size_t
dw1000_probe_record_format(char *buf, size_t len,
		    const struct dw1000_probe_record *record,
		    const struct dw1000_probe_origin *origin)
{
    uint64_t p = record->present;

    char b_t_sp[DW1000_PROBE_FIELD_BUFSZ], b_t_rp[DW1000_PROBE_FIELD_BUFSZ];
    char b_t_sr[DW1000_PROBE_FIELD_BUFSZ], b_t_rr[DW1000_PROBE_FIELD_BUFSZ];
    char b_t_sf[DW1000_PROBE_FIELD_BUFSZ], b_t_rf[DW1000_PROBE_FIELD_BUFSZ];
    char b_sym[DW1000_PROBE_FIELD_BUFSZ], b_asym[DW1000_PROBE_FIELD_BUFSZ];
    char b_resp_temp[DW1000_PROBE_FIELD_BUFSZ], b_resp_vbat[DW1000_PROBE_FIELD_BUFSZ];
    char b_init_temp[DW1000_PROBE_FIELD_BUFSZ], b_init_vbat[DW1000_PROBE_FIELD_BUFSZ];
    char b_resp_rx[DW1000_PROBE_FIELD_BUFSZ], b_resp_fp[DW1000_PROBE_FIELD_BUFSZ];
    char b_init_rx[DW1000_PROBE_FIELD_BUFSZ], b_init_fp[DW1000_PROBE_FIELD_BUFSZ];
    char b_ss[DW1000_PROBE_FIELD_BUFSZ];
    char b_ttck[DW1000_PROBE_FIELD_BUFSZ], b_carint[DW1000_PROBE_FIELD_BUFSZ];
    /* The sixteen diagnostics, by side, in the line's order */
    char b_rd[8][DW1000_PROBE_U16_BUFSZ], b_id[8][DW1000_PROBE_U16_BUFSZ];

    return (size_t)snprintf(buf, len,
	"TWR seq=%lu"
	" t_sp=%s t_rp=%s t_sr=%s t_rr=%s t_sf=%s t_rf=%s"
	" sym_mm=%s asym_mm=%s"
	" resp_temp=%s resp_vbat=%s init_temp=%s init_vbat=%s"
	" resp_rx=%s resp_fp=%s init_rx=%s init_fp=%s"
	" exchange=%s ss_mm=%s"
	" init_ttck_ppm=%s init_carint_ppm=%s"
	" resp_rxpacc=%s resp_rxpacc_nosat=%s resp_fp_index=%s"
	" resp_fp_ampl1=%s resp_fp_ampl2=%s resp_fp_ampl3=%s"
	" resp_std_noise=%s resp_cir_pwr=%s"
	" init_rxpacc=%s init_rxpacc_nosat=%s init_fp_index=%s"
	" init_fp_ampl1=%s init_fp_ampl2=%s init_fp_ampl3=%s"
	" init_std_noise=%s init_cir_pwr=%s"
	" xseq=%lu"
	" status=%s node=%s role=%s run=%s",
	(unsigned long)record->seq,
	fmt_u64(b_t_sp, sizeof(b_t_sp), p, DW1000_PROBE_F_T_SP, record->t_sp),
	fmt_u64(b_t_rp, sizeof(b_t_rp), p, DW1000_PROBE_F_T_RP, record->t_rp),
	fmt_u64(b_t_sr, sizeof(b_t_sr), p, DW1000_PROBE_F_T_SR, record->t_sr),
	fmt_u64(b_t_rr, sizeof(b_t_rr), p, DW1000_PROBE_F_T_RR, record->t_rr),
	fmt_u64(b_t_sf, sizeof(b_t_sf), p, DW1000_PROBE_F_T_SF, record->t_sf),
	fmt_u64(b_t_rf, sizeof(b_t_rf), p, DW1000_PROBE_F_T_RF, record->t_rf),
	fmt_tenths(b_sym,  sizeof(b_sym),  p, DW1000_PROBE_F_SYM,  record->sym_dmm),
	fmt_tenths(b_asym, sizeof(b_asym), p, DW1000_PROBE_F_ASYM, record->asym_dmm),
	fmt_i16(b_resp_temp, sizeof(b_resp_temp),
		p, DW1000_PROBE_F_RESP_TEMP, record->resp_temp),
	fmt_u16(b_resp_vbat, sizeof(b_resp_vbat),
		p, DW1000_PROBE_F_RESP_VBAT, record->resp_vbat),
	fmt_i16(b_init_temp, sizeof(b_init_temp),
		p, DW1000_PROBE_F_INIT_TEMP, record->init_temp),
	fmt_u16(b_init_vbat, sizeof(b_init_vbat),
		p, DW1000_PROBE_F_INIT_VBAT, record->init_vbat),
	fmt_u16(b_resp_rx, sizeof(b_resp_rx), p, DW1000_PROBE_F_RESP_RX, record->resp_rx),
	fmt_u16(b_resp_fp, sizeof(b_resp_fp), p, DW1000_PROBE_F_RESP_FP, record->resp_fp),
	fmt_u16(b_init_rx, sizeof(b_init_rx), p, DW1000_PROBE_F_INIT_RX, record->init_rx),
	fmt_u16(b_init_fp, sizeof(b_init_fp), p, DW1000_PROBE_F_INIT_FP, record->init_fp),
	dw1000_probe_exchange_name(record->exchange),
	fmt_tenths(b_ss, sizeof(b_ss), p, DW1000_PROBE_F_SS, record->ss_dmm),
	fmt_thousandths(b_ttck, sizeof(b_ttck),
			p, DW1000_PROBE_F_INIT_TTCK, record->init_ttck_ppb),
	fmt_thousandths(b_carint, sizeof(b_carint),
			p, DW1000_PROBE_F_INIT_CARINT, record->init_carint_ppb),
	FMT_DIAG(b_rd[0], DW1000_PROBE_F_RESP_RXPACC,       resp_rxpacc),
	FMT_DIAG(b_rd[1], DW1000_PROBE_F_RESP_RXPACC_NOSAT, resp_rxpacc_nosat),
	FMT_DIAG(b_rd[2], DW1000_PROBE_F_RESP_FP_INDEX,     resp_fp_index),
	FMT_DIAG(b_rd[3], DW1000_PROBE_F_RESP_FP_AMPL1,     resp_fp_ampl1),
	FMT_DIAG(b_rd[4], DW1000_PROBE_F_RESP_FP_AMPL2,     resp_fp_ampl2),
	FMT_DIAG(b_rd[5], DW1000_PROBE_F_RESP_FP_AMPL3,     resp_fp_ampl3),
	FMT_DIAG(b_rd[6], DW1000_PROBE_F_RESP_STD_NOISE,    resp_std_noise),
	FMT_DIAG(b_rd[7], DW1000_PROBE_F_RESP_CIR_PWR,      resp_cir_pwr),
	FMT_DIAG(b_id[0], DW1000_PROBE_F_INIT_RXPACC,       init_rxpacc),
	FMT_DIAG(b_id[1], DW1000_PROBE_F_INIT_RXPACC_NOSAT, init_rxpacc_nosat),
	FMT_DIAG(b_id[2], DW1000_PROBE_F_INIT_FP_INDEX,     init_fp_index),
	FMT_DIAG(b_id[3], DW1000_PROBE_F_INIT_FP_AMPL1,     init_fp_ampl1),
	FMT_DIAG(b_id[4], DW1000_PROBE_F_INIT_FP_AMPL2,     init_fp_ampl2),
	FMT_DIAG(b_id[5], DW1000_PROBE_F_INIT_FP_AMPL3,     init_fp_ampl3),
	FMT_DIAG(b_id[6], DW1000_PROBE_F_INIT_STD_NOISE,    init_std_noise),
	FMT_DIAG(b_id[7], DW1000_PROBE_F_INIT_CIR_PWR,      init_cir_pwr),
	(unsigned long)record->xseq,
	dw1000_probe_status_name(record->status),
	fmt_str(origin->node),
	dw1000_probe_role_name(origin->role),
	fmt_str(origin->run));
}

#undef FMT_DIAG

const char *
dw1000_probe_twrr_heard_name(dw1000_probe_twrr_heard_t heard)
{
    switch (heard) {
    case DW1000_PROBE_TWRR_HEARD_POLL:   return "p";
    case DW1000_PROBE_TWRR_HEARD_FINAL:  return "pf";
    case DW1000_PROBE_TWRR_HEARD__COUNT: break;
    }
    return "invalid";
}

const char *
dw1000_probe_twrr_sent_name(dw1000_probe_twrr_sent_t sent)
{
    switch (sent) {
    case DW1000_PROBE_TWRR_SENT_NONE:     return "-";
    case DW1000_PROBE_TWRR_SENT_RESPONSE: return "r";
    case DW1000_PROBE_TWRR_SENT_REPORT:   return "rt";
    case DW1000_PROBE_TWRR_SENT__COUNT:   break;
    }
    return "invalid";
}

/* One FINAL value of the line below, `p` and `twrr` being its own. */
#define FMT_FINAL(b, bit, field)					\
    fmt_u16((b), sizeof(b), p, (bit), twrr->field)

size_t
dw1000_probe_twrr_format(char *buf, size_t len,
                         const struct dw1000_probe_twrr *twrr,
                         const struct dw1000_probe_origin *origin)
{
    const uint64_t p = twrr->present;
    char b[8][DW1000_PROBE_U16_BUFSZ];

    return (size_t)snprintf(buf, len,
	"TWRR xseq=%lu heard=%s sent=%s"
	" final_rxpacc=%s final_rxpacc_nosat=%s final_fp_index=%s"
	" final_fp_ampl1=%s final_fp_ampl2=%s final_fp_ampl3=%s"
	" final_std_noise=%s final_cir_pwr=%s"
	" node=%s role=%s run=%s",
	(unsigned long)twrr->xseq,
	dw1000_probe_twrr_heard_name(twrr->heard),
	dw1000_probe_twrr_sent_name(twrr->sent),
	FMT_FINAL(b[0], DW1000_PROBE_TWRR_F_RXPACC,       final_rxpacc),
	FMT_FINAL(b[1], DW1000_PROBE_TWRR_F_RXPACC_NOSAT, final_rxpacc_nosat),
	FMT_FINAL(b[2], DW1000_PROBE_TWRR_F_FP_INDEX,     final_fp_index),
	FMT_FINAL(b[3], DW1000_PROBE_TWRR_F_FP_AMPL1,     final_fp_ampl1),
	FMT_FINAL(b[4], DW1000_PROBE_TWRR_F_FP_AMPL2,     final_fp_ampl2),
	FMT_FINAL(b[5], DW1000_PROBE_TWRR_F_FP_AMPL3,     final_fp_ampl3),
	FMT_FINAL(b[6], DW1000_PROBE_TWRR_F_STD_NOISE,    final_std_noise),
	FMT_FINAL(b[7], DW1000_PROBE_TWRR_F_CIR_PWR,      final_cir_pwr),
	fmt_str(origin->node),
	dw1000_probe_role_name(origin->role),
	fmt_str(origin->run));
}

#undef FMT_FINAL

size_t
dw1000_probe_stats_format(char *buf, size_t len,
		   const struct dw1000_probe_stats *stats,
		   const struct dw1000_probe_origin *origin)
{
    char b_applied[DW1000_PROBE_FIELD_BUFSZ], b_req[DW1000_PROBE_FIELD_BUFSZ];

    /* The reception account goes between `of=` and the origin, so that
       the origin keys stay last as they are on every other line. A
       positional reader of the STATS line would break on any insertion
       at all; this line has never had one, and record.h states the key
       set as the contract. */
    return (size_t)snprintf(buf, len,
	"STATS role=%s tx_power_db=%s tx_power_req_db=%s driver=%s"
	" completed=%u of=%u"
	" heard=%u drop_unwatched=%u drop_overrun=%u drop_foreign=%u"
	" drop_short=%u drop_type=%u drop_dst=%u drop_src=%u drop_seq=%u"
	" node=%s run=%s",
	dw1000_probe_role_name(origin->role),
	fmt_tx_power_applied(b_applied, sizeof(b_applied), stats->tx_power_db_x10),
	fmt_tx_power_req(b_req, sizeof(b_req), stats->tx_power_req_db_x10),
	fmt_str(stats->driver_version),
	(unsigned)stats->resolved,
	(unsigned)stats->attempted,
	(unsigned)stats->heard,
	(unsigned)stats->drop_unwatched,
	(unsigned)stats->drop_overrun,
	(unsigned)stats->drop_foreign,
	(unsigned)stats->drop_short,
	(unsigned)stats->drop_type,
	(unsigned)stats->drop_dst,
	(unsigned)stats->drop_src,
	(unsigned)stats->drop_seq,
	fmt_str(origin->node),
	fmt_str(origin->run));
}

size_t
dw1000_probe_ready_format(char *buf, size_t len,
		   const struct dw1000_probe_origin *origin)
{
    return (size_t)snprintf(buf, len,
	"READY role=%s node=%s run=%s",
	dw1000_probe_role_name(origin->role),
	fmt_str(origin->node),
	fmt_str(origin->run));
}

size_t
dw1000_probe_temp_format(char *buf, size_t len,
		  uint32_t elapsed_ds, int16_t temp, uint16_t vbat,
		  const struct dw1000_probe_origin *origin)
{
    return (size_t)snprintf(buf, len,
	"TEMP %u.%u %d %u node=%s run=%s",
	(unsigned)(elapsed_ds / 10), (unsigned)(elapsed_ds % 10),
	(int)temp, (unsigned)vbat,
	fmt_str(origin->node),
	fmt_str(origin->run));
}

/** @} */
