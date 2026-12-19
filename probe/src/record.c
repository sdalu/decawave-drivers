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
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include <dw1000/probe/record.h>
#include <dw1000/probe/role.h>

#include "fmt.h"

/* The group masks are written as their bits in record.h; these pin each
 * to its value, so a bit moved, or left out of a group, fails the build. */
_Static_assert(DW1000_PROBE_F_INSTANTS_SS == UINT64_C(0x000f),
	       "DW1000_PROBE_F_INSTANTS_SS");
_Static_assert(DW1000_PROBE_F_INSTANTS    == UINT64_C(0x003f),
	       "DW1000_PROBE_F_INSTANTS");
_Static_assert(DW1000_PROBE_F_DISTANCES   == UINT64_C(0x100c0),
	       "DW1000_PROBE_F_DISTANCES");
_Static_assert(DW1000_PROBE_F_RESP_DIAG   == UINT64_C(0x007f80000),
	       "DW1000_PROBE_F_RESP_DIAG");
_Static_assert(DW1000_PROBE_F_INIT_DIAG   == UINT64_C(0x7f8000000),
	       "DW1000_PROBE_F_INIT_DIAG");
_Static_assert(DW1000_PROBE_F_ALL         == UINT64_C(0x7ffffffffff),
	       "DW1000_PROBE_F_ALL");

/*===========================================================================*/
/* Status                                                                    */
/*===========================================================================*/

const char *
dw1000_probe_status_name(dw1000_probe_status_t status)
{
    switch (status) {
    case DW1000_PROBE_STATUS_NO_POLL:      return "no-poll";
    case DW1000_PROBE_STATUS_NO_RESPONSE:  return "no-response";
    case DW1000_PROBE_STATUS_NO_FINAL:     return "no-final";
    case DW1000_PROBE_STATUS_NO_REPORT:    return "no-report";
    case DW1000_PROBE_STATUS_NO_T_RF:      return "no-t-rf";
    case DW1000_PROBE_STATUS_BAD_DISTANCE: return "bad-distance";
    case DW1000_PROBE_STATUS_OK:           return "ok";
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

const char *
dw1000_probe_reply_name(dw1000_probe_reply_t reply)
{
    switch (reply) {
    case DW1000_PROBE_REPLY_IMMEDIATE:  return "immediate";
    case DW1000_PROBE_REPLY_LEAD:       return "lead";
    case DW1000_PROBE_REPLY_WAIT:       return "wait";
    case DW1000_PROBE_REPLY__COUNT:     break;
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

/* The responder's clock offset from one span measured on each clock,
 * @p resp ticks on the responder's and @p init on the initiator's:
 * resp / init - 1, in parts per billion, into @p ppb. False, @p ppb
 * untouched, for a span that is not positive (a lost or aliased stamp)
 * or a value past int32_t, which a peer's REPORT can make. */
static bool
offset_ppb(int64_t resp, int64_t init, int32_t *ppb)
{
    if (resp <= 0 || init <= 0)
	return false;

    /* Both positive, so the difference cannot overflow. */
    const double v = round(1e9 * (double)(resp - init) / (double)init);

    if (!(v >= (double)INT32_MIN && v <= (double)INT32_MAX))
	return false;
    *ppb = (int32_t)v;
    return true;
}

void
dw1000_probe_interval_offset(struct dw1000_probe_record *record)
{
    const uint64_t need = DW1000_PROBE_F_T_SP | DW1000_PROBE_F_T_RP |
			  DW1000_PROBE_F_T_SF | DW1000_PROBE_F_T_RF;

    record->present &= ~DW1000_PROBE_F_INIT_IVL;
    if ((record->present & need) != need)
	return;
    if (offset_ppb(delta40(record->t_rf, record->t_rp),
		   delta40(record->t_sf, record->t_sp),
		   &record->init_ivl_ppb))
	record->present |= DW1000_PROBE_F_INIT_IVL;
}

bool
dw1000_probe_poll_ivl_add(struct dw1000_probe_poll_ivl *acc,
			  const struct dw1000_probe_record *prev,
			  const struct dw1000_probe_record *next)
{
    const uint64_t need = DW1000_PROBE_F_T_SP | DW1000_PROBE_F_T_RP;

    if (next->xseq != prev->xseq + 1u ||
	(prev->present & need) != need || (next->present & need) != need ||
	acc->pairs == UINT32_MAX)
	return false;

    const int64_t init = delta40(next->t_sp, prev->t_sp);
    const int64_t resp = delta40(next->t_rp, prev->t_rp);

    if (init <= 0 || resp <= 0 ||
	init > INT64_MAX - acc->init_ticks ||
	resp > INT64_MAX - acc->resp_ticks)
	return false;
    acc->init_ticks += init;
    acc->resp_ticks += resp;
    acc->pairs++;
    return true;
}

bool
dw1000_probe_poll_ivl_ppb(const struct dw1000_probe_poll_ivl *acc,
			  int32_t *ppb)
{
    return acc->pairs != 0 &&
	   offset_ppb(acc->resp_ticks, acc->init_ticks, ppb);
}

dw1000_probe_status_t
dw1000_probe_report_status(const struct dw1000_probe_record *record)
{
    const bool     ss     = record->exchange == DW1000_PROBE_EXCHANGE_SS;
    const uint64_t yields = ss ? DW1000_PROBE_F_SS : DW1000_PROBE_F_DISTANCES;
    const bool every_distance = (record->present & yields) == yields;

    /* In the order of precedence: the missing instant before the
     * arithmetic, so a double-sided REPORT without t_rf is no-t-rf
     * whether or not ss could be computed. */
    if (!ss && !(record->present & DW1000_PROBE_F_T_RF))
	return DW1000_PROBE_STATUS_NO_T_RF;
    if (!every_distance)
	return DW1000_PROBE_STATUS_BAD_DISTANCE;
    return DW1000_PROBE_STATUS_OK;
}

/*===========================================================================*/
/* Power packing                                                          */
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
fmt_u16(char *buf, size_t len, uint64_t present, uint64_t bit, uint16_t v)
{
    const char *absent = fmt_absent(present, bit);
    if (absent != NULL)
	return absent;
    snprintf(buf, len, "%u", (unsigned)v);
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

/* Three decimals, thousandths taken as a signed magnitude, for the same
 * reason as tenths above: -1234 is "-1.234" and -5 is "-0.005".
 */
static void
fmt_thousandths_core(char *buf, size_t len, int64_t v_x1000)
{
    int64_t mag = v_x1000 < 0 ? -v_x1000 : v_x1000;
    snprintf(buf, len, "%s%" PRId64 ".%03" PRId64,
	     v_x1000 < 0 ? "-" : "", mag / 1000, mag % 1000);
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

/* A reply time, `reply_us=`: `-` for `immediate`, which has none. */
static const char *
fmt_reply_us(char *buf, size_t len, dw1000_probe_reply_t reply,
	     uint32_t reply_us)
{
    if (reply == DW1000_PROBE_REPLY_IMMEDIATE)
	return "-";
    snprintf(buf, len, "%" PRIu32, reply_us);
    return buf;
}

/*===========================================================================*/
/* The lines                                                                 */
/*===========================================================================*/

/* How a row of the table below prints its member. */
typedef enum {
    FIELD_U32,          /* uint32_t, decimal                          */
    FIELD_U64,          /* uint64_t, decimal                          */
    FIELD_U8,           /* uint8_t, decimal                           */
    FIELD_U16,          /* uint16_t, decimal                          */
    FIELD_I16,          /* int16_t, decimal                           */
    FIELD_I32,          /* int32_t, decimal                           */
    FIELD_TENTHS,      /* int32_t, one decimal: fmt_tenths_core()    */
    FIELD_THOUSANDTHS,  /* int32_t, three decimals                    */
    FIELD_EXCHANGE,     /* dw1000_probe_exchange_t, by its name       */
    FIELD_STATUS,       /* dw1000_probe_status_t, by its name         */
    FIELD_REPLY,        /* dw1000_probe_reply_t, by its name          */
    FIELD_REPLY_US,     /* uint32_t, decimal; `-` when the record's
			   reply is immediate                         */
} field_kind_t;

/* One printed field of the TWR line: `key=` and its value, or `key=-`
 * when @p bit is clear in the record's `present`. A @p bit of 0 is a
 * field every record carries. */
struct field {
    const char   *key;
    field_kind_t  kind;
    uint64_t      bit;
    size_t        offset;   /* of the member in struct dw1000_probe_record */
};

#define FIELD(key, kind, bit, member)					\
    { (key), (kind), (bit), offsetof(struct dw1000_probe_record, member) }

/* The TWR line, in its order; the origin's three keys follow it. */
static const struct field twr_fields[] = {
    FIELD("seq",               FIELD_U32,
	  0, seq),
    FIELD("t_sp",              FIELD_U64,
	  DW1000_PROBE_F_T_SP, t_sp),
    FIELD("t_rp",              FIELD_U64,
	  DW1000_PROBE_F_T_RP, t_rp),
    FIELD("t_sr",              FIELD_U64,
	  DW1000_PROBE_F_T_SR, t_sr),
    FIELD("t_rr",              FIELD_U64,
	  DW1000_PROBE_F_T_RR, t_rr),
    FIELD("t_sf",              FIELD_U64,
	  DW1000_PROBE_F_T_SF, t_sf),
    FIELD("t_rf",              FIELD_U64,
	  DW1000_PROBE_F_T_RF, t_rf),
    FIELD("sym_mm",            FIELD_TENTHS,
	  DW1000_PROBE_F_SYM, sym_dmm),
    FIELD("asym_mm",           FIELD_TENTHS,
	  DW1000_PROBE_F_ASYM, asym_dmm),
    FIELD("resp_temp",         FIELD_I16,
	  DW1000_PROBE_F_RESP_TEMP, resp_temp),
    FIELD("resp_vbat",         FIELD_U16,
	  DW1000_PROBE_F_RESP_VBAT, resp_vbat),
    FIELD("init_temp",         FIELD_I16,
	  DW1000_PROBE_F_INIT_TEMP, init_temp),
    FIELD("init_vbat",         FIELD_U16,
	  DW1000_PROBE_F_INIT_VBAT, init_vbat),
    FIELD("resp_rx",           FIELD_U16,
	  DW1000_PROBE_F_RESP_RX, resp_rx),
    FIELD("resp_fp",           FIELD_U16,
	  DW1000_PROBE_F_RESP_FP, resp_fp),
    FIELD("init_rx",           FIELD_U16,
	  DW1000_PROBE_F_INIT_RX, init_rx),
    FIELD("init_fp",           FIELD_U16,
	  DW1000_PROBE_F_INIT_FP, init_fp),
    FIELD("exchange",          FIELD_EXCHANGE,
	  0, exchange),
    FIELD("ss_mm",             FIELD_TENTHS,
	  DW1000_PROBE_F_SS, ss_dmm),
    FIELD("init_ttck_ppm",     FIELD_THOUSANDTHS,
	  DW1000_PROBE_F_INIT_TTCK, init_ttck_ppb),
    FIELD("init_rxtofs",       FIELD_I32,
	  DW1000_PROBE_F_INIT_RXTOFS, init_rxtofs),
    FIELD("init_rxttcki",      FIELD_U32,
	  DW1000_PROBE_F_INIT_RXTTCKI, init_rxttcki),
    FIELD("init_carint_ppm",   FIELD_THOUSANDTHS,
	  DW1000_PROBE_F_INIT_CARINT, init_carint_ppb),
    FIELD("init_ivl_ppm",      FIELD_THOUSANDTHS,
	  DW1000_PROBE_F_INIT_IVL, init_ivl_ppb),
    FIELD("resp_rxpacc",       FIELD_U16,
	  DW1000_PROBE_F_RESP_RXPACC, resp_rxpacc),
    FIELD("resp_rxpacc_nosat", FIELD_U16,
	  DW1000_PROBE_F_RESP_RXPACC_NOSAT, resp_rxpacc_nosat),
    FIELD("resp_fp_index",     FIELD_U16,
	  DW1000_PROBE_F_RESP_FP_INDEX, resp_fp_index),
    FIELD("resp_fp_ampl1",     FIELD_U16,
	  DW1000_PROBE_F_RESP_FP_AMPL1, resp_fp_ampl1),
    FIELD("resp_fp_ampl2",     FIELD_U16,
	  DW1000_PROBE_F_RESP_FP_AMPL2, resp_fp_ampl2),
    FIELD("resp_fp_ampl3",     FIELD_U16,
	  DW1000_PROBE_F_RESP_FP_AMPL3, resp_fp_ampl3),
    FIELD("resp_std_noise",    FIELD_U16,
	  DW1000_PROBE_F_RESP_STD_NOISE, resp_std_noise),
    FIELD("resp_cir_pwr",      FIELD_U16,
	  DW1000_PROBE_F_RESP_CIR_PWR, resp_cir_pwr),
    FIELD("init_rxpacc",       FIELD_U16,
	  DW1000_PROBE_F_INIT_RXPACC, init_rxpacc),
    FIELD("init_rxpacc_nosat", FIELD_U16,
	  DW1000_PROBE_F_INIT_RXPACC_NOSAT, init_rxpacc_nosat),
    FIELD("init_fp_index",     FIELD_U16,
	  DW1000_PROBE_F_INIT_FP_INDEX, init_fp_index),
    FIELD("init_fp_ampl1",     FIELD_U16,
	  DW1000_PROBE_F_INIT_FP_AMPL1, init_fp_ampl1),
    FIELD("init_fp_ampl2",     FIELD_U16,
	  DW1000_PROBE_F_INIT_FP_AMPL2, init_fp_ampl2),
    FIELD("init_fp_ampl3",     FIELD_U16,
	  DW1000_PROBE_F_INIT_FP_AMPL3, init_fp_ampl3),
    FIELD("init_std_noise",    FIELD_U16,
	  DW1000_PROBE_F_INIT_STD_NOISE, init_std_noise),
    FIELD("init_cir_pwr",      FIELD_U16,
	  DW1000_PROBE_F_INIT_CIR_PWR, init_cir_pwr),
    FIELD("resp_max_noise",    FIELD_U16,
	  DW1000_PROBE_F_RESP_MAX_NOISE, resp_max_noise),
    FIELD("init_max_noise",    FIELD_U16,
	  DW1000_PROBE_F_INIT_MAX_NOISE, init_max_noise),
    FIELD("resp_die_pmsc",     FIELD_U8,
	  DW1000_PROBE_F_RESP_DIE_PMSC, resp_die_pmsc),
    FIELD("init_die_pmsc",     FIELD_U8,
	  DW1000_PROBE_F_INIT_DIE_PMSC, init_die_pmsc),
    FIELD("xseq",              FIELD_U32,
	  0, xseq),
    FIELD("reply",             FIELD_REPLY,
	  DW1000_PROBE_F_REPLY, reply),
    FIELD("reply_us",          FIELD_REPLY_US,
	  DW1000_PROBE_F_REPLY, reply_us),
    FIELD("status",            FIELD_STATUS,
	  0, status),
};

#undef FIELD

/* One row's value, rendered into @p buf or as a literal. The member is
 * copied out rather than read through a cast pointer, which would break
 * the aliasing rules. */
static const char *
field_value(const struct field *f, const struct dw1000_probe_record *record,
	    char *buf, size_t len)
{
    const unsigned char *m = (const unsigned char *)record + f->offset;
    uint64_t                u64;
    uint32_t                u32;
    uint16_t                u16;
    int16_t                 i16;
    int32_t                 i32;
    dw1000_probe_exchange_t exchange;
    dw1000_probe_status_t   status;
    dw1000_probe_reply_t    reply;

    if (f->bit != 0 && (record->present & f->bit) == 0)
	return "-";

    switch (f->kind) {
    case FIELD_U32:
	memcpy(&u32, m, sizeof(u32));
	snprintf(buf, len, "%" PRIu32, u32);
	return buf;
    case FIELD_U64:
	memcpy(&u64, m, sizeof(u64));
	snprintf(buf, len, "%" PRIu64, u64);
	return buf;
    case FIELD_U8:
	snprintf(buf, len, "%u", (unsigned)*m);
	return buf;
    case FIELD_U16:
	memcpy(&u16, m, sizeof(u16));
	snprintf(buf, len, "%u", (unsigned)u16);
	return buf;
    case FIELD_I16:
	memcpy(&i16, m, sizeof(i16));
	snprintf(buf, len, "%d", (int)i16);
	return buf;
    case FIELD_I32:
	memcpy(&i32, m, sizeof(i32));
	snprintf(buf, len, "%" PRId32, i32);
	return buf;
    case FIELD_TENTHS:
	memcpy(&i32, m, sizeof(i32));
	fmt_tenths_core(buf, len, i32);
	return buf;
    case FIELD_THOUSANDTHS:
	memcpy(&i32, m, sizeof(i32));
	fmt_thousandths_core(buf, len, i32);
	return buf;
    case FIELD_EXCHANGE:
	memcpy(&exchange, m, sizeof(exchange));
	return dw1000_probe_exchange_name(exchange);
    case FIELD_STATUS:
	memcpy(&status, m, sizeof(status));
	return dw1000_probe_status_name(status);
    case FIELD_REPLY:
	memcpy(&reply, m, sizeof(reply));
	return dw1000_probe_reply_name(reply);
    case FIELD_REPLY_US:
	memcpy(&u32, m, sizeof(u32));
	return fmt_reply_us(buf, len, record->reply, u32);
    }
    return "invalid";
}

/* A line written piece by piece with snprintf()'s contract for the
 * whole: at most @p len bytes, NUL included, and @p pos counting every
 * byte the line would have had. */
struct line {
    char   *buf;
    size_t  len;
    size_t  pos;
};

static void
line_put(struct line *l, const char *key, const char *value)
{
    char  *at   = l->pos < l->len ? l->buf + l->pos : NULL;
    size_t room = l->pos < l->len ? l->len - l->pos : 0;
    int    n    = snprintf(at, room, " %s=%s", key, value);

    /* "%s" of a string can fail only past INT_MAX bytes, which no field
     * or origin string the line's bound allows comes near. */
    if (n > 0)
	l->pos += (size_t)n;
}

/* `role=`, then `end=` for a role that has one. */
static void
put_role(struct line *l, dw1000_probe_role_t role)
{
    const char *end = dw1000_probe_role_end(role);

    line_put(l, "role", dw1000_probe_role_name(role));
    if (end != NULL)
	line_put(l, "end", end);
}

size_t
dw1000_probe_record_format(char *buf, size_t len,
		    const struct dw1000_probe_record *record,
		    const struct dw1000_probe_origin *origin)
{
    struct line l = { buf, len, 0 };
    char        v[DW1000_PROBE_FIELD_BUFSZ];
    size_t      i;
    int         n = snprintf(buf, len, "TWR");

    l.pos = n > 0 ? (size_t)n : 0;
    for (i = 0; i < sizeof(twr_fields) / sizeof(twr_fields[0]); i++)
	line_put(&l, twr_fields[i].key,
		 field_value(&twr_fields[i], record, v, sizeof(v)));
    line_put(&l, "node", fmt_str(origin->node));
    put_role(&l, origin->role);
    line_put(&l, "run",  fmt_str(origin->run));
    return l.pos;
}

/* One receive diagnostic, a uint16_t, into a scratch buffer of its own
 * size: eight of them at DW1000_PROBE_FIELD_BUFSZ would be a stack cost
 * a small host feels. */
#define DW1000_PROBE_U16_BUFSZ 8        /* "65535" and its NUL, with slack */
#define DW1000_PROBE_U32_BUFSZ 16       /* "4294967295" and its NUL, slack */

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
    case DW1000_PROBE_TWRR_SENT_NONE:     return "none";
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
    char b[9][DW1000_PROBE_U16_BUFSZ];
    char us[DW1000_PROBE_U32_BUFSZ];

    return (size_t)snprintf(buf, len,
	"TWRR xseq=%lu heard=%s sent=%s"
	" final_rxpacc=%s final_rxpacc_nosat=%s final_fp_index=%s"
	" final_fp_ampl1=%s final_fp_ampl2=%s final_fp_ampl3=%s"
	" final_std_noise=%s final_cir_pwr=%s final_max_noise=%s"
	" reply=%s reply_us=%s"
	" node=%s role=" DW1000_PROBE_ROLE_FMT " run=%s",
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
	FMT_FINAL(b[8], DW1000_PROBE_TWRR_F_MAX_NOISE,    final_max_noise),
	dw1000_probe_reply_name(twrr->reply),
	fmt_reply_us(us, sizeof(us), twrr->reply, twrr->reply_us),
	fmt_str(origin->node),
	DW1000_PROBE_ROLE_ARGS(origin->role),
	fmt_str(origin->run));
}

#undef FMT_FINAL

/* The cross-exchange offset, in ppm with three decimals, or "-". */
static const char *
fmt_poll_ivl(char *buf, size_t len, const struct dw1000_probe_stats *stats)
{
    if (!stats->init_poll_ivl_known)
	return "-";
    fmt_thousandths_core(buf, len, stats->init_poll_ivl_ppb);
    return buf;
}

size_t
dw1000_probe_stats_format(char *buf, size_t len,
		   const struct dw1000_probe_stats *stats,
		   const struct dw1000_probe_origin *origin)
{
    char b_applied[DW1000_PROBE_FIELD_BUFSZ], b_req[DW1000_PROBE_FIELD_BUFSZ];
    char b_ivl[DW1000_PROBE_FIELD_BUFSZ];

    /* The reception account goes between `of=` and the origin, so that
       the origin keys stay last as they are on every other line; the
       chip's rejections, outside the account, come after it. A reader
       takes the line by key: record.h states the key set as the
       contract. */
    return (size_t)snprintf(buf, len,
	"STATS tx_power_db=%s tx_power_req_db=%s driver=%s"
	" ok=%lu of=%lu"
	" rx_frames=%lu drop_unwatched=%lu drop_overrun=%lu drop_foreign=%lu"
	" drop_short=%lu drop_type=%lu drop_dst=%lu drop_src=%lu drop_seq=%lu"
	" rx_rejected=%lu rej_sfdto=%lu rej_phe=%lu rej_rfsl=%lu rej_fce=%lu"
	" rej_lde=%lu rej_filtered=%lu rej_cut=%lu"
	" init_poll_ivl_ppm=%s init_poll_pairs=%lu"
	" node=%s role=" DW1000_PROBE_ROLE_FMT " run=%s",
	fmt_tx_power_applied(b_applied, sizeof(b_applied), stats->tx_power_db_x10),
	fmt_tx_power_req(b_req, sizeof(b_req), stats->tx_power_req_db_x10),
	fmt_str(stats->driver_version),
	(unsigned long)stats->ok,
	(unsigned long)stats->attempted,
	(unsigned long)stats->rx_frames,
	(unsigned long)stats->drop_unwatched,
	(unsigned long)stats->drop_overrun,
	(unsigned long)stats->drop_foreign,
	(unsigned long)stats->drop_short,
	(unsigned long)stats->drop_type,
	(unsigned long)stats->drop_dst,
	(unsigned long)stats->drop_src,
	(unsigned long)stats->drop_seq,
	(unsigned long)stats->rx_rejected,
	(unsigned long)stats->rx_rejected_by[DW1000_PROBE_REJECT_SFDTO],
	(unsigned long)stats->rx_rejected_by[DW1000_PROBE_REJECT_PHE],
	(unsigned long)stats->rx_rejected_by[DW1000_PROBE_REJECT_RFSL],
	(unsigned long)stats->rx_rejected_by[DW1000_PROBE_REJECT_FCE],
	(unsigned long)stats->rx_rejected_by[DW1000_PROBE_REJECT_LDE],
	(unsigned long)stats->rx_rejected_by[DW1000_PROBE_REJECT_FILTERED],
	(unsigned long)stats->rx_rejected_by[DW1000_PROBE_REJECT_CUT],
	fmt_poll_ivl(b_ivl, sizeof(b_ivl), stats),
	(unsigned long)stats->init_poll_pairs,
	fmt_str(origin->node),
	DW1000_PROBE_ROLE_ARGS(origin->role),
	fmt_str(origin->run));
}

const char *
dw1000_probe_reject_name(dw1000_probe_reject_t reason)
{
    switch (reason) {
    case DW1000_PROBE_REJECT_SFDTO:    return "sfdto";
    case DW1000_PROBE_REJECT_PHE:      return "phe";
    case DW1000_PROBE_REJECT_RFSL:     return "rfsl";
    case DW1000_PROBE_REJECT_FCE:      return "fce";
    case DW1000_PROBE_REJECT_LDE:      return "lde";
    case DW1000_PROBE_REJECT_FILTERED: return "filtered";
    case DW1000_PROBE_REJECT_CUT:      return "cut";
    case DW1000_PROBE_REJECT__COUNT:   break;
    }
    return "invalid";
}

const char *
dw1000_probe_cir_frame_name(dw1000_probe_cir_frame_t frame)
{
    switch (frame) {
    case DW1000_PROBE_CIR_FRAME_POLL:     return "poll";
    case DW1000_PROBE_CIR_FRAME_RESPONSE: return "response";
    case DW1000_PROBE_CIR_FRAME_FINAL:    return "final";
    case DW1000_PROBE_CIR_FRAME_REPORT:   return "report";
    case DW1000_PROBE_CIR_FRAME__COUNT:   break;
    }
    return "invalid";
}

/* One character more of a line, counted whether it fits or not; the
 * NUL is the caller's. */
static void
line_char(struct line *l, char c)
{
    if (l->pos + 1 < l->len)
	l->buf[l->pos] = c;
    l->pos++;
}

/* @p n octets in base64, RFC 4648 section 4: the standard alphabet and
 * its `=` padding. */
static void
line_base64(struct line *l, const uint8_t *data, size_t n)
{
    static const char alphabet[] =
	"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

    for (size_t i = 0; i < n; i += 3) {
	const size_t   left = n - i;
	const uint32_t w    = ((uint32_t)data[i] << 16) |
	                      (left > 1 ? (uint32_t)data[i + 1] << 8 : 0) |
	                      (left > 2 ? (uint32_t)data[i + 2]      : 0);

	line_char(l, alphabet[(w >> 18) & 0x3f]);
	line_char(l, alphabet[(w >> 12) & 0x3f]);
	line_char(l, left > 1 ? alphabet[(w >> 6) & 0x3f] : '=');
	line_char(l, left > 2 ? alphabet[w & 0x3f]        : '=');
    }
}

size_t
dw1000_probe_cir_format(char *buf, size_t len,
                        const struct dw1000_probe_cir *cir,
                        const struct dw1000_probe_origin *origin)
{
    struct line l = { buf, len, 0 };
    char        xseq[16], fp_index[DW1000_PROBE_U16_BUFSZ];
    char        rxpacc[DW1000_PROBE_U16_BUFSZ], octets[24];
    const bool  known = cir->known;
    const bool  read  = cir->data != NULL;
    int         n     = snprintf(buf, len, "CIR");

    l.pos = n > 0 ? (size_t)n : 0;
    snprintf(xseq,     sizeof(xseq),     "%lu", (unsigned long)cir->xseq);
    snprintf(fp_index, sizeof(fp_index), "%u",  (unsigned)cir->fp_index);
    snprintf(rxpacc,   sizeof(rxpacc),   "%u",  (unsigned)cir->rxpacc);
    snprintf(octets,   sizeof(octets),   "%zu", read ? cir->len : 0);

    line_put(&l, "xseq",     known ? xseq : "-");
    line_put(&l, "frame",    known ? dw1000_probe_cir_frame_name(cir->frame)
                                   : "-");
    line_put(&l, "fp_index", known ? fp_index : "-");
    line_put(&l, "rxpacc",   known ? rxpacc   : "-");
    line_put(&l, "len",      octets);
    if (read) {
	line_put(&l, "data", "");
	line_base64(&l, cir->data, cir->len);
	/* line_put() terminates what it writes, line_char() does not. */
	if (len > 0)
	    buf[l.pos < len ? l.pos : len - 1] = '\0';
    } else {
	line_put(&l, "data", "-");
    }
    line_put(&l, "node", fmt_str(origin->node));
    put_role(&l, origin->role);
    line_put(&l, "run",  fmt_str(origin->run));
    return l.pos;
}

size_t
dw1000_probe_ready_format(char *buf, size_t len,
		   const struct dw1000_probe_origin *origin)
{
    return (size_t)snprintf(buf, len,
	"READY node=%s role=" DW1000_PROBE_ROLE_FMT " run=%s",
	fmt_str(origin->node),
	DW1000_PROBE_ROLE_ARGS(origin->role),
	fmt_str(origin->run));
}

size_t
dw1000_probe_ready_reply_format(char *buf, size_t len,
		   const struct dw1000_probe_origin *origin,
		   dw1000_probe_reply_t reply, uint32_t reply_us)
{
    char us[DW1000_PROBE_U32_BUFSZ];

    return (size_t)snprintf(buf, len,
	"READY reply=%s reply_us=%s node=%s role=" DW1000_PROBE_ROLE_FMT
	" run=%s",
	dw1000_probe_reply_name(reply),
	fmt_reply_us(us, sizeof(us), reply, reply_us),
	fmt_str(origin->node),
	DW1000_PROBE_ROLE_ARGS(origin->role),
	fmt_str(origin->run));
}

size_t
dw1000_probe_temp_format(char *buf, size_t len,
		  uint32_t elapsed_ds, int16_t temp, uint16_t vbat,
		  const struct dw1000_probe_origin *origin)
{
    return (size_t)snprintf(buf, len,
	"TEMP elapsed_s=%u.%u temp_cdeg=%d vbat_mv=%u"
	" node=%s role=" DW1000_PROBE_ROLE_FMT " run=%s",
	(unsigned)(elapsed_ds / 10), (unsigned)(elapsed_ds % 10),
	(int)temp, (unsigned)vbat,
	fmt_str(origin->node),
	DW1000_PROBE_ROLE_ARGS(origin->role),
	fmt_str(origin->run));
}

/* One read of an RXOFF line: its four keys, `-` when refused. */
static size_t
rxoff_read_format(char *buf, size_t len, const char *name,
                  const struct dw1000_probe_rxoff_read *r)
{
    if (!r->read)
        return (size_t)snprintf(buf, len, " %s_us=- %s_pmsc=- "
                                "%s_temp_cdeg=- %s_vbat_mv=-",
                                name, name, name, name);
    return (size_t)snprintf(buf, len, " %s_us=%lu %s_pmsc=%u "
                            "%s_temp_cdeg=%d %s_vbat_mv=%u",
                            name, (unsigned long)r->after_us,
                            name, (unsigned)r->pmsc,
                            name, (int)r->temp, name, (unsigned)r->vbat);
}

size_t
dw1000_probe_rxoff_format(char *buf, size_t len,
                          const struct dw1000_probe_rxoff *r,
                          const struct dw1000_probe_origin *origin)
{
    static const uint32_t delays[] = DW1000_PROBE_RXOFF_DELAYS_US;
    char   part[128];
    size_t n;

    _Static_assert(sizeof(delays) / sizeof(delays[0]) ==
                   DW1000_PROBE_RXOFF_DELAYS,
                   "one delay per off read");

    n = (size_t)snprintf(buf, len, "RXOFF rep=%lu", (unsigned long)r->rep);
    (void)rxoff_read_format(part, sizeof(part), "on", &r->on);
    n += (size_t)snprintf(n < len ? buf + n : NULL, n < len ? len - n : 0,
                          "%s", part);
    for (unsigned i = 0; i < DW1000_PROBE_RXOFF_DELAYS; i++) {
        char name[16];

        if (i + 1 == DW1000_PROBE_RXOFF_DELAYS)
            snprintf(name, sizeof(name), "ref");
        else
            snprintf(name, sizeof(name), "off%lu", (unsigned long)delays[i]);
        (void)rxoff_read_format(part, sizeof(part), name, &r->off[i]);
        n += (size_t)snprintf(n < len ? buf + n : NULL,
                              n < len ? len - n : 0, "%s", part);
    }
    n += (size_t)snprintf(n < len ? buf + n : NULL, n < len ? len - n : 0,
        " node=%s role=" DW1000_PROBE_ROLE_FMT " run=%s",
        fmt_str(origin->node), DW1000_PROBE_ROLE_ARGS(origin->role),
        fmt_str(origin->run));
    return n;
}

uint32_t
dw1000_probe_rank(uint32_t n, unsigned pct)
{
    return (uint32_t)(((uint64_t)n * pct + 99) / 100);
}

size_t
dw1000_probe_rearm_format(char *buf, size_t len,
		  const struct dw1000_probe_rearm *r,
		  const struct dw1000_probe_origin *origin)
{
    return (size_t)snprintf(buf, len,
	"REARM n=%lu min_us=%lu median_us=%lu p99_us=%lu max_us=%lu"
	" over=%lu other=%lu node=%s role=" DW1000_PROBE_ROLE_FMT " run=%s",
	(unsigned long)r->n, (unsigned long)r->min_us,
	(unsigned long)r->median_us, (unsigned long)r->p99_us,
	(unsigned long)r->max_us, (unsigned long)r->over,
	(unsigned long)r->other, fmt_str(origin->node),
	DW1000_PROBE_ROLE_ARGS(origin->role),
	fmt_str(origin->run));
}

size_t
dw1000_probe_temp_rx_format(char *buf, size_t len,
		  uint32_t elapsed_ds, int16_t temp, uint16_t vbat,
		  const struct dw1000_probe_rx_progress *rx,
		  const struct dw1000_probe_origin *origin)
{
    /* The progress keys go before the origin, which stays last as it is
       on every other line. */
    return (size_t)snprintf(buf, len,
	"TEMP elapsed_s=%u.%u temp_cdeg=%d vbat_mv=%u"
	" rx_frames=%lu rx_rejected=%lu rx_overruns=%lu"
	" state=%s sys_state=0x%08lx sys_status=0x%08lx"
	" node=%s role=" DW1000_PROBE_ROLE_FMT " run=%s",
	(unsigned)(elapsed_ds / 10), (unsigned)(elapsed_ds % 10),
	(int)temp, (unsigned)vbat,
	(unsigned long)rx->frames,
	(unsigned long)rx->rejected,
	(unsigned long)rx->overruns,
	fmt_str(rx->state),
	(unsigned long)rx->sys_state,
	(unsigned long)rx->sys_status,
	fmt_str(origin->node),
	DW1000_PROBE_ROLE_ARGS(origin->role),
	fmt_str(origin->run));
}

/** @} */


/*======================================================================*/
/* The trailer                                                          */
/*======================================================================*/

uint32_t
dw1000_probe_crc32(const void *data, size_t len)
{
    const uint8_t *p   = data;
    uint32_t       crc = 0xFFFFFFFFu;

    for (size_t i = 0; i < len; i++) {
        crc ^= p[i];
        for (int b = 0; b < 8; b++)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

size_t
dw1000_probe_trailer_format(char *buf, size_t len, uint32_t ln,
                            const char *line)
{
    const int n = snprintf(buf, len, "*%" PRIu32 ":%08" PRIx32, ln,
                           dw1000_probe_crc32(line, strlen(line)));

    return n < 0 ? 0 : (size_t)n;
}
