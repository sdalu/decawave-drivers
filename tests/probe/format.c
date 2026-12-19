/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Stage 0 of the probe: the format is provable with no chip, no driver
 * and no radio, which is the whole point of keeping probe/include/probe/
 * free of <dw1000/dw1000.h>. This links only probe/src (role and record)
 * and port/emulation, and checks:
 *
 *  - the complete TWR line, byte for byte, against the jig in the brief;
 *  - that a cleared DW1000_PROBE_F_* bit prints '-' and nothing else moves;
 *  - that each field alone prints its own value under its own key, and
 *    every other optional field '-';
 *  - the sign/magnitude split for negative tenths-of-a-mm distances;
 *  - the raw time tracking registers, RXTOFS signed and RXTTCKI
 *    unsigned, at their extremes, beside init_ttck_ppm;
 *  - NULL and empty origin strings, both printing '-';
 *  - every status and role name, canonical and out of range;
 *  - dw1000_probe_role_lookup()'s round trip and its rejections;
 *  - dw1000_probe_pack_power()'s rounding, clamp and non-finite rejection;
 *  - that a too-small buffer reports the untruncated length and writes
 *    nothing past it;
 *  - the STATS, READY and TEMP lines, the reception account on STATS
 *    and the rx role's progress on TEMP included;
 *  - the CIR line: the whole accumulator byte for byte against its
 *    base64, the padding by RFC 4648's vectors, a lost CIR, the frame
 *    names, the widest line and a cut one;
 *  - dw1000_probe_distances(): no-drift, drift (single-sided, symmetric
 *    and Neirynck disagreeing by the stated amounts), the 40-bit counter
 *    wrap, single-sided only, a missing instant, the four intervals
 *    summing to zero, and an estimate past int32_t left absent;
 *  - dw1000_probe_exchange_name(), canonical and out of range;
 *  - the settle rule (<dw1000/probe/settle.h>): which parameters it
 *    refuses, a still die settling on the fourth window, a die
 *    dithering a whole LSB between readings settling all the same, a
 *    steady climb that a neighbour-to-neighbour test would have passed
 *    giving up instead, the threshold being strict, the rounding of a
 *    negative mean, and the SETTLE line byte for byte.
 *
 * One line per case; a failing case says why on its own line. Run by
 * tests/tests-probe.sh.
 */

#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <dw1000/probe/osal.h>
#include <dw1000/probe/record.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/settle.h>

#include "../common/check.h"


/*----------------------------------------------------------------------*/
/* 1. The complete record, byte for byte                                */
/*----------------------------------------------------------------------*/

static const char *
case_complete_record(void)
{
    static const char expected[] =
	"TWR seq=7 t_sp=1000000 t_rp=2000000 t_sr=3000000 t_rr=4000000"
	" t_sf=5000000 t_rf=6000000 sym_mm=362.5 asym_mm=-12.5"
	" resp_temp=2537 resp_vbat=3300 init_temp=-150 init_vbat=3280"
	" resp_rx=8825 resp_fp=9012 init_rx=8790 init_fp=8955"
	" exchange=ds ss_mm=1032.2"
	" init_ttck_ppm=-1.234 init_rxtofs=41 init_rxttcki=33292288"
	" init_carint_ppm=0.005 init_ivl_ppm=0.021"
	" resp_rxpacc=1021 resp_rxpacc_nosat=1022 resp_fp_index=48000"
	" resp_fp_ampl1=12001 resp_fp_ampl2=12002 resp_fp_ampl3=12003"
	" resp_std_noise=61 resp_cir_pwr=23001"
	" init_rxpacc=993 init_rxpacc_nosat=994 init_fp_index=47900"
	" init_fp_ampl1=11001 init_fp_ampl2=11002 init_fp_ampl3=11003"
	" init_std_noise=59 init_cir_pwr=22001"
	" resp_max_noise=3001 init_max_noise=3002"
	" resp_die_pmsc=5 init_die_pmsc=1"
	" xseq=4100 reply=lead reply_us=8000"
	" status=ok node=D4 role=twr end=resp run=r1";
    struct dw1000_probe_record r = {
	.seq = 7, .status = DW1000_PROBE_STATUS_OK, .present = DW1000_PROBE_F_ALL,
	.t_sp = 1000000, .t_rp = 2000000, .t_sr = 3000000,
	.t_rr = 4000000, .t_sf = 5000000, .t_rf = 6000000,
	.exchange = DW1000_PROBE_EXCHANGE_DS,
	.ss_dmm = 10322, .sym_dmm = 3625, .asym_dmm = -125,
	.resp_temp = 2537, .resp_vbat = 3300,
	.init_temp = -150, .init_vbat = 3280,
	.resp_rx = 8825, .resp_fp = 9012,
	.init_rx = 8790, .init_fp = 8955,
	.init_ttck_ppb = -1234, .init_carint_ppb = 5, .init_ivl_ppb = 21,
	.init_rxtofs = 41, .init_rxttcki = 33292288,
	.resp_rxpacc = 1021, .resp_rxpacc_nosat = 1022,
	.resp_fp_index = 48000, .resp_fp_ampl1 = 12001,
	.resp_fp_ampl2 = 12002, .resp_fp_ampl3 = 12003,
	.resp_std_noise = 61, .resp_cir_pwr = 23001,
	.init_rxpacc = 993, .init_rxpacc_nosat = 994,
	.init_fp_index = 47900, .init_fp_ampl1 = 11001,
	.init_fp_ampl2 = 11002, .init_fp_ampl3 = 11003,
	.init_std_noise = 59, .init_cir_pwr = 22001,
	.resp_max_noise = 3001, .init_max_noise = 3002,
	.resp_die_pmsc = 5, .init_die_pmsc = 1,
	.xseq = 4100,
	.reply = DW1000_PROBE_REPLY_LEAD, .reply_us = 8000,
    };
    struct dw1000_probe_origin o = {
	.node = "D4", .role = DW1000_PROBE_ROLE_TWR_RESP, .run = "r1",
    };
    char buf[DW1000_PROBE_RECORD_MAX];
    size_t n;

    n = dw1000_probe_record_format(buf, sizeof(buf), &r, &o);
    if (n != strlen(expected))
	return REASON("length %zu, want %zu", n, strlen(expected));
    if (strcmp(buf, expected) != 0)
	return REASON("got '%s'", buf);

    /* The other two modes: `wait` with its value, `immediate` with none,
     * whatever the member holds. */
    r.reply = DW1000_PROBE_REPLY_WAIT;
    dw1000_probe_record_format(buf, sizeof(buf), &r, &o);
    if (strstr(buf, " xseq=4100 reply=wait reply_us=8000 status=ok ") == NULL)
	return REASON("wait: got '%s'", buf);
    r.reply = DW1000_PROBE_REPLY_IMMEDIATE;
    dw1000_probe_record_format(buf, sizeof(buf), &r, &o);
    if (strstr(buf, " xseq=4100 reply=immediate reply_us=- status=ok ") ==
	NULL)
	return REASON("immediate: got '%s'", buf);
    if (strcmp(dw1000_probe_reply_name(DW1000_PROBE_REPLY__COUNT),
	       "invalid") != 0)
	return "reply __COUNT should be 'invalid'";
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 2. A cleared bit prints '-'                                          */
/*----------------------------------------------------------------------*/

/* The line with the value of the one field `name` replaced by `value`.
 * Returns false when the field is not there. */
static bool
line_with_value(char *dst, size_t cap, const char *full, const char *name,
		const char *value)
{
    char key[40];
    const char *at, *end;
    int k = snprintf(key, sizeof(key), " %s=", name);

    if (k < 0 || (size_t)k >= sizeof(key))
	return false;
    at = strstr(full, key);
    if (at == NULL)
	return false;
    at += k;
    end = strchr(at, ' ');
    if (end == NULL)
	return false;
    return snprintf(dst, cap, "%.*s%s%s", (int)(at - full), full, value, end)
	    < (int)cap;
}

/* The line with the one field `name` replaced by '-': the whole line a
 * cleared bit must produce. */
static bool
line_with_dash(char *dst, size_t cap, const char *full, const char *name)
{
    return line_with_value(dst, cap, full, name, "-");
}

static const char *
case_cleared_bits(void)
{
    struct dw1000_probe_record base = {
	.seq = 7, .status = DW1000_PROBE_STATUS_OK, .present = DW1000_PROBE_F_ALL,
	.t_sp = 1000000, .t_rp = 2000000, .t_sr = 3000000,
	.t_rr = 4000000, .t_sf = 5000000, .t_rf = 6000000,
	.exchange = DW1000_PROBE_EXCHANGE_DS,
	.ss_dmm = 10322, .sym_dmm = 3625, .asym_dmm = -125,
	.resp_temp = 2537, .resp_vbat = 3300,
	.init_temp = -150, .init_vbat = 3280,
	.resp_rx = 8825, .resp_fp = 9012,
	.init_rx = 8790, .init_fp = 8955,
	.init_ttck_ppb = -1234, .init_carint_ppb = 5, .init_ivl_ppb = 21,
	.init_rxtofs = 41, .init_rxttcki = 33292288,
	.resp_rxpacc = 1021, .resp_rxpacc_nosat = 1022,
	.resp_fp_index = 48000, .resp_fp_ampl1 = 12001,
	.resp_fp_ampl2 = 12002, .resp_fp_ampl3 = 12003,
	.resp_std_noise = 61, .resp_cir_pwr = 23001,
	.init_rxpacc = 993, .init_rxpacc_nosat = 994,
	.init_fp_index = 47900, .init_fp_ampl1 = 11001,
	.init_fp_ampl2 = 11002, .init_fp_ampl3 = 11003,
	.init_std_noise = 59, .init_cir_pwr = 22001,
	.resp_max_noise = 3001, .init_max_noise = 3002,
	.resp_die_pmsc = 5, .init_die_pmsc = 1,
	.reply = DW1000_PROBE_REPLY_LEAD, .reply_us = 8000,
    };
    struct dw1000_probe_origin o = {
	.node = "D4", .role = DW1000_PROBE_ROLE_TWR_RESP, .run = "r1",
    };
    /* One row per bit of DW1000_PROBE_F_ALL but DW1000_PROBE_F_REPLY,
     * which clears two fields and is asked after the loop; the names are
     * the field names
     * on the line. A name that ends another ("sym_mm" in "asym_mm") is
     * found by its leading space. */
    static const struct { uint64_t bit; const char *name; } t[] = {
	{ DW1000_PROBE_F_T_SP,        "t_sp"            },
	{ DW1000_PROBE_F_T_RP,        "t_rp"            },
	{ DW1000_PROBE_F_T_SR,        "t_sr"            },
	{ DW1000_PROBE_F_T_RR,        "t_rr"            },
	{ DW1000_PROBE_F_T_SF,        "t_sf"            },
	{ DW1000_PROBE_F_T_RF,        "t_rf"            },
	{ DW1000_PROBE_F_SYM,         "sym_mm"          },
	{ DW1000_PROBE_F_ASYM,        "asym_mm"         },
	{ DW1000_PROBE_F_RESP_TEMP,   "resp_temp"       },
	{ DW1000_PROBE_F_RESP_VBAT,   "resp_vbat"       },
	{ DW1000_PROBE_F_INIT_TEMP,   "init_temp"       },
	{ DW1000_PROBE_F_INIT_VBAT,   "init_vbat"       },
	{ DW1000_PROBE_F_RESP_RX,     "resp_rx"         },
	{ DW1000_PROBE_F_RESP_FP,     "resp_fp"         },
	{ DW1000_PROBE_F_INIT_RX,     "init_rx"         },
	{ DW1000_PROBE_F_INIT_FP,     "init_fp"         },
	{ DW1000_PROBE_F_SS,          "ss_mm"           },
	{ DW1000_PROBE_F_INIT_TTCK,   "init_ttck_ppm"   },
	{ DW1000_PROBE_F_INIT_RXTOFS, "init_rxtofs"     },
	{ DW1000_PROBE_F_INIT_RXTTCKI, "init_rxttcki"   },
	{ DW1000_PROBE_F_INIT_CARINT, "init_carint_ppm" },
	{ DW1000_PROBE_F_INIT_IVL,    "init_ivl_ppm"    },
	{ DW1000_PROBE_F_RESP_RXPACC,       "resp_rxpacc"       },
	{ DW1000_PROBE_F_RESP_RXPACC_NOSAT, "resp_rxpacc_nosat" },
	{ DW1000_PROBE_F_RESP_FP_INDEX,     "resp_fp_index"     },
	{ DW1000_PROBE_F_RESP_FP_AMPL1,     "resp_fp_ampl1"     },
	{ DW1000_PROBE_F_RESP_FP_AMPL2,     "resp_fp_ampl2"     },
	{ DW1000_PROBE_F_RESP_FP_AMPL3,     "resp_fp_ampl3"     },
	{ DW1000_PROBE_F_RESP_STD_NOISE,    "resp_std_noise"    },
	{ DW1000_PROBE_F_RESP_CIR_PWR,      "resp_cir_pwr"      },
	{ DW1000_PROBE_F_INIT_RXPACC,       "init_rxpacc"       },
	{ DW1000_PROBE_F_INIT_RXPACC_NOSAT, "init_rxpacc_nosat" },
	{ DW1000_PROBE_F_INIT_FP_INDEX,     "init_fp_index"     },
	{ DW1000_PROBE_F_INIT_FP_AMPL1,     "init_fp_ampl1"     },
	{ DW1000_PROBE_F_INIT_FP_AMPL2,     "init_fp_ampl2"     },
	{ DW1000_PROBE_F_INIT_FP_AMPL3,     "init_fp_ampl3"     },
	{ DW1000_PROBE_F_INIT_STD_NOISE,    "init_std_noise"    },
	{ DW1000_PROBE_F_INIT_CIR_PWR,      "init_cir_pwr"      },
	{ DW1000_PROBE_F_RESP_MAX_NOISE,    "resp_max_noise"    },
	{ DW1000_PROBE_F_INIT_MAX_NOISE,    "init_max_noise"    },
	{ DW1000_PROBE_F_RESP_DIE_PMSC,     "resp_die_pmsc"     },
	{ DW1000_PROBE_F_INIT_DIE_PMSC,     "init_die_pmsc"     },
    };
    char full[DW1000_PROBE_RECORD_MAX];
    char want[DW1000_PROBE_RECORD_MAX];
    char buf[DW1000_PROBE_RECORD_MAX];
    uint64_t seen = 0;
    size_t i;

    dw1000_probe_record_format(full, sizeof(full), &base, &o);
    for (i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
	struct dw1000_probe_record r = base;

	seen |= t[i].bit;
	if (!line_with_dash(want, sizeof(want), full, t[i].name))
	    return REASON("field '%s' not in '%s'", t[i].name, full);
	r.present = DW1000_PROBE_F_ALL & ~t[i].bit;
	dw1000_probe_record_format(buf, sizeof(buf), &r, &o);
	if (strcmp(buf, want) != 0)
	    return REASON("clearing 0x%" PRIx64 ": got '%s', want '%s'",
			  t[i].bit, buf, want);
    }
    {
	struct dw1000_probe_record r = base;
	char half[DW1000_PROBE_RECORD_MAX];

	seen |= DW1000_PROBE_F_REPLY;
	if (!line_with_dash(half, sizeof(half), full, "reply") ||
	    !line_with_dash(want, sizeof(want), half, "reply_us"))
	    return REASON("reply fields not in '%s'", full);
	r.present = DW1000_PROBE_F_ALL & ~DW1000_PROBE_F_REPLY;
	dw1000_probe_record_format(buf, sizeof(buf), &r, &o);
	if (strcmp(buf, want) != 0)
	    return REASON("clearing the reply: got '%s', want '%s'",
			  buf, want);
    }
    if (seen != DW1000_PROBE_F_ALL)
	return REASON("table covers 0x%" PRIx64 ", DW1000_PROBE_F_ALL is"
		      " 0x%" PRIx64, seen, (uint64_t)DW1000_PROBE_F_ALL);
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 2b. Each field alone                                                 */
/*----------------------------------------------------------------------*/

/* Every member holds a value no other member holds, so a row of the
 * formatter's table with the wrong bit or the wrong member prints a
 * value, or a '-', somewhere this case does not expect it. */
static const char *
case_each_field_alone(void)
{
    static const char none[] =
	"TWR seq=7 t_sp=- t_rp=- t_sr=- t_rr=- t_sf=- t_rf=-"
	" sym_mm=- asym_mm=-"
	" resp_temp=- resp_vbat=- init_temp=- init_vbat=-"
	" resp_rx=- resp_fp=- init_rx=- init_fp=-"
	" exchange=ds ss_mm=-"
	" init_ttck_ppm=- init_rxtofs=- init_rxttcki=-"
	" init_carint_ppm=- init_ivl_ppm=-"
	" resp_rxpacc=- resp_rxpacc_nosat=- resp_fp_index=-"
	" resp_fp_ampl1=- resp_fp_ampl2=- resp_fp_ampl3=-"
	" resp_std_noise=- resp_cir_pwr=-"
	" init_rxpacc=- init_rxpacc_nosat=- init_fp_index=-"
	" init_fp_ampl1=- init_fp_ampl2=- init_fp_ampl3=-"
	" init_std_noise=- init_cir_pwr=-"
	" resp_max_noise=- init_max_noise=-"
	" resp_die_pmsc=- init_die_pmsc=-"
	" xseq=4100 reply=- reply_us=-"
	" status=no-final node=D4 role=twr end=init run=r1";
    const struct dw1000_probe_record base = {
	.seq = 7, .status = DW1000_PROBE_STATUS_NO_FINAL,
	.t_sp = 1000001, .t_rp = 2000002, .t_sr = 3000003,
	.t_rr = 4000004, .t_sf = 5000005, .t_rf = 6000006,
	.exchange = DW1000_PROBE_EXCHANGE_DS,
	.ss_dmm = 10322, .sym_dmm = 3625, .asym_dmm = -125,
	.resp_temp = 2537, .resp_vbat = 3300,
	.init_temp = -150, .init_vbat = 3280,
	.resp_rx = 8825, .resp_fp = 9012,
	.init_rx = 8790, .init_fp = 8955,
	.init_ttck_ppb = -1234, .init_carint_ppb = 5, .init_ivl_ppb = 21,
	.init_rxtofs = -4142, .init_rxttcki = 33292288,
	.resp_rxpacc = 1021, .resp_rxpacc_nosat = 1022,
	.resp_fp_index = 48000, .resp_fp_ampl1 = 12001,
	.resp_fp_ampl2 = 12002, .resp_fp_ampl3 = 12003,
	.resp_std_noise = 61, .resp_cir_pwr = 23001,
	.init_rxpacc = 993, .init_rxpacc_nosat = 994,
	.init_fp_index = 47900, .init_fp_ampl1 = 11001,
	.init_fp_ampl2 = 11002, .init_fp_ampl3 = 11003,
	.init_std_noise = 59, .init_cir_pwr = 22001,
	.resp_max_noise = 3001, .init_max_noise = 3002,
	.resp_die_pmsc = 5, .init_die_pmsc = 1,
	.xseq = 4100,
	.reply = DW1000_PROBE_REPLY_WAIT, .reply_us = 7001,
    };
    const struct dw1000_probe_origin o = {
	.node = "D4", .role = DW1000_PROBE_ROLE_TWR_INIT, .run = "r1",
    };
    static const struct {
	uint64_t bit; const char *name; const char *value;
    } t[] = {
	{ DW1000_PROBE_F_T_SP,              "t_sp",              "1000001" },
	{ DW1000_PROBE_F_T_RP,              "t_rp",              "2000002" },
	{ DW1000_PROBE_F_T_SR,              "t_sr",              "3000003" },
	{ DW1000_PROBE_F_T_RR,              "t_rr",              "4000004" },
	{ DW1000_PROBE_F_T_SF,              "t_sf",              "5000005" },
	{ DW1000_PROBE_F_T_RF,              "t_rf",              "6000006" },
	{ DW1000_PROBE_F_SYM,               "sym_mm",            "362.5"   },
	{ DW1000_PROBE_F_ASYM,              "asym_mm",           "-12.5"   },
	{ DW1000_PROBE_F_RESP_TEMP,         "resp_temp",         "2537"    },
	{ DW1000_PROBE_F_RESP_VBAT,         "resp_vbat",         "3300"    },
	{ DW1000_PROBE_F_INIT_TEMP,         "init_temp",         "-150"    },
	{ DW1000_PROBE_F_INIT_VBAT,         "init_vbat",         "3280"    },
	{ DW1000_PROBE_F_RESP_RX,           "resp_rx",           "8825"    },
	{ DW1000_PROBE_F_RESP_FP,           "resp_fp",           "9012"    },
	{ DW1000_PROBE_F_INIT_RX,           "init_rx",           "8790"    },
	{ DW1000_PROBE_F_INIT_FP,           "init_fp",           "8955"    },
	{ DW1000_PROBE_F_SS,                "ss_mm",             "1032.2"  },
	{ DW1000_PROBE_F_INIT_TTCK,         "init_ttck_ppm",     "-1.234"  },
	{ DW1000_PROBE_F_INIT_RXTOFS,       "init_rxtofs",       "-4142"   },
	{ DW1000_PROBE_F_INIT_RXTTCKI,      "init_rxttcki",      "33292288"},
	{ DW1000_PROBE_F_INIT_CARINT,       "init_carint_ppm",   "0.005"   },
	{ DW1000_PROBE_F_INIT_IVL,          "init_ivl_ppm",      "0.021"   },
	{ DW1000_PROBE_F_RESP_RXPACC,       "resp_rxpacc",       "1021"    },
	{ DW1000_PROBE_F_RESP_RXPACC_NOSAT, "resp_rxpacc_nosat", "1022"    },
	{ DW1000_PROBE_F_RESP_FP_INDEX,     "resp_fp_index",     "48000"   },
	{ DW1000_PROBE_F_RESP_FP_AMPL1,     "resp_fp_ampl1",     "12001"   },
	{ DW1000_PROBE_F_RESP_FP_AMPL2,     "resp_fp_ampl2",     "12002"   },
	{ DW1000_PROBE_F_RESP_FP_AMPL3,     "resp_fp_ampl3",     "12003"   },
	{ DW1000_PROBE_F_RESP_STD_NOISE,    "resp_std_noise",    "61"      },
	{ DW1000_PROBE_F_RESP_CIR_PWR,      "resp_cir_pwr",      "23001"   },
	{ DW1000_PROBE_F_INIT_RXPACC,       "init_rxpacc",       "993"     },
	{ DW1000_PROBE_F_INIT_RXPACC_NOSAT, "init_rxpacc_nosat", "994"     },
	{ DW1000_PROBE_F_INIT_FP_INDEX,     "init_fp_index",     "47900"   },
	{ DW1000_PROBE_F_INIT_FP_AMPL1,     "init_fp_ampl1",     "11001"   },
	{ DW1000_PROBE_F_INIT_FP_AMPL2,     "init_fp_ampl2",     "11002"   },
	{ DW1000_PROBE_F_INIT_FP_AMPL3,     "init_fp_ampl3",     "11003"   },
	{ DW1000_PROBE_F_INIT_STD_NOISE,    "init_std_noise",    "59"      },
	{ DW1000_PROBE_F_INIT_CIR_PWR,      "init_cir_pwr",      "22001"   },
	{ DW1000_PROBE_F_RESP_MAX_NOISE,    "resp_max_noise",    "3001"    },
	{ DW1000_PROBE_F_INIT_MAX_NOISE,    "init_max_noise",    "3002"    },
	{ DW1000_PROBE_F_RESP_DIE_PMSC,     "resp_die_pmsc",     "5"       },
	{ DW1000_PROBE_F_INIT_DIE_PMSC,     "init_die_pmsc",     "1"       },
    };
    char want[DW1000_PROBE_RECORD_MAX];
    char buf[DW1000_PROBE_RECORD_MAX];
    struct dw1000_probe_record r = base;
    uint64_t seen = 0;
    size_t i;

    r.present = 0;
    dw1000_probe_record_format(buf, sizeof(buf), &r, &o);
    if (strcmp(buf, none) != 0)
	return REASON("nothing present: got '%s'", buf);
    for (i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
	seen |= t[i].bit;
	if (!line_with_value(want, sizeof(want), none, t[i].name, t[i].value))
	    return REASON("field '%s' not in the line", t[i].name);
	r.present = t[i].bit;
	dw1000_probe_record_format(buf, sizeof(buf), &r, &o);
	if (strcmp(buf, want) != 0)
	    return REASON("%s alone: got '%s'", t[i].name, buf);
    }
    {
	char half[DW1000_PROBE_RECORD_MAX];

	seen |= DW1000_PROBE_F_REPLY;
	if (!line_with_value(half, sizeof(half), none, "reply", "wait") ||
	    !line_with_value(want, sizeof(want), half, "reply_us", "7001"))
	    return REASON("reply fields not in the line");
	r.present = DW1000_PROBE_F_REPLY;
	dw1000_probe_record_format(buf, sizeof(buf), &r, &o);
	if (strcmp(buf, want) != 0)
	    return REASON("the reply alone: got '%s'", buf);
    }
    if (seen != DW1000_PROBE_F_ALL)
	return REASON("table covers 0x%" PRIx64 ", DW1000_PROBE_F_ALL is"
		      " 0x%" PRIx64, seen, (uint64_t)DW1000_PROBE_F_ALL);
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 3. Negative distances                                                */
/*----------------------------------------------------------------------*/

static const char *
case_negative_distances(void)
{
    static const struct { int32_t v; const char *want; } t[] = {
	{ -125, "-12.5" },
	{ -5,   "-0.5"  },
	{ 0,    "0.0"   },
    };
    struct dw1000_probe_record r = { .status = DW1000_PROBE_STATUS_OK, .present = DW1000_PROBE_F_SYM };
    struct dw1000_probe_origin o = { .node = "N", .role = DW1000_PROBE_ROLE_TWR_RESP, .run = "r" };
    char buf[DW1000_PROBE_RECORD_MAX];
    char needle[64];
    size_t i;

    for (i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
	r.sym_dmm = t[i].v;
	dw1000_probe_record_format(buf, sizeof(buf), &r, &o);
	/* asym is absent throughout, so the value ends unambiguously at
	 * " asym_mm=-".
	 */
	snprintf(needle, sizeof(needle), " sym_mm=%s asym_mm=-", t[i].want);
	if (strstr(buf, needle) == NULL)
	    return REASON("sym_dmm=%d: '%s' not in '%s'",
			  t[i].v, needle, buf);
    }
    return NULL;
}


/* The clock offsets: parts per billion printed as ppm with three
 * decimals, the sign taken once off the whole value as for tenths.
 */
static const char *
case_clock_offsets(void)
{
    static const struct { int32_t v; const char *want; } t[] = {
	{ -1234,   "-1.234"  },
	{ -5,      "-0.005"  },
	{ 0,       "0.000"   },
	{ 20000,   "20.000"  },
	{ INT32_MIN, "-2147483.648" },
    };
    struct dw1000_probe_record r = {
	.status = DW1000_PROBE_STATUS_OK,
	.present = DW1000_PROBE_F_INIT_TTCK,
    };
    struct dw1000_probe_origin o = { .node = "N", .role = DW1000_PROBE_ROLE_TWR_INIT, .run = "r" };
    char buf[DW1000_PROBE_RECORD_MAX];
    char needle[64];
    size_t i;

    for (i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
	r.init_ttck_ppb = t[i].v;
	dw1000_probe_record_format(buf, sizeof(buf), &r, &o);
	/* The raw registers are absent throughout, so the value ends
	 * unambiguously at " init_rxtofs=-".
	 */
	snprintf(needle, sizeof(needle),
		 " init_ttck_ppm=%s init_rxtofs=-", t[i].want);
	if (strstr(buf, needle) == NULL)
	    return REASON("init_ttck_ppb=%d: '%s' not in '%s'",
			  (int)t[i].v, needle, buf);
    }
    return NULL;
}

/* The two raw time tracking registers: RXTOFS signed as the driver
 * sign-extends it, its 19-bit extremes included, RXTTCKI unsigned to
 * its 32-bit top, both as plain integers beside init_ttck_ppm.
 */
static const char *
case_time_tracking_raw(void)
{
    static const struct {
	int32_t tofs; uint32_t ttcki; const char *want;
    } t[] = {
	{ -262144, 33292288,   " init_rxtofs=-262144 init_rxttcki=33292288 " },
	{ 262143,  32505856,   " init_rxtofs=262143 init_rxttcki=32505856 "  },
	{ -1,      1,          " init_rxtofs=-1 init_rxttcki=1 "             },
	{ 0,       0,          " init_rxtofs=0 init_rxttcki=0 "              },
	{ 0,       UINT32_MAX, " init_rxtofs=0 init_rxttcki=4294967295 "     },
    };
    struct dw1000_probe_record r = {
	.status = DW1000_PROBE_STATUS_OK,
	.present = DW1000_PROBE_F_INIT_RXTOFS | DW1000_PROBE_F_INIT_RXTTCKI,
    };
    struct dw1000_probe_origin o = { .node = "N", .role = DW1000_PROBE_ROLE_TWR_INIT, .run = "r" };
    char buf[DW1000_PROBE_RECORD_MAX];
    size_t i;

    for (i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
	r.init_rxtofs  = t[i].tofs;
	r.init_rxttcki = t[i].ttcki;
	dw1000_probe_record_format(buf, sizeof(buf), &r, &o);
	if (strstr(buf, t[i].want) == NULL)
	    return REASON("rxtofs=%" PRId32 " rxttcki=%" PRIu32
			  ": '%s' not in '%s'", t[i].tofs, t[i].ttcki,
			  t[i].want, buf);
	/* Beside init_ttck_ppm, which they are the operands of. */
	if (strstr(buf, " init_ttck_ppm=- init_rxtofs=") == NULL)
	    return REASON("not beside init_ttck_ppm: '%s'", buf);
    }
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 4. NULL and empty origin strings                                     */
/*----------------------------------------------------------------------*/

static const char *
case_null_and_empty_origin(void)
{
    struct dw1000_probe_origin null_o  = { .node = NULL, .role = DW1000_PROBE_ROLE_RX, .run = NULL };
    struct dw1000_probe_origin empty_o = { .node = "",   .role = DW1000_PROBE_ROLE_RX, .run = "" };
    char buf[128];

    dw1000_probe_ready_format(buf, sizeof(buf), &null_o);
    if (strcmp(buf, "READY node=- role=rx run=-") != 0)
	return REASON("NULL node/run: got '%s'", buf);

    dw1000_probe_ready_format(buf, sizeof(buf), &empty_o);
    if (strcmp(buf, "READY node=- role=rx run=-") != 0)
	return REASON("empty node/run: got '%s'", buf);

    return NULL;
}


/*----------------------------------------------------------------------*/
/* 5. Every status and role name, including out of range                */
/*----------------------------------------------------------------------*/

/* The enum in the order of precedence, first match wins: the first link
 * of the chain that failed, then the arithmetic, then ok. Every name is
 * ok, a no- (a frame or an instant did not leave or arrive) or a bad-
 * (everything arrived, the arithmetic failed). */
static const char *
case_status_names(void)
{
    static const char *want[] = {
	"no-poll", "no-response", "no-final", "no-report", "no-t-rf",
	"bad-distance", "ok",
    };
    size_t i;
    const char *got;

    if (sizeof(want) / sizeof(want[0]) != DW1000_PROBE_STATUS__COUNT)
	return REASON("%d statuses, want %zu", DW1000_PROBE_STATUS__COUNT,
		      sizeof(want) / sizeof(want[0]));
    for (i = 0; i < sizeof(want) / sizeof(want[0]); i++) {
	got = dw1000_probe_status_name((dw1000_probe_status_t)i);
	if (strcmp(got, want[i]) != 0)
	    return REASON("status %zu: got '%s', want '%s'", i, got, want[i]);
	if (strcmp(got, "ok") != 0 && strncmp(got, "no-", 3) != 0 &&
	    strncmp(got, "bad-", 4) != 0)
	    return REASON("status %zu: '%s' is not ok, no- or bad-", i, got);
    }
    if (strcmp(dw1000_probe_status_name(DW1000_PROBE_STATUS__COUNT), "invalid") != 0)
	return "status __COUNT should be 'invalid'";
    if (strcmp(dw1000_probe_status_name((dw1000_probe_status_t)999), "invalid") != 0)
	return "status 999 should be 'invalid'";
    return NULL;
}

static const char *
case_role_names(void)
{
    static const char *want[] = {
	"twr", "twr", "tx", "rx", "temperature", "seq", "seq",
	"spitime", "check", "rxclear", "dsend",
    };
    static const char *const want_end[] = {
	"init", "resp", NULL, NULL, NULL, "send", "receive", NULL, NULL,
	NULL, NULL,
    };
    size_t i;
    const char *got, *end;

    for (i = 0; i < sizeof(want) / sizeof(want[0]); i++) {
	got = dw1000_probe_role_name((dw1000_probe_role_t)i);
	if (strcmp(got, want[i]) != 0)
	    return REASON("role %zu: got '%s', want '%s'", i, got, want[i]);
	end = dw1000_probe_role_end((dw1000_probe_role_t)i);
	if ((end == NULL) != (want_end[i] == NULL) ||
	    (end != NULL && strcmp(end, want_end[i]) != 0))
	    return REASON("role %zu: end '%s', want '%s'", i,
			  end ? end : "(null)",
			  want_end[i] ? want_end[i] : "(null)");
    }
    if (dw1000_probe_role_end(DW1000_PROBE_ROLE__COUNT) != NULL ||
	dw1000_probe_role_end((dw1000_probe_role_t)999) != NULL)
	return "an out-of-range role should have no end";
    if (strcmp(dw1000_probe_role_name(DW1000_PROBE_ROLE__COUNT), "invalid") != 0)
	return "role __COUNT should be 'invalid'";
    if (strcmp(dw1000_probe_role_name((dw1000_probe_role_t)999), "invalid") != 0)
	return "role 999 should be 'invalid'";
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 6. dw1000_probe_role_lookup()                                               */
/*----------------------------------------------------------------------*/

static const char *
case_role_lookup(void)
{
    size_t i;
    dw1000_probe_role_t r;

    for (i = 0; i < DW1000_PROBE_ROLE__COUNT; i++) {
	const char *name = dw1000_probe_role_name((dw1000_probe_role_t)i);
	const char *end  = dw1000_probe_role_end((dw1000_probe_role_t)i);
	if (!dw1000_probe_role_lookup(name, end, &r))
	    return REASON("lookup('%s', '%s') failed", name,
			  end ? end : "(null)");
	if (r != (dw1000_probe_role_t)i)
	    return REASON("lookup('%s', '%s') gave %d, want %zu",
			  name, end ? end : "(null)", (int)r, i);
    }
    if (dw1000_probe_role_lookup("resp", NULL, &r))
	return "lookup('resp') should have failed";
    if (dw1000_probe_role_lookup("twr", NULL, &r))
	return "lookup('twr') alone should have failed";
    if (!dw1000_probe_role_lookup("twr", "init", &r) ||
	r != DW1000_PROBE_ROLE_TWR_INIT)
	return "lookup('twr', 'init') should give TWR_INIT";
    if (!dw1000_probe_role_lookup("twr", "resp", &r) ||
	r != DW1000_PROBE_ROLE_TWR_RESP)
	return "lookup('twr', 'resp') should give TWR_RESP";
    if (dw1000_probe_role_lookup("twr", "bogus", &r))
	return "lookup('twr', 'bogus') should have failed";
    if (dw1000_probe_role_lookup("seq", NULL, &r) ||
	dw1000_probe_role_lookup("seq", "init", &r))
	return "lookup('seq') alone or with init should have failed";
    if (dw1000_probe_role_lookup("twr_init", NULL, &r) ||
	dw1000_probe_role_lookup("twr_init", "init", &r) ||
	dw1000_probe_role_lookup("twr_resp", NULL, &r))
	return "the one-word twr names should have failed";
    if (dw1000_probe_role_lookup("tx", "init", &r))
	return "lookup('tx', 'init'): a role with no end takes none";
    if (dw1000_probe_role_lookup("", NULL, &r))
	return "lookup('') should have failed";
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 7. dw1000_probe_pack_power()                                                */
/*----------------------------------------------------------------------*/

static const char *
case_pack_power(void)
{
    uint16_t out;

    if (!dw1000_probe_pack_power(-88.25, &out) || out != 8825)
	return REASON("-88.25 -> %u, want 8825", out);

    if (!dw1000_probe_pack_power(-1000.0, &out) || out != 65535)
	return REASON("clamp: -1000.0 -> %u, want 65535", out);

    if (!dw1000_probe_pack_power(0.0, &out) || out != 0)
	return REASON("0.0 -> %u, want 0", out);

    /* Finite, and far past what lround() converts. */
    if (!dw1000_probe_pack_power(-1e300, &out) || out != 65535)
	return REASON("clamp: -1e300 -> %u, want 65535", out);
    if (!dw1000_probe_pack_power(1e300, &out) || out != 0)
	return REASON("clamp: 1e300 -> %u, want 0", out);

    if (dw1000_probe_pack_power(INFINITY, &out))
	return "INFINITY should return false";
    if (dw1000_probe_pack_power(-INFINITY, &out))
	return "-INFINITY should return false";
    if (dw1000_probe_pack_power(NAN, &out))
	return "NAN should return false";

    return NULL;
}


/*----------------------------------------------------------------------*/
/* 8. Truncation                                                        */
/*----------------------------------------------------------------------*/

static const char *
case_truncation(void)
{
    struct dw1000_probe_record r = {
	.seq = 7, .status = DW1000_PROBE_STATUS_OK, .present = DW1000_PROBE_F_ALL,
	.t_sp = 1000000, .t_rp = 2000000, .t_sr = 3000000,
	.t_rr = 4000000, .t_sf = 5000000, .t_rf = 6000000,
	.sym_dmm = 3625, .asym_dmm = -125,
	.resp_temp = 2537, .resp_vbat = 3300,
	.init_temp = -150, .init_vbat = 3280,
	.resp_rx = 8825, .resp_fp = 9012,
	.init_rx = 8790, .init_fp = 8955,
    };
    struct dw1000_probe_origin o = {
	.node = "D4", .role = DW1000_PROBE_ROLE_TWR_RESP, .run = "r1",
    };
    char   full[DW1000_PROBE_RECORD_MAX];
    size_t want;

    /* A small buffer with one guard byte right after it, in the same
     * array, so nothing but the compiler's own padding rules can
     * separate them, unlike two struct members.
     */
    char   arena[16];
    size_t small_len = 8;
    size_t got;

    want = dw1000_probe_record_format(full, sizeof(full), &r, &o);

    arena[small_len] = (char)0xAA;
    got = dw1000_probe_record_format(arena, small_len, &r, &o);

    if (got != want)
	return REASON("truncated return %zu, want %zu", got, want);
    if (got < small_len)
	return "return value does not indicate truncation";
    if (arena[small_len] != (char)0xAA)
	return "the guard byte after the buffer was overwritten";
    if (memcmp(arena, full, small_len - 1) != 0)
	return "truncated bytes do not match the full line's prefix";
    if (arena[small_len - 1] != '\0')
	return "truncated buffer is not NUL-terminated";

    return NULL;
}


/*----------------------------------------------------------------------*/
/* 9. STATS, READY, TEMP                                                */
/*----------------------------------------------------------------------*/

static const char *
case_stats_ready_temp(void)
{
    struct dw1000_probe_stats st = {
	.tx_power_db_x10     = 75,
	.tx_power_req_db_x10 = -1,
	.driver_version      = "1.1.0",
	.attempted           = 40,
	.ok                  = 38,
	.rx_frames           = 97,
	.drop_unwatched      = 2,
	.drop_overrun        = 1,
	.drop_foreign        = 11,
	.drop_short          = 0,
	.drop_type           = 3,
	.drop_dst            = 4,
	.drop_src            = 6,
	.drop_seq            = 5,
	.rx_rejected         = 7,
	.rx_rejected_by      = { 1, 2, 0, 3, 0, 0, 1 },
    };
    struct dw1000_probe_origin o = {
	.node = "D4", .role = DW1000_PROBE_ROLE_TWR_RESP, .run = "r1",
    };
    char buf[DW1000_PROBE_RECORD_MAX];

    dw1000_probe_stats_format(buf, sizeof(buf), &st, &o);
    if (strcmp(buf,
	    "STATS tx_power_db=7.5 tx_power_req_db=auto"
	    " driver=1.1.0 ok=38 of=40"
	    " rx_frames=97 drop_unwatched=2 drop_overrun=1 drop_foreign=11"
	    " drop_short=0 drop_type=3 drop_dst=4 drop_src=6 drop_seq=5"
	    " rx_rejected=7 rej_sfdto=1 rej_phe=2 rej_rfsl=0 rej_fce=3"
	    " rej_lde=0 rej_filtered=0 rej_cut=1"
	    " init_poll_ivl_ppm=- init_poll_pairs=0"
	    " node=D4 role=twr end=resp run=r1") != 0)
	return REASON("STATS: got '%s'", buf);

    /* The cross-exchange offset, when the initiator has one: three
       decimals of ppm, and the pairs it was taken over. */
    {
	struct dw1000_probe_stats ivl = st;
	char ivlbuf[DW1000_PROBE_RECORD_MAX];

	ivl.init_poll_ivl_known = true;
	ivl.init_poll_ivl_ppb   = -4321;
	ivl.init_poll_pairs     = 29;
	dw1000_probe_stats_format(ivlbuf, sizeof(ivlbuf), &ivl, &o);
	if (strstr(ivlbuf, " rej_cut=1 init_poll_ivl_ppm=-4.321"
			   " init_poll_pairs=29 node=D4 ") == NULL)
	    return REASON("STATS with an offset: got '%s'", ivlbuf);
    }

    /* An output-off setting is -1 in the applied field and prints "off",
       not the "-0.1" the bit pattern would give. */
    {
	struct dw1000_probe_stats off = st;
	char offbuf[DW1000_PROBE_RECORD_MAX];

	off.tx_power_db_x10 = -1;
	dw1000_probe_stats_format(offbuf, sizeof(offbuf), &off, &o);
	if (strstr(offbuf, " tx_power_db=off tx_power_req_db=auto ") == NULL)
	    return REASON("STATS with the output off: got '%s'", offbuf);
    }

    /* The account is a partition, so the drops can never exceed what was
       heard and the remainder is the frames that matched. Checked on the
       jig above rather than left as prose in record.h: 97 - 32 = 65. */
    {
	unsigned dropped = (unsigned)st.drop_unwatched + st.drop_overrun +
			   st.drop_foreign + st.drop_short + st.drop_type +
			   st.drop_dst + st.drop_src + st.drop_seq;
	if (dropped != 32 || st.rx_frames - dropped != 65)
	    return REASON("STATS account: %u dropped of %u received",
			  dropped, (unsigned)st.rx_frames);
    }

    dw1000_probe_ready_format(buf, sizeof(buf), &o);
    if (strcmp(buf, "READY node=D4 role=twr end=resp run=r1") != 0)
	return REASON("READY: got '%s'", buf);
    dw1000_probe_ready_reply_format(buf, sizeof(buf), &o,
				    DW1000_PROBE_REPLY_LEAD, 8000);
    if (strcmp(buf, "READY reply=lead reply_us=8000"
		    " node=D4 role=twr end=resp run=r1") != 0)
	return REASON("READY, lead: got '%s'", buf);
    dw1000_probe_ready_reply_format(buf, sizeof(buf), &o,
				    DW1000_PROBE_REPLY_IMMEDIATE, 8000);
    if (strcmp(buf, "READY reply=immediate reply_us=-"
		    " node=D4 role=twr end=resp run=r1") != 0)
	return REASON("READY, immediate: got '%s'", buf);

    dw1000_probe_temp_format(buf, sizeof(buf), 125, 2537, 3300, &o);
    if (strcmp(buf, "TEMP elapsed_s=12.5 temp_cdeg=2537 vbat_mv=3300"
		    " node=D4 role=twr end=resp run=r1") != 0)
	return REASON("TEMP: got '%s'", buf);
    {
	struct dw1000_probe_rx_progress rx = {
	    .frames = 1667, .rejected = 2, .overruns = 0,
	    .state = "rx", .sys_state = 0x00050100, .sys_status = 0x00806f03,
	};
	dw1000_probe_temp_rx_format(buf, sizeof(buf), 125, 2537, 3300,
				    &rx, &o);
	if (strcmp(buf, "TEMP elapsed_s=12.5 temp_cdeg=2537 vbat_mv=3300"
			" rx_frames=1667 rx_rejected=2"
			" rx_overruns=0 state=rx sys_state=0x00050100"
			" sys_status=0x00806f03 node=D4 role=twr end=resp"
			" run=r1") != 0)
	    return REASON("TEMP, rx: got '%s'", buf);
	rx.state = "idle";
	rx.sys_state = 0x00010000;
	dw1000_probe_temp_rx_format(buf, sizeof(buf), 125, 2537, 3300,
				    &rx, &o);
	if (strstr(buf, " state=idle sys_state=0x00010000 ") == NULL)
	    return REASON("TEMP, rx idle: got '%s'", buf);
	rx.state = NULL;
	dw1000_probe_temp_rx_format(buf, sizeof(buf), 125, 2537, 3300,
				    &rx, &o);
	if (strstr(buf, " state=- ") == NULL)
	    return REASON("TEMP, rx no state: got '%s'", buf);
    }

    {
	const struct dw1000_probe_rearm r = {
	    .n = 4997, .over = 1, .other = 0, .min_us = 61,
	    .median_us = 72, .p99_us = 90, .max_us = 1400,
	};
	dw1000_probe_rearm_format(buf, sizeof(buf), &r, &o);
	if (strcmp(buf, "REARM n=4997 min_us=61 median_us=72 p99_us=90"
			" max_us=1400 over=1 other=0"
			" node=D4 role=twr end=resp run=r1") != 0)
	    return REASON("REARM: got '%s'", buf);
    }

    /* RXOFF: the on read, the five off reads named by their delay, the
       reference, four keys each; a refused read is `-` four times. */
    {
	struct dw1000_probe_rxoff r = {
	    .rep = 3,
	    .on  = { true, 20012, 5, 2731, 2876 },
	    .off = {
		{ true, 31, 1, 2512, 3301 },     { true, 55, 1, 2512, 3305 },
		{ false, 0, 0, 0, 0 },           { true, 1003, 1, 2501, 3310 },
		{ true, 20040, 1, 2501, 3310 },  { true, 200100, 1, 2490, 3312 },
	    },
	};
	dw1000_probe_rxoff_format(buf, sizeof(buf), &r, &o);
	if (strcmp(buf, "RXOFF rep=3"
			" on_us=20012 on_pmsc=5 on_temp_cdeg=2731 on_vbat_mv=2876"
			" off0_us=31 off0_pmsc=1 off0_temp_cdeg=2512"
			" off0_vbat_mv=3301"
			" off50_us=55 off50_pmsc=1 off50_temp_cdeg=2512"
			" off50_vbat_mv=3305"
			" off200_us=- off200_pmsc=- off200_temp_cdeg=-"
			" off200_vbat_mv=-"
			" off1000_us=1003 off1000_pmsc=1 off1000_temp_cdeg=2501"
			" off1000_vbat_mv=3310"
			" off20000_us=20040 off20000_pmsc=1"
			" off20000_temp_cdeg=2501 off20000_vbat_mv=3310"
			" ref_us=200100 ref_pmsc=1 ref_temp_cdeg=2490"
			" ref_vbat_mv=3312"
			" node=D4 role=twr end=resp run=r1") != 0)
	    return REASON("RXOFF: got '%s'", buf);
    }

    /* The nearest rank, ceil(pct n / 100), from 1: an even count's
       median is its lower middle, and 100 samples' p99 the 99th. */
    {
	static const struct { uint32_t n; unsigned pct; uint32_t want; }
	    rank[] = {
	    { 0, 50, 0 }, { 1, 50, 1 }, { 1, 99, 1 }, { 2, 50, 1 },
	    { 4, 50, 2 }, { 5, 50, 3 }, { 100, 99, 99 }, { 101, 99, 100 },
	    { 1000, 99, 990 }, { UINT32_MAX, 99, 4252017623u },
	};
	for (size_t i = 0; i < sizeof(rank) / sizeof(rank[0]); i++)
	    if (dw1000_probe_rank(rank[i].n, rank[i].pct) != rank[i].want)
		return REASON("rank of %" PRIu32 " at %u: %" PRIu32
			      ", want %" PRIu32, rank[i].n, rank[i].pct,
			      dw1000_probe_rank(rank[i].n, rank[i].pct),
			      rank[i].want);
    }

    /* DW1000_PROBE_RECORD_MAX claims to hold any line these formatters
       produce, given a node and a run of 64 bytes each. STATS is the
       line that grew when the reception account was added to it, so the
       claim is measured here rather than recomputed by hand: every count
       at its widest, the worst tx_power pair, and both origin strings at
       the stated bound. */
    {
	char wide[65];
	struct dw1000_probe_stats big = {
	    .tx_power_db_x10     = -9999,
	    .tx_power_req_db_x10 = 9999,
	    .driver_version      = "1.99.99+65535.gdeadbeefdeadbeef.dirty",
	    .attempted           = UINT32_MAX,
	    .ok                  = UINT32_MAX,
	    .rx_frames           = UINT32_MAX,
	    .drop_unwatched      = UINT32_MAX,
	    .drop_overrun        = UINT32_MAX,
	    .drop_foreign        = UINT32_MAX,
	    .drop_short          = UINT32_MAX,
	    .drop_type           = UINT32_MAX,
	    .drop_dst            = UINT32_MAX,
	    .drop_src            = UINT32_MAX,
	    .drop_seq            = UINT32_MAX,
	    .init_poll_ivl_known = true,
	    .init_poll_ivl_ppb   = INT32_MIN,
	    .init_poll_pairs     = UINT32_MAX,
	};
	struct dw1000_probe_origin wo;
	size_t want;

	memset(wide, 'x', sizeof(wide) - 1);
	wide[sizeof(wide) - 1] = '\0';
	wo.node = wide;
	wo.role = DW1000_PROBE_ROLE_TWR_RESP;
	wo.run  = wide;

	want = dw1000_probe_stats_format(buf, sizeof(buf), &big, &wo);
	if (want >= DW1000_PROBE_RECORD_MAX)
	    return REASON("the widest STATS line wants %zu bytes,"
			  " DW1000_PROBE_RECORD_MAX is %d",
			  want, DW1000_PROBE_RECORD_MAX);

	/* And the widest RXOFF line: every read given, at its widest. */
	{
	    const struct dw1000_probe_rxoff_read w = {
		true, UINT32_MAX, UINT8_MAX, INT16_MIN, UINT16_MAX,
	    };
	    struct dw1000_probe_rxoff wr = { .rep = UINT32_MAX, .on = w };

	    for (unsigned i = 0; i < DW1000_PROBE_RXOFF_DELAYS; i++)
		wr.off[i] = w;
	    want = dw1000_probe_rxoff_format(buf, sizeof(buf), &wr, &wo);
	    if (want >= DW1000_PROBE_RECORD_MAX)
		return REASON("the widest RXOFF line wants %zu bytes,"
			      " DW1000_PROBE_RECORD_MAX is %d",
			      want, DW1000_PROBE_RECORD_MAX);
	}
    }

    return NULL;
}


/*----------------------------------------------------------------------*/
/* 10. dw1000_probe_distances()                                         */
/*----------------------------------------------------------------------*/

/* Runs the four instants through dw1000_probe_distances() and checks all
 * three estimates against the ground truth, computed from the reference
 * implementation.
 */
static const char *
check_vector(const char *label,
	     uint64_t t_sp, uint64_t t_rp, uint64_t t_sr,
	     uint64_t t_rr, uint64_t t_sf, uint64_t t_rf,
	     int32_t want_ss, int32_t want_sym, int32_t want_asym)
{
    struct dw1000_probe_record r = {
	.present = DW1000_PROBE_F_INSTANTS,
	.t_sp = t_sp, .t_rp = t_rp, .t_sr = t_sr,
	.t_rr = t_rr, .t_sf = t_sf, .t_rf = t_rf,
    };

    if (!dw1000_probe_distances(&r))
	return REASON("%s: dw1000_probe_distances() returned false", label);
    if ((r.present & DW1000_PROBE_F_SS) == 0)
	return REASON("%s: F_SS not set", label);
    if ((r.present & (DW1000_PROBE_F_SYM | DW1000_PROBE_F_ASYM))
	    != (DW1000_PROBE_F_SYM | DW1000_PROBE_F_ASYM))
	return REASON("%s: F_SYM/F_ASYM not set", label);
    if (r.ss_dmm != want_ss)
	return REASON("%s: ss_dmm=%d, want %d", label, r.ss_dmm, want_ss);
    if (r.sym_dmm != want_sym)
	return REASON("%s: sym_dmm=%d, want %d", label, r.sym_dmm, want_sym);
    if (r.asym_dmm != want_asym)
	return REASON("%s: asym_dmm=%d, want %d", label, r.asym_dmm, want_asym);
    return NULL;
}

/* A. No clock drift: all three estimates agree. */
static const char *
case_distances_no_drift(void)
{
    return check_vector("A",
	1000000, 1000220, 26000220, 26000440, 57000440, 57000660,
	10322, 10322, 10322);
}

/* B. Responder's crystal 20 ppm fast: the three MUST disagree, and by
 * these amounts: ss_dmm is negative, which is why the field is signed.
 */
static const char *
case_distances_drift(void)
{
    return check_vector("B",
	1000000, 1000220, 26000720, 26000440, 57000440, 57001780,
	-1408, 11729, 10322);
}

/* C. The 40-bit counter wraps mid-exchange: same intervals, same result,
 * as A.
 */
static const char *
case_distances_wrap(void)
{
    return check_vector("C",
	1099511627276ull, 1099511627496ull, 1099536627496ull,
	1099536627716ull, 1099567627716ull, 1099567627936ull,
	10322, 10322, 10322);
}

/* Only the four SS instants present: true, ss bit set, sym/asym clear. */
static const char *
case_distances_ss_only(void)
{
    struct dw1000_probe_record r = {
	.present = DW1000_PROBE_F_INSTANTS_SS,
	.t_sp = 1000000, .t_rp = 1000220,
	.t_sr = 26000220, .t_rr = 26000440,
    };

    if (!dw1000_probe_distances(&r))
	return "ss-only: dw1000_probe_distances() returned false";
    if ((r.present & DW1000_PROBE_F_SS) == 0)
	return "ss-only: F_SS not set";
    if (r.present & (DW1000_PROBE_F_SYM | DW1000_PROBE_F_ASYM))
	return "ss-only: F_SYM/F_ASYM set with no t_sf/t_rf";
    if (r.ss_dmm != 10322)
	return REASON("ss-only: ss_dmm=%d, want 10322", r.ss_dmm);
    return NULL;
}

/* One SS instant missing: false, and the record is untouched. */
static const char *
case_distances_missing_instant(void)
{
    struct dw1000_probe_record r = {
	.present = DW1000_PROBE_F_INSTANTS_SS & ~DW1000_PROBE_F_T_RR,
	.t_sp = 1000000, .t_rp = 1000220,
	.t_sr = 26000220, .t_rr = 26000440,
    };
    struct dw1000_probe_record before = r;

    if (dw1000_probe_distances(&r))
	return "missing instant: dw1000_probe_distances() returned true";
    if (memcmp(&r, &before, sizeof(r)) != 0)
	return "missing instant: the record was modified";
    return NULL;
}

/* All six present, but the four intervals sum to zero: still true, ss
 * still valid, sym/asym left clear (DW1000_PROBE_STATUS_BAD_DISTANCE).
 * round1=1000 reply1=1000 round2=1000 reply2=-3000, chosen so the sum is
 * exactly zero; reply2 is realized as a 40-bit wraparound (t_sf just
 * behind t_rr) rather than a negative timestamp.
 */
static const char *
case_distances_bad_distance(void)
{
    struct dw1000_probe_record r = {
	.present = DW1000_PROBE_F_INSTANTS,
	.t_sp = 0, .t_rp = 0, .t_sr = 1000, .t_rr = 1000,
	.t_sf = 1099511625776ull, .t_rf = 2000,
    };

    if (!dw1000_probe_distances(&r))
	return "bad-distance: dw1000_probe_distances() returned false";
    if ((r.present & DW1000_PROBE_F_SS) == 0)
	return "bad-distance: F_SS not set";
    if (r.present & (DW1000_PROBE_F_SYM | DW1000_PROBE_F_ASYM))
	return "bad-distance: F_SYM/F_ASYM set despite a zero-sum interval";
    if (r.ss_dmm != 0)
	return REASON("bad-distance: ss_dmm=%d, want 0", r.ss_dmm);
    return NULL;
}

/* The responder's two instants arrive in REPORT, so a peer can supply
 * any 40-bit word for them: here t_rf a quarter of the counter after
 * t_sr, a round2 whose product with round1 is past int64_t. The
 * Neirynck product is not taken, and the record is the one the zero sum
 * makes: ss valid, sym/asym left clear (DW1000_PROBE_STATUS_BAD_DISTANCE).
 */
static const char *
case_distances_wide_interval(void)
{
    struct dw1000_probe_record r = {
	.present = DW1000_PROBE_F_INSTANTS,
	.t_sp = 1000000000ull, .t_rp = 5000000100ull,
	.t_sr = 5128000100ull, .t_rr = 1128000200ull,
	.t_sf = 1256000200ull, .t_rf = 5128000100ull + (1ull << 38),
    };

    if (!dw1000_probe_distances(&r))
	return "wide interval: dw1000_probe_distances() returned false";
    if ((r.present & DW1000_PROBE_F_SS) == 0)
	return "wide interval: F_SS not set";
    if (r.present & (DW1000_PROBE_F_SYM | DW1000_PROBE_F_ASYM))
	return REASON("wide interval: F_SYM/F_ASYM set, asym_dmm=%d",
		      r.asym_dmm);
    return NULL;
}

/* A distance past int32_t tenths of a millimetre is absent, never
 * narrowed into the field: the responder's instants arrive in REPORT,
 * and a peer's words can make any interval. Each estimate is judged on
 * its own, and the answer stays true, the SS instants being there.
 *
 *  - single-sided only, 5e7 ticks either way: ss past both bounds;
 *  - four frames, round1 and round2 1e8 ticks, the replies 0: all three
 *    past the bound (5e7 ticks each);
 *  - four frames, round1 1e8 ticks, round2 and reply2 1000: ss alone
 *    past it, sym and asym standing.
 */
static const char *
case_distances_too_far(void)
{
    static const struct {
	const char *label;
	uint64_t    present;
	uint64_t    t_sp, t_rp, t_sr, t_rr, t_sf, t_rf;
	uint64_t    want;
    } t[] = {
	{ "ss, positive", DW1000_PROBE_F_INSTANTS_SS,
	  0, 0, 0, 100000000, 0, 0, 0 },
	{ "ss, negative", DW1000_PROBE_F_INSTANTS_SS,
	  0, 0, 100000000, 0, 0, 0, 0 },
	{ "all three",    DW1000_PROBE_F_INSTANTS,
	  0, 0, 0, 100000000, 100000000, 100000000, 0 },
	{ "ss alone",     DW1000_PROBE_F_INSTANTS,
	  0, 0, 0, 100000000, 100001000, 1000,
	  DW1000_PROBE_F_SYM | DW1000_PROBE_F_ASYM },
    };
    const uint64_t bits =
	DW1000_PROBE_F_SS | DW1000_PROBE_F_SYM | DW1000_PROBE_F_ASYM;
    size_t i;

    for (i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
	struct dw1000_probe_record r = {
	    .present = t[i].present,
	    .t_sp = t[i].t_sp, .t_rp = t[i].t_rp, .t_sr = t[i].t_sr,
	    .t_rr = t[i].t_rr, .t_sf = t[i].t_sf, .t_rf = t[i].t_rf,
	};

	if (!dw1000_probe_distances(&r))
	    return REASON("too far, %s: dw1000_probe_distances() returned"
			  " false", t[i].label);
	if ((r.present & bits) != t[i].want)
	    return REASON("too far, %s: present 0x%" PRIx64 " of 0x%" PRIx64
			  ", want 0x%" PRIx64 " (ss_dmm=%" PRId32 ")",
			  t[i].label, r.present & bits, bits, t[i].want,
			  r.ss_dmm);
    }
    return NULL;
}

/* The status of an exchange whose REPORT arrived, from its four intervals
 * (ticks; single-sided, the first two), through dw1000_probe_distances()
 * and the line: no-t-rf for a double-sided REPORT without t_rf, whatever
 * ss is; else bad-distance when a distance the exchange yields is absent;
 * else ok, every one of them printed. Each estimate is judged on its own,
 * so one past int32_t costs that one alone and the line says so. */
static const char *
case_report_status(void)
{
    static const struct {
	const char *label;
	bool        ds;
	bool        no_t_rf;
	int64_t     round1, reply1, round2, reply2;
	const char *want;
	uint64_t    printed;
    } t[] = {
	{ "ds clean", true, false,
	  25000440, 25000000, 25000440, 25000000,
	  "ok", DW1000_PROBE_F_DISTANCES },
	{ "ds, ss past int32_t", true, false,
	  300000000, 100000000, 100000000, 299999560,
	  "bad-distance", DW1000_PROBE_F_SYM | DW1000_PROBE_F_ASYM },
	{ "ds, sym past int32_t", true, false,
	  1440, 1000, 500000000, 100000000,
	  "bad-distance", DW1000_PROBE_F_SS | DW1000_PROBE_F_ASYM },
	{ "ds, asym past int32_t", true, false,
	  -99999779, -100000219, 100000000, 100000000,
	  "bad-distance", DW1000_PROBE_F_SS | DW1000_PROBE_F_SYM },
	{ "ds, zero-sum intervals", true, false,
	  1000, 1000, 1000, -3000,
	  "bad-distance", DW1000_PROBE_F_SS },
	{ "ds, Neirynck product past int64_t", true, false,
	  128000200, 128000000, INT64_C(1) << 38, 128000000,
	  "bad-distance", DW1000_PROBE_F_SS },
	{ "ss clean", false, false,
	  25000440, 25000000, 0, 0,
	  "ok", DW1000_PROBE_F_SS },
	{ "ss, ss past int32_t", false, false,
	  300000000, 100000000, 0, 0,
	  "bad-distance", 0 },
	{ "ds, no t_rf, ss fitting", true, true,
	  25000440, 25000000, 25000440, 25000000,
	  "no-t-rf", DW1000_PROBE_F_SS },
	{ "ds, no t_rf, ss past int32_t", true, true,
	  300000000, 100000000, 100000000, 299999560,
	  "no-t-rf", 0 },
    };
    static const struct {
	uint64_t    bit;
	const char *absent;
    } distance[] = {
	{ DW1000_PROBE_F_SS,   " ss_mm=- "   },
	{ DW1000_PROBE_F_SYM,  " sym_mm=- "  },
	{ DW1000_PROBE_F_ASYM, " asym_mm=- " },
    };
    const uint64_t mask = (UINT64_C(1) << 40) - 1;
    struct dw1000_probe_origin o = {
	.node = "N", .role = DW1000_PROBE_ROLE_TWR_INIT, .run = "r",
    };
    char buf[DW1000_PROBE_RECORD_MAX];
    char want[48];
    size_t i, k;

    for (i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
	struct dw1000_probe_record r;

	memset(&r, 0, sizeof(r));
	r.exchange = t[i].ds ? DW1000_PROBE_EXCHANGE_DS
			     : DW1000_PROBE_EXCHANGE_SS;
	r.present  = t[i].ds ? DW1000_PROBE_F_INSTANTS
			     : DW1000_PROBE_F_INSTANTS_SS;
	if (t[i].no_t_rf)
	    r.present &= ~DW1000_PROBE_F_T_RF;
	r.t_sp = 1000000;
	r.t_rr = (r.t_sp + (uint64_t)t[i].round1) & mask;
	r.t_rp = 5000000000ull;
	r.t_sr = (r.t_rp + (uint64_t)t[i].reply1) & mask;
	if (t[i].ds) {
	    r.t_rf = (r.t_sr + (uint64_t)t[i].round2) & mask;
	    r.t_sf = (r.t_rr + (uint64_t)t[i].reply2) & mask;
	}

	if (!dw1000_probe_distances(&r))
	    return REASON("%s: dw1000_probe_distances() returned false",
			  t[i].label);
	r.status = dw1000_probe_report_status(&r);
	dw1000_probe_record_format(buf, sizeof(buf), &r, &o);

	snprintf(want, sizeof(want), " status=%s ", t[i].want);
	if (strstr(buf, want) == NULL)
	    return REASON("%s: want%s, got '%s'", t[i].label, want,
			  dw1000_probe_status_name(r.status));
	for (k = 0; k < sizeof(distance) / sizeof(distance[0]); k++) {
	    const bool absent = strstr(buf, distance[k].absent) != NULL;

	    if (absent == ((t[i].printed & distance[k].bit) != 0))
		return REASON("%s:%s %s", t[i].label, distance[k].absent,
			      absent ? "absent" : "printed");
	}
    }
    return NULL;
}

/* The widest TWR line: every field present and at its widest, the
 * longest role and status names, and both origin strings at the 64
 * bytes DW1000_PROBE_RECORD_MAX states. */
static const char *
case_record_widest(void)
{
    char wide[65];
    char buf[DW1000_PROBE_RECORD_MAX];
    struct dw1000_probe_origin o;
    struct dw1000_probe_record r;
    size_t want = 0;
    int role, status, reply;

    memset(wide, 'x', sizeof(wide) - 1);
    wide[sizeof(wide) - 1] = '\0';
    o.node = wide;
    o.run  = wide;

    memset(&r, 0, sizeof(r));
    r.seq      = UINT32_MAX;
    r.xseq     = UINT32_MAX;
    r.exchange = DW1000_PROBE_EXCHANGE_DS;
    r.present  = DW1000_PROBE_F_ALL;
    r.t_sp = r.t_rp = r.t_sr = r.t_rr = r.t_sf = r.t_rf = 0xFFFFFFFFFFull;
    r.ss_dmm = r.sym_dmm = r.asym_dmm = INT32_MIN;
    r.resp_temp = r.init_temp = INT16_MIN;
    r.resp_vbat = r.init_vbat = UINT16_MAX;
    r.resp_rx = r.resp_fp = r.init_rx = r.init_fp = UINT16_MAX;
    r.init_ttck_ppb = r.init_carint_ppb = r.init_ivl_ppb = INT32_MIN;
    r.init_rxtofs   = INT32_MIN;
    r.init_rxttcki  = UINT32_MAX;
    r.resp_rxpacc = r.resp_rxpacc_nosat = r.resp_fp_index = UINT16_MAX;
    r.resp_fp_ampl1 = r.resp_fp_ampl2 = r.resp_fp_ampl3 = UINT16_MAX;
    r.resp_std_noise = r.resp_cir_pwr = UINT16_MAX;
    r.init_rxpacc = r.init_rxpacc_nosat = r.init_fp_index = UINT16_MAX;
    r.init_fp_ampl1 = r.init_fp_ampl2 = r.init_fp_ampl3 = UINT16_MAX;
    r.init_std_noise = r.init_cir_pwr = UINT16_MAX;
    r.resp_max_noise = r.init_max_noise = UINT16_MAX;
    r.resp_die_pmsc  = r.init_die_pmsc  = UINT8_MAX;
    r.reply_us       = UINT32_MAX;

    for (role = 0; role < DW1000_PROBE_ROLE__COUNT; role++)
	for (status = 0; status < DW1000_PROBE_STATUS__COUNT; status++)
	    for (reply = 0; reply < DW1000_PROBE_REPLY__COUNT; reply++) {
		size_t n;

		o.role   = (dw1000_probe_role_t)role;
		r.status = (dw1000_probe_status_t)status;
		r.reply  = (dw1000_probe_reply_t)reply;
		n = dw1000_probe_record_format(buf, sizeof(buf), &r, &o);
		if (n > want)
		    want = n;
	    }
    if (want >= DW1000_PROBE_RECORD_MAX)
	return REASON("the widest TWR line wants %zu bytes,"
		      " DW1000_PROBE_RECORD_MAX is %d",
		      want, DW1000_PROBE_RECORD_MAX);
    return NULL;
}


/*----------------------------------------------------------------------*/
/* The responder's TWRR line                                            */
/*----------------------------------------------------------------------*/

static const struct dw1000_probe_twrr twrr_base = {
    .xseq = 4100,
    .heard = DW1000_PROBE_TWRR_HEARD_FINAL,
    .sent = DW1000_PROBE_TWRR_SENT_REPORT,
    .present = DW1000_PROBE_TWRR_F_ALL,
    .final_rxpacc = 1021, .final_rxpacc_nosat = 1022,
    .final_fp_index = 48000, .final_fp_ampl1 = 12001,
    .final_fp_ampl2 = 12002, .final_fp_ampl3 = 12003,
    .final_std_noise = 61, .final_cir_pwr = 23001,
    .final_max_noise = 3003,
    .reply = DW1000_PROBE_REPLY_LEAD, .reply_us = 8000,
};

static const char *
case_twrr_complete(void)
{
    static const char expected[] =
	"TWRR xseq=4100 heard=pf sent=rt"
	" final_rxpacc=1021 final_rxpacc_nosat=1022 final_fp_index=48000"
	" final_fp_ampl1=12001 final_fp_ampl2=12002 final_fp_ampl3=12003"
	" final_std_noise=61 final_cir_pwr=23001 final_max_noise=3003"
	" reply=lead reply_us=8000"
	" node=D4 role=twr end=resp run=r1";
    static const char poll_only[] =
	"TWRR xseq=4100 heard=p sent=none"
	" final_rxpacc=- final_rxpacc_nosat=- final_fp_index=-"
	" final_fp_ampl1=- final_fp_ampl2=- final_fp_ampl3=-"
	" final_std_noise=- final_cir_pwr=- final_max_noise=-"
	" reply=immediate reply_us=-"
	" node=D4 role=twr end=resp run=r1";
    static const char response[] = " heard=p sent=r final_rxpacc=- ";
    struct dw1000_probe_origin o = {
	.node = "D4", .role = DW1000_PROBE_ROLE_TWR_RESP, .run = "r1",
    };
    struct dw1000_probe_twrr t = twrr_base;
    char buf[DW1000_PROBE_TWRR_MAX];
    size_t n;

    n = dw1000_probe_twrr_format(buf, sizeof(buf), &t, &o);
    if (n != strlen(expected))
	return REASON("length %zu, want %zu", n, strlen(expected));
    if (strcmp(buf, expected) != 0)
	return REASON("got '%s'", buf);

    /* The POLL alone, nothing sent, the FINAL's values all absent; a
     * responder replying at once, whose reply time has no value. */
    t.heard   = DW1000_PROBE_TWRR_HEARD_POLL;
    t.sent    = DW1000_PROBE_TWRR_SENT_NONE;
    t.present = 0;
    t.reply   = DW1000_PROBE_REPLY_IMMEDIATE;
    dw1000_probe_twrr_format(buf, sizeof(buf), &t, &o);
    if (strcmp(buf, poll_only) != 0)
	return REASON("got '%s'", buf);

    t.sent = DW1000_PROBE_TWRR_SENT_RESPONSE;
    dw1000_probe_twrr_format(buf, sizeof(buf), &t, &o);
    if (strstr(buf, response) == NULL)
	return REASON("sent=r: '%s'", buf);

    if (strcmp(dw1000_probe_twrr_heard_name(DW1000_PROBE_TWRR_HEARD__COUNT),
	       "invalid") != 0 ||
	strcmp(dw1000_probe_twrr_sent_name(DW1000_PROBE_TWRR_SENT__COUNT),
	       "invalid") != 0)
	return "__COUNT should be 'invalid'";
    return NULL;
}

static const char *
case_twrr_cleared_bits(void)
{
    struct dw1000_probe_origin o = {
	.node = "D4", .role = DW1000_PROBE_ROLE_TWR_RESP, .run = "r1",
    };
    static const struct { uint32_t bit; const char *name; } t[] = {
	{ DW1000_PROBE_TWRR_F_RXPACC,       "final_rxpacc"       },
	{ DW1000_PROBE_TWRR_F_RXPACC_NOSAT, "final_rxpacc_nosat" },
	{ DW1000_PROBE_TWRR_F_FP_INDEX,     "final_fp_index"     },
	{ DW1000_PROBE_TWRR_F_FP_AMPL1,     "final_fp_ampl1"     },
	{ DW1000_PROBE_TWRR_F_FP_AMPL2,     "final_fp_ampl2"     },
	{ DW1000_PROBE_TWRR_F_FP_AMPL3,     "final_fp_ampl3"     },
	{ DW1000_PROBE_TWRR_F_STD_NOISE,    "final_std_noise"    },
	{ DW1000_PROBE_TWRR_F_CIR_PWR,      "final_cir_pwr"      },
	{ DW1000_PROBE_TWRR_F_MAX_NOISE,    "final_max_noise"    },
    };
    char full[DW1000_PROBE_TWRR_MAX];
    char want[DW1000_PROBE_TWRR_MAX];
    char buf[DW1000_PROBE_TWRR_MAX];
    uint32_t seen = 0;
    size_t i;

    dw1000_probe_twrr_format(full, sizeof(full), &twrr_base, &o);
    for (i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
	struct dw1000_probe_twrr r = twrr_base;

	seen |= t[i].bit;
	if (!line_with_dash(want, sizeof(want), full, t[i].name))
	    return REASON("field '%s' not in '%s'", t[i].name, full);
	r.present = DW1000_PROBE_TWRR_F_ALL & ~t[i].bit;
	dw1000_probe_twrr_format(buf, sizeof(buf), &r, &o);
	if (strcmp(buf, want) != 0)
	    return REASON("clearing 0x%" PRIx32 ": got '%s', want '%s'",
			  t[i].bit, buf, want);
    }
    if (seen != DW1000_PROBE_TWRR_F_ALL)
	return REASON("table covers 0x%" PRIx32 ", DW1000_PROBE_TWRR_F_ALL"
		      " is 0x%" PRIx32, seen,
		      (uint32_t)DW1000_PROBE_TWRR_F_ALL);
    return NULL;
}

/* The widest TWRR line: every field present at its widest, every
 * heard and sent, the longest role name, both origin strings at the 64
 * bytes DW1000_PROBE_TWRR_MAX states. */
static const char *
case_twrr_widest(void)
{
    char wide[65];
    char buf[DW1000_PROBE_TWRR_MAX];
    struct dw1000_probe_origin o;
    struct dw1000_probe_twrr r;
    size_t want = 0;
    int role, heard, sent, reply;

    memset(wide, 'x', sizeof(wide) - 1);
    wide[sizeof(wide) - 1] = '\0';
    o.node = wide;
    o.run  = wide;

    memset(&r, 0, sizeof(r));
    r.xseq    = UINT32_MAX;
    r.present = DW1000_PROBE_TWRR_F_ALL;
    r.final_rxpacc = r.final_rxpacc_nosat = r.final_fp_index = UINT16_MAX;
    r.final_fp_ampl1 = r.final_fp_ampl2 = r.final_fp_ampl3 = UINT16_MAX;
    r.final_std_noise = r.final_cir_pwr = r.final_max_noise = UINT16_MAX;
    r.reply_us        = UINT32_MAX;

    for (role = 0; role < DW1000_PROBE_ROLE__COUNT; role++)
	for (heard = 0; heard < DW1000_PROBE_TWRR_HEARD__COUNT; heard++)
	    for (sent = 0; sent < DW1000_PROBE_TWRR_SENT__COUNT; sent++)
		for (reply = 0; reply < DW1000_PROBE_REPLY__COUNT; reply++) {
		    size_t n;

		    o.role  = (dw1000_probe_role_t)role;
		    r.heard = (dw1000_probe_twrr_heard_t)heard;
		    r.sent  = (dw1000_probe_twrr_sent_t)sent;
		    r.reply = (dw1000_probe_reply_t)reply;
		    n = dw1000_probe_twrr_format(buf, sizeof(buf), &r, &o);
		    if (n > want)
			want = n;
		}
    if (want >= DW1000_PROBE_TWRR_MAX)
	return REASON("the widest TWRR line wants %zu bytes,"
		      " DW1000_PROBE_TWRR_MAX is %d",
		      want, DW1000_PROBE_TWRR_MAX);
    return NULL;
}


/* The CIR line, byte for byte, for the whole accumulator: "Man" over
 * and over, RFC 4648's own example ("TWFu"), ending on two octets so
 * that the line ends padded ("TWE="), the first three octets put where
 * the alphabet's last two letters come out ("+/+/"). */
static uint8_t cir_buf[DW1000_PROBE_CIR_LEN];
static char    cir_want[DW1000_PROBE_CIR_MAX];
static char    cir_line[DW1000_PROBE_CIR_MAX + 1];

static const char *
case_cir_line(void)
{
    struct dw1000_probe_cir c = {
	.known = true, .xseq = 4100, .frame = DW1000_PROBE_CIR_FRAME_RESPONSE,
	.fp_index = 47900, .rxpacc = 993,
	.data = cir_buf, .len = sizeof(cir_buf),
    };
    struct dw1000_probe_origin o = {
	.node = "D4", .role = DW1000_PROBE_ROLE_TWR_INIT, .run = "r1",
    };
    size_t i, at, n;

    for (i = 0; i < sizeof(cir_buf); i++)
	cir_buf[i] = (uint8_t)"Man"[i % 3];
    cir_buf[0] = 0xfb;
    cir_buf[1] = 0xff;
    cir_buf[2] = 0xbf;

    at = (size_t)snprintf(cir_want, sizeof(cir_want),
			  "CIR xseq=4100 frame=response fp_index=47900"
			  " rxpacc=993 len=4064 data=+/+/");
    for (i = 1; i < sizeof(cir_buf) / 3; i++, at += 4)
	memcpy(&cir_want[at], "TWFu", 4);
    at += (size_t)snprintf(&cir_want[at], sizeof(cir_want) - at,
			   "TWE= node=D4 role=twr end=init run=r1");

    n = dw1000_probe_cir_format(cir_line, sizeof(cir_line), &c, &o);
    if (strcmp(cir_line, cir_want) != 0) {
	for (i = 0; cir_line[i] == cir_want[i]; i++)
	    ;
	return REASON("differs at byte %zu: \"%.24s\", want \"%.24s\"",
		      i, &cir_line[i], &cir_want[i]);
    }
    if (n != at)
	return REASON("returned %zu, the line is %zu", n, at);
    if (DW1000_PROBE_BASE64_LEN(DW1000_PROBE_CIR_LEN) != 5420)
	return "the base64 of the accumulator is not 5420 characters";
    return NULL;
}

/* The padding, by RFC 4648's test vectors (section 10), and the empty
 * CIR, which is no padding at all. */
static const char *
case_cir_base64_vectors(void)
{
    static const char *const in[] = {
	"", "f", "fo", "foo", "foob", "fooba", "foobar",
    };
    static const char *const out[] = {
	"", "Zg==", "Zm8=", "Zm9v", "Zm9vYg==", "Zm9vYmE=", "Zm9vYmFy",
    };
    struct dw1000_probe_origin o = { "T1", DW1000_PROBE_ROLE_TWR_RESP, NULL };
    char line[160], want[160];
    size_t k;

    for (k = 0; k < sizeof(in) / sizeof(in[0]); k++) {
	struct dw1000_probe_cir c = {
	    .known = true, .xseq = 1, .frame = DW1000_PROBE_CIR_FRAME_POLL,
	    .data = (const uint8_t *)in[k], .len = strlen(in[k]),
	};

	snprintf(want, sizeof(want),
		 "CIR xseq=1 frame=poll fp_index=0 rxpacc=0 len=%zu data=%s"
		 " node=T1 role=twr end=resp run=-", strlen(in[k]), out[k]);
	dw1000_probe_cir_format(line, sizeof(line), &c, &o);
	if (strcmp(line, want) != 0)
	    return REASON("\"%s\": %s", in[k], line);
    }
    return NULL;
}

/* A lost CIR: its frame known, or not even that. */
static const char *
case_cir_lost(void)
{
    struct dw1000_probe_cir c = {
	.known = true, .xseq = 7, .frame = DW1000_PROBE_CIR_FRAME_FINAL,
	.fp_index = 46100, .rxpacc = 881, .data = NULL, .len = 4064,
    };
    struct dw1000_probe_origin o = { "T1", DW1000_PROBE_ROLE_TWR_RESP, "r" };
    char line[160];

    dw1000_probe_cir_format(line, sizeof(line), &c, &o);
    if (strcmp(line, "CIR xseq=7 frame=final fp_index=46100 rxpacc=881"
		     " len=0 data=- node=T1 role=twr end=resp run=r") != 0)
	return REASON("lost, known: %s", line);
    c.known = false;
    dw1000_probe_cir_format(line, sizeof(line), &c, &o);
    if (strcmp(line, "CIR xseq=- frame=- fp_index=- rxpacc=-"
		     " len=0 data=- node=T1 role=twr end=resp run=r") != 0)
	return REASON("lost, unknown: %s", line);
    return NULL;
}

/* The four frame names, and out of range. */
static const char *
case_cir_frame_names(void)
{
    static const char *const want[] = {
	"poll", "response", "final", "report",
    };
    int f;

    for (f = 0; f < DW1000_PROBE_CIR_FRAME__COUNT; f++)
	if (strcmp(dw1000_probe_cir_frame_name((dw1000_probe_cir_frame_t)f),
		   want[f]) != 0)
	    return REASON("frame %d is %s", f,
			  dw1000_probe_cir_frame_name(
			      (dw1000_probe_cir_frame_t)f));
    if (strcmp(dw1000_probe_cir_frame_name(DW1000_PROBE_CIR_FRAME__COUNT),
	       "invalid") != 0)
	return "out of range is not \"invalid\"";
    return NULL;
}

/* The widest CIR line fits DW1000_PROBE_CIR_MAX, every value at its
 * widest and both origin strings at 64 bytes; and one cut short says
 * so, writes nothing past its buffer and ends in a NUL, the cut falling
 * inside the base64. */
static const char *
case_cir_widest_and_cut(void)
{
    char wide[65];
    struct dw1000_probe_origin o;
    struct dw1000_probe_cir c = {
	.known = true, .xseq = UINT32_MAX, .fp_index = UINT16_MAX,
	.rxpacc = UINT16_MAX, .data = cir_buf, .len = sizeof(cir_buf),
    };
    char   arena[200];
    size_t small_len = 120, want = 0, n;
    int    role, f;

    memset(wide, 'x', sizeof(wide) - 1);
    wide[sizeof(wide) - 1] = '\0';
    o.node = wide;
    o.run  = wide;
    for (role = 0; role < DW1000_PROBE_ROLE__COUNT; role++)
	for (f = 0; f < DW1000_PROBE_CIR_FRAME__COUNT; f++) {
	    o.role  = (dw1000_probe_role_t)role;
	    c.frame = (dw1000_probe_cir_frame_t)f;
	    n = dw1000_probe_cir_format(cir_line, sizeof(cir_line), &c, &o);
	    if (n > want)
		want = n;
	}
    if (want >= DW1000_PROBE_CIR_MAX)
	return REASON("the widest CIR line wants %zu bytes,"
		      " DW1000_PROBE_CIR_MAX is %d", want,
		      DW1000_PROBE_CIR_MAX);

    n = dw1000_probe_cir_format(cir_line, sizeof(cir_line), &c, &o);
    arena[small_len] = (char)0xAA;
    if (dw1000_probe_cir_format(arena, small_len, &c, &o) != n)
	return "a cut line does not report its whole length";
    if (arena[small_len] != (char)0xAA)
	return "the guard byte after the buffer was overwritten";
    if (arena[small_len - 1] != '\0' ||
	memcmp(arena, cir_line, small_len - 1) != 0)
	return "a cut line is not the whole line's prefix, terminated";
    return NULL;
}


/* The record's seq counts the run past the 65535 a 16-bit field repeats
 * at. */
static const char *
case_seq_wide(void)
{
    struct dw1000_probe_record r = {
	.seq = 65536, .status = DW1000_PROBE_STATUS_OK,
    };
    struct dw1000_probe_origin o = { "T1", DW1000_PROBE_ROLE_TWR_INIT, "r1" };
    char buf[DW1000_PROBE_RECORD_MAX];

    dw1000_probe_record_format(buf, sizeof(buf), &r, &o);
    if (strncmp(buf, "TWR seq=65536 ", 14) != 0)
	return REASON("seq 65536 printed as: %.20s", buf);
    r.seq = UINT32_MAX;
    dw1000_probe_record_format(buf, sizeof(buf), &r, &o);
    if (strncmp(buf, "TWR seq=4294967295 ", 19) != 0)
	return REASON("seq UINT32_MAX printed as: %.30s", buf);
    return NULL;
}

/* A record recomputed from instants that earn fewer distances does not
 * keep the bits of the earlier computation. */
static const char *
case_distances_stale_bits(void)
{
    struct dw1000_probe_record r = {
	.present = DW1000_PROBE_F_INSTANTS | DW1000_PROBE_F_SS |
		   DW1000_PROBE_F_SYM | DW1000_PROBE_F_ASYM,
	.t_sp = 0, .t_rp = 0, .t_sr = 1000, .t_rr = 1000,
	.t_sf = 1099511625776ull, .t_rf = 2000,
    };

    /* The instants of case_distances_bad_distance(): a zero sum. */
    if (!dw1000_probe_distances(&r))
	return "stale bits: dw1000_probe_distances() returned false";
    if (r.present & (DW1000_PROBE_F_SYM | DW1000_PROBE_F_ASYM))
	return "stale bits: sym/asym kept from the earlier computation";
    return NULL;
}

/* The interval method on one exchange, with a known offset: the
 * responder 20 ppm fast counts 20 ticks more per million between the
 * POLL and the FINAL than the initiator does, and init_ivl is +20 ppm,
 * the sign of init_ttck and init_carint. The same 20 ppm slow is
 * negative; equal rates are 0; the responder's stamps across the 40-bit
 * wrap change nothing; a missing instant leaves the field absent, and
 * clears a bit an earlier computation set. */
static const char *
case_interval_offset(void)
{
    static const struct {
	const char *name;
	uint64_t    t_rp, t_rf;
	uint64_t    present;
	bool        known;
	int32_t     ppb;
    } t[] = {
	/* t_sp = 1000, t_sf = 1000 + 1e8: the initiator's 1e8 ticks. */
	{ "responder 20 ppm fast", 5000, 5000 + 100002000, 0, true,  20000 },
	{ "responder 20 ppm slow", 5000, 5000 +  99998000, 0, true, -20000 },
	{ "same rate",             5000, 5000 + 100000000, 0, true,      0 },
	{ "responder across the wrap",
	  0xFFFFFFF000ull, (0xFFFFFFF000ull + 100000500) & 0xFFFFFFFFFFull,
	  0, true, 5000 },
	{ "no t_rf", 5000, 5000 + 100002000, DW1000_PROBE_F_T_RF, false, 0 },
	{ "no t_sf", 5000, 5000 + 100002000, DW1000_PROBE_F_T_SF, false, 0 },
	{ "FINAL before POLL", 5000, 4000, 0, false, 0 },
    };
    size_t i;

    for (i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
	struct dw1000_probe_record r = {
	    .present = (DW1000_PROBE_F_INSTANTS | DW1000_PROBE_F_INIT_IVL) &
		       ~t[i].present,
	    .t_sp = 1000, .t_sf = 1000 + 100000000,
	    .t_rp = t[i].t_rp, .t_rf = t[i].t_rf,
	};

	dw1000_probe_interval_offset(&r);
	if (((r.present & DW1000_PROBE_F_INIT_IVL) != 0) != t[i].known)
	    return REASON("%s: init_ivl %s", t[i].name,
			  t[i].known ? "absent" : "present");
	if (t[i].known && r.init_ivl_ppb != t[i].ppb)
	    return REASON("%s: init_ivl_ppb=%d, want %d", t[i].name,
			  (int)r.init_ivl_ppb, (int)t[i].ppb);
    }
    return NULL;
}

/* The cross-exchange offset: POLLs 1e9 initiator ticks apart, received
 * 1e9 + 5000 responder ticks apart, are +5 ppm over two pairs, the
 * responder fast. A pair is taken only from consecutive exchange numbers
 * holding both POLL stamps; nothing taken is no value at all. */
static const char *
case_poll_ivl(void)
{
    struct dw1000_probe_poll_ivl acc = { 0, 0, 0 };
    struct dw1000_probe_record   r[4];
    const uint64_t need = DW1000_PROBE_F_T_SP | DW1000_PROBE_F_T_RP;
    int32_t ppb = 12345;
    size_t  i;

    if (dw1000_probe_poll_ivl_ppb(&acc, &ppb) || ppb != 12345)
	return "poll ivl: a value with no pair";

    memset(r, 0, sizeof(r));
    for (i = 0; i < 4; i++) {
	r[i].xseq    = (uint32_t)(10 + i);
	r[i].present = need;
	/* The initiator's counter wraps between the second and third. */
	r[i].t_sp    = (0xFF00000000ull + i * 1000000000ull) & 0xFFFFFFFFFFull;
	r[i].t_rp    = 7000 + i * 1000005000ull;
    }
    if (!dw1000_probe_poll_ivl_add(&acc, &r[0], &r[1]) ||
	!dw1000_probe_poll_ivl_add(&acc, &r[1], &r[2]))
	return "poll ivl: a consecutive pair refused";
    if (dw1000_probe_poll_ivl_add(&acc, &r[0], &r[2]))
	return "poll ivl: a pair two exchanges apart taken";
    r[3].present = DW1000_PROBE_F_T_SP;
    if (dw1000_probe_poll_ivl_add(&acc, &r[2], &r[3]))
	return "poll ivl: a pair without t_rp taken";
    if (acc.pairs != 2)
	return REASON("poll ivl: %u pairs, want 2", (unsigned)acc.pairs);
    if (!dw1000_probe_poll_ivl_ppb(&acc, &ppb) || ppb != 5000)
	return REASON("poll ivl: %d ppb, want 5000", (int)ppb);
    return NULL;
}

/*----------------------------------------------------------------------*/
/* 11. dw1000_probe_exchange_name()                                     */
/*----------------------------------------------------------------------*/

static const char *
case_exchange_names(void)
{
    if (strcmp(dw1000_probe_exchange_name(DW1000_PROBE_EXCHANGE_SS), "ss") != 0)
	return "exchange SS: wrong name";
    if (strcmp(dw1000_probe_exchange_name(DW1000_PROBE_EXCHANGE_DS), "ds") != 0)
	return "exchange DS: wrong name";
    if (strcmp(dw1000_probe_exchange_name(DW1000_PROBE_EXCHANGE__COUNT), "invalid") != 0)
	return "exchange __COUNT should be 'invalid'";
    if (strcmp(dw1000_probe_exchange_name((dw1000_probe_exchange_t)999), "invalid") != 0)
	return "exchange 999 should be 'invalid'";
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 12. The settle rule                                                  */
/*----------------------------------------------------------------------*/

static const char *
case_settle_params(void)
{
    static const struct dw1000_probe_settle_params def =
	DW1000_PROBE_SETTLE_PARAMS_DEFAULT;
    struct dw1000_probe_settle_params p;

    if (!dw1000_probe_settle_params_valid(&def))
	return "the defaults are refused";
    if (dw1000_probe_settle_lines(&def) != 32)
	return REASON("default line bound %zu, want 30 windows and 2 TEMP",
		      dw1000_probe_settle_lines(&def));
    if (dw1000_probe_settle_params_valid(NULL))
	return "NULL accepted";
    p = def;
    p.window_s = 1; p.interval_ms = 300; p.give_up_s = 100;
    if (dw1000_probe_settle_params_valid(&p))
	return "a window of 3.33 readings accepted";

#define REFUSED(field, value, why)					\
    do {								\
	p = def; p.field = (value);					\
	if (dw1000_probe_settle_params_valid(&p))			\
	    return why " accepted";					\
    } while (0)

    REFUSED(interval_ms,    0,    "a zero interval");
    REFUSED(window_s,       0,    "a zero window");
    REFUSED(threshold_cdeg, 0,    "a zero threshold");
    REFUSED(windows,        1,    "a single window");
    REFUSED(windows,        DW1000_PROBE_SETTLE_WINDOWS_MAX + 1,
	    "more windows than the ring");
    REFUSED(interval_ms,    31000, "a window holding no reading");
    REFUSED(give_up_s,      119,  "a give-up shorter than the windows");
#undef REFUSED

    p = def; p.give_up_s = 120;
    if (!dw1000_probe_settle_params_valid(&p))
	return "a give-up exactly the windows' length refused";

    /* The window's length in readings is held in 32 bits: the last
     * window that fits is accepted, the first that does not is refused. */
    p = def; p.interval_ms = 1; p.window_s = 4294967; p.give_up_s = UINT32_MAX;
    if (!dw1000_probe_settle_params_valid(&p))
	return "a window of UINT32_MAX readings or fewer refused";
    p.window_s = 4294968;
    if (dw1000_probe_settle_params_valid(&p))
	return "a window of more than UINT32_MAX readings accepted";
    return NULL;
}

/* Feeds @p temp() for each reading until the rule leaves SAMPLING for the
 * last time or @p limit readings have gone in; returns the final state
 * and leaves the rule where it ended. */
static dw1000_probe_settle_state_t
settle_until_final(struct dw1000_probe_settle *rule,
		   int16_t (*temp)(uint32_t i), uint32_t limit)
{
    dw1000_probe_settle_state_t st = DW1000_PROBE_SETTLE_SAMPLING;
    uint32_t i;

    for (i = 0; i < limit; i++) {
	st = dw1000_probe_settle_feed(rule, temp(i));
	if (st == DW1000_PROBE_SETTLE_SETTLED ||
	    st == DW1000_PROBE_SETTLE_GAVE_UP)
	    break;
    }
    return st;
}

static int16_t still(uint32_t i)    { (void)i; return 3100; }
static int16_t dither(uint32_t i)   { return (i & 1) ? 3211 : 3100; }
/* 0.15 degree a window: every step between neighbours is under 0.2, and
 * four windows span 0.45. */
static int16_t climb(uint32_t i)    { return (int16_t)(3000 + (i / 30) * 15); }

static const char *
case_settle_still(void)
{
    static const struct dw1000_probe_settle_params def =
	DW1000_PROBE_SETTLE_PARAMS_DEFAULT;
    struct dw1000_probe_settle rule;
    dw1000_probe_settle_state_t st;
    uint32_t i;

    dw1000_probe_settle_start(&rule, &def);

    /* Twenty-nine readings leave the first window open. */
    for (i = 0; i < 29; i++)
	if ((st = dw1000_probe_settle_feed(&rule, 3100)) !=
	    DW1000_PROBE_SETTLE_SAMPLING)
	    return REASON("reading %u closed a window (%s)", i,
			  dw1000_probe_settle_state_name(st));
    /* The thirtieth closes it, and one window has no spread. */
    st = dw1000_probe_settle_feed(&rule, 3100);
    if (st != DW1000_PROBE_SETTLE_UNSETTLED || rule.spread != -1)
	return REASON("first window: %s, spread %ld",
		      dw1000_probe_settle_state_name(st), (long)rule.spread);

    st = settle_until_final(&rule, still, 1000);
    if (st != DW1000_PROBE_SETTLE_SETTLED)
	return REASON("a still die ended %s",
		      dw1000_probe_settle_state_name(st));
    if (rule.closed != 4 || rule.mean != 3100 || rule.spread != 0)
	return REASON("settled at window %lu, mean %d, spread %ld; "
		      "want 4, 3100, 0", (unsigned long)rule.closed,
		      rule.mean, (long)rule.spread);
    /* Final: more readings change nothing. */
    if (dw1000_probe_settle_feed(&rule, 9999) != DW1000_PROBE_SETTLE_SETTLED ||
	rule.closed != 4)
	return "a reading after SETTLED moved the rule";
    return NULL;
}

/* No two consecutive readings within 1.1 degree, and settled all the
 * same: the means are what is compared. */
static const char *
case_settle_dither(void)
{
    static const struct dw1000_probe_settle_params def =
	DW1000_PROBE_SETTLE_PARAMS_DEFAULT;
    struct dw1000_probe_settle rule;
    dw1000_probe_settle_state_t st;

    dw1000_probe_settle_start(&rule, &def);
    st = settle_until_final(&rule, dither, 1000);
    if (st != DW1000_PROBE_SETTLE_SETTLED || rule.closed != 4)
	return REASON("a dithering die ended %s at window %lu",
		      dw1000_probe_settle_state_name(st),
		      (unsigned long)rule.closed);
    /* 3155.5, halves away from zero. */
    if (rule.mean != 3156)
	return REASON("mean %d, want 3156", rule.mean);
    return NULL;
}

static const char *
case_settle_climb(void)
{
    static const struct dw1000_probe_settle_params def =
	DW1000_PROBE_SETTLE_PARAMS_DEFAULT;
    struct dw1000_probe_settle rule;
    dw1000_probe_settle_state_t st;

    dw1000_probe_settle_start(&rule, &def);
    st = settle_until_final(&rule, climb, 10000);
    if (st != DW1000_PROBE_SETTLE_GAVE_UP)
	return REASON("a climbing die ended %s",
		      dw1000_probe_settle_state_name(st));
    if (rule.closed != 30)
	return REASON("gave up at window %lu, want 30 (15 min of 30 s)",
		      (unsigned long)rule.closed);
    if (rule.spread != 45)
	return REASON("spread %ld, want 45", (long)rule.spread);
    if (dw1000_probe_settle_feed(&rule, 3000) != DW1000_PROBE_SETTLE_GAVE_UP)
	return "a reading after GAVE_UP moved the rule";
    return NULL;
}

/* Two readings a window, two windows, threshold 20: means 3100 and 3120
 * are a spread of exactly the threshold, which is not below it. */
static const char *
case_settle_strict_and_negative(void)
{
    static const struct dw1000_probe_settle_params p = {
	.interval_ms = 1000, .window_s = 2, .windows = 2,
	.threshold_cdeg = 20, .give_up_s = 100,
    };
    struct dw1000_probe_settle rule;
    dw1000_probe_settle_state_t st;

    dw1000_probe_settle_start(&rule, &p);
    dw1000_probe_settle_feed(&rule, 3100);
    dw1000_probe_settle_feed(&rule, 3100);
    dw1000_probe_settle_feed(&rule, 3120);
    st = dw1000_probe_settle_feed(&rule, 3120);
    if (st != DW1000_PROBE_SETTLE_UNSETTLED || rule.spread != 20)
	return REASON("spread %ld at the threshold gave %s",
		      (long)rule.spread, dw1000_probe_settle_state_name(st));
    dw1000_probe_settle_feed(&rule, 3139);
    st = dw1000_probe_settle_feed(&rule, 3139);
    if (st != DW1000_PROBE_SETTLE_SETTLED || rule.spread != 19)
	return REASON("spread %ld under the threshold gave %s",
		      (long)rule.spread, dw1000_probe_settle_state_name(st));

    /* -1.5 hundredths rounds away from zero, as +1.5 would. */
    dw1000_probe_settle_start(&rule, &p);
    dw1000_probe_settle_feed(&rule, -1);
    dw1000_probe_settle_feed(&rule, -2);
    if (rule.mean != -2)
	return REASON("mean of -1 and -2 is %d, want -2", rule.mean);
    return NULL;
}

/* The longest window the parameters allow at the shortest interval: a
 * million readings of 30 degrees, whose sum is past int32_t. */
static const char *
case_settle_long_window(void)
{
    static const struct dw1000_probe_settle_params p = {
	.interval_ms = 1, .window_s = 1000, .windows = 2,
	.threshold_cdeg = 20, .give_up_s = 2000,
    };
    struct dw1000_probe_settle rule;
    uint32_t i;

    if (!dw1000_probe_settle_params_valid(&p))
	return "the parameters are refused";
    dw1000_probe_settle_start(&rule, &p);
    for (i = 0; i < 1000000u; i++)
	dw1000_probe_settle_feed(&rule, 3000);
    if (rule.closed != 1 || rule.mean != 3000)
	return REASON("window %lu closed with mean %d, want 1 and 3000",
		      (unsigned long)rule.closed, rule.mean);
    return NULL;
}

static const char *
case_settle_line(void)
{
    static const struct dw1000_probe_settle_params def =
	DW1000_PROBE_SETTLE_PARAMS_DEFAULT;
    static const char want1[] =
	"SETTLE window=1 elapsed=29.0 mean=3100 spread=- threshold=20"
	" state=unsettled node=rpi-d role=rx run=-";
    static const char want4[] =
	"SETTLE window=4 elapsed=119.0 mean=3100 spread=0 threshold=20"
	" state=settled node=rpi-d role=rx run=r7";
    struct dw1000_probe_origin o = {
	.node = "rpi-d", .role = DW1000_PROBE_ROLE_RX, .run = NULL,
    };
    struct dw1000_probe_settle rule;
    char buf[DW1000_PROBE_RECORD_MAX];
    size_t n;
    uint32_t i;

    dw1000_probe_settle_start(&rule, &def);
    for (i = 0; i < 30; i++)
	dw1000_probe_settle_feed(&rule, 3100);
    n = dw1000_probe_settle_format(buf, sizeof(buf), &rule, 290, &o);
    if (strcmp(buf, want1) != 0 || n != strlen(want1))
	return REASON("got \"%s\"", buf);

    settle_until_final(&rule, still, 1000);
    o.run = "r7";
    dw1000_probe_settle_format(buf, sizeof(buf), &rule, 1190, &o);
    if (strcmp(buf, want4) != 0)
	return REASON("got \"%s\"", buf);

    if (strcmp(dw1000_probe_settle_state_name(DW1000_PROBE_SETTLE__COUNT),
	       "invalid") != 0)
	return "state __COUNT should be 'invalid'";
    return NULL;
}


/* The two dies of an exchange (struct dw1000_probe_settle_pair), on a
 * small rule: a reading every 100 ms, 1 s windows of ten, two of them
 * within 0.2 degree, giving up at 4 s. Exchanges every 30 ms. */
static const struct dw1000_probe_settle_params pair_params = {
    .interval_ms = 100, .window_s = 1, .windows = 2,
    .threshold_cdeg = 20, .give_up_s = 4,
};

#define PAIR_INIT (1u << DW1000_PROBE_SETTLE_DIE_INIT)
#define PAIR_RESP (1u << DW1000_PROBE_SETTLE_DIE_RESP)

/* Each die sampled at its interval, not at every exchange: one reading
 * a 100 ms, the first at the start, so the first window closes on the
 * exchange at 900 ms, the tenth due; a still die settles on the second,
 * at 1.9 s, and takes nothing after. */
static const char *
case_settle_pair_sampled(void)
{
    struct dw1000_probe_settle_pair pair;
    const bool    have[2] = { true, true };
    const int16_t temp[2] = { 3100, 2900 };
    unsigned      closed_at[2][3] = { { 0 } };
    unsigned      lines[2] = { 0, 0 };

    dw1000_probe_settle_pair_start(&pair, &pair_params);
    for (uint64_t t = 0; t <= 3000000; t += 30000) {
	const unsigned changed =
	    dw1000_probe_settle_pair_feed(&pair, t, have, temp);

	for (int d = 0; d < 2; d++)
	    if (changed & (1u << d)) {
		if (lines[d] < 3)
		    closed_at[d][lines[d]] = (unsigned)(t / 1000);
		lines[d]++;
	    }
    }
    for (int d = 0; d < 2; d++) {
	if (lines[d] != 2 || closed_at[d][0] != 900 || closed_at[d][1] != 1920)
	    return REASON("die %d: %u lines, windows closed at %u ms and %u ms;"
			  " want 2, at 900 ms and 1920 ms", d, lines[d],
			  closed_at[d][0], closed_at[d][1]);
	if (pair.rule[d].state != DW1000_PROBE_SETTLE_SETTLED ||
	    pair.rule[d].closed != 2)
	    return REASON("die %d: %s after %lu windows", d,
			  dw1000_probe_settle_state_name(pair.rule[d].state),
			  (unsigned long)pair.rule[d].closed);
    }
    if (pair.rule[0].mean != 3100 || pair.rule[1].mean != 2900)
	return "the two series were mixed";
    if (!dw1000_probe_settle_pair_done(&pair))
	return "both settled, not done";
    return NULL;
}

/* Each die its own attempt: one still, the other climbing half a degree
 * a window. The still one settles; the climbing one is fed on, gives up
 * at its fourth window (4 s of 1 s windows), and only then is the pair
 * done. */
static const char *
case_settle_pair_apart(void)
{
    struct dw1000_probe_settle_pair pair;
    const bool have[2] = { true, true };
    uint64_t   t;

    dw1000_probe_settle_pair_start(&pair, &pair_params);
    for (t = 0; t <= 10000000 && !dw1000_probe_settle_pair_done(&pair);
	 t += 30000) {
	const int16_t temp[2] = { 3100, (int16_t)(3000 + (t / 1000000) * 50) };

	(void)dw1000_probe_settle_pair_feed(&pair, t, have, temp);
	if (t < 1920000 && dw1000_probe_settle_pair_done(&pair))
	    return "done before either could settle";
    }
    if (pair.rule[0].state != DW1000_PROBE_SETTLE_SETTLED)
	return REASON("still die: %s",
		      dw1000_probe_settle_state_name(pair.rule[0].state));
    if (pair.rule[1].state != DW1000_PROBE_SETTLE_GAVE_UP ||
	pair.rule[1].closed != 4)
	return REASON("climbing die: %s after %lu windows, want gave-up "
		      "after 4", dw1000_probe_settle_state_name(pair.rule[1].state),
		      (unsigned long)pair.rule[1].closed);
    if (pair.rule[0].closed != 2)
	return REASON("the still die took readings after it settled: %lu "
		      "windows", (unsigned long)pair.rule[0].closed);
    return NULL;
}

/* A die whose readings never come (no REPORT, a refused read) gives up
 * by the clock at the give-up time, once, with no window closed; one
 * whose reading is missing when due takes the next exchange's instead. */
static const char *
case_settle_pair_missing(void)
{
    struct dw1000_probe_settle_pair pair;
    const int16_t temp[2] = { 3100, 2900 };
    unsigned      resp_lines = 0;
    uint64_t      t, gave_up_at = 0;

    dw1000_probe_settle_pair_start(&pair, &pair_params);
    for (t = 0; t <= 6000000; t += 30000) {
	const bool have[2] = { true, false };
	const unsigned changed =
	    dw1000_probe_settle_pair_feed(&pair, t, have, temp);

	if (changed & PAIR_RESP) {
	    resp_lines++;
	    gave_up_at = t;
	}
    }
    if (resp_lines != 1 || gave_up_at != 4020000 ||
	pair.rule[1].state != DW1000_PROBE_SETTLE_GAVE_UP ||
	pair.rule[1].closed != 0)
	return REASON("no readings: %u lines, the last at %lu us, %s, %lu "
		      "windows; want one gave-up line at the first exchange"
		      " past 4 s, no window", resp_lines,
		      (unsigned long)gave_up_at,
		      dw1000_probe_settle_state_name(pair.rule[1].state),
		      (unsigned long)pair.rule[1].closed);
    if (!dw1000_probe_settle_pair_done(&pair))
	return "settled and gave up, not done";

    /* Missing at its due time, the responder's sample is the next
     * exchange's: one reading fed, not skipped. */
    dw1000_probe_settle_pair_start(&pair, &pair_params);
    {
	const bool none[2] = { true, false };
	const bool both[2] = { true, true };

	(void)dw1000_probe_settle_pair_feed(&pair, 0, none, temp);
	if (pair.rule[1].n != 0 || pair.rule[0].n != 1)
	    return "a missing reading was fed";
	(void)dw1000_probe_settle_pair_feed(&pair, 30000, both, temp);
	if (pair.rule[1].n != 1 || pair.rule[0].n != 1)
	    return REASON("after the missing one: %lu and %lu readings, "
			  "want 1 and 1", (unsigned long)pair.rule[0].n,
			  (unsigned long)pair.rule[1].n);
	(void)dw1000_probe_settle_pair_feed(&pair, 60000, both, temp);
	if (pair.rule[1].n != 1)
	    return "the responder fed twice in one interval";
	(void)dw1000_probe_settle_pair_feed(&pair, 120000, both, temp);
	if (pair.rule[1].n != 2 || pair.rule[0].n != 2)
	    return REASON("at 120 ms: %lu and %lu readings, want 2 and 2",
			  (unsigned long)pair.rule[0].n,
			  (unsigned long)pair.rule[1].n);
    }
    return NULL;
}

/* The pair's SETTLE line: `die=` before the origin. */
static const char *
case_settle_pair_line(void)
{
    static const char want[] =
	"SETTLE window=1 elapsed=0.9 mean=2900 spread=- threshold=20"
	" state=unsettled die=resp node=rpi-c role=twr end=init run=r7";
    const struct dw1000_probe_origin o = {
	.node = "rpi-c", .role = DW1000_PROBE_ROLE_TWR_INIT, .run = "r7",
    };
    struct dw1000_probe_settle_pair pair;
    const bool    have[2] = { true, true };
    const int16_t temp[2] = { 3100, 2900 };
    char buf[DW1000_PROBE_RECORD_MAX];
    size_t n;

    dw1000_probe_settle_pair_start(&pair, &pair_params);
    for (uint64_t t = 0; t <= 900000; t += 100000)
	(void)dw1000_probe_settle_pair_feed(&pair, t, have, temp);
    n = dw1000_probe_settle_die_format(buf, sizeof(buf),
				       &pair.rule[DW1000_PROBE_SETTLE_DIE_RESP],
				       9, DW1000_PROBE_SETTLE_DIE_RESP, &o);
    if (strcmp(buf, want) != 0 || n != strlen(want))
	return REASON("got \"%s\"", buf);
    if (strcmp(dw1000_probe_settle_die_name(DW1000_PROBE_SETTLE_DIE_INIT),
	       "init") != 0 ||
	strcmp(dw1000_probe_settle_die_name(DW1000_PROBE_SETTLE_DIE__COUNT),
	       "invalid") != 0)
	return "die names";
    return NULL;
}


/*----------------------------------------------------------------------*/
/* Plumbing                                                             */
/*----------------------------------------------------------------------*/

int
main(void)
{
    step("complete record",            case_complete_record());
    step("cleared bit prints -",       case_cleared_bits());
    step("each field alone",           case_each_field_alone());
    step("negative distances",         case_negative_distances());
    step("clock offsets",              case_clock_offsets());
    step("time tracking, raw",         case_time_tracking_raw());
    step("NULL/empty node and run",    case_null_and_empty_origin());
    step("status names",               case_status_names());
    step("role names",                 case_role_names());
    step("role lookup round-trip",     case_role_lookup());
    step("pack power",                 case_pack_power());
    step("truncation",                 case_truncation());
    step("STATS/READY/TEMP lines",     case_stats_ready_temp());
    step("distances: no drift (A)",    case_distances_no_drift());
    step("distances: drift (B)",       case_distances_drift());
    step("distances: 40-bit wrap (C)", case_distances_wrap());
    step("distances: ss only",         case_distances_ss_only());
    step("distances: missing instant", case_distances_missing_instant());
    step("distances: zero-sum",        case_distances_bad_distance());
    step("distances: a peer's wide interval",
	 case_distances_wide_interval());
    step("distances: past int32_t, absent",
	 case_distances_too_far());
    step("status after a REPORT",      case_report_status());
    step("the widest TWR line fits",   case_record_widest());
    step("TWRR line, complete",        case_twrr_complete());
    step("TWRR line, cleared bit",     case_twrr_cleared_bits());
    step("the widest TWRR line fits",  case_twrr_widest());
    step("CIR line, the whole accumulator", case_cir_line());
    step("CIR line, base64 padding",   case_cir_base64_vectors());
    step("CIR line, a lost CIR",       case_cir_lost());
    step("CIR frame names",            case_cir_frame_names());
    step("the widest CIR line fits, a cut one ends",
					case_cir_widest_and_cut());
    step("a long run's seq",           case_seq_wide());
    step("distances: stale bits",      case_distances_stale_bits());
    step("interval offset, one exchange", case_interval_offset());
    step("interval offset, POLL to POLL", case_poll_ivl());
    step("exchange names",             case_exchange_names());
    step("settle: parameters",         case_settle_params());
    step("settle: a still die",        case_settle_still());
    step("settle: a dithering die",    case_settle_dither());
    step("settle: a steady climb",     case_settle_climb());
    step("settle: strict, negative",   case_settle_strict_and_negative());
    step("settle: a long window's mean", case_settle_long_window());
    step("settle: the SETTLE line",    case_settle_line());
    step("settle pair: each die sampled at its interval",
	 case_settle_pair_sampled());
    step("settle pair: each die its own attempt",
	 case_settle_pair_apart());
    step("settle pair: a die's readings missing",
	 case_settle_pair_missing());
    step("settle pair: the SETTLE line names the die",
	 case_settle_pair_line());

    return failures == 0 ? 0 : 1;
}
