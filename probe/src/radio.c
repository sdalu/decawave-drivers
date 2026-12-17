/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The radio a run uses: see <dw1000/probe/radio.h>. Every rule about what
 * the chip accepts is the driver's (dw1000_validate_*(),
 * dw1000_radio_is_valid()); what is here is spelling, units and the
 * line.
 */

#include <limits.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <dw1000/dw1000.h>
#include <dw1000/dw1000_state.h>
#include <dw1000/dw1000_validate.h>
#include <dw1000/probe/osal.h>
#include <dw1000/probe/record.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/radio.h>

#include "fmt.h"


static void
say(const char **errmsg, const char *why)
{
    if (errmsg != NULL)
        *errmsg = why;
}


/*======================================================================*/
/* Settings                                                             */
/*======================================================================*/

void
dw1000_probe_radio_default(struct dw1000_probe_radio *radio,
                           uint16_t tx_antenna_delay,
                           uint16_t rx_antenna_delay)
{
    radio->channel          = 5;
    radio->bitrate_kbps     = 6800;
    radio->prf_mhz          = 64;
    /* 128 is a proprietary length; a build without them takes the
     * shortest standard one, or the defaults would not validate. */
    radio->preamble         = DW1000_WITH_PROPRIETARY_PREAMBLE_LENGTH ? 128
                                                                      : 64;
    radio->pac              = 8;
    radio->tx_code          = 10;
    radio->rx_code          = 10;
    /* The standard SFD as a start value only: the parser refuses a run
     * on the air that names no --sfd, so no run takes this one, nor the
     * build's, unasked. */
    radio->sfd_decawave     = false;
    radio->tx_antenna_delay = tx_antenna_delay;
    radio->rx_antenna_delay = rx_antenna_delay;
}


/*======================================================================*/
/* Spelling                                                             */
/*======================================================================*/

/* A whole number, as typed: digits only, so that "5x" and "-1" are not
 * read as 5 and as a large unsigned. */
static bool
whole(const char *s, unsigned long max, unsigned long *out)
{
    char *end;
    unsigned long v;

    if (*s < '0' || *s > '9')
        return false;
    v = strtoul(s, &end, 10);
    if (*end != '\0' || v > max)
        return false;
    *out = v;
    return true;
}

/* The option's value when @p arg is `--name=value`, else NULL. */
static const char *
value_of(const char *arg, const char *name)
{
    size_t n = strlen(name);

    if (strncmp(arg, name, n) != 0 || arg[n] != '=')
        return NULL;
    return arg + n + 1;
}

dw1000_probe_radio_option_t
dw1000_probe_radio_option(struct dw1000_probe_radio *radio, const char *arg,
                          const char **errmsg)
{
    const char *v;
    unsigned long n;

    say(errmsg, NULL);

    /* Each numeric field: parsed, then checked on its own by the driver's
     * validator, whose message says what the accepted values are. */
#define FIELD(name, validate, field, max)                               \
    if ((v = value_of(arg, name)) != NULL) {                            \
        if (!whole(v, ULONG_MAX, &n)) {                                 \
            say(errmsg, name " takes a whole number");                  \
            return DW1000_PROBE_RADIO_OPTION_BAD;                       \
        }                                                               \
        /* Over the field: the validator sees the field's largest value, \
         * for its accepted-values message; nothing is stored. */       \
        bool over = n > (max);                                          \
        if (over)                                                       \
            n = (max);                                                  \
        if (!validate((int)n, NULL, errmsg))                            \
            return DW1000_PROBE_RADIO_OPTION_BAD;                       \
        if (over) {                                                     \
            say(errmsg, name " is out of range");                       \
            return DW1000_PROBE_RADIO_OPTION_BAD;                       \
        }                                                               \
        field;                                                          \
        return DW1000_PROBE_RADIO_OPTION_SET;                           \
    }

    FIELD("--channel",  dw1000_validate_channel, radio->channel      = (uint8_t)n,  255)
    FIELD("--bitrate",  dw1000_validate_bitrate, radio->bitrate_kbps = (uint16_t)n, 65535)
    FIELD("--prf",      dw1000_validate_prf,     radio->prf_mhz      = (uint8_t)n,  255)
    FIELD("--preamble", dw1000_validate_plen,    radio->preamble     = (uint16_t)n, 65535)
    FIELD("--pac",      dw1000_validate_pac,     radio->pac          = (uint8_t)n,  255)
    FIELD("--code",     dw1000_validate_pcode,
          radio->tx_code = radio->rx_code = (uint8_t)n, 255)
    FIELD("--tx-code",  dw1000_validate_pcode,   radio->tx_code      = (uint8_t)n,  255)
    FIELD("--rx-code",  dw1000_validate_pcode,   radio->rx_code      = (uint8_t)n,  255)
#undef FIELD

    if ((v = value_of(arg, "--sfd")) != NULL) {
        if (strcmp(v, "decawave") == 0) {
#if DW1000_WITH_PROPRIETARY_SFD
            radio->sfd_decawave = true;
#else
            say(errmsg, "the Decawave SFD needs a driver built with "
                        "DW1000_WITH_PROPRIETARY_SFD");
            return DW1000_PROBE_RADIO_OPTION_BAD;
#endif
        } else if (strcmp(v, "standard") == 0) {
            radio->sfd_decawave = false;
        } else {
            say(errmsg, "--sfd is decawave or standard");
            return DW1000_PROBE_RADIO_OPTION_BAD;
        }
        return DW1000_PROBE_RADIO_OPTION_SET;
    }

    /* Antenna delays, in device ticks, one way: the unit the chip holds
     * and the SETUP line prints, so a value read off one capture can be
     * typed into the next run unchanged. Every 16-bit value is a delay
     * the chip takes. */
    {
        static const char *const names[] = {
            "--antenna-delay", "--tx-antenna-delay", "--rx-antenna-delay",
        };
        size_t i;

        for (i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
            if ((v = value_of(arg, names[i])) == NULL)
                continue;
            if (!whole(v, 65535, &n)) {
                say(errmsg, "an antenna delay is device ticks, 0 .. 65535");
                return DW1000_PROBE_RADIO_OPTION_BAD;
            }
            if (i != 2) radio->tx_antenna_delay = (uint16_t)n;
            if (i != 1) radio->rx_antenna_delay = (uint16_t)n;
            return DW1000_PROBE_RADIO_OPTION_SET;
        }
    }

    return DW1000_PROBE_RADIO_OPTION_NONE;
}


/*======================================================================*/
/* Value parsers                                                        */
/*======================================================================*/

/* A short address: hex only, "0x" then 1 to 4 hex digits, 0x0001 ..
 * 0xffff. By hand: strtol() would also take a sign, leading blanks, and
 * under base 0 a decimal or an octal number. A shell on any platform
 * calls this. */
bool
dw1000_probe_parse_addr(const char *s, uint16_t *out)
{
    unsigned long v = 0;
    int digits = 0;

    if (s[0] != '0' || (s[1] != 'x' && s[1] != 'X'))
        return false;
    for (const char *p = s + 2; *p != '\0'; p++, digits++) {
        const char c = *p;
        int d;

        if (c >= '0' && c <= '9')      d = c - '0';
        else if (c >= 'a' && c <= 'f') d = c - 'a' + 10;
        else if (c >= 'A' && c <= 'F') d = c - 'A' + 10;
        else                           return false;
        if (digits == 4)
            return false;
        v = v * 16 + (unsigned long)d;
    }
    if (digits == 0 || v == 0)
        return false;
    *out = (uint16_t)v;
    return true;
}


/* The grammar and grid of --power=, which a shell on any platform
 * calls: tenths of a dB, hand-parsed because the chip's grid is half-dB
 * steps and a float would only invite a value between two settings.
 */
bool
dw1000_probe_parse_power(const char *s, uint8_t *encoded)
{
    if (strcmp(s, "auto") == 0) {
        *encoded = DW1000_TX_POWER_AUTO;
        return true;
    }

    const char *p = s;
    int tenths = 0, digits = 0;

    /* Stopped once well past the most (30.5 dB), as dw1000_probe_parse_cdeg()
     * is: a digit left over refuses the value, where taking it would overflow
     * int for a long enough one. */
    for (; *p >= '0' && *p <= '9' && tenths < 1000; p++) {
        tenths = tenths * 10 + (*p - '0');
        digits++;
    }
    tenths *= 10;
    if (*p == '.') {
        p++;
        if (*p < '0' || *p > '9')
            return false;
        tenths += (*p++ - '0');
    }
    if (digits == 0 || *p != '\0')
        return false;
    if (tenths % 5 != 0 || tenths > 305)
        return false;

    *encoded = DW1000_TX_POWER_05DB((uint8_t)(tenths / 5));
    return true;
}


/* Degrees with at most two decimals, to hundredths: "0.2" -> 20. By hand
 * for the reason dw1000_probe_parse_power() gives; the grammar of
 * --settle-threshold, which a shell on any platform calls. */
bool
dw1000_probe_parse_cdeg(const char *s, uint16_t *out)
{
    const char *p = s;
    unsigned long v = 0;
    int digits = 0, decimals = 0;

    for (; *p >= '0' && *p <= '9' && v < 1000; p++, digits++)
        v = v * 10 + (unsigned long)(*p - '0');
    if (*p == '.') {
        /* A digit after the point, as dw1000_probe_parse_power() asks. */
        if (p[1] < '0' || p[1] > '9')
            return false;
        for (p++; *p >= '0' && *p <= '9' && decimals < 2; p++, decimals++)
            v = v * 10 + (unsigned long)(*p - '0');
    }
    if (digits == 0 || *p != '\0')
        return false;
    for (; decimals < 2; decimals++)
        v *= 10;
    if (v == 0 || v > 65535)
        return false;
    *out = (uint16_t)v;
    return true;
}



/*======================================================================*/
/* Validation                                                           */
/*======================================================================*/

bool
dw1000_probe_radio_resolve(const struct dw1000_probe_radio *radio,
                           uint8_t tx_power, struct dw1000_radio *out,
                           const char **errmsg)
{
    memset(out, 0, sizeof(*out));
    say(errmsg, NULL);

    if (!dw1000_validate_channel(radio->channel,      &out->channel,  errmsg) ||
        !dw1000_validate_bitrate(radio->bitrate_kbps, &out->bitrate,  errmsg) ||
        !dw1000_validate_prf    (radio->prf_mhz,      &out->prf,      errmsg) ||
        !dw1000_validate_plen   (radio->preamble,     &out->tx_plen,  errmsg) ||
        !dw1000_validate_pac    (radio->pac,          &out->rx_pac,   errmsg) ||
        !dw1000_validate_pcode  (radio->tx_code,      &out->tx_pcode, errmsg) ||
        !dw1000_validate_pcode  (radio->rx_code,      &out->rx_pcode, errmsg))
        return false;

#if DW1000_WITH_PROPRIETARY_SFD
    out->proprietary.sfd = radio->sfd_decawave ? 1 : 0;
#else
    if (radio->sfd_decawave) {
        say(errmsg, "the Decawave SFD needs a driver built with "
                    "DW1000_WITH_PROPRIETARY_SFD");
        return false;
    }
#endif
    out->tx_power = tx_power;

    /* Every field passed on its own, so a refusal here is the
     * combination's. The message names the two rules across fields the
     * driver has; the verdict is the driver's, whatever the message. */
    if (!dw1000_radio_is_valid(out)) {
        say(errmsg, "the driver refuses this combination: a preamble code "
                    "must suit the PRF (1..8 at 16 MHz, 9..24 at 64 MHz, "
                    "UM 10.5), and the preamble length the bit rate (64 at "
                    "6.8M, 128 to 1024 at 850k and 6.8M, above 1024 at "
                    "110k, UM table 32)");
        return false;
    }
    return true;
}


/*======================================================================*/
/* The line                                                             */
/*======================================================================*/

static unsigned
pac_symbols(uint8_t pac)
{
    switch (pac) {
    case DW1000_PAC8:  return 8;
    case DW1000_PAC16: return 16;
    case DW1000_PAC32: return 32;
    case DW1000_PAC64: return 64;
    }
    return 0;
}

static const char *
send_name(dw1000_probe_send_t send)
{
    switch (send) {
    case DW1000_PROBE_SEND_IMMEDIATE: return "immediate";
    case DW1000_PROBE_SEND_DELAYED:   return "delayed";
    case DW1000_PROBE_SEND_NONE:      return "-";
    case DW1000_PROBE_SEND__COUNT:    break;
    }
    return "invalid";
}

size_t
dw1000_probe_radio_format(char *buf, size_t len, dw1000_t *dw,
                          dw1000_probe_send_t send, bool cir,
                          uint8_t frame_len,
                          const struct dw1000_probe_identity *id,
                          const struct dw1000_probe_origin *origin)
{
    static const struct dw1000_probe_identity none = { 0 };
    dw1000_radio_state_t st;
    uint8_t  pac;
    uint8_t  half_db;
    unsigned power;
    char     power_str[16];
    int      n;

    dw1000_get_radio_state(dw, &st);
    pac = dw->radio.rx_pac;

    half_db = dw1000_tx_power_to_05db(st.tx_power);
    power   = half_db * 5u;
    if (half_db == UINT8_MAX)
        snprintf(power_str, sizeof power_str, "off");
    else
        snprintf(power_str, sizeof power_str, "%u.%u", power / 10,
                 power % 10);

    n = snprintf(buf, len,
        "SETUP channel=%u bitrate=%u prf=%u preamble=%u pac=%u"
        " tx_code=%u rx_code=%u sfd=%s tx_antd=%u rx_antd=%u"
        " tx_power_db=%s dblbuff=%u rxauto=%u send=%s cir=%u",
        (unsigned)st.tx_channel, (unsigned)st.bitrate_kbps,
        (unsigned)st.rx_prf, (unsigned)st.tx_plen, pac_symbols(pac),
        (unsigned)st.tx_pcode, (unsigned)st.rx_pcode,
        st.dwsfd ? "decawave" : "standard",
        (unsigned)st.tx_antenna_delay, (unsigned)st.rx_antenna_delay,
        power_str,
        (unsigned)(dw->config->dblbuff != 0),
        (unsigned)(dw->config->rxauto != 0),
        send_name(send), (unsigned)cir);
    if (n < 0)
        return 0;

    size_t total = (size_t)n;
    size_t used;

    /* On a padded run alone, so that a run padding nothing prints the
     * line it prints without the option. */
    if (frame_len != 0) {
        used = total < len ? total : (len > 0 ? len - 1 : 0);
        int p = snprintf(buf + used, len - used, " len=%u",
                         (unsigned)frame_len);
        total += p < 0 ? 0 : (size_t)p;
    }

    /* Which build, on which host, scheduled how: the driver's own
     * version, the rest the application's. */
    if (id == NULL)
        id = &none;
    used = total < len ? total : (len > 0 ? len - 1 : 0);
    int b = snprintf(buf + used, len - used,
                     " driver=%s app=%s bitters=%s firmware=%s host=%s"
                     " sched=%s governor=%s",
                     DW1000_VERSION_FULL, fmt_str(id->app),
                     fmt_str(id->bitters), fmt_str(id->firmware), fmt_str(id->host),
                     fmt_str(id->sched), fmt_str(id->governor));
    total += b < 0 ? 0 : (size_t)b;
    if (origin == NULL)
        return total;

    used = total < len ? total : (len > 0 ? len - 1 : 0);
    int m = snprintf(buf + used, len - used,
                     " node=%s role=" DW1000_PROBE_ROLE_FMT " run=%s",
                     fmt_str(origin->node),
                     DW1000_PROBE_ROLE_ARGS(origin->role),
                     fmt_str(origin->run));
    return total + (m < 0 ? 0 : (size_t)m);
}
