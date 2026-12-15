/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_PROBE_ROLE_H
#define DW1000_PROBE_ROLE_H

/**
 * @file    role.h
 * @brief   What the instrument can be asked to do.
 *
 * The set of roles is the instrument's definition, so it is here. How a
 * particular host spells the verb that selects one (a shell subcommand,
 * an argv word, a key in a config file) is the application's, and may
 * differ. What must not differ is what is printed: `role=` and, for a
 * role of two ends (the ranging exchange, the sequence), `end=` right
 * after it. That is read by one parser, and a board saying `role=resp` where a Linux host says
 * `role=twr end=resp` would make the parser need to know which it was
 * reading.
 *
 * @addtogroup PROBE
 * @{
 */

#include <stdbool.h>

/**
 * @brief The roles.
 */
typedef enum {
    DW1000_PROBE_ROLE_TWR_INIT = 0,    /**< initiator of the four-frame exchange  */
    DW1000_PROBE_ROLE_TWR_RESP,        /**< responder; answers POLLs, emits TWRR  */
    DW1000_PROBE_ROLE_TX,              /**< transmit only: heats the far end, a
                                            plain traffic source                */
    DW1000_PROBE_ROLE_RX,              /**< receive only: heats this end          */
    DW1000_PROBE_ROLE_TEMPERATURE,     /**< radio stopped, sample the die         */
    DW1000_PROBE_ROLE_SEQ_SEND,        /**< a sequence of frames, each after
                                            a chosen radio history (seq.h)    */
    DW1000_PROBE_ROLE_SEQ_RECEIVE,     /**< the stamps of the sequence's
                                            frames, another chip's (seq.h)    */
    DW1000_PROBE_ROLE_SPITIME,         /**< the host time of each driver
                                            operation (spitime.h)               */
    DW1000_PROBE_ROLE_CHECK,           /**< can this node be measured: the
                                            wiring and the bus checked
                                            (check.h)                           */
    DW1000_PROBE_ROLE_RXCLEAR,         /**< what a status clear does to a
                                            frame, both buffers held
                                            (rxclear.h)                         */
    DW1000_PROBE_ROLE_DSEND,           /**< the delayed-send lead this host
                                            affords under a chosen load
                                            (solo.h)                            */
    DW1000_PROBE_ROLE__COUNT
} dw1000_probe_role_t;

/**
 * @brief The canonical spelling of a role, as printed in `role=`.
 *
 * These spellings and no others:
 *
 *     "twr"  "tx"  "rx"  "temperature"  "seq"  "spitime"  "check"
 *     "rxclear"  "dsend"
 *
 * Both ends of the ranging exchange are "twr", both of the sequence
 * "seq"; dw1000_probe_role_end() tells them apart.
 *
 * They are written out here because this is where a `resp`-versus-`twr`
 * drift would otherwise happen unseen, inside an implementation nobody
 * re-reads.
 *
 * Never returns NULL; an out-of-range role gives "invalid".
 */
const char *dw1000_probe_role_name(dw1000_probe_role_t role);

/**
 * @brief The end a role is, as printed in `end=`.
 *
 * "init" for DW1000_PROBE_ROLE_TWR_INIT, "resp" for
 * DW1000_PROBE_ROLE_TWR_RESP, "send" for DW1000_PROBE_ROLE_SEQ_SEND,
 * "receive" for DW1000_PROBE_ROLE_SEQ_RECEIVE, NULL for every other role
 * (and for an out-of-range one): those print no `end=`.
 */
const char *dw1000_probe_role_end(dw1000_probe_role_t role);

/**
 * @brief printf pieces that print a role as `role=` and, when it has
 *        one, ` end=`: use `"role=" DW1000_PROBE_ROLE_FMT` with
 *        DW1000_PROBE_ROLE_ARGS(role) among the arguments.
 *
 * The argument expands to three arguments and evaluates its role twice.
 * Every printer of `role=` goes through this, so the `end=` key cannot be
 * left out of one line.
 */
#define DW1000_PROBE_ROLE_FMT "%s%s%s"
#define DW1000_PROBE_ROLE_ARGS(role) \
    dw1000_probe_role_name(role), \
    dw1000_probe_role_end(role) != NULL ? " end=" : "", \
    dw1000_probe_role_end(role) != NULL ? dw1000_probe_role_end(role) : ""

/**
 * @brief The role a canonical name and end denote.
 *
 * The inverse of dw1000_probe_role_name() and dw1000_probe_role_end().
 * Matching is exact: a shell that wants to accept abbreviations does that
 * itself, because which abbreviations are acceptable is a question about
 * that shell's users. For "twr" the end must be "init" or "resp", for
 * "seq" "send" or "receive"; for every other role it must be NULL.
 *
 * @param[in]  name  a canonical name
 * @param[in]  end   the end word, or NULL for a role that has none
 * @param[out] role  set only on success
 * @return     true if the pair was recognised
 */
bool dw1000_probe_role_lookup(const char *name, const char *end,
                              dw1000_probe_role_t *role);

/** @} */

#endif
