/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_PROBE_ARGS_H
#define DW1000_PROBE_ARGS_H

/**
 * @file    args.h
 * @brief   A run's words into struct dw1000_probe_params: one grammar,
 *          one table, every shell.
 *
 * THE GRAMMAR. The words after the program name:
 *
 *     [options] <verb> [<word>] <positional>... [options]
 *
 *     verb word   the command (dw1000_probe_args_cmds[]): `twr init`,
 *                 `seq send`, `tx`, `dsend`, `info`, ...
 *     positional  the command's own, in table order: an address, a
 *                 count, a duration; a count is always positional
 *     option      `--name`, `--name=value`; anywhere; `--` ends them
 *
 * THE VALUES. Each option and each positional is one row of
 * dw1000_probe_args_table[]: its name, its type, the commands that take
 * it, its field in struct dw1000_probe_params, its range, its default
 * and its help line. The types:
 *
 *     type       as typed                 stored
 *     flag       --ss                     the row's value, in a bool
 *     count      --warmup=7, 30           a whole number, min to max
 *     duration   --gap=10ms, 1.5ms, 60s   microseconds over the field's
 *                                         unit, min to max microseconds
 *     durations  --sweep=100us,0.2ms      one to n durations, and n
 *     pair       --leads=17ms,2ms         two durations, two fields
 *                --cpu=300us/1ms
 *     listen     --listen=400us,100us     a listen and an idle, the
 *                --listen=400us           idle 0us when left out, in a
 *                                         struct dw1000_probe_listen
 *     enum       --io, --io=rearm         the word's index
 *     words      --force=sys,ldo          one bit per word given, by
 *                                         the word's index
 *     reply      --reply-lead=3ms         the duration, and the row's
 *                                         reply mode
 *     address    0xc939                   dw1000_probe_parse_addr()
 *     radio      --channel=5              dw1000_probe_radio_option()
 *     power      --power=12.5             dw1000_probe_parse_power()
 *     degrees    --settle-threshold=0.2   dw1000_probe_parse_cdeg()
 *
 * A duration always carries its unit, `us`, `ms` or `s`, and may have
 * decimals as long as it is a whole number of microseconds; a field
 * held in seconds takes whole seconds. A bare number is refused: the
 * unit is never guessed. The PARAMS keys keep their unit in their
 * names (`gap_us`, `seconds`).
 *
 * ONE MEANING PER ROW. A name may have several rows, each for other
 * commands (`--gap` is four: between two exchanges for twr init,
 * between two frames' slots for tx and for dsend, after each frame for
 * seq send): each row says what the option means for its
 * commands.
 *
 * THE CHECKS. An option a command does not take is refused, not
 * ignored; so is a value out of its row's range, an option given twice
 * (each spelling is its own row: `--code` then `--tx-code` is not a
 * repeat), a missing or extra positional, and the combinations the
 * roles cannot run (each role's *_params_valid()). Every refusal is
 * one message naming the command, the option and what it accepts.
 * The checks that need the radio up (a lead against the preamble's
 * airtime, a reply time against the frame's) are the shell's, after
 * bring-up.
 *
 * THE CALLER'S. The parser starts from the params it is given: a host
 * passes dw1000_probe_params_default()'s, a board its sticky settings.
 * dw1000_probe_args::given then says which rows the words named, so
 * that a board keeps only those. Options no row names go to the
 * caller's hook (the host's `--node`, `--run`, `--rt`) before they are
 * refused as unknown.
 *
 * Nothing here allocates: the tables are const, a parse holds a
 * struct dw1000_probe_args (a few words) and the caller's error buffer.
 *
 * @addtogroup PROBE
 * @{
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <dw1000/probe/role.h>
#include <dw1000/probe/run.h>

/*===========================================================================*/
/* Commands                                                                  */
/*===========================================================================*/

/**
 * @brief What the verb and its word select: a role, one side of one, or
 *        a read-back.
 */
typedef enum {
    DW1000_PROBE_CMD_TWR_INIT = 0,
    DW1000_PROBE_CMD_TWR_RESP,
    DW1000_PROBE_CMD_TX,
    DW1000_PROBE_CMD_RX,
    DW1000_PROBE_CMD_TEMPERATURE,
    DW1000_PROBE_CMD_SEQ_SEND,
    DW1000_PROBE_CMD_SEQ_RECEIVE,
    DW1000_PROBE_CMD_SPITIME_CALLS,
    DW1000_PROBE_CMD_SPITIME_EVENTS,
    DW1000_PROBE_CMD_CHECK,
    DW1000_PROBE_CMD_RXCLEAR,
    DW1000_PROBE_CMD_DSEND,
    DW1000_PROBE_CMD_INFO,             /**< read-back: no role runs     */
    DW1000_PROBE_CMD_CONFIG,           /**< read-back                   */
    DW1000_PROBE_CMD_POWER,            /**< read-back                   */
    DW1000_PROBE_CMD__COUNT
} dw1000_probe_cmd_t;

/** @brief A command as a bit of a dw1000_probe_arg::cmds set. */
#define DW1000_PROBE_CMD_BIT(c)  (1u << (c))

/** @brief Every command, the read-backs included. */
#define DW1000_PROBE_CMDS_ALL    (DW1000_PROBE_CMD_BIT(DW1000_PROBE_CMD__COUNT) - 1u)

/**
 * @brief One command: its words, the role it runs, its help line.
 */
struct dw1000_probe_args_cmd {
    const char         *name;   /**< as messages print it: "twr init"   */
    const char         *verb;   /**< the first word: "twr"              */
    const char         *word;   /**< the second, or NULL: "init"        */
    dw1000_probe_role_t role;   /**< DW1000_PROBE_ROLE__COUNT for a
                                     read-back                          */
    const char         *help;   /**< one line                           */
};

/** @brief The commands, indexed by dw1000_probe_cmd_t. */
extern const struct dw1000_probe_args_cmd
    dw1000_probe_args_cmds[DW1000_PROBE_CMD__COUNT];

/*===========================================================================*/
/* The table                                                                 */
/*===========================================================================*/

/**
 * @brief A row's type: how its value is typed and stored (the table at
 *        the top of this file).
 */
typedef enum {
    DW1000_PROBE_ARG_FLAG = 0,
    DW1000_PROBE_ARG_COUNT,
    DW1000_PROBE_ARG_DURATION,
    DW1000_PROBE_ARG_DURATIONS,
    DW1000_PROBE_ARG_PAIR,
    DW1000_PROBE_ARG_LISTEN,
    DW1000_PROBE_ARG_ENUM,
    DW1000_PROBE_ARG_REPLY,
    DW1000_PROBE_ARG_ADDRESS,
    DW1000_PROBE_ARG_RADIO,
    DW1000_PROBE_ARG_POWER,
    DW1000_PROBE_ARG_DEGREES,
    DW1000_PROBE_ARG_WORDS,
    DW1000_PROBE_ARG__COUNT
} dw1000_probe_arg_type_t;

/** @brief dw1000_probe_arg::flags: a positional, not an option. */
#define DW1000_PROBE_ARG_POSITIONAL 0x01u
/** @brief A positional that may be left out, or an option whose value
 *         may (`--io` alone is its row's dw1000_probe_arg::min). */
#define DW1000_PROBE_ARG_OPTIONAL   0x02u
/** @brief Given, it sets dw1000_probe_params::settle too. */
#define DW1000_PROBE_ARG_SETTLE     0x04u

/**
 * @brief One option or positional: a row of the table.
 */
struct dw1000_probe_arg {
    const char *name;      /**< without its `--`; a positional's name
                                as usage prints it, `<count>`         */
    const char *metavar;   /**< the value as usage prints it, or NULL */
    const char *help;      /**< what it means for its commands        */
    const char *def;       /**< the default as typed, or NULL: the
                                row's value in the params the caller
                                starts from, which the test holds to
                                dw1000_probe_params_default()        */
    const char *const *words; /**< enum, words: its words,
                                   NULL-terminated                   */
    uint64_t    min;       /**< count: the least; duration(s), pair,
                                listen: microseconds (listen: the
                                listen's, the idle's being 0); flag:
                                the value set; enum: the index a bare
                                option takes; reply: the
                                dw1000_probe_reply_t                  */
    uint64_t    max;       /**< count: the most; duration(s), pair,
                                listen: microseconds (listen: each)   */
    void      (*bounds)(uint64_t *min, uint64_t *max);
                           /**< count, duration, reply: NULL, or what
                                narrows the range usage and refusals
                                print to the one the role's library
                                gives for the default params
                                (dw1000_probe_args_range()). The parser
                                checks @p min and @p max; the checks
                                across rows refuse the rest against the
                                params the parse holds                */
    uint32_t    cmds;      /**< the commands that take it, by
                                DW1000_PROBE_CMD_BIT()                */
    uint32_t    unit_us;   /**< duration(s), pair, listen: the field's
                                unit                                  */
    uint16_t    offset;    /**< its field in struct dw1000_probe_params;
                                listen: a struct dw1000_probe_listen   */
    uint16_t    offset2;   /**< durations: the count's field (uint8_t);
                                pair: the second value's field;
                                reply: the mode's                     */
    uint8_t     size;      /**< count, enum: the field's size         */
    uint8_t     type;      /**< dw1000_probe_arg_type_t               */
    uint8_t     flags;     /**< DW1000_PROBE_ARG_POSITIONAL, ...      */
    uint8_t     n;         /**< durations: the most values; pair: the
                                character between the two             */
};

/** @brief The rows, options and positionals, in usage order. */
extern const struct dw1000_probe_arg dw1000_probe_args_table[];
/** @brief How many rows dw1000_probe_args_table[] has. */
extern const size_t dw1000_probe_args_rows;

/** @brief The most rows dw1000_probe_args::given records. */
#define DW1000_PROBE_ARGS_ROWS_MAX 96u

/*===========================================================================*/
/* Parsing                                                                   */
/*===========================================================================*/

/**
 * @brief What a parse found besides the values.
 */
struct dw1000_probe_args {
    dw1000_probe_cmd_t cmd;    /**< DW1000_PROBE_CMD__COUNT until known */
    uint32_t given[DW1000_PROBE_ARGS_ROWS_MAX / 32u];
                               /**< the rows the words named, by index  */
};

/** @brief dw1000_probe_args_hook_t's answer: the option is not the
 *         caller's either, and is refused as unknown. */
#define DW1000_PROBE_ARGS_NOT_MINE 1

/**
 * @brief The caller's own options, those no row names.
 *
 * @param ctx   dw1000_probe_args_cfg::ctx
 * @param arg   the option as typed, `--node=rpi-a`
 * @param cmd   the command, known by then
 * @param p     the params being filled
 * @param err   on a refusal, why, naming @p arg
 * @return 0 taken, -1 refused, DW1000_PROBE_ARGS_NOT_MINE
 */
typedef int (*dw1000_probe_args_hook_t)(void *ctx, const char *arg,
                                        dw1000_probe_cmd_t cmd,
                                        struct dw1000_probe_params *p,
                                        char *err, size_t errlen);

/**
 * @brief What a shell offers.
 */
struct dw1000_probe_args_cfg {
    uint32_t                 cmds;  /**< the commands it runs, by
                                         DW1000_PROBE_CMD_BIT(); another
                                         verb is unknown               */
    dw1000_probe_args_hook_t hook;  /**< its own options, or NULL      */
    void                    *ctx;   /**< passed to @p hook             */
};

/**
 * @brief The words of a run into @p p.
 *
 * @p p is not reset: every value the words do not name keeps what it
 * holds (the caller's defaults, or a board's sticky settings). The
 * command's role, and its side, are written in.
 *
 * @param argc, argv  the words after the program name
 * @param cfg         the shell's commands and its hook
 * @param p           the values, in and out
 * @param a           the command and the rows given; may be NULL
 * A word holding a `*` is refused, whatever it is: a `*` starts a line's
 * trailer (dw1000_emit()), and every word can reach a line.
 *
 * @param err         on refusal, one line, no newline: `tx: --gap=10:
 *                    a duration takes its unit, us, ms or s, 0us to
 *                    4294967295us`
 * @return 0, or -1 refused
 */
int dw1000_probe_args_parse(int argc, char *const argv[],
                            const struct dw1000_probe_args_cfg *cfg,
                            struct dw1000_probe_params *p,
                            struct dw1000_probe_args *a,
                            char *err, size_t errlen);

/**
 * @brief One row's value into @p p, for @p cmd: what the parser does
 *        for each word, its range checks included, without the checks
 *        across rows.
 *
 * @param value  the text after `=`, the positional as typed, or NULL
 *               for an option given bare
 * @return 0, or -1 refused, @p err naming @p cmd and the row
 */
int dw1000_probe_args_apply(const struct dw1000_probe_arg *row,
                            dw1000_probe_cmd_t cmd, const char *value,
                            struct dw1000_probe_params *p,
                            char *err, size_t errlen);

/**
 * @brief The row @p name has for @p cmd, or NULL; with
 *        DW1000_PROBE_CMD__COUNT, its first row whatever the command.
 *        @p name is without its `--`.
 */
const struct dw1000_probe_arg *dw1000_probe_args_find(const char *name,
                                                      dw1000_probe_cmd_t cmd);

/**
 * @brief The range of a count, duration or reply row as usage and
 *        refusals print it: its @p min (1 us for a reply, whose @p min
 *        is the mode) and @p max, narrowed by its @p bounds when it has
 *        one, and never past them.
 */
void dw1000_probe_args_range(const struct dw1000_probe_arg *row,
                             uint64_t *min, uint64_t *max);

/** @brief Whether the words named a row called @p name. */
bool dw1000_probe_args_given(const struct dw1000_probe_args *a,
                             const char *name);

/** @brief Whether the words named a row of @p type: a board asks it of
 *         DW1000_PROBE_ARG_RADIO to know whether the radio changed. */
bool dw1000_probe_args_given_type(const struct dw1000_probe_args *a,
                                  dw1000_probe_arg_type_t type);

/**
 * @brief The usage text, one line at a time to @p put, from the tables:
 *        the commands of @p cmds with their positionals, then every
 *        option they take, with its commands, range and default.
 */
void dw1000_probe_args_usage(void (*put)(void *ctx, const char *line),
                             void *ctx, const char *prog, uint32_t cmds);

/** @} */

#endif
