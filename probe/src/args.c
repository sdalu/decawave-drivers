/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * A run's words into struct dw1000_probe_params: see
 * <dw1000/probe/args.h>. The grammar is the two tables below; the code
 * reads them, so that a new option or command is a row, not a branch.
 */

#include <inttypes.h>
#include <limits.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <dw1000/dw1000.h>
#include <dw1000/probe/args.h>
#include <dw1000/probe/check.h>
#include <dw1000/probe/exchange.h>
#include <dw1000/probe/listen.h>
#include <dw1000/probe/radio.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/run.h>
#include <dw1000/probe/seq.h>
#include <dw1000/probe/settle.h>
#include <dw1000/probe/solo.h>
#include <dw1000/probe/spitime.h>


/*======================================================================*/
/* The commands                                                         */
/*======================================================================*/

const struct dw1000_probe_args_cmd
dw1000_probe_args_cmds[DW1000_PROBE_CMD__COUNT] = {
    [DW1000_PROBE_CMD_TWR_INIT] = {
        "twr init", "twr", "init", DW1000_PROBE_ROLE_TWR_INIT,
        "the exchange's initiator: it records (TWR lines)" },
    [DW1000_PROBE_CMD_TWR_RESP] = {
        "twr resp", "twr", "resp", DW1000_PROBE_ROLE_TWR_RESP,
        "the exchange's responder: it answers whoever polls it" },
    [DW1000_PROBE_CMD_TX] = {
        "tx", "tx", NULL, DW1000_PROBE_ROLE_TX,
        "send frames, one a slot: a plain traffic source" },
    [DW1000_PROBE_CMD_RX] = {
        "rx", "rx", NULL, DW1000_PROBE_ROLE_RX,
        "listen, counting the frames received and rejected" },
    [DW1000_PROBE_CMD_TEMPERATURE] = {
        "temperature", "temperature", NULL, DW1000_PROBE_ROLE_TEMPERATURE,
        "the radio stopped, sample the die" },
    [DW1000_PROBE_CMD_SEQ_SEND] = {
        "seq send", "seq", "send", DW1000_PROBE_ROLE_SEQ_SEND,
        "how does a frame sent after a given radio history look to "
        "another chip? cycles of frames, each after its own (SEQTX lines)" },
    [DW1000_PROBE_CMD_SEQ_RECEIVE] = {
        "seq receive", "seq", "receive", DW1000_PROBE_ROLE_SEQ_RECEIVE,
        "the stamps of the sender's frames (SEQRX lines), the rejected "
        "counted by reason" },
    [DW1000_PROBE_CMD_SPITIME_CALLS] = {
        "spitime calls", "spitime", "calls", DW1000_PROBE_ROLE_SPITIME,
        "time each driver call, no partner (SPIOP lines)" },
    [DW1000_PROBE_CMD_SPITIME_EVENTS] = {
        "spitime events", "spitime", "events", DW1000_PROBE_ROLE_SPITIME,
        "time the event pass and the turnaround, a sender on the "
        "air (SPIOP lines)" },
    [DW1000_PROBE_CMD_CHECK] = {
        "check", "check", NULL, DW1000_PROBE_ROLE_CHECK,
        "can this node be measured? one CHECK line a check, the verdict "
        "the exit status; sends nothing without --air" },
    [DW1000_PROBE_CMD_RXCLEAR] = {
        "rxclear", "rxclear", NULL, DW1000_PROBE_ROLE_RXCLEAR,
        "what a status clear does to a frame, both buffers held, a sender "
        "on the air (RXCLEAR lines)" },
    [DW1000_PROBE_CMD_DSEND] = {
        "dsend", "dsend", NULL, DW1000_PROBE_ROLE_DSEND,
        "what delayed-send lead can this host afford under a chosen load? "
        "every frame a delayed send; the END line says" },
    [DW1000_PROBE_CMD_INFO] = {
        "info", "info", NULL, DW1000_PROBE_ROLE__COUNT,
        "read-back: chip and lot id, OTP references, radio, power" },
    [DW1000_PROBE_CMD_CONFIG] = {
        "config", "config", NULL, DW1000_PROBE_ROLE__COUNT,
        "read-back: the radio configuration off the chip" },
    [DW1000_PROBE_CMD_POWER] = {
        "power", "power", NULL, DW1000_PROBE_ROLE__COUNT,
        "read-back: the applied transmit power off the chip" },
};


/*======================================================================*/
/* The table                                                            */
/*======================================================================*/

#define C(x)    DW1000_PROBE_CMD_BIT(DW1000_PROBE_CMD_##x)
#define TWR     (C(TWR_INIT) | C(TWR_RESP))
#define EVERY   DW1000_PROBE_CMDS_ALL
/* The roles whose run is listening for frames: the receiver's own
 * switches are theirs. */
#define RECEIVING (TWR | C(RX) | C(SEQ_RECEIVE))
#define SPITIME (C(SPITIME_CALLS) | C(SPITIME_EVENTS))
/* The roles that can run until the die settles. */
#define SETTLE  (C(RX) | C(TEMPERATURE))

#define F(m)    ((uint16_t)offsetof(struct dw1000_probe_params, m))
#define Z(m)    ((uint8_t)sizeof(((struct dw1000_probe_params *)0)->m))

#define US      1u
#define MS      1000u
#define SEC     1000000u

#define POS     DW1000_PROBE_ARG_POSITIONAL
#define OPT     DW1000_PROBE_ARG_OPTIONAL

static const char *const io_words[] = { "none", "keep", "rearm", NULL };

/* The rows' bounds as printed: what the roles' libraries give for the
 * default params, the widest any combination of options leaves, the
 * checks across rows refusing the rest: --ss with --cir
 * lengthens the pause before REPORT, seq's optional frames lengthen the
 * cycle, and the frame's airtime narrows the reply time. */
static const struct dw1000_probe_twr_params twr_default =
    DW1000_PROBE_TWR_PARAMS_DEFAULT;

static void
twr_gap_bounds(uint64_t *min, uint64_t *max)
{
    (void)min;
    *max = dw1000_probe_twr_gap_max_us(&twr_default);
}

static void
twr_reply_bounds(uint64_t *min, uint64_t *max)
{
    uint32_t lo, hi;

    dw1000_probe_twr_reply_limits(&twr_default, &lo, &hi);
    *min = lo;
    *max = hi;
}

static void
seq_cycles_bounds(uint64_t *min, uint64_t *max)
{
    static const struct dw1000_probe_seq_params d =
        DW1000_PROBE_SEQ_PARAMS_DEFAULT;

    (void)min;
    *max = dw1000_probe_seq_cycles_max(&d);
}

const struct dw1000_probe_arg dw1000_probe_args_table[] = {
    /* --- positionals, in the order they are typed ---------------- */
    { .name = "own_addr", .metavar = "ADDR", .type = DW1000_PROBE_ARG_ADDRESS,
      .flags = POS, .cmds = TWR, .offset = F(twr.own_addr),
      .help = "this node's address, in hex (0xc939)" },
    { .name = "peer_addr", .metavar = "ADDR",
      .type = DW1000_PROBE_ARG_ADDRESS, .flags = POS, .cmds = C(TWR_INIT),
      .offset = F(twr.peer_addr),
      .help = "the responder's address, not own_addr" },
    { .name = "count", .type = DW1000_PROBE_ARG_COUNT, .flags = POS,
      .cmds = C(TWR_INIT), .offset = F(twr.count), .size = Z(twr.count),
      .min = 1, .max = LONG_MAX,
      .help = "the exchanges counted, after the warm-up" },
    { .name = "count", .type = DW1000_PROBE_ARG_COUNT, .flags = POS,
      .cmds = C(TWR_RESP), .offset = F(twr.count), .size = Z(twr.count),
      .min = 1, .max = LONG_MAX,
      .help = "the most POLLs to answer, the initiator's warm-up "
              "included; it stops when the initiator does" },
    { .name = "count", .type = DW1000_PROBE_ARG_COUNT, .flags = POS,
      .cmds = C(TX) | C(DSEND), .offset = F(count), .size = Z(count),
      .min = 1, .max = LONG_MAX, .help = "the frames to send" },
    { .name = "duration", .type = DW1000_PROBE_ARG_DURATION,
      .flags = POS | OPT, .cmds = C(RX), .offset = F(seconds),
      .size = Z(seconds), .unit_us = SEC,
      .min = 1ull * SEC, .max = (uint64_t)(UINT32_MAX / 1000u) * SEC,
      .help = "how long to listen; none with --settle" },
    { .name = "duration", .type = DW1000_PROBE_ARG_DURATION,
      .flags = POS | OPT, .cmds = C(TEMPERATURE), .offset = F(seconds),
      .size = Z(seconds), .unit_us = SEC, .def = "0s",
      .min = 0, .max = (uint64_t)(UINT32_MAX / 1000u) * SEC,
      .help = "how long to sample; 0s, or none, one reading; none with "
              "--settle" },
    { .name = "cycles", .type = DW1000_PROBE_ARG_COUNT, .flags = POS,
      .cmds = C(SEQ_SEND), .offset = F(seq.cycles),
      .size = Z(seq.cycles), .min = 1, .max = UINT32_MAX,
      .bounds = seq_cycles_bounds, .help = "the cycles to send" },
    { .name = "duration", .type = DW1000_PROBE_ARG_DURATION, .flags = POS,
      .cmds = C(SEQ_RECEIVE), .offset = F(seconds),
      .size = Z(seconds), .unit_us = SEC,
      .min = 1ull * SEC, .max = (uint64_t)(UINT32_MAX / 1000u) * SEC,
      .help = "how long to listen" },
    { .name = "count", .type = DW1000_PROBE_ARG_COUNT, .flags = POS,
      .cmds = SPITIME, .offset = F(spitime.count),
      .size = Z(spitime.count), .min = 1,
      .max = DW1000_PROBE_SPITIME_COUNT_MAX,
      .help = "the samples of each operation" },
    { .name = "reads", .type = DW1000_PROBE_ARG_COUNT, .flags = POS | OPT,
      .cmds = C(CHECK), .offset = F(check.reads), .size = Z(check.reads),
      .min = 1, .max = DW1000_PROBE_CHECK_READS_MAX, .def = "10000",
      .help = "the DEV_ID reads of spi_read, spi_rx and spi_tx; speeds "
              "makes a tenth at each speed" },

    /* --- every command: the radio, the power, the buffering ------- */
    { .name = "channel", .metavar = "N", .type = DW1000_PROBE_ARG_RADIO,
      .cmds = EVERY, .def = "5", .help = "1 2 3 4 5 7" },
    { .name = "bitrate", .metavar = "KBPS", .type = DW1000_PROBE_ARG_RADIO,
      .cmds = EVERY, .def = "6800", .help = "110 850 6800" },
    { .name = "prf", .metavar = "MHZ", .type = DW1000_PROBE_ARG_RADIO,
      .cmds = EVERY, .def = "64", .help = "16 64" },
    { .name = "preamble", .metavar = "SYMBOLS",
      .type = DW1000_PROBE_ARG_RADIO, .cmds = EVERY,
      .def = DW1000_WITH_PROPRIETARY_PREAMBLE_LENGTH ? "128" : "64",
      .help = "the preamble's length" },
    { .name = "pac", .metavar = "SYMBOLS", .type = DW1000_PROBE_ARG_RADIO,
      .cmds = EVERY, .def = "8", .help = "8 16 32 64" },
    { .name = "code", .metavar = "N", .type = DW1000_PROBE_ARG_RADIO,
      .cmds = EVERY, .def = "10", .help = "the preamble code, both ways" },
    { .name = "tx-code", .metavar = "N", .type = DW1000_PROBE_ARG_RADIO,
      .cmds = EVERY, .help = "the preamble code, sending" },
    { .name = "rx-code", .metavar = "N", .type = DW1000_PROBE_ARG_RADIO,
      .cmds = EVERY, .help = "the preamble code, receiving" },
    { .name = "sfd", .metavar = "decawave|standard",
      .type = DW1000_PROBE_ARG_RADIO, .cmds = EVERY,
      .help = "the SFD; no default, required on the air" },
    { .name = "antenna-delay", .metavar = "TICKS",
      .type = DW1000_PROBE_ARG_RADIO, .cmds = EVERY,
      .help = "both ways, device ticks; the platform's by default" },
    { .name = "tx-antenna-delay", .metavar = "TICKS",
      .type = DW1000_PROBE_ARG_RADIO, .cmds = EVERY,
      .help = "sending, device ticks" },
    { .name = "rx-antenna-delay", .metavar = "TICKS",
      .type = DW1000_PROBE_ARG_RADIO, .cmds = EVERY,
      .help = "receiving, device ticks" },
    { .name = "power", .metavar = "DB|auto", .type = DW1000_PROBE_ARG_POWER,
      .cmds = EVERY, .offset = F(power), .size = Z(power), .def = "auto",
      .help = "the transmit power, dB" },
    { .name = "dblbuff", .type = DW1000_PROBE_ARG_FLAG, .min = 1,
      .cmds = EVERY, .offset = F(dblbuff), .size = Z(dblbuff),
      .help = "double-buffered receive" },
    { .name = "no-dblbuff", .type = DW1000_PROBE_ARG_FLAG, .min = 0,
      .cmds = EVERY, .offset = F(dblbuff), .size = Z(dblbuff),
      .help = "single-buffered receive" },

    /* --- the roles that listen: the receiver's switches ------------ */
    { .name = "rxauto", .type = DW1000_PROBE_ARG_FLAG, .min = 1,
      .cmds = RECEIVING, .offset = F(rxauto), .size = Z(rxauto),
      .help = "the chip re-enables the receiver itself (RXAUTR)" },
    { .name = "no-rxauto", .type = DW1000_PROBE_ARG_FLAG, .min = 0,
      .cmds = RECEIVING, .offset = F(rxauto), .size = Z(rxauto),
      .help = "the driver re-enables it" },
    { .name = "rearm-stamp", .type = DW1000_PROBE_ARG_FLAG, .min = 1,
      .cmds = TWR | C(SEQ_RECEIVE) | C(SPITIME_EVENTS),
      .offset = F(rearm_stamp), .size = Z(rearm_stamp),
      .help = "the driver dates each re-enable, one SPI access more a "
              "frame; spitime events prints them on a REARM line" },

    /* --- twr ------------------------------------------------------- */
    { .name = "ss", .type = DW1000_PROBE_ARG_FLAG, .min = 1, .cmds = TWR,
      .offset = F(twr.ss), .size = Z(twr.ss),
      .help = "single-sided, three frames; both ends must agree" },
    { .name = "warmup", .metavar = "N", .type = DW1000_PROBE_ARG_COUNT,
      .cmds = C(TWR_INIT), .offset = F(twr.warmup), .size = Z(twr.warmup),
      .min = 0, .max = 100000, .def = "5",
      .help = "the exchanges run first and not counted; after --settle's" },
    { .name = "cir", .type = DW1000_PROBE_ARG_FLAG, .min = 1, .cmds = TWR,
      .offset = F(twr.cir), .size = Z(twr.cir),
      .help = "a CIR line for each frame of an exchange this node "
              "receives; slows the replies" },
    { .name = "len", .metavar = "OCTETS", .type = DW1000_PROBE_ARG_COUNT,
      .cmds = TWR, .offset = F(twr.len), .size = Z(twr.len),
      .min = DW1000_PROBE_LEN_MIN, .max = DW1000_PROBE_LEN_MAX,
      .help = "each frame this node sends padded to this PSDU length, "
              "CRC included, when shorter; none by default" },
    { .name = "gap", .metavar = "DURATION", .type = DW1000_PROBE_ARG_DURATION,
      .cmds = C(TWR_INIT), .offset = F(twr.gap_us), .size = Z(twr.gap_us),
      .unit_us = US, .min = 1, .max = UINT32_MAX,
      .bounds = twr_gap_bounds, .def = "20ms",
      .help = "between two exchanges, from the end of one; covers the "
              "CIR lines' write at both ends" },
    { .name = "reply-lead", .metavar = "DURATION",
      .type = DW1000_PROBE_ARG_REPLY, .cmds = C(TWR_RESP),
      .offset = F(twr.reply_us), .offset2 = F(twr.reply),
      .size = Z(twr.reply), .unit_us = US, .min = DW1000_PROBE_REPLY_LEAD,
      .max = UINT32_MAX, .bounds = twr_reply_bounds,
      .help = "RESPONSE a delayed send, its RMARKER this long after the "
              "POLL's RX timestamp" },
    { .name = "reply-wait", .metavar = "DURATION",
      .type = DW1000_PROBE_ARG_REPLY, .cmds = C(TWR_RESP),
      .offset = F(twr.reply_us), .offset2 = F(twr.reply),
      .size = Z(twr.reply), .unit_us = US, .min = DW1000_PROBE_REPLY_WAIT,
      .max = UINT32_MAX, .bounds = twr_reply_bounds,
      .help = "RESPONSE sent at once, once the host has waited this long "
              "from taking the POLL" },
    { .name = "listen", .metavar = "FRAME:LISTEN[,IDLE]",
      .type = DW1000_PROBE_ARG_LISTEN, .cmds = C(TWR_INIT),
      .words = &dw1000_probe_twr_frame_names[DW1000_PROBE_TWR_FRAME_POLL],
      .offset = F(twr.listen), .offset2 = F(twr.listen_frame),
      .unit_us = US, .min = 1, .max = UINT32_MAX,
      .help = "before the frame this node sends, poll alone: the receiver "
              "on LISTEN, then off, the radio idle IDLE (from 0us, 0us "
              "when left out), then the POLL at the gap's end; LISTEN "
              "and IDLE together at most --gap less 100us" },
    { .name = "listen", .metavar = "FRAME:LISTEN[,IDLE]",
      .type = DW1000_PROBE_ARG_LISTEN, .cmds = C(TWR_RESP),
      .words = &dw1000_probe_twr_frame_names[DW1000_PROBE_TWR_FRAME_POLL],
      .offset = F(twr.listen), .offset2 = F(twr.listen_frame),
      .unit_us = US, .min = 1,
      .max = DW1000_PROBE_TWR_REPORT_DELAY_US
             - DW1000_PROBE_TWR_LISTEN_MARGIN_US,
      .help = "before the frame this node sends, report alone: the "
              "receiver on LISTEN, then off, the radio idle IDLE (from "
              "0us, 0us when left out), then the REPORT at its time; "
              "LISTEN and IDLE together at most the report delay less "
              "100us" },

    /* --- tx: a plain traffic source -------------------------------- */
    { .name = "gap", .metavar = "DURATION", .type = DW1000_PROBE_ARG_DURATION,
      .cmds = C(TX), .offset = F(gap_us), .size = Z(gap_us), .unit_us = US,
      .min = 0, .max = UINT32_MAX, .def = "10ms",
      .help = "between two frames' slots, on an absolute schedule" },
    { .name = "len", .metavar = "OCTETS", .type = DW1000_PROBE_ARG_COUNT,
      .cmds = C(TX), .offset = F(len), .size = Z(len),
      .min = DW1000_PROBE_LEN_MIN, .max = DW1000_PROBE_LEN_MAX,
      .help = "each frame padded to this PSDU length, CRC included; 10 "
              "octets by default" },
    { .name = "jitter", .metavar = "DURATION",
      .type = DW1000_PROBE_ARG_DURATION, .cmds = C(TX),
      .offset = F(jitter_us), .size = Z(jitter_us), .unit_us = US,
      .min = 1, .max = UINT32_MAX,
      .help = "each frame a random 0 to this less 1 us late in its slot" },

    /* --- dsend ----------------------------------------------------- */
    { .name = "gap", .metavar = "DURATION", .type = DW1000_PROBE_ARG_DURATION,
      .cmds = C(DSEND), .offset = F(gap_us), .size = Z(gap_us),
      .unit_us = US, .min = 0, .max = UINT32_MAX,
      .help = "between two frames' slots, on an absolute schedule; "
              "required" },
    { .name = "lead", .metavar = "DURATION", .type = DW1000_PROBE_ARG_DURATION,
      .cmds = C(DSEND), .offset = F(dsend.lead_us), .size = Z(dsend.lead_us),
      .unit_us = US, .min = 1, .max = DW1000_PROBE_DSEND_LEAD_MAX_US,
      .help = "each frame a delayed send this long after the read that "
              "dates it; above the preamble's airtime; required" },
    { .name = "io", .metavar = "keep|rearm", .type = DW1000_PROBE_ARG_ENUM,
      .flags = OPT, .cmds = C(DSEND), .words = io_words,
      .min = DW1000_PROBE_IO_KEEP, .offset = F(dsend.io), .size = Z(dsend.io),
      .def = "none",
      .help = "listen between the sends, kept up by the driver (keep, "
              "alone) or re-armed by the callbacks" },
    { .name = "cpu", .metavar = "BUSY/PERIOD", .type = DW1000_PROBE_ARG_PAIR,
      .n = '/', .cmds = C(DSEND), .offset = F(dsend.cpu_busy_us),
      .offset2 = F(dsend.cpu_period_us), .unit_us = US,
      .min = 1, .max = 1ull * SEC,
      .help = "a thread above the sender, on its processor, busy BUSY of "
              "every PERIOD" },

    /* --- rx, temperature: the settle rule -------------------------- */
    { .name = "settle", .type = DW1000_PROBE_ARG_FLAG, .min = 1,
      .cmds = C(RX), .offset = F(settle), .size = Z(settle),
      .help = "listen until the die settles, not for <duration>" },
    { .name = "settle", .type = DW1000_PROBE_ARG_FLAG, .min = 1,
      .cmds = C(TEMPERATURE), .offset = F(settle), .size = Z(settle),
      .help = "sample, the radio stopped, until the die settles, not for "
              "<duration>" },
    { .name = "rxoff", .metavar = "N", .type = DW1000_PROBE_ARG_COUNT,
      .cmds = C(TEMPERATURE), .offset = F(rxoff), .size = Z(rxoff),
      .min = 1, .max = DW1000_PROBE_RXOFF_REPS_MAX,
      .help = "N times: the receiver on, then off and the die read "
              "after each of 0, 50us, 200us, 1ms, 20ms and 200ms (RXOFF "
              "lines), not sampled" },
    { .name = "settle", .type = DW1000_PROBE_ARG_FLAG, .min = 1,
      .cmds = C(TWR_INIT), .offset = F(twr.settle), .size = Z(twr.settle),
      .help = "first, exchanges not counted until both dies settle (SETTLE "
              "lines, die=init and die=resp), then the warm-up" },
    { .name = "settle-window", .metavar = "DURATION",
      .type = DW1000_PROBE_ARG_DURATION, .flags = DW1000_PROBE_ARG_SETTLE,
      .cmds = SETTLE, .offset = F(settle_params.window_s),
      .size = Z(settle_params.window_s), .unit_us = SEC,
      .min = 1ull * SEC, .max = (uint64_t)UINT32_MAX * SEC, .def = "30s",
      .help = "a window's length, whole seconds; implies --settle" },
    { .name = "settle-window", .metavar = "DURATION",
      .type = DW1000_PROBE_ARG_DURATION, .flags = DW1000_PROBE_ARG_SETTLE,
      .cmds = C(TWR_INIT), .offset = F(twr.settle_params.window_s),
      .size = Z(twr.settle_params.window_s), .unit_us = SEC,
      .min = 1ull * SEC, .max = (uint64_t)UINT32_MAX * SEC, .def = "30s",
      .help = "a window's length, whole seconds; implies --settle" },
    { .name = "settle-windows", .metavar = "N", .type = DW1000_PROBE_ARG_COUNT,
      .flags = DW1000_PROBE_ARG_SETTLE, .cmds = SETTLE,
      .offset = F(settle_params.windows), .size = Z(settle_params.windows),
      .min = 2, .max = DW1000_PROBE_SETTLE_WINDOWS_MAX, .def = "4",
      .help = "the windows whose means must agree; implies --settle" },
    { .name = "settle-windows", .metavar = "N", .type = DW1000_PROBE_ARG_COUNT,
      .flags = DW1000_PROBE_ARG_SETTLE, .cmds = C(TWR_INIT),
      .offset = F(twr.settle_params.windows),
      .size = Z(twr.settle_params.windows),
      .min = 2, .max = DW1000_PROBE_SETTLE_WINDOWS_MAX, .def = "4",
      .help = "the windows whose means must agree; implies --settle" },
    { .name = "settle-threshold", .metavar = "DEG",
      .type = DW1000_PROBE_ARG_DEGREES, .flags = DW1000_PROBE_ARG_SETTLE,
      .cmds = SETTLE, .offset = F(settle_params.threshold_cdeg),
      .size = Z(settle_params.threshold_cdeg), .def = "0.2",
      .help = "their spread below this, degrees, two decimals at most; "
              "implies --settle" },
    { .name = "settle-threshold", .metavar = "DEG",
      .type = DW1000_PROBE_ARG_DEGREES, .flags = DW1000_PROBE_ARG_SETTLE,
      .cmds = C(TWR_INIT), .offset = F(twr.settle_params.threshold_cdeg),
      .size = Z(twr.settle_params.threshold_cdeg), .def = "0.2",
      .help = "their spread below this, degrees, two decimals at most; "
              "implies --settle" },
    { .name = "settle-give-up", .metavar = "DURATION",
      .type = DW1000_PROBE_ARG_DURATION, .flags = DW1000_PROBE_ARG_SETTLE,
      .cmds = SETTLE, .offset = F(settle_params.give_up_s),
      .size = Z(settle_params.give_up_s), .unit_us = SEC,
      .min = 1ull * SEC, .max = (uint64_t)UINT32_MAX * SEC, .def = "900s",
      .help = "stop trying after this long, whole seconds; implies "
              "--settle" },
    { .name = "settle-give-up", .metavar = "DURATION",
      .type = DW1000_PROBE_ARG_DURATION, .flags = DW1000_PROBE_ARG_SETTLE,
      .cmds = C(TWR_INIT), .offset = F(twr.settle_params.give_up_s),
      .size = Z(twr.settle_params.give_up_s), .unit_us = SEC,
      .min = 1ull * SEC, .max = (uint64_t)UINT32_MAX * SEC, .def = "900s",
      .help = "stop trying after this long, whole seconds; implies "
              "--settle" },

    /* --- seq send -------------------------------------------------- */
    { .name = "leads", .metavar = "LONG,SHORT", .type = DW1000_PROBE_ARG_PAIR,
      .n = ',', .cmds = C(SEQ_SEND), .offset = F(seq.first_us),
      .offset2 = F(seq.fired_us), .unit_us = US,
      .min = 1, .max = DW1000_PROBE_SEQ_LEAD_MAX_US, .def = "17ms,2ms",
      .help = "the long and the short lead; the short at least 1ms and "
              "below the long" },
    { .name = "gap", .metavar = "DURATION", .type = DW1000_PROBE_ARG_DURATION,
      .cmds = C(SEQ_SEND), .offset = F(seq.gap_us),
      .size = Z(seq.gap_us), .unit_us = US,
      .min = 1, .max = DW1000_PROBE_SEQ_LEAD_MAX_US, .def = "10ms",
      .help = "after each frame's completion, before the next frame" },
    { .name = "rxon", .type = DW1000_PROBE_ARG_FLAG, .min = 1,
      .cmds = C(SEQ_SEND), .offset = F(seq.rxon),
      .size = Z(seq.rxon),
      .help = "the receiver on between the sends" },
    { .name = "idleoff", .type = DW1000_PROBE_ARG_FLAG, .min = 1,
      .cmds = C(SEQ_SEND), .offset = F(seq.idleoff),
      .size = Z(seq.idleoff), .help = "the Y and W frames too" },
    { .name = "cancel", .type = DW1000_PROBE_ARG_FLAG, .min = 1,
      .cmds = C(SEQ_SEND), .offset = F(seq.cancel),
      .size = Z(seq.cancel),
      .help = "the C send too, armed and taken back" },
    { .name = "len", .metavar = "OCTETS", .type = DW1000_PROBE_ARG_COUNT,
      .cmds = C(SEQ_SEND), .offset = F(seq.len), .size = Z(seq.len),
      .min = DW1000_PROBE_LEN_MIN, .max = DW1000_PROBE_LEN_MAX,
      .help = "every frame padded to this PSDU length, CRC included, "
              "when shorter (19 octets by default)" },
    { .name = "listen", .metavar = "LISTEN[,IDLE]",
      .type = DW1000_PROBE_ARG_LISTEN, .cmds = C(SEQ_SEND),
      .offset = F(seq.listen), .unit_us = US,
      .min = 1, .max = DW1000_PROBE_SEQ_LEAD_MAX_US,
      .help = "the L frame too: the receiver on LISTEN, then off, the radio "
              "idle IDLE (from 0us, 0us when left out), then the frame at "
              "once" },
    { .name = "dsweep", .metavar = "DURATION,...",
      .type = DW1000_PROBE_ARG_DURATIONS, .n = DW1000_PROBE_SEQ_SWEEP_MAX,
      .cmds = C(SEQ_SEND), .offset = F(seq.dsweep_us),
      .offset2 = F(seq.dsweeps), .unit_us = US,
      .min = 1, .max = DW1000_PROBE_SEQ_LEAD_MAX_US,
      .help = "a D frame at each lead" },
    { .name = "sweep", .metavar = "DURATION,...",
      .type = DW1000_PROBE_ARG_DURATIONS, .n = DW1000_PROBE_SEQ_SWEEP_MAX,
      .cmds = C(SEQ_SEND), .offset = F(seq.sweep_us),
      .offset2 = F(seq.sweeps), .unit_us = US,
      .min = 1, .max = DW1000_PROBE_SEQ_LEAD_MAX_US,
      .help = "a W frame after each idle time" },
    { .name = "force", .metavar = "BLOCK,...", .type = DW1000_PROBE_ARG_WORDS,
      .cmds = C(SEQ_SEND), .words = dw1000_probe_seq_force_words,
      .offset = F(seq.force), .size = Z(seq.force),
      .help = "hold these blocks on for the run, the idle included: the "
              "system clock (sys), the receive clock (rx), the PLLs (pll), "
              "the regulators (ldo)" },
    { .name = "onsweep", .metavar = "DURATION,...",
      .type = DW1000_PROBE_ARG_DURATIONS, .n = DW1000_PROBE_SEQ_SWEEP_MAX,
      .cmds = C(SEQ_SEND), .offset = F(seq.onsweep_us),
      .offset2 = F(seq.onsweeps), .unit_us = US,
      .min = 1, .max = DW1000_PROBE_SEQ_LEAD_MAX_US,
      .help = "a V frame after each time the receiver is on" },

    /* --- check ----------------------------------------------------- */
    { .name = "air", .type = DW1000_PROBE_ARG_FLAG, .min = 1, .cmds = C(CHECK),
      .offset = F(check.air), .size = Z(check.air),
      .help = "spi_tx sends a frame every 32 reads: frames on the air" },
    { .name = "force", .type = DW1000_PROBE_ARG_FLAG, .min = 1,
      .cmds = C(CHECK), .offset = F(force), .size = Z(force),
      .help = "run on past a failed bring-up, to diagnose it" },
};

const size_t dw1000_probe_args_rows =
    sizeof(dw1000_probe_args_table) / sizeof(dw1000_probe_args_table[0]);

_Static_assert(sizeof(dw1000_probe_args_table) /
               sizeof(dw1000_probe_args_table[0]) <= DW1000_PROBE_ARGS_ROWS_MAX,
               "dw1000_probe_args::given has a bit for every row");
_Static_assert(DW1000_PROBE_CMD__COUNT <= 32,
               "a row's command set is 32 bits");


/*======================================================================*/
/* Messages                                                             */
/*======================================================================*/

/* `<command>: <what>: ` then @p fmt: every refusal opens on the command
 * and the option or positional as typed. */
__attribute__((format(printf, 6, 7))) static int
refuse(char *err, size_t len, dw1000_probe_cmd_t cmd,
       const struct dw1000_probe_arg *row, const char *value,
       const char *fmt, ...)
{
    va_list ap;
    size_t  n = 0;
    int     w;

    if (err == NULL || len == 0)
        return -1;
    err[0] = '\0';
    if (cmd < DW1000_PROBE_CMD__COUNT)
        w = snprintf(err, len, "%s: ", dw1000_probe_args_cmds[cmd].name);
    else
        w = 0;
    if (w > 0)
        n = (size_t)w < len ? (size_t)w : len - 1;
    if (row != NULL && (row->flags & DW1000_PROBE_ARG_POSITIONAL))
        w = snprintf(err + n, len - n, "<%s> '%s': ", row->name,
                     value != NULL ? value : "");
    else if (row != NULL)
        w = snprintf(err + n, len - n, "--%s%s%s: ", row->name,
                     value != NULL ? "=" : "", value != NULL ? value : "");
    else
        w = 0;
    if (w > 0)
        n += (size_t)w < len - n ? (size_t)w : len - n - 1;
    va_start(ap, fmt);
    vsnprintf(err + n, len - n, fmt, ap);
    va_end(ap);
    return -1;
}

/* @p us as typed: in seconds for a field held in seconds, else in the
 * largest unit it is a whole number of. */
static const char *
fmt_dur(char *buf, size_t len, uint64_t us, uint32_t unit_us)
{
    if (unit_us == SEC || (us != 0 && us % SEC == 0))
        snprintf(buf, len, "%" PRIu64 "s", us / SEC);
    else if (us != 0 && us % MS == 0)
        snprintf(buf, len, "%" PRIu64 "ms", us / MS);
    else
        snprintf(buf, len, "%" PRIu64 "us", us);
    return buf;
}

/* A row's words joined by ' ', into @p buf. */
static const char *
row_words(char *buf, size_t len, const struct dw1000_probe_arg *row)
{
    size_t n = 0;

    buf[0] = '\0';
    for (const char *const *w = row->words; *w != NULL; w++) {
        int k = snprintf(buf + n, len - n, "%s%s", w == row->words
                         ? "" : " ", *w);
        if (k < 0 || (size_t)k >= len - n)
            break;
        n += (size_t)k;
    }
    return buf;
}

void
dw1000_probe_args_range(const struct dw1000_probe_arg *row, uint64_t *min,
                        uint64_t *max)
{
    const uint64_t least = row->type == DW1000_PROBE_ARG_REPLY
                           ? 1 : row->min;

    *min = least;
    *max = row->max;
    if (row->bounds == NULL)
        return;
    row->bounds(min, max);
    /* Bounds narrow the row's own range, never widen it. */
    if (*min < least)
        *min = least;
    if (*max > row->max)
        *max = row->max;
}

/* A row's range as messages and usage print it, or "" for none. */
static const char *
fmt_range(char *buf, size_t len, const struct dw1000_probe_arg *row)
{
    char lo[24], hi[24];
    uint64_t min, max;

    buf[0] = '\0';
    dw1000_probe_args_range(row, &min, &max);
    switch ((dw1000_probe_arg_type_t)row->type) {
    case DW1000_PROBE_ARG_COUNT:
        snprintf(buf, len, "%" PRIu64 " to %" PRIu64, min, max);
        break;
    case DW1000_PROBE_ARG_DURATION:
    case DW1000_PROBE_ARG_DURATIONS:
    case DW1000_PROBE_ARG_PAIR:
    case DW1000_PROBE_ARG_LISTEN:
    case DW1000_PROBE_ARG_REPLY:
        snprintf(buf, len, "%s to %s%s",
                 fmt_dur(lo, sizeof(lo), min, row->unit_us),
                 fmt_dur(hi, sizeof(hi), max, row->unit_us),
                 row->type == DW1000_PROBE_ARG_REPLY
                 ? ", narrowed by the frame's airtime" : "");
        break;
    case DW1000_PROBE_ARG_ADDRESS:
        snprintf(buf, len, "0x0001 to 0xffff");
        break;
    case DW1000_PROBE_ARG_POWER:
        snprintf(buf, len, "0 to 30.5 on the 0.5 dB grid, or auto");
        break;
    case DW1000_PROBE_ARG_DEGREES:
        snprintf(buf, len, "0.01 to 655.35");
        break;
    case DW1000_PROBE_ARG_ENUM:
        row_words(buf, len, row);
        break;
    case DW1000_PROBE_ARG_WORDS: {
        size_t n = strlen(row_words(buf, len, row));

        snprintf(buf + n, len - n, ", joined by ,");
        break;
    }
    case DW1000_PROBE_ARG_FLAG:
    case DW1000_PROBE_ARG_RADIO:
    case DW1000_PROBE_ARG__COUNT:
        break;
    }
    return buf;
}


/*======================================================================*/
/* Values                                                               */
/*======================================================================*/

/* A whole number, digits only: "5x", "-1" and "" are not one. */
static bool
whole(const char *s, uint64_t *out)
{
    uint64_t v = 0;

    if (*s == '\0')
        return false;
    for (; *s != '\0'; s++) {
        if (*s < '0' || *s > '9')
            return false;
        if (v > (UINT64_MAX - 9) / 10)
            return false;
        v = v * 10 + (uint64_t)(*s - '0');
    }
    *out = v;
    return true;
}

/* A duration up to @p end: digits, an optional fraction, its unit; in
 * microseconds. 1 malformed (no unit among them), 2 past every range,
 * 0 read. */
static int
duration(const char *s, const char *end, uint64_t *us)
{
    uint64_t whole_part = 0, frac = 0, scale = 1, mult;
    unsigned digits = 0, decimals = 0;

    for (; s < end && *s >= '0' && *s <= '9'; s++, digits++) {
        if (whole_part > 1000000000000ull)
            return 2;
        whole_part = whole_part * 10 + (uint64_t)(*s - '0');
    }
    if (s < end && *s == '.') {
        for (s++; s < end && *s >= '0' && *s <= '9'; s++, decimals++) {
            if (decimals == 6)
                return 1;
            frac  = frac * 10 + (uint64_t)(*s - '0');
            scale = scale * 10;
        }
        if (decimals == 0)
            return 1;
    }
    if (digits == 0)
        return 1;
    if (end - s == 2 && strncmp(s, "us", 2) == 0)
        mult = US;
    else if (end - s == 2 && strncmp(s, "ms", 2) == 0)
        mult = MS;
    else if (end - s == 1 && *s == 's')
        mult = SEC;
    else
        return 1;
    /* A fraction of a microsecond is no duration this takes. */
    if ((frac * mult) % scale != 0)
        return 1;
    *us = whole_part * mult + (frac * mult) / scale;
    return 0;
}

/* @p us within the row's range and whole in its unit; else refused. */
static int
check_dur(char *err, size_t len, dw1000_probe_cmd_t cmd,
          const struct dw1000_probe_arg *row, const char *value, uint64_t us,
          int rc)
{
    char range[64];
    uint64_t lo = row->type == DW1000_PROBE_ARG_REPLY ? 1 : row->min;

    fmt_range(range, sizeof(range), row);
    if (rc == 1)
        return refuse(err, len, cmd, row, value, "a duration takes its "
                      "unit, us, ms or s, %s", range);
    if (rc == 2 || us < lo || us > row->max)
        return refuse(err, len, cmd, row, value, "out of range, %s", range);
    if (us % row->unit_us != 0)
        return refuse(err, len, cmd, row, value, "whole %s only, %s",
                      row->unit_us == SEC ? "seconds" : "milliseconds",
                      range);
    return 0;
}

static void
put(struct dw1000_probe_params *p, uint16_t offset, uint8_t size, uint64_t v)
{
    unsigned char *f = (unsigned char *)p + offset;

    switch (size) {
    case 1: { uint8_t  x = (uint8_t)v;  memcpy(f, &x, 1); break; }
    case 2: { uint16_t x = (uint16_t)v; memcpy(f, &x, 2); break; }
    case 4: { uint32_t x = (uint32_t)v; memcpy(f, &x, 4); break; }
    case 8: { uint64_t x = v;           memcpy(f, &x, 8); break; }
    default: break;
    }
}

/* [FRAME:]LISTEN[,IDLE] into the row's struct dw1000_probe_listen: the
 * listen within the row's range, the idle from 0 to its most, 0 when
 * left out; with the row's words, FRAME first, one of them, its place
 * in them plus one into the uint8_t at offset2. */
static int
apply_listen(const struct dw1000_probe_arg *row, dw1000_probe_cmd_t cmd,
             const char *value, struct dw1000_probe_params *p, char *err,
             size_t errlen)
{
    const char *at  = value;
    const char *end = value + strlen(value);
    const char *sep;
    struct dw1000_probe_listen l = { 0, 0 };
    uint64_t listen = 0, idle = 0;
    size_t   frame = 0;
    char     range[64], hi[24], words[64];

    fmt_range(range, sizeof(range), row);
    if (row->words != NULL) {
        const char *colon = strchr(value, ':');

        for (frame = 0; colon != NULL && row->words[frame] != NULL; frame++)
            if (strlen(row->words[frame]) == (size_t)(colon - value) &&
                strncmp(row->words[frame], value, (size_t)(colon - value))
                == 0)
                break;
        if (colon == NULL || row->words[frame] == NULL) {
            row_words(words, sizeof(words), row);
            return refuse(err, errlen, cmd, row, value, "FRAME:LISTEN"
                          "[,IDLE], FRAME one of %s", words);
        }
        at = colon + 1;
    }
    sep = strchr(at, ',');
    if (duration(at, sep != NULL ? sep : end, &listen) != 0 ||
        (sep != NULL && duration(sep + 1, end, &idle) != 0) ||
        listen < row->min || listen > row->max || idle > row->max)
        return refuse(err, errlen, cmd, row, value, "%sLISTEN[,IDLE], the "
                      "listen %s, the idle 0us to %s",
                      row->words != NULL ? "FRAME:" : "", range,
                      fmt_dur(hi, sizeof(hi), row->max, row->unit_us));
    l.listen_us = (uint32_t)listen;
    l.idle_us   = (uint32_t)idle;
    memcpy((unsigned char *)p + row->offset, &l, sizeof(l));
    if (row->words != NULL)
        put(p, row->offset2, 1, frame + 1);
    return 0;
}

int
dw1000_probe_args_apply(const struct dw1000_probe_arg *row,
                        dw1000_probe_cmd_t cmd, const char *value,
                        struct dw1000_probe_params *p, char *err,
                        size_t errlen)
{
    char     range[64];
    uint64_t v, w;
    int      rc;

    fmt_range(range, sizeof(range), row);
    if (row->type == DW1000_PROBE_ARG_FLAG) {
        if (value != NULL)
            return refuse(err, errlen, cmd, row, value, "takes no value");
    } else if (value == NULL && !(row->flags & DW1000_PROBE_ARG_OPTIONAL)) {
        return refuse(err, errlen, cmd, row, NULL, "needs a value: --%s=%s",
                      row->name, row->metavar != NULL ? row->metavar : "");
    }

    switch ((dw1000_probe_arg_type_t)row->type) {
    case DW1000_PROBE_ARG_FLAG:
        put(p, row->offset, row->size, row->min);
        break;

    case DW1000_PROBE_ARG_COUNT:
        if (!whole(value, &v) || v < row->min || v > row->max)
            return refuse(err, errlen, cmd, row, value,
                          "a whole number, %s", range);
        put(p, row->offset, row->size, v);
        break;

    case DW1000_PROBE_ARG_DURATION:
    case DW1000_PROBE_ARG_REPLY:
        v  = 0;
        rc = duration(value, value + strlen(value), &v);
        if (check_dur(err, errlen, cmd, row, value, v, rc) < 0)
            return -1;
        put(p, row->offset, 4, v / row->unit_us);
        if (row->type == DW1000_PROBE_ARG_REPLY)
            put(p, row->offset2, row->size, row->min);
        break;

    case DW1000_PROBE_ARG_PAIR: {
        const char *sep = strchr(value, row->n);

        if (sep == NULL)
            return refuse(err, errlen, cmd, row, value, "two durations "
                          "joined by '%c', each %s", row->n, range);
        v = w = 0;
        rc = duration(value, sep, &v);
        if (rc == 0)
            rc = duration(sep + 1, sep + 1 + strlen(sep + 1), &w);
        if (rc != 0 || v < row->min || v > row->max ||
            w < row->min || w > row->max)
            return refuse(err, errlen, cmd, row, value, "two durations "
                          "joined by '%c', each %s", row->n, range);
        put(p, row->offset,  4, v / row->unit_us);
        put(p, row->offset2, 4, w / row->unit_us);
        break;
    }

    case DW1000_PROBE_ARG_LISTEN:
        if (apply_listen(row, cmd, value, p, err, errlen) < 0)
            return -1;
        break;

    case DW1000_PROBE_ARG_DURATIONS:
        /* Read twice: checked whole, then stored, so that a refused
         * list leaves the field as it was. */
        for (int store = 0; store < 2; store++) {
            unsigned    n = 0;
            const char *s = value;

            for (;;) {
                const char *end = strchr(s, ',');

                if (end == NULL)
                    end = s + strlen(s);
                v = 0;
                if (n == row->n || duration(s, end, &v) != 0 ||
                    v < row->min || v > row->max)
                    return refuse(err, errlen, cmd, row, value, "1 to %u "
                                  "durations joined by ',', each %s",
                                  (unsigned)row->n, range);
                if (store)
                    put(p, (uint16_t)(row->offset + n * sizeof(uint32_t)),
                        4, v / row->unit_us);
                n++;
                if (*end == '\0')
                    break;
                s = end + 1;
            }
            if (store)
                put(p, row->offset2, 1, n);
        }
        break;

    case DW1000_PROBE_ARG_ENUM:
        if (value == NULL) {
            v = row->min;
        } else {
            for (v = 0; row->words[v] != NULL; v++)
                if (strcmp(row->words[v], value) == 0)
                    break;
            if (row->words[v] == NULL)
                return refuse(err, errlen, cmd, row, value, "one of %s",
                              range);
        }
    put(p, row->offset, row->size, v);
    break;

case DW1000_PROBE_ARG_WORDS: {
    const char *s = value != NULL ? value : "";
    uint64_t    set = 0;

    for (;;) {
        const char  *comma = strchr(s, ',');
        const size_t k = comma != NULL ? (size_t)(comma - s) : strlen(s);
        unsigned     i;

        for (i = 0; row->words[i] != NULL; i++)
            if (strlen(row->words[i]) == k &&
                strncmp(row->words[i], s, k) == 0)
                break;
        if (row->words[i] == NULL || (set & (1ull << i)))
            return refuse(err, errlen, cmd, row, value, "%s, each "
                          "once", range);
        set |= 1ull << i;
        if (comma == NULL)
            break;
        s = comma + 1;
    }
    put(p, row->offset, row->size, set);
    break;
}

    case DW1000_PROBE_ARG_ADDRESS: {
        uint16_t addr;

        if (!dw1000_probe_parse_addr(value, &addr))
            return refuse(err, errlen, cmd, row, value, "an address, %s",
                          range);
        put(p, row->offset, 2, addr);
        break;
    }

    case DW1000_PROBE_ARG_RADIO: {
        char        arg[96];
        const char *why = NULL;

        if ((size_t)snprintf(arg, sizeof(arg), "--%s=%s", row->name, value)
            >= sizeof(arg))
            return refuse(err, errlen, cmd, row, value, "too long");
        switch (dw1000_probe_radio_option(&p->radio, arg, &why)) {
        case DW1000_PROBE_RADIO_OPTION_SET:
            break;
        case DW1000_PROBE_RADIO_OPTION_BAD:
            return refuse(err, errlen, cmd, row, value, "%s",
                          why != NULL ? why : "refused");
        case DW1000_PROBE_RADIO_OPTION_NONE:
            return refuse(err, errlen, cmd, row, value, "not a radio option");
        }
        break;
    }

    case DW1000_PROBE_ARG_POWER: {
        uint8_t power;

        if (!dw1000_probe_parse_power(value, &power))
            return refuse(err, errlen, cmd, row, value, "dB, %s", range);
        put(p, row->offset, 1, power);
        break;
    }

    case DW1000_PROBE_ARG_DEGREES: {
        uint16_t cdeg;

        if (!dw1000_probe_parse_cdeg(value, &cdeg))
            return refuse(err, errlen, cmd, row, value, "degrees, two "
                          "decimals at most, %s", range);
        put(p, row->offset, 2, cdeg);
        break;
    }

    case DW1000_PROBE_ARG__COUNT:
        return refuse(err, errlen, cmd, row, value, "no such type");
    }

    if (row->flags & DW1000_PROBE_ARG_SETTLE) {
        if (cmd == DW1000_PROBE_CMD_TWR_INIT)
            p->twr.settle = true;
        else
            p->settle = true;
    }
    return 0;
}


/*======================================================================*/
/* Lookups                                                              */
/*======================================================================*/

static bool
takes(const struct dw1000_probe_arg *row, dw1000_probe_cmd_t cmd)
{
    return cmd >= DW1000_PROBE_CMD__COUNT ||
           (row->cmds & DW1000_PROBE_CMD_BIT(cmd)) != 0;
}

const struct dw1000_probe_arg *
dw1000_probe_args_find(const char *name, dw1000_probe_cmd_t cmd)
{
    for (size_t i = 0; i < dw1000_probe_args_rows; i++) {
        const struct dw1000_probe_arg *row = &dw1000_probe_args_table[i];

        if (strcmp(row->name, name) == 0 && takes(row, cmd))
            return row;
    }
    return NULL;
}

static bool
given_row(const struct dw1000_probe_args *a, size_t i)
{
    return (a->given[i / 32] >> (i % 32)) & 1u;
}

bool
dw1000_probe_args_given(const struct dw1000_probe_args *a, const char *name)
{
    for (size_t i = 0; i < dw1000_probe_args_rows; i++)
        if (given_row(a, i) &&
            strcmp(dw1000_probe_args_table[i].name, name) == 0)
            return true;
    return false;
}

bool
dw1000_probe_args_given_type(const struct dw1000_probe_args *a,
                             dw1000_probe_arg_type_t type)
{
    for (size_t i = 0; i < dw1000_probe_args_rows; i++)
        if (given_row(a, i) && dw1000_probe_args_table[i].type == type)
            return true;
    return false;
}

/* The command's @p k-th positional row (from 0), or NULL. */
static const struct dw1000_probe_arg *
positional(dw1000_probe_cmd_t cmd, unsigned k)
{
    for (size_t i = 0; i < dw1000_probe_args_rows; i++) {
        const struct dw1000_probe_arg *row = &dw1000_probe_args_table[i];

        if ((row->flags & DW1000_PROBE_ARG_POSITIONAL) && takes(row, cmd) &&
            k-- == 0)
            return row;
    }
    return NULL;
}

/* The commands of @p set, by name, joined by ", ", into @p buf. */
static const char *
fmt_cmds(char *buf, size_t len, uint32_t set)
{
    size_t n = 0;

    buf[0] = '\0';
    for (unsigned c = 0; c < DW1000_PROBE_CMD__COUNT; c++) {
        int k;

        if (!(set & DW1000_PROBE_CMD_BIT(c)))
            continue;
        k = snprintf(buf + n, len - n, "%s%s", n ? ", " : "",
                     dw1000_probe_args_cmds[c].name);
        if (k < 0 || (size_t)k >= len - n)
            break;
        n += (size_t)k;
    }
    return buf;
}


/*======================================================================*/
/* The checks across rows                                               */
/*======================================================================*/

/* twr's --listen: the frame this end sends that takes one, and the two
 * inside the time before it. */
static int
check_twr_listen(dw1000_probe_cmd_t cmd, const struct dw1000_probe_twr_params *t,
                 char *err, size_t len)
{
    const bool     init = cmd == DW1000_PROBE_CMD_TWR_INIT;
    const uint32_t room = init ? t->gap_us : t->report_delay_us;
    const uint32_t most = room > DW1000_PROBE_TWR_LISTEN_MARGIN_US
                          ? room - DW1000_PROBE_TWR_LISTEN_MARGIN_US : 0;
    char d[24];

    switch ((dw1000_probe_twr_frame_t)t->listen_frame) {
    case DW1000_PROBE_TWR_FRAME_NONE:
        return 0;
    case DW1000_PROBE_TWR_FRAME_RESPONSE:
    case DW1000_PROBE_TWR_FRAME_FINAL:
        return refuse(err, len, cmd, NULL, NULL, "--listen=%s: %s answers "
                      "the frame the receiver just took, after the reply "
                      "time the exchange measures: a listen before it "
                      "would change it",
                      dw1000_probe_twr_frame_names[t->listen_frame],
                      t->listen_frame == DW1000_PROBE_TWR_FRAME_FINAL
                      ? "FINAL" : "RESPONSE");
    case DW1000_PROBE_TWR_FRAME_POLL:
    case DW1000_PROBE_TWR_FRAME_REPORT:
        if ((t->listen_frame == DW1000_PROBE_TWR_FRAME_POLL) != init)
            return refuse(err, len, cmd, NULL, NULL, "--listen=%s: this "
                          "end sends no %s; it takes %s",
                          dw1000_probe_twr_frame_names[t->listen_frame],
                          init ? "REPORT" : "POLL", init ? "poll" : "report");
        if ((uint64_t)t->listen.listen_us + t->listen.idle_us <= most)
            return 0;
        return refuse(err, len, cmd, NULL, NULL, "--listen=%s: LISTEN and "
                      "IDLE together are at most %s (the %s less %uus)",
                      dw1000_probe_twr_frame_names[t->listen_frame],
                      fmt_dur(d, sizeof(d), most, US),
                      init ? "gap" : "report delay",
                      DW1000_PROBE_TWR_LISTEN_MARGIN_US);
    case DW1000_PROBE_TWR_FRAME__COUNT:
        break;
    }
    return refuse(err, len, cmd, NULL, NULL, "--listen: no such frame");
}

static int
check_twr(dw1000_probe_cmd_t cmd, const struct dw1000_probe_args *a,
          const struct dw1000_probe_params *p, char *err, size_t len)
{
    const struct dw1000_probe_twr_params *t = &p->twr;
    char d[24];

#if !DW1000_WITH_ACCUMULATOR
    if (t->cir)
        return refuse(err, len, cmd, NULL, NULL, "--cir needs the driver's "
                      "accumulator read (DW1000_WITH_ACCUMULATOR)");
#endif
    if (dw1000_probe_args_given(a, "reply-lead") &&
        dw1000_probe_args_given(a, "reply-wait"))
        return refuse(err, len, cmd, NULL, NULL, "--reply-lead and "
                      "--reply-wait exclude each other");
    if (check_twr_listen(cmd, t, err, len) < 0)
        return -1;
    if (cmd == DW1000_PROBE_CMD_TWR_INIT && t->settle &&
        !dw1000_probe_settle_params_valid(&t->settle_params))
        return refuse(err, len, cmd, NULL, NULL, "these settle values "
                      "cannot settle: the give-up must cover the windows, "
                      "a window one reading");
    if (cmd == DW1000_PROBE_CMD_TWR_INIT && t->own_addr == t->peer_addr)
        return refuse(err, len, cmd, NULL, NULL, "<own_addr> and "
                      "<peer_addr> are the same: they must differ");
    if (dw1000_probe_twr_params_valid(t))
        return 0;

    /* Why: the reply time when the same values at once would run, the
     * gap when the shortest one would. */
    struct dw1000_probe_twr_params at_once  = *t;
    struct dw1000_probe_twr_params shortest = *t;
    char lo[24], hi[24];
    uint32_t floor_us, ceiling_us;

    at_once.reply    = DW1000_PROBE_REPLY_IMMEDIATE;
    at_once.reply_us = 0;
    shortest.gap_us  = 1;
    dw1000_probe_twr_reply_limits(t, &floor_us, &ceiling_us);
    if (t->reply != DW1000_PROBE_REPLY_IMMEDIATE &&
        dw1000_probe_twr_params_valid(&at_once))
        return refuse(err, len, cmd, NULL, NULL, "--reply-%s=%s is outside "
                      "%s to %s, the host's setup to the frame timeout "
                      "less it", t->reply == DW1000_PROBE_REPLY_LEAD
                      ? "lead" : "wait",
                      fmt_dur(d, sizeof(d), t->reply_us, US),
                      fmt_dur(lo, sizeof(lo), floor_us, US),
                      fmt_dur(hi, sizeof(hi), ceiling_us, US));
    if (dw1000_probe_twr_params_valid(&shortest))
        return refuse(err, len, cmd, NULL, NULL, "--gap=%s is above %s: "
                      "the responder's wait for the next POLL (%s) must "
                      "outlast %u POLLs lost in a row",
                      fmt_dur(d, sizeof(d), t->gap_us, US),
                      fmt_dur(hi, sizeof(hi),
                              dw1000_probe_twr_gap_max_us(t), US),
                      fmt_dur(lo, sizeof(lo), t->poll_timeout_us, US),
                      (unsigned)DW1000_PROBE_TWR_POLLS_LOST_MAX);
    return refuse(err, len, cmd, NULL, NULL, "these twr values cannot run");
}

/* --settle against <duration>, and the rule's values: rx and
 * temperature alike, @p does saying what the role does until then. */
static int
check_settle(dw1000_probe_cmd_t cmd, const struct dw1000_probe_args *a,
             const struct dw1000_probe_params *p, const char *does,
             char *err, size_t len)
{
    if (!p->settle)
        return 0;
    if (dw1000_probe_args_given(a, "duration"))
        return refuse(err, len, cmd, NULL, NULL, "<duration> does not go "
                      "with --settle: it %s until settled", does);
    if (!dw1000_probe_settle_params_valid(&p->settle_params))
        return refuse(err, len, cmd, NULL, NULL, "these settle values "
                      "cannot settle: the give-up must cover the windows, "
                      "a window one reading");
    return 0;
}

static int
check_role(dw1000_probe_cmd_t cmd, const struct dw1000_probe_args *a,
           const struct dw1000_probe_params *p, char *err, size_t len)
{
    const char *why;

    switch (cmd) {
    case DW1000_PROBE_CMD_TWR_INIT:
    case DW1000_PROBE_CMD_TWR_RESP:
        return check_twr(cmd, a, p, err, len);

    case DW1000_PROBE_CMD_DSEND:
#if !DW1000_WITH_EXTENDED_SEND
        return refuse(err, len, cmd, NULL, NULL, "needs the driver's "
                      "extended send (DW1000_WITH_EXTENDED_SEND)");
#endif
        if (!dw1000_probe_args_given(a, "lead") ||
            !dw1000_probe_args_given(a, "gap"))
            return refuse(err, len, cmd, NULL, NULL, "needs --%s: it has "
                          "no default", !dw1000_probe_args_given(a, "lead")
                          ? "lead" : "gap");
        if (p->dsend.cpu_busy_us >= p->dsend.cpu_period_us &&
            p->dsend.cpu_busy_us != 0)
            return refuse(err, len, cmd, NULL, NULL, "--cpu: BUSY must be "
                          "below PERIOD");
        return 0;

    case DW1000_PROBE_CMD_RX:
        if (!p->settle && !dw1000_probe_args_given(a, "duration"))
            return refuse(err, len, cmd, NULL, NULL, "needs <duration>, "
                          "or --settle");
        return check_settle(cmd, a, p, "listens", err, len);

    case DW1000_PROBE_CMD_TEMPERATURE:
        if (p->rxoff != 0 && (p->settle ||
                              dw1000_probe_args_given(a, "duration")))
            return refuse(err, len, cmd, NULL, NULL, "--rxoff does not go "
                          "with %s: it reads the die after the receiver, "
                          "not on a schedule", p->settle ? "--settle"
                                                         : "<duration>");
        return check_settle(cmd, a, p, "samples", err, len);

    case DW1000_PROBE_CMD_SEQ_SEND:
        if (!dw1000_probe_seq_params_valid(&p->seq, &why))
            return refuse(err, len, cmd, NULL, NULL, "these seq values "
                          "cannot run: %s", why);
        return 0;

    default:
        return 0;
    }
}


/* Whether the command puts frames on the air or the receiver on: the
 * radio roles, check with --air. The read-backs, temperature (the
 * radio stopped) and check without --air send and hear nothing. */
static bool
uses_air(dw1000_probe_cmd_t cmd, const struct dw1000_probe_params *p)
{
    switch (cmd) {
    case DW1000_PROBE_CMD_TEMPERATURE:
    case DW1000_PROBE_CMD_INFO:
    case DW1000_PROBE_CMD_CONFIG:
    case DW1000_PROBE_CMD_POWER:
        return false;
    case DW1000_PROBE_CMD_CHECK:
        return p->check.air;
    default:
        return true;
    }
}

static int
check(dw1000_probe_cmd_t cmd, const struct dw1000_probe_args *a,
      const struct dw1000_probe_params *p, char *err, size_t len)
{
    if (check_role(cmd, a, p, err, len) < 0)
        return -1;
    /* The two SFDs do not hear each other: a run on the air names the
     * one it uses, never takes it from a build or a default. */
    if (uses_air(cmd, p) && !dw1000_probe_args_given(a, "sfd"))
        return refuse(err, len, cmd, NULL, NULL, "needs --sfd=decawave or "
                      "--sfd=standard: the SFD has no default");
    return 0;
}


/*======================================================================*/
/* Parsing                                                              */
/*======================================================================*/

static bool
is_option(const char *w)
{
    return w[0] == '-' && w[1] == '-' && w[2] != '\0';
}

/* The command the words select: the first word that is no option, and
 * for a verb with words, the second. */
static int
select_cmd(int argc, char *const argv[], const struct dw1000_probe_args_cfg *cfg,
           dw1000_probe_cmd_t *out, char *err, size_t len)
{
    const char *w[2] = { NULL, NULL };
    int         n = 0;
    bool        ended = false;

    for (int i = 0; i < argc && n < 2; i++) {
        if (!ended && strcmp(argv[i], "--") == 0) {
            ended = true;
            continue;
        }
        if (!ended && is_option(argv[i]))
            continue;
        w[n++] = argv[i];
    }
    if (w[0] == NULL)
        return refuse(err, len, DW1000_PROBE_CMD__COUNT, NULL, NULL,
                      "no role given");

    bool verb_known = false;
    char words[64];
    size_t wn = 0;

    words[0] = '\0';
    for (unsigned c = 0; c < DW1000_PROBE_CMD__COUNT; c++) {
        const struct dw1000_probe_args_cmd *k = &dw1000_probe_args_cmds[c];

        if (!(cfg->cmds & DW1000_PROBE_CMD_BIT(c)) ||
            strcmp(k->verb, w[0]) != 0)
            continue;
        verb_known = true;
        if (k->word == NULL) {
            *out = (dw1000_probe_cmd_t)c;
            return 0;
        }
        if (w[1] != NULL && strcmp(k->word, w[1]) == 0) {
            *out = (dw1000_probe_cmd_t)c;
            return 0;
        }
        int m = snprintf(words + wn, sizeof(words) - wn, "%s%s",
                         wn ? " or " : "", k->word);
        if (m > 0 && (size_t)m < sizeof(words) - wn)
            wn += (size_t)m;
    }
    if (!verb_known)
        return refuse(err, len, DW1000_PROBE_CMD__COUNT, NULL, NULL,
                      "unknown role '%s'", w[0]);
    if (w[1] == NULL)
        return refuse(err, len, DW1000_PROBE_CMD__COUNT, NULL, NULL,
                      "%s needs %s", w[0], words);
    return refuse(err, len, DW1000_PROBE_CMD__COUNT, NULL, NULL,
                  "%s: '%s' is not %s", w[0], w[1], words);
}

int
dw1000_probe_args_parse(int argc, char *const argv[],
                        const struct dw1000_probe_args_cfg *cfg,
                        struct dw1000_probe_params *p,
                        struct dw1000_probe_args *a, char *err, size_t len)
{
    struct dw1000_probe_args mine;
    dw1000_probe_cmd_t       cmd;
    unsigned                 words = 0, k = 0;
    bool                     ended = false;

    if (a == NULL)
        a = &mine;
    memset(a, 0, sizeof(*a));
    a->cmd = DW1000_PROBE_CMD__COUNT;
    if (err != NULL && len > 0)
        err[0] = '\0';

    /* A `*` starts a line's trailer (dw1000_emit()), and every word can
     * reach a line: the command on PARAMS, a node or run name on every
     * line's origin. */
    for (int i = 0; i < argc; i++)
        if (strchr(argv[i], '*') != NULL)
            return refuse(err, len, DW1000_PROBE_CMD__COUNT, NULL, NULL,
                          "'%s': no word may hold a '*', which starts a "
                          "line's trailer", argv[i]);

    if (select_cmd(argc, argv, cfg, &cmd, err, len) < 0)
        return -1;
    a->cmd            = cmd;
    p->role           = dw1000_probe_args_cmds[cmd].role;
    p->spitime.events = cmd == DW1000_PROBE_CMD_SPITIME_EVENTS;
    words             = dw1000_probe_args_cmds[cmd].word != NULL ? 2 : 1;

    for (int i = 0; i < argc; i++) {
        const char *w = argv[i];

        if (!ended && strcmp(w, "--") == 0) {
            ended = true;
            continue;
        }

        if (ended || !is_option(w)) {
            const struct dw1000_probe_arg *row;

            if (words > 0) {           /* the verb and its word */
                words--;
                continue;
            }
            if ((row = positional(cmd, k)) == NULL)
                return refuse(err, len, cmd, NULL, NULL, "one argument too "
                              "many: '%s'", w);
            if (dw1000_probe_args_apply(row, cmd, w, p, err, len) < 0)
                return -1;
            a->given[(size_t)(row - dw1000_probe_args_table) / 32] |=
                1u << ((size_t)(row - dw1000_probe_args_table) % 32);
            k++;
            continue;
        }

        /* An option: --name or --name=value. */
        const char *eq    = strchr(w, '=');
        size_t      nlen  = eq != NULL ? (size_t)(eq - w - 2) : strlen(w + 2);
        const struct dw1000_probe_arg *row = NULL;
        uint32_t    where = 0;
        char        name[32];

        if (nlen < sizeof(name)) {
            memcpy(name, w + 2, nlen);
            name[nlen] = '\0';
            for (size_t r = 0; r < dw1000_probe_args_rows; r++) {
                const struct dw1000_probe_arg *x = &dw1000_probe_args_table[r];

                if ((x->flags & DW1000_PROBE_ARG_POSITIONAL) ||
                    strcmp(x->name, name) != 0)
                    continue;
                where |= x->cmds;
                if (takes(x, cmd))
                    row = x;
            }
        }
        if (where == 0) {
            int rc = DW1000_PROBE_ARGS_NOT_MINE;

            if (cfg->hook != NULL)
                rc = cfg->hook(cfg->ctx, w, cmd, p, err, len);
            if (rc == 0)
                continue;
            if (rc < 0)
                return -1;
            return refuse(err, len, cmd, NULL, NULL, "unknown option %s", w);
        }
        if (row == NULL) {
            char at[160];

            return refuse(err, len, cmd, NULL, NULL, "--%s does not apply "
                          "(only to %s)", name,
                          fmt_cmds(at, sizeof(at), where & cfg->cmds));
        }

        const size_t i_row = (size_t)(row - dw1000_probe_args_table);

        if (given_row(a, i_row))
            return refuse(err, len, cmd, NULL, NULL, "--%s given twice: one "
                          "value decides", name);
        if (dw1000_probe_args_apply(row, cmd, eq != NULL ? eq + 1 : NULL, p,
                                    err, len) < 0)
            return -1;
        a->given[i_row / 32] |= 1u << (i_row % 32);
    }

    /* The positionals left out: only optional ones may be. */
    for (const struct dw1000_probe_arg *row; (row = positional(cmd, k)) != NULL;
         k++)
        if (!(row->flags & DW1000_PROBE_ARG_OPTIONAL))
            return refuse(err, len, cmd, NULL, NULL, "needs <%s>",
                          row->name);

    return check(cmd, a, p, err, len);
}


/*======================================================================*/
/* Usage                                                                */
/*======================================================================*/

#define USAGE_WIDTH  78
#define USAGE_INDENT 24

/* @p label, then @p text wrapped from column USAGE_INDENT. */
static void
usage_entry(void (*put_line)(void *, const char *), void *ctx,
            const char *label, const char *text)
{
    char        line[USAGE_WIDTH + 2];
    size_t      n;
    const char *s = text;

    n = (size_t)snprintf(line, sizeof(line), "  %s", label);
    if (n >= sizeof(line))
        n = sizeof(line) - 1;
    if (n + 1 >= USAGE_INDENT) {
        put_line(ctx, line);
        n = 0;
    }
    while (*s != '\0') {
        while (n < USAGE_INDENT)
            line[n++] = ' ';
        size_t room = USAGE_WIDTH - USAGE_INDENT, take = strlen(s);

        if (take > room) {
            take = room;
            while (take > 0 && s[take] != ' ')
                take--;
            if (take == 0)
                take = room;
        }
        memcpy(line + n, s, take);
        line[n + take] = '\0';
        put_line(ctx, line);
        n = 0;
        s += take;
        while (*s == ' ')
            s++;
    }
}

void
dw1000_probe_args_usage(void (*put_line)(void *ctx, const char *line),
                        void *ctx, const char *prog, uint32_t cmds)
{
    char line[192], text[384], at[160], range[64];

    snprintf(line, sizeof(line), "usage: %s [options] <role> <arguments> "
             "[options]", prog);
    put_line(ctx, line);
    put_line(ctx, "  options anywhere, -- ends them; a duration takes its "
             "unit: us, ms or s");
    put_line(ctx, "");
    put_line(ctx, "roles:");
    for (unsigned c = 0; c < DW1000_PROBE_CMD__COUNT; c++) {
        const struct dw1000_probe_args_cmd *k = &dw1000_probe_args_cmds[c];
        size_t n;

        if (!(cmds & DW1000_PROBE_CMD_BIT(c)))
            continue;
        n = (size_t)snprintf(line, sizeof(line), "%s", k->name);
        for (unsigned i = 0; n < sizeof(line); i++) {
            const struct dw1000_probe_arg *row =
                positional((dw1000_probe_cmd_t)c, i);

            if (row == NULL)
                break;
            n += (size_t)snprintf(line + n, sizeof(line) - n,
                                  (row->flags & DW1000_PROBE_ARG_OPTIONAL)
                                  ? " [<%s>]" : " <%s>", row->name);
        }
        usage_entry(put_line, ctx, line, k->help);
    }

    for (int pass = 0; pass < 2; pass++) {
        put_line(ctx, "");
        put_line(ctx, pass == 0 ? "arguments:" : "options:");
        for (size_t i = 0; i < dw1000_probe_args_rows; i++) {
            const struct dw1000_probe_arg *row = &dw1000_probe_args_table[i];
            const bool pos   = (row->flags & DW1000_PROBE_ARG_POSITIONAL) != 0;
            const uint32_t s = row->cmds & cmds;
            size_t n;

            if (pos != (pass == 0) || s == 0)
                continue;
            if (pos)
                snprintf(line, sizeof(line), "<%s>", row->name);
            else if (row->metavar == NULL)
                snprintf(line, sizeof(line), "--%s", row->name);
            else
                snprintf(line, sizeof(line), "--%s%s%s%s", row->name,
                         (row->flags & DW1000_PROBE_ARG_OPTIONAL) ? "[=" : "=",
                         row->metavar,
                         (row->flags & DW1000_PROBE_ARG_OPTIONAL) ? "]" : "");
            n = (size_t)snprintf(text, sizeof(text), "%s: %s",
                                 s == cmds ? "every role"
                                           : fmt_cmds(at, sizeof(at), s),
                                 row->help);
            fmt_range(range, sizeof(range), row);
            if (range[0] != '\0' && n < sizeof(text) &&
                row->type != DW1000_PROBE_ARG_ENUM &&
                row->type != DW1000_PROBE_ARG_WORDS)
                n += (size_t)snprintf(text + n, sizeof(text) - n, "; %s",
                                      range);
            if (row->def != NULL && n < sizeof(text))
                snprintf(text + n, sizeof(text) - n, "; default %s",
                         row->def);
            usage_entry(put_line, ctx, line, text);
        }
    }
}
