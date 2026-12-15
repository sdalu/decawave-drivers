/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The explorer: the driver against the model over every sequence of
 * host calls and medium inputs up to a depth, each input also landed in
 * every SPI gap of the call under way, the invariants below checked
 * after every symbol. The engine (explore_engine.c, explore.h) walks
 * the sequences; this file is the node, the medium, and the three
 * tables: the host calls, the medium inputs, the invariants.
 *
 * The node is a sim node (dw1000_emulation_sim_node(), virtual time),
 * its medium this file: a send is kept until the input tx_done completes
 * it, a frame arrives only as an input. The host clock dw1000_now() is
 * the sim's (-Wl,--wrap=dw1000_now), so a run is the same on every
 * machine and every load. The line callback only records the edge: an
 * event-driven host runs dw1000_process_events() as a host call of its
 * own ("pass"), offered while an edge is owed or the line is high.
 *
 * Configurations, one walk each (32, and the masked ones):
 *
 *   buffer    single, double             config.dblbuff
 *   rxauto    off, on                    config.rxauto
 *   keep      off, on                    config.rx_keep_on
 *   host      event: the pass            poll: the two polled acks
 *   callback  event only: none; send     (rx_ok sends); rxstart (rx_ok,
 *             single buffered only, and rx_error start the receiver)
 *
 * An event configuration is also walked masked (EXPLORE_MASKED, below),
 * named with "-masked" after it: each pass runs inside the host's
 * dw1000_interrupt(mask, false) ... (mask, true), the mask the node
 * started with, as the nodes run theirs. Inside the pass dw->sys_mask
 * reads 0.
 *
 * The callback behaviours are a dimension of the configuration rather
 * than symbols: a callback runs inside a pass, not between two calls.
 * rx_ok starts no receiver double buffered: the config's contract
 * (dw1000.h, dblbuff) forbids it.
 *
 * The inputs (table 2). A response is a good frame: the driver and the
 * model see bytes and an instant, and "good" lands at every instant. A
 * send completes only on tx_done. Both receive timeouts are programmed
 * at setup; the model's one timeout slot holds the earlier, and "pto"
 * or "fwto" names which counter runs out (its flag), the clock moving
 * to the slot's instant. "time" moves it to any other deadline (a
 * delayed start, W4R, a phase). In a gap the clock jumps
 * (dw1000_emulation_sim_jump()): chip time passing inside the call.
 * dw1000_txrx_stop() is off and idle, its two settings.
 *
 * A failure prints its sequence (FAIL). Driver bugs HEAD has and the
 * walk keeps meeting are recognised by a signature as they happen
 * (expected[], below): the branch is counted, printed once per walk
 * (known), and not followed; any other failure fails the gate.
 *
 * A digest of the state (digest()) prunes a state met at no greater
 * depth; it is coarse with EXPLORE_OLD_TREE, the build against a driver
 * tree older than its fields (plus -Drx_w4r_taken=rx_reset_due for one
 * without that field, which invariant.h only prints).
 *
 * Gate and deep run (tests/tests-emulation.sh, `make explore-deep`):
 *
 *   EXPLORE_DEPTH    the bound; 4 in the gate, 5 in explore-deep
 *   EXPLORE_SAMPLE   num/den of the landings kept, chosen per landing by
 *                    a hash of its sequence and EXPLORE_SEED; 1/1 keeps
 *                    all, explore-deep 1/64, the gate 1/32
 *   EXPLORE_SEED     the sample's seed (default 1)
 *   EXPLORE_CONFIG   one configuration by name, else every one; a
 *                    "-masked" name whatever EXPLORE_MASKED says
 *   EXPLORE_MASKED   a name prefix: each event configuration it begins
 *                    is walked masked too; unset or empty, none. The
 *                    gate and explore-deep: double-noauto-keep-event-,
 *                    the nodes'
 *   EXPLORE_REPLAY   a sequence as a failure prints it: run it alone in
 *                    EXPLORE_CONFIG, saying what each symbol did
 *
 *   EXPLORE_CONFIG=single-noauto-nokeep-event-none \
 *   EXPLORE_REPLAY='rx,~good,pass@good#2' ./explore
 *
 * Before its walk, each configuration replays the sequences of the bugs
 * fixed since the explorer found them (fixed[], below), from a fresh
 * node, one step each: a sequence that no longer ends clean fails the
 * gate whatever the sample keeps.
 */

#include <inttypes.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <unistd.h>

#include "dw1000/dw1000.h"
#include "dw1000/dw1000_send.h"
#include "dw1000/emulation.h"
#include "dw1000/emulation_sim.h"
#include "dw1000/osal.h"

#include "../common/check.h"
#include "stub.h"
#include "invariant.h"
#include "explore.h"


/*----------------------------------------------------------------------*/
/* Constants                                                            */
/*----------------------------------------------------------------------*/

#define SIM_START	0x10000000000ull	/* the sim's first instant */
#define TX_LEAD		DW1000_USEC_TO_CLOCK(1000)	/* a delayed send */
#define RX_LEAD		DW1000_USEC_TO_CLOCK(500)	/* a delayed receive */
#define FWTO_US		1000		/* dw1000_rx_set_timeout() */
#define PRETOC_PACS	2000		/* dw1000_rx_set_timeout_preamble() */
#define PAYLOAD_LEN	20
#define FRAME_LEN	(PAYLOAD_LEN + DW1000_CRC_LENGTH)
#define FRAMES_MAX	256		/* frames per sequence, ample */
#define MASK40		((1ull << 40) - 1)

/* A frame's payload: 0x41 0x88, the magic, the id (little-endian), then
 * filler. The node's own sends carry another magic. */
#define MAGIC_AIR	0x7AE5
#define MAGIC_OWN	0x7BE5

static struct dw1000_radio radio = {
    .channel  = 5,
    .prf      = DW1000_PRF_64MHZ,
    .rx_pac   = DW1000_PAC8,
    .tx_plen  = DW1000_PLEN_128,
    .tx_pcode = 10,
    .rx_pcode = 10,
    .bitrate  = DW1000_BITRATE_6800KBPS,
    .tx_power = DW1000_TX_POWER_AUTO,
    .proprietary.sfd = 0,
};


/*----------------------------------------------------------------------*/
/* The configuration                                                    */
/*----------------------------------------------------------------------*/

enum cb_mode { CB_NONE, CB_SEND, CB_RXSTART };

static struct {
    bool         dblbuff, rxauto, keep, poll;
    enum cb_mode cb;
    bool         masked;	/* each pass inside the host's mask */
    char         name[64];
} cfg;

static void
cfg_name(void)
{
    static const char *const cb[] = { "none", "send", "rxstart" };

    snprintf(cfg.name, sizeof(cfg.name), "%s-%s-%s-%s-%s%s",
	     cfg.dblbuff ? "double" : "single", cfg.rxauto ? "auto" : "noauto",
	     cfg.keep ? "keep" : "nokeep", cfg.poll ? "poll" : "event",
	     cb[cfg.cb], cfg.masked ? "-masked" : "");
}


/*----------------------------------------------------------------------*/
/* The node and its medium                                              */
/*----------------------------------------------------------------------*/

static struct dw1000_emulation_sim *sim;
static struct dw1000_emulation     *emu;
static dw1000_t                     dw;
static dw1000_config_t              config;
static struct dw1000_ioline         irq_line   = { .line = DW1000_IOLINE_IRQ };
static struct dw1000_ioline         reset_line = { .line = DW1000_IOLINE_RESET };
static dw1000_spi_driver_t          spi;
static uint32_t                     host_mask;	/* SYS_MASK once started */

/* What the medium and the oracle know. Plain data: a fork copies it. */
enum frame_fate {
    F_UNHEARD = 0,		/* the receiver was not on */
    F_PENDING,			/* in a buffer, not reported yet */
    F_REPORTED,
    F_LOST_OFF,			/* dropped by dw1000_txrx_off() */
    F_LOST_OVERRUN,		/* an overrun: at arrival, or recovered */
};

static struct {
    bool     send_on_air;	/* a send handed to the medium */
    uint32_t send_seq;
    bool     edge;		/* an edge not yet passed */

    unsigned frames;		/* ids handed out */
    uint8_t  fate[FRAMES_MAX];
    int      in_buffer[2];	/* the id the IC wrote there last, or -1 */

    unsigned completed;		/* sends the medium completed */
    unsigned reported;		/* tx_done calls and polled acks */
    unsigned dropped;		/* completions dropped by txrx_off, or
				 * cancelled by dw1000_configure() */
    uint32_t consumed0;		/* dw.tx_consumed at the start */
    unsigned rx_resets0;	/* the model's count at the start */

    unsigned rxenab_both_held;	/* RXENAB written, both held, no RXAUTR */
    bool     idled;		/* the last host call was txrx_idle */
    bool     in_off;		/* inside the host's txrx_off */
    bool     in_rx_start;	/* inside a dw1000_rx_start() */
    bool     in_configure;	/* inside the host's dw1000_configure() */
    bool     configure_enabled;	/* an RXENAB written in it */
    bool     in_pass;		/* inside dw1000_process_events() */
    bool     overrun_read;	/* a status read in this call showed RXOVRR:
				 * its recovery drops both buffers */
    unsigned resets_overrun;	/* receiver resets of an overrun recovery */
    bool     landed_rx;		/* a receive input landed in this call */
    int      landed_frame;	/* the frame a landing wrote, or -1 */
    unsigned limbo;		/* completions standing after a configure
				 * that cancelled their send: reported
				 * later or not, either is right */
    uint32_t landed;		/* receive events a landing raised in this
				 * call, the driver not having read them */
    bool     err_owed;		/* a receive error or timeout the model
				 * raised, not reported yet */
    bool     configured;	/* dw1000_configure() ran in the sequence */
    const char *known;		/* a known driver bug's signature fired */
    char     why[192];		/* the first violation the oracle saw */
} o;

/* The SPI read under way (__wrap__dw1000_spi_recv()), for the read
 * hook. */
static struct {
    uint8_t  reg;
    size_t   off, len;
    uint8_t *data;
} rd;

static void
violation(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

static void
violation(const char *fmt, ...)
{
    va_list ap;

    if (o.why[0] != '\0')
	return;
    va_start(ap, fmt);
    vsnprintf(o.why, sizeof(o.why), fmt, ap);
    va_end(ap);
}

static struct emu_core *
core(void)
{
    return &emu->core;
}

static uint64_t
sim_now(void)
{
    return dw1000_emulation_sim_now(sim);
}

static uint32_t
status_of(bool ic)
{
    uint8_t b[4];

    e_reg_read(core(), DW1000_REG_SYS_STATUS, 0, b, 4, ic);
    return inv_le32(b);
}

static uint32_t
reg32(uint8_t reg, size_t off)
{
    uint8_t b[4];

    e_reg_read(core(), reg, off, b, 4, true);
    return inv_le32(b);
}

static void
air_tx(void *ctx, struct dw1000_emulation *e,
       const struct dw1000_emulation_tx *tx)
{
    (void)ctx; (void)e;
    o.send_on_air = true;
    o.send_seq    = tx->seq;
}

static void
air_rx_on(void *ctx, struct dw1000_emulation *e)
{
    (void)ctx; (void)e;
}

static const struct dw1000_emulation_air air = {
    .tx    = air_tx,
    .rx_on = air_rx_on,
};

static void
line_cb(int line, void *args)
{
    (void)args;
    if (line == DW1000_IOLINE_IRQ)
	o.edge = true;
}

/* The engine counts the gaps of a host call: after each SPI write (the
 * gap hook) and each SPI read (the read hook). */
static void
gap_hook(void *arg, bool frame)
{
    (void)arg; (void)frame;
    xp_gap();
}

/* A SYS_STATUS read shows the driver what a landing raised in the
 * octets it covers. */
static uint32_t spi_word(size_t off, const uint8_t *data, size_t len);

static void
read_hook(void *arg, uint8_t reg)
{
    (void)arg;
    if ((reg == DW1000_REG_SYS_STATUS) && (rd.reg == reg)) {
	for (size_t i = rd.off; (i < rd.off + rd.len) && (i < 4); i++)
	    o.landed &= ~(0xFFu << (8 * i));
	if (spi_word(rd.off, rd.data, rd.len) & DW1000_FLG_SYS_STATUS_RXOVRR)
	    o.overrun_read = true;
    }
    xp_gap();
}

/* dw1000_now(), on the sim's clock: microseconds. */
dw1000_time_t __real_dw1000_now(void);
dw1000_time_t __wrap_dw1000_now(void);

dw1000_time_t
__wrap_dw1000_now(void)
{
    return (sim != NULL) ? (sim_now() * 10000u) / 638976u : 0;
}

#define ERR_TO_BITS	(DW1000_MSK_SYS_STATUS_ALL_RX_TO  |		\
			 DW1000_MSK_SYS_STATUS_ALL_RX_ERR)

#define RX_EVENT_BITS	(DW1000_FLG_SYS_STATUS_RXFCG      |		\
			 DW1000_FLG_SYS_STATUS_RXDFR      |		\
			 DW1000_MSK_SYS_STATUS_ALL_RX_TO  |		\
			 DW1000_MSK_SYS_STATUS_ALL_RX_ERR)

static bool frames_pending(void);
static const char *known(void);
static void frames_lost(enum frame_fate why);

/* The SPI header: register file and offset. */
static uint8_t
spi_reg(const uint8_t *hdr, size_t hdrlen, size_t *off)
{
    *off = 0;
    if ((hdrlen >= 2) && (hdr[0] & 0x40)) {
	*off = hdr[1] & 0x7F;
	if ((hdrlen >= 3) && (hdr[1] & 0x80))
	    *off |= (size_t)hdr[2] << 7;
    }
    return hdr[0] & 0x3F;
}

/* The bits of a 32-bit register a write at @p off of @p len octets
 * carries, as a word. */
static uint32_t
spi_word(size_t off, const uint8_t *data, size_t len)
{
    uint32_t w = 0;

    for (size_t i = off; (i < off + len) && (i < 4); i++)
	w |= (uint32_t)data[i - off] << (8 * i);
    return w;
}

void __real__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __wrap__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);

void
__wrap__dw1000_spi_recv(dw1000_spi_driver_t *s, uint8_t *hdr,
			size_t hdrlen, uint8_t *data, size_t datalen)
{
    rd.reg  = spi_reg(hdr, hdrlen, &rd.off);
    rd.len  = datalen;
    rd.data = data;
    __real__dw1000_spi_recv(s, hdr, hdrlen, data, datalen);
    rd.reg  = 0xFF;
}

/* Every SPI write, before the model takes it: an RXENAB written while
 * both buffers are held and RXAUTR is clear; and the two signatures of
 * the known window (expected[], below): an RXENAB, or a SYS_STATUS
 * clear, over a receive event a landing raised and no read showed. */
void __real__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __wrap__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);

void
__wrap__dw1000_spi_send(dw1000_spi_driver_t *s, uint8_t *hdr,
			size_t hdrlen, uint8_t *data, size_t datalen)
{
    size_t         off;
    const uint8_t  reg = spi_reg(hdr, hdrlen, &off);
    const uint32_t w   = spi_word(off, data, datalen);

    if ((emu != NULL) && (reg == DW1000_REG_SYS_CTRL) &&
	(w & DW1000_FLG_SYS_CTRL_RXENAB)) {
	if (core()->dblbuff && (core()->pending >= 2) &&
	    !(reg32(DW1000_REG_SYS_CFG, 0) & DW1000_FLG_SYS_CFG_RXAUTR)) {
	    if (o.landed & DW1000_FLG_SYS_STATUS_RXFCG) {
		if (o.known == NULL)
		    o.known = "W1";
	    } else if (!o.in_pass) {
		if (o.known == NULL)
		    o.known = "D1";
	    } else {
		o.rxenab_both_held++;
	    }
	}
	if ((o.landed & RX_EVENT_BITS) && (o.known == NULL))
	    o.known = "W1";
	if (o.in_rx_start && o.landed_rx && (o.known == NULL))
	    o.known = (w & DW1000_FLG_SYS_CTRL_RXDLYE) ? "W3D" : "W3";
	/* Double buffered, RXAUTR clear, a pass's enable over a receive
	 * error or timeout in the chip's buffer that the host's buffer,
	 * which the pass reads, does not show: the enable clears it. */
	if (core()->dblbuff && o.in_pass &&
	    !(reg32(DW1000_REG_SYS_CFG, 0) & DW1000_FLG_SYS_CFG_RXAUTR) &&
	    (status_of(true) & (DW1000_MSK_SYS_STATUS_ALL_RX_ERR |
				DW1000_MSK_SYS_STATUS_ALL_RX_TO)) &&
	    !(status_of(false) & (DW1000_MSK_SYS_STATUS_ALL_RX_ERR |
				  DW1000_MSK_SYS_STATUS_ALL_RX_TO)) &&
	    (o.known == NULL))
	    o.known = "E3";
	/* Single buffered, an enable over a frame the driver has read and
	 * not reported: the chip clears its flags (UM 7.2.17), the frame
	 * is lost. */
	if (!core()->dblbuff && frames_pending() &&
	    ((status_of(true) | status_of(false)) &
	     DW1000_FLG_SYS_STATUS_RXFCG) && (o.known == NULL))
	    o.known = "E2";
	/* Outside a pass, an enable over a receive error or timeout read
	 * and standing, which a host's start records instead. */
	if (!o.in_pass &&
	    ((status_of(true) | status_of(false)) &
	     (DW1000_MSK_SYS_STATUS_ALL_RX_TO |
	      DW1000_MSK_SYS_STATUS_ALL_RX_ERR)) && (o.known == NULL))
	    o.known = cfg.poll ? "E1P" : "E1";
    }
    /* HRBPT hands the host's buffer back: its frame must be reported. */
    if ((emu != NULL) && (reg == DW1000_REG_SYS_CTRL) &&
	(w & DW1000_FLG_SYS_CTRL_HRBPT) && core()->dblbuff && !o.in_off &&
	!o.overrun_read &&
	!((status_of(true) | status_of(false)) &
	  DW1000_FLG_SYS_STATUS_RXOVRR) &&
	(o.in_buffer[core()->rbp_host] >= 0) &&
	(o.fate[o.in_buffer[core()->rbp_host]] == F_PENDING) &&
	(o.known == NULL))
	o.known = (o.landed & RX_EVENT_BITS) ? (o.in_pass ? "W2" : "W2P") : "B1";
    /* A response-expected start puts WAIT4RESP's receiver up as well. */
    if ((emu != NULL) && (reg == DW1000_REG_SYS_CTRL) &&
	((w & (DW1000_FLG_SYS_CTRL_TXSTRT | DW1000_FLG_SYS_CTRL_WAIT4RESP)) ==
	 (DW1000_FLG_SYS_CTRL_TXSTRT | DW1000_FLG_SYS_CTRL_WAIT4RESP)) &&
	(o.known == NULL)) {
	if (o.landed & RX_EVENT_BITS)
	    o.known = "W1";
	else if (!core()->dblbuff && frames_pending() &&
		 ((status_of(true) | status_of(false)) &
		  DW1000_FLG_SYS_STATUS_RXFCG))
	    o.known = "T1";
    }
    if ((emu != NULL) && (reg == DW1000_REG_SYS_STATUS) && !o.in_off &&
	(o.landed & w & RX_EVENT_BITS) && (o.known == NULL))
	o.known = o.in_pass ? "W2" : "W2P";
    /* UM 4.3.5's overrun recovery is a receiver reset over the frames
     * held: not counted against the driver. */
    if ((emu != NULL) && (reg == DW1000_REG_PMSC) &&
	(off <= 3) && (3 < off + datalen) && (data[3 - off] == 0xE0) &&
	((status_of(true) | status_of(false)) & DW1000_FLG_SYS_STATUS_RXOVRR))
	o.resets_overrun++;
    /* dw1000_configure() drops a frame not reported with its TRXOFF, as
     * it documents, and every receive event standing with it, an error
     * or a timeout among them: the clear before its first enable. */
    if ((emu != NULL) && (reg == DW1000_REG_SYS_CTRL) && o.in_configure &&
	(w & DW1000_FLG_SYS_CTRL_RXENAB))
	o.configure_enabled = true;
    if ((emu != NULL) && (reg == DW1000_REG_SYS_STATUS) &&
	o.in_configure && !o.configure_enabled &&
	((w & DW1000_MSK_SYS_STATUS_ALL_RX) == DW1000_MSK_SYS_STATUS_ALL_RX)) {
	frames_lost(F_LOST_OFF);
	o.err_owed = false;
    }
    /* A TRXOFF's clear of every receive event, outside the host's
     * txrx_off and an overrun's recovery, over a frame not reported. */
    if ((emu != NULL) && (reg == DW1000_REG_SYS_STATUS) && !o.in_off &&
	((w & DW1000_MSK_SYS_STATUS_ALL_RX) == DW1000_MSK_SYS_STATUS_ALL_RX) &&
	!((status_of(true) | status_of(false)) &
	  DW1000_FLG_SYS_STATUS_RXOVRR) &&
	frames_pending() && (o.known == NULL))
	o.known = "L1";
    __real__dw1000_spi_send(s, hdr, hdrlen, data, datalen);
}


/*----------------------------------------------------------------------*/
/* Frames                                                               */
/*----------------------------------------------------------------------*/

static size_t
frame_make(uint8_t *f, uint16_t magic, unsigned id, bool good_fcs)
{
    uint16_t fcs;

    f[0] = 0x41;
    f[1] = 0x88;
    f[2] = (uint8_t)magic;
    f[3] = (uint8_t)(magic >> 8);
    f[4] = (uint8_t)id;
    f[5] = (uint8_t)(id >> 8);
    memset(f + 6, 0xA5, PAYLOAD_LEN - 6);
    fcs = crc16_ccitt(f, PAYLOAD_LEN);
    if (!good_fcs)
	fcs ^= 0xFFFF;
    f[PAYLOAD_LEN]     = (uint8_t)fcs;
    f[PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);
    return FRAME_LEN;
}

/* A frame the host has read out: rx_ok, or a polling host's read. */
static void
frame_reported(const char *how)
{
    uint8_t  b[6];
    unsigned id;

    memset(b, 0, sizeof(b));
    dw1000_rx_read_frame_data(&dw, b, sizeof(b), 0);
    if ((b[2] | (b[3] << 8)) != MAGIC_AIR) {
	violation("%s reports a frame that is none of the medium's"
		  " (%02x %02x %02x %02x)", how, b[0], b[1], b[2], b[3]);
	return;
    }
    id = b[4] | (b[5] << 8);
    if (id >= o.frames) {
	violation("%s reports frame %u, never sent", how, id);
	return;
    }
    switch (o.fate[id]) {
    case F_PENDING:
	o.fate[id] = F_REPORTED;
	break;
    case F_REPORTED:
	violation("%s reports frame %u a second time", how, id);
	break;
    case F_UNHEARD:
	violation("%s reports frame %u, which the model never received",
		  how, id);
	break;
    case F_LOST_OFF:
	if (o.known == NULL)
	    o.known = "O1";
	break;
    default:
	if (o.known == NULL)
	    o.known = "V1";
	break;
    }
}

static bool
frames_pending(void)
{
    for (unsigned id = 0; id < o.frames; id++)
	if (o.fate[id] == F_PENDING)
	    return true;
    return false;
}

static void
frames_lost(enum frame_fate why)
{
    for (unsigned id = 0; id < o.frames; id++)
	if (o.fate[id] == F_PENDING)
	    o.fate[id] = (uint8_t)why;
}

/* A frame arrives now: written, dropped by an overrun, or unheard. */
static void
frame_arrives(bool good_fcs, bool phy_fail)
{
    static const struct dw1000_emulation_rx_plan phy = { .phy_fail = true };
    struct emu_core *c = core();
    uint8_t          f[FRAME_LEN];
    const unsigned   id      = o.frames;
    const bool       tracked = good_fcs && !phy_fail;
    const bool       heard   = E_IS_STATE(c, RX);
    const int        slot    = c->dblbuff ? c->rbp_ic : 0;
    const unsigned   pending = c->pending;

    if (tracked && (o.frames < FRAMES_MAX))
	o.frames++;
    frame_make(f, MAGIC_AIR, tracked ? id : 0xFFFF, good_fcs);
    if (phy_fail && heard)
	dw1000_emulation_rx_next(emu, &phy);
    dw1000_emulation_air_rx(emu, sim_now() & MASK40, false, f, sizeof(f));

    if (!tracked || !heard || (id >= FRAMES_MAX))
	return;
    if (c->dblbuff && (pending >= 2)) {
	o.fate[id] = F_LOST_OVERRUN;
	return;
    }
    if ((o.in_buffer[slot] >= 0) && (o.fate[o.in_buffer[slot]] == F_PENDING))
	violation("frame %d overwritten in buffer %d by frame %u, never"
		  " reported", o.in_buffer[slot], slot, id);
    o.in_buffer[slot] = (int)id;
    o.fate[id]        = F_PENDING;
}


/*----------------------------------------------------------------------*/
/* Callbacks                                                            */
/*----------------------------------------------------------------------*/

static uint8_t own[PAYLOAD_LEN];

static void
cb_tx_done(dw1000_t *d, uint32_t status)
{
    (void)d; (void)status;
    o.reported++;
}

static void
rx_start_cb(dw1000_t *d)
{
    const bool was = o.in_rx_start;

    o.in_rx_start = true;
    (void)dw1000_rx_start(d, DW1000_RX_IMMEDIATE);
    o.in_rx_start = was;
}

static void
cb_rx_ok(dw1000_t *d, uint32_t status, size_t length, bool ranging)
{
    (void)status; (void)length; (void)ranging;
    frame_reported("rx_ok");
    if (cfg.cb == CB_SEND)
	(void)dw1000_tx_send(d, own, sizeof(own), DW1000_TX_IMMEDIATE);
    else if ((cfg.cb == CB_RXSTART) && !cfg.dblbuff)
	rx_start_cb(d);
}

static void
cb_rx_error(dw1000_t *d, uint32_t status)
{
    o.err_owed = false;
    if (status & DW1000_FLG_SYS_STATUS_RXOVRR)
	frames_lost(F_LOST_OVERRUN);
    if (cfg.cb == CB_RXSTART)
	rx_start_cb(d);
}

static void
cb_rx_timeout(dw1000_t *d, uint32_t status)
{
    (void)d; (void)status;
    o.err_owed = false;
}

static void
cb_tx_dropped(dw1000_t *d)
{
    (void)d;
}


/*----------------------------------------------------------------------*/
/* Table 1: the host calls                                              */
/*----------------------------------------------------------------------*/

static bool
any(void)
{
    return true;
}

static bool
pass_due(void)
{
    return !cfg.poll && (o.edge || core()->irq);
}

static bool
poll_tx_due(void)
{
    return cfg.poll &&
	   ((status_of(true) | status_of(false)) & DW1000_FLG_SYS_STATUS_TXFRS);
}

#define RX_DONE_BITS	(DW1000_FLG_SYS_STATUS_RXFCG     |		\
			 DW1000_MSK_SYS_STATUS_ALL_RX_TO |		\
			 DW1000_MSK_SYS_STATUS_ALL_RX_ERR)

static bool
poll_rx_due(void)
{
    return cfg.poll && ((status_of(true) | status_of(false)) & RX_DONE_BITS);
}

static void
tx_send_mode(int mode)
{
    if (mode & DW1000_TX_DELAYED_START)
	dw1000_txrx_set_time(&dw, (sim_now() + TX_LEAD) & MASK40);
    (void)dw1000_tx_send(&dw, own, sizeof(own), mode);
}

static void h_tx(void)       { tx_send_mode(DW1000_TX_IMMEDIATE); }
static void h_tx_resp(void)  { tx_send_mode(DW1000_TX_RESPONSE_EXPECTED); }
static void h_tx_dly(void)   { tx_send_mode(DW1000_TX_DELAYED_START); }
static void h_tx_dly_resp(void)
{ tx_send_mode(DW1000_TX_DELAYED_START | DW1000_TX_RESPONSE_EXPECTED); }

/* dw1000_tx_start() on its own: the transceiver idled first, as its
 * documentation asks, then the frame, its control, the start. */
static void
h_tx_start(void)
{
    dw1000_txrx_idle(&dw);
    dw1000_tx_write_frame_data(&dw, own, sizeof(own), 0);
    if (dw1000_tx_fctrl(&dw, sizeof(own) + DW1000_CRC_LENGTH, 0,
			DW1000_TX_IMMEDIATE) == 0)
	(void)dw1000_tx_start(&dw, DW1000_TX_IMMEDIATE);
}

static void
h_rx(void)
{
    o.in_rx_start = true;
    (void)dw1000_rx_start(&dw, DW1000_RX_IMMEDIATE);
    o.in_rx_start = false;
}

static void
h_rx_dly(void)
{
    dw1000_txrx_set_time(&dw, (sim_now() + RX_LEAD) & MASK40);
    o.in_rx_start = true;
    (void)dw1000_rx_start(&dw, DW1000_RX_DELAYED_START);
    o.in_rx_start = false;
}

/* The completions not reported whose TXFRS no longer stands: gone with
 * a TRXOFF the host asked for. */
static bool
sends_lost(void)
{
    unsigned left = o.completed - o.reported - o.dropped - o.limbo -
		    (dw.tx_consumed - o.consumed0);
    bool     stands = false;

    if ((left > 0) &&
	((status_of(true) | status_of(false)) & DW1000_FLG_SYS_STATUS_TXFRS)) {
	left--;
	stands = true;
    }
    o.dropped += left;
    return stands;
}

/* dw1000_txrx_off() drops every event: the frames and the completion
 * not reported are lost, as it documents. */
static void
h_off(void)
{
    o.in_off = true;
    dw1000_txrx_off(&dw);
    o.in_off = false;
    if (core()->dblbuff && (core()->pending >= 2) &&
	(status_of(false) & DW1000_FLG_SYS_STATUS_RXFCG) && (o.known == NULL))
	o.known = "O1";
    frames_lost(F_LOST_OFF);
    sends_lost();
    o.err_owed = false;
}

/* Under rx_keep_on the receiver stays down after it, as documented,
 * until a call puts it back (inv_want()). */
static void
h_idle(void)
{
    dw1000_txrx_idle(&dw);
    o.idled = true;
}

/* Its tuning ends on a TRXOFF that "cancels a pending send, raising no
 * event" (dw1000_configure(), dw1000.c): a completion not yet reported
 * goes with it. A frame not reported is dropped with every receive event
 * (dw1000.h), counted at that clear (__wrap__dw1000_spi_send()). */
static void
h_configure(void)
{
    o.in_configure = true;
    o.configured   = true;
    o.configure_enabled = false;
    (void)dw1000_configure(&dw, &radio);
    o.in_configure = false;
    if (sends_lost())
	o.limbo++;
}

/* Masked (cfg.masked), the pass runs inside the host's mask as the
 * nodes' event loops run it: the node's starting mask (host_mask)
 * masked before, unmasked after. */
static void
h_pass(void)
{
    o.edge         = false;
    o.overrun_read = false;
    o.in_pass      = true;
    if (cfg.masked)
	dw1000_interrupt(&dw, host_mask, false);
    (void)dw1000_process_events(&dw);
    if (cfg.masked)
	dw1000_interrupt(&dw, host_mask, true);
    o.in_pass = false;
    if ((o.landed_frame >= 0) && (o.fate[o.landed_frame] == F_PENDING) &&
	!o.edge && !core()->irq && (o.known == NULL))
	o.known = "W4";
}

/* Spank's send on the nodes (spank, driver.h, _spank_driver_tx_prepare()):
 * the transceiver idled, the completion acknowledged as a polling host
 * does, then the send. Offered in the nodes' configuration only, and
 * with no send pending and every completion accounted for: Spank waits
 * for tx_done, or for its abort's TRXOFF, before the next one. */
static bool
spank_due(void)
{
    return cfg.dblbuff && !cfg.rxauto && cfg.keep && !cfg.poll &&
	   !o.send_on_air && !_dw1000_tx_pending(&dw) &&
	   (o.completed == o.reported + o.dropped + o.limbo +
			   (dw.tx_consumed - o.consumed0));
}

static void
h_spank_send(void)
{
    dw1000_txrx_idle(&dw);
    dw1000_tx_clear_status_done(&dw);
    tx_send_mode(DW1000_TX_IMMEDIATE);
}

static const char *inv_want(void);

static void
h_poll_tx(void)
{
    if (dw1000_tx_is_status_done(&dw)) {
	o.reported++;
	dw1000_tx_clear_status_done(&dw);
	if ((inv_want() != NULL) && (o.known == NULL))
	    o.known = "P4";
    }
}

static void
h_poll_rx(void)
{
    const unsigned resets = dw1000_emulation_rx_resets_exposed(emu) -
			    o.resets_overrun;
    uint32_t       st     = dw1000_rx_is_status_done(&dw);
    struct emu_core *c    = core();

    if (st == 0)
	return;
    if (st & ERR_TO_BITS)
	o.err_owed = false;
    if (st & DW1000_FLG_SYS_STATUS_RXFCG) {
	/* Pointers aligned, nothing held: RXFCG is the chip's record of
	 * its last reception (DW1000.md), no frame. */
	if (c->dblbuff && (c->rbp_host == c->rbp_ic) && (c->pending == 0)) {
	    if (o.known == NULL)
		o.known = "P2";
	    violation("dw1000_rx_is_status_done() shows RXFCG with the"
		      " pointers aligned and no frame held");
	    return;
	}
	frame_reported("a polled read");
    }
    dw1000_rx_clear_status_done(&dw);
    if ((inv_kinds & (INV_I | INV_II)) && (o.known == NULL))
	o.known = "P1";
    if ((dw1000_emulation_rx_resets_exposed(emu) - o.resets_overrun !=
	 resets) &&
	(o.known == NULL))
	o.known = "R1";
    if (o.landed_rx && (o.known == NULL))
	o.known = "P3";
    if ((inv_want() != NULL) && (o.known == NULL))
	o.known = "P4";
}

static const struct host {
    const char *name;
    bool      (*offered)(void);
    void      (*run)(void);
} hosts[] = {
    { "tx",          any,         h_tx          }, /* tx_send immediate */
    { "tx_resp",     any,         h_tx_resp     }, /* response expected */
    { "tx_dly",      any,         h_tx_dly      }, /* DX_TIME + 1 ms */
    { "tx_dly_resp", any,         h_tx_dly_resp },
    { "tx_start",    any,         h_tx_start    }, /* raw, after idle */
    { "rx",          any,         h_rx          }, /* rx_start immediate */
    { "rx_dly",      any,         h_rx_dly      }, /* DX_TIME + 500 us */
    { "off",         any,         h_off         }, /* txrx_off */
    { "idle",        any,         h_idle        }, /* txrx_idle */
    { "configure",   any,         h_configure   },
    { "pass",        pass_due,    h_pass        }, /* event-driven host */
    { "poll_tx",     poll_tx_due, h_poll_tx     }, /* polling host */
    { "poll_rx",     poll_rx_due, h_poll_rx     },
    { "spank_send",  spank_due,   h_spank_send  }, /* idle, ack, send */
};
#define N_HOSTS (sizeof(hosts) / sizeof(hosts[0]))


/*----------------------------------------------------------------------*/
/* Table 2: the medium inputs                                           */
/*----------------------------------------------------------------------*/

/* The earliest armed deadline slot of the model, or -1. */
static int
next_slot(void)
{
    const struct emu_core *c = core();
    int best = -1;

    for (int i = 0; i < E_DEADLINE_COUNT; i++)
	if (c->deadline[i].armed &&
	    ((best < 0) || (c->deadline[i].at < c->deadline[best].at)))
	    best = i;
    return best;
}

static bool
receiving(bool in_gap)
{
    (void)in_gap;
    return E_IS_STATE(core(), RX);
}

static bool
sending(bool in_gap)
{
    (void)in_gap;
    return o.send_on_air && E_IS_STATE(core(), TX) &&
	   (o.send_seq == core()->tx_seq);
}

static bool
timeout_next(bool in_gap)
{
    (void)in_gap;
    return E_IS_STATE(core(), RX) && (next_slot() == E_DEADLINE_RXTO);
}

static bool
other_next(bool in_gap)
{
    const int s = next_slot();

    (void)in_gap;
    return (s >= 0) && (s != E_DEADLINE_RXTO);
}

/* Chip time passes to the earliest deadline, which then fires: at rest
 * the sim runs to it (the line callbacks included); in a gap the clock
 * jumps there and the deadline runs, the edges owed to the pass. */
static void
to_next_deadline(bool in_gap)
{
    const uint64_t at = core()->deadline[next_slot()].at;

    if (in_gap) {
	dw1000_emulation_sim_jump(sim, at);
	emu_node_advance(emu);
    } else {
	dw1000_emulation_sim_run_until(sim, at);
    }
}

static void m_good(bool g)    { (void)g; frame_arrives(true, false); }
static void m_bad_fcs(bool g) { (void)g; frame_arrives(false, false); }
static void m_phy_err(bool g) { (void)g; frame_arrives(true, true); }

static void
m_tx_done(bool g)
{
    const uint64_t stamp = (DW1000_CLOCK_ROUNDUP(sim_now()) +
			    core()->tx_antd) & MASK40;

    (void)g;
    o.send_on_air = false;
    o.completed++;
    dw1000_emulation_air_tx_done(emu, stamp, o.send_seq);
}

/* The receive timeout slot holds the earlier of the two counters the
 * driver programmed (both are, at setup); the input names which one
 * runs out first. */
static void
timeout(bool in_gap, uint32_t flag)
{
    core()->deadline[E_DEADLINE_RXTO].arg = flag;
    to_next_deadline(in_gap);
}

static void m_pto(bool g)  { timeout(g, DW1000_FLG_SYS_STATUS_RXPTO); }
static void m_fwto(bool g) { timeout(g, DW1000_FLG_SYS_STATUS_RXRFTO); }
static void m_time(bool g) { to_next_deadline(g); }

static const struct input {
    const char *name;
    bool      (*offered)(bool in_gap);
    void      (*run)(bool in_gap);
} inputs[] = {
    { "good",    receiving,    m_good    }, /* a good frame, also the response */
    { "bad_fcs", receiving,    m_bad_fcs }, /* RXFCE */
    { "phy_err", receiving,    m_phy_err }, /* RXPHE (a receive plan) */
    { "tx_done", sending,      m_tx_done }, /* the send's completion */
    { "pto",     timeout_next, m_pto     }, /* preamble timeout */
    { "fwto",    timeout_next, m_fwto    }, /* frame wait timeout */
    { "time",    other_next,   m_time    }, /* a delayed start, W4R, ... */
};
#define N_INPUTS (sizeof(inputs) / sizeof(inputs[0]))


/*----------------------------------------------------------------------*/
/* Table 3: the invariants                                              */
/*----------------------------------------------------------------------*/

static char why[256];

/* invariant.h's three, at the exit of every outermost public call. */
static const char *
inv_driver_model(void)
{
    if (inv_violations == 0)
	return NULL;
    snprintf(why, sizeof(why), "invariant.h:%s%s%s (its line above)",
	     (inv_kinds & INV_I) ? " (i)" : "", (inv_kinds & INV_II) ? " (ii)" : "",
	     (inv_kinds & INV_III) ? " (iii)" : "");
    return why;
}

/* Each good frame the model wrote is reported once, or lost by a
 * documented cause (txrx_off, an overrun); found as the host reads. */
static const char *
inv_frames(void)
{
    return (o.why[0] != '\0') ? o.why : NULL;
}

/* No completion reported that the medium did not make. */
static const char *
inv_sends(void)
{
    const unsigned consumed = dw.tx_consumed - o.consumed0;

    if (o.reported + consumed + o.dropped <= o.completed)
	return NULL;
    snprintf(why, sizeof(why), "%u completions, %u reported, %u consumed,"
	     " %u dropped by txrx_off", o.completed, o.reported, consumed,
	     o.dropped);
    return why;
}

/* At rest, a receiver the host wants is up, or something is owed that
 * will put it back: a send on its way, an interrupt (an event-driven
 * host) or a status a polling host reads. */
static const char *
inv_want(void)
{
    const struct emu_core *c = core();
    const bool up      = E_IS_STATE(c, RX) || E_IS_STATE(c, RX_WAIT) ||
			 E_IS_STATE(c, TX) || E_IS_STATE(c, TX_WAIT);
    const bool owed    = cfg.poll
	? (((status_of(true) | status_of(false)) &
	    (RX_DONE_BITS | DW1000_FLG_SYS_STATUS_TXFRS)) != 0)
	: (o.edge || c->irq);

    if ((dw.rx_want == DW1000_RX_WANT_NONE) || up || owed || o.idled)
	return NULL;
    snprintf(why, sizeof(why), "rx_want %u, the model %s, no interrupt or"
	     " status owed", dw.rx_want, e_state[c->state]);
    return why;
}

static const char *
inv_rxenab(void)
{
    if (o.rxenab_both_held == 0)
	return NULL;
    return "RXENAB written with both buffers held and RXAUTR clear";
}

static const char *
inv_resets(void)
{
    if (dw1000_emulation_rx_resets_exposed(emu) - o.rx_resets0 <=
	o.resets_overrun)
	return NULL;
    return "a receiver reset written with a frame held or the receiver on"
	   " (dw1000_emulation_rx_resets_exposed())";
}

/* RXAUTR clear, each receive error or timeout the model raised is
 * reported (rx_error, rx_timeout, a polled read), or dropped by a
 * documented cause (txrx_off): found once no such event stands any
 * more, or at the bound. */
static const char *
inv_errors(void)
{
    if (!o.err_owed ||
	((status_of(true) | status_of(false)) & ERR_TO_BITS))
	return NULL;
    if (o.configured && (known() == NULL))
	o.known = "L1E";
    return "a receive error or timeout cleared and never reported";
}

static const struct invariant {
    const char *(*check)(void);
} invariants[] = {
    { inv_driver_model },
    { inv_frames       },
    { inv_sends        },
    { inv_want         },
    { inv_rxenab       },
    { inv_resets       },
    { inv_errors       },
};

/* At the bound: what a host would do next to take what stands
 * (passes, or polls), then nothing good may be left unreported. */
static const char *
inv_left(void)
{
    const unsigned consumed = dw.tx_consumed - o.consumed0;

    if (o.err_owed) {
	if (o.configured && (known() == NULL))
	    o.known = "L1E";
	return "a receive error or timeout standing, never reported";
    }
    for (unsigned id = 0; id < o.frames; id++)
	if (o.fate[id] == F_PENDING) {
	    snprintf(why, sizeof(why), "frame %u was received and never"
		     " reported", id);
	    return why;
	}
    if ((o.reported + consumed + o.dropped > o.completed) ||
	(o.reported + consumed + o.dropped + o.limbo < o.completed)) {
	snprintf(why, sizeof(why), "%u completions, %u reported, %u consumed,"
		 " %u dropped by txrx_off: one never reported", o.completed,
		 o.reported, consumed, o.dropped);
	return why;
    }
    return NULL;
}


/*----------------------------------------------------------------------*/
/* The alphabet handed to the engine                                    */
/*----------------------------------------------------------------------*/

static const char *host_name(unsigned h)  { return hosts[h].name; }
static const char *input_name(unsigned m) { return inputs[m].name; }
static bool host_offered(unsigned h)      { return hosts[h].offered(); }
static bool input_offered(unsigned m, bool g) { return inputs[m].offered(g); }

static void
host_run(unsigned h)
{
    o.idled        = false;
    o.overrun_read = false;
    o.landed       = 0;
    o.landed_rx  = false;
    o.landed_frame = -1;
    hosts[h].run();
    o.landed     = 0;
    o.landed_rx  = false;
}

/* In a gap, what the input raised is unread until a status read shows
 * it. */
static void
input_run(unsigned m, bool g)
{
    const uint32_t before = status_of(true) | status_of(false);
    const bool     rx     = E_IS_STATE(core(), RX);
    const unsigned frames = o.frames;

    inputs[m].run(g);
    /* Under RXAUTR the chip's own re-enable drops a failure the host
     * may never see (DW1000.md, "RXPHE does not persist to a later
     * RXFCG under RXAUTR", "RXAUTR loses frames the host never sees
     * fail"): no error is owed there. */
    if (!cfg.rxauto &&
	((status_of(true) | status_of(false)) & ~before & ERR_TO_BITS))
	o.err_owed = true;
    /* A completion of a response-expected send: WAIT4RESP's enable
     * clears a receive error or timeout standing (UM 7.2.17). */
    if (o.err_owed && (inputs[m].run == m_tx_done) &&
	!((status_of(true) | status_of(false)) & ERR_TO_BITS) &&
	(known() == NULL))
	o.known = "T1E";
    if (g) {
	o.landed    |= (status_of(true) | status_of(false)) & ~before &
		       RX_EVENT_BITS;
	/* A frame written over a standing RXFCG raises no new bit. */
	if ((o.frames != frames) && (o.fate[frames] == F_PENDING)) {
	    o.landed |= DW1000_FLG_SYS_STATUS_RXFCG;
	    o.landed_frame = (int)frames;
	}
	o.landed_rx |= rx && (inputs[m].run != m_tx_done) &&
		       (inputs[m].run != m_time);
    }
}

static void
settle(void)
{
    dw1000_emulation_sim_run_until(sim, sim_now());
}

static const char *
check(void)
{
    const char *w = NULL;

    for (size_t i = 0; (w == NULL) &&
	 (i < sizeof(invariants) / sizeof(invariants[0])); i++)
	w = invariants[i].check();
    inv_violations = 0;
    inv_kinds      = 0;
    return w;
}

/* A send still on the air at the bound completes first: on a node its
 * completion always comes, and the pass it runs may be what reports an
 * event the bound would otherwise judge left standing (an error in the
 * other buffer behind Spank's send). The input the walk offers as
 * "tx_done", then the passes (final()). A pass may start a send of its
 * own (rx_ok sends), which holds an error behind it the same way: the
 * two alternate until no send is on the air, FINAL_ROUNDS at most.
 *
 * A delayed send still waiting (the model's TX_WAIT, or TX before its
 * RMARKER: E_DEADLINE_TX armed, nothing on the air yet) comes due the
 * same way: the sim runs to that deadline, twice at most (the start,
 * then the RMARKER), then the send completes. On a node it always
 * comes due, and its completion's pass reports what stood behind it. */
#define FINAL_ROUNDS	8
static bool
send_waiting(void)
{
    return !sending(false) && core()->deadline[E_DEADLINE_TX].armed;
}

static void
final_send(void)
{
    for (unsigned k = 0; (k < 2) && send_waiting(); k++) {
	dw1000_emulation_sim_run_until(sim, core()->deadline[E_DEADLINE_TX].at);
	settle();
    }
    for (unsigned m = 0; m < N_INPUTS; m++)
	if ((inputs[m].run == m_tx_done) && sending(false)) {
	    input_run(m, false);
	    settle();
	    return;
	}
}

static const char *
final(void)
{
    const char *w;

    for (unsigned r = 0; ; r++) {
	final_send();
	if ((w = check()) != NULL)
	    return w;
	for (unsigned i = 0; i < 4; i++) {
	    if (cfg.poll) {
		if (poll_tx_due())
		    h_poll_tx();
		if (poll_rx_due())
		    h_poll_rx();
	    } else if (pass_due()) {
		h_pass();
	    }
	    settle();
	    if ((w = check()) != NULL)
		return w;
	}
	if (!sending(false) && !send_waiting())
	    break;
	if (r + 1 == FINAL_ROUNDS)
	    return "a send still on the air after the end of walk's"
		   " completions and passes (FINAL_ROUNDS)";
    }
    return inv_left();
}

static uint64_t
mix(uint64_t h, uint64_t v)
{
    h ^= v;
    h *= 0x100000001b3ull;
    return h ^ (h >> 31);
}

/* What the future depends on: the driver's bookkeeping, the chip's
 * state and status words, its deadlines relative to now, the medium,
 * and the oracle's books in a form that forgets the frames' numbers. */
static uint64_t
digest(void)
{
    const struct emu_core *c   = core();
    const uint64_t         now = sim_now();
    uint64_t               h   = 0xcbf29ce484222325ull;
    unsigned               pend = 0;

    /* The fields every driver tree the explorer has been run on has;
     * EXPLORE_OLD_TREE builds against older ones (a coarser digest
     * only merges more states). */
    h = mix(h, dw.state);           h = mix(h, dw.rx_want);
    h = mix(h, (uint8_t)dw.rx_want_mode);
    h = mix(h, dw.rx_held);         h = mix(h, dw.rx_irq_held);
    h = mix(h, dw.rx_reset_due);    h = mix(h, dw.sys_mask);
    h = mix(h, dw.reg.sys_cfg);
#if !defined(EXPLORE_OLD_TREE)
    h = mix(h, dw.rx_pass);         h = mix(h, dw.rx_delayed);
    h = mix(h, dw.rx_exposed);      h = mix(h, dw.tx_delayed);
    h = mix(h, dw.tx_kept);         h = mix(h, dw.tx_wake);
    h = mix(h, dw.tx_suspect != 0);
    h = mix(h, dw.rx_w4r_taken);    h = mix(h, dw.rx_w4r_alone);
    h = mix(h, dw.rx_live_lost);
#endif

    h = mix(h, (uint64_t)c->state); h = mix(h, c->irq);
    h = mix(h, status_of(true));    h = mix(h, status_of(false));
    h = mix(h, c->rx_live);         h = mix(h, inv_le32(c->reg_SYS_MASK));
    h = mix(h, reg32(DW1000_REG_SYS_CTRL, 0));
    h = mix(h, reg32(DW1000_REG_SYS_CFG, 0));
    h = mix(h, reg32(DW1000_REG_PMSC, 0));
    h = mix(h, c->dblbuff);         h = mix(h, (uint64_t)c->rbp_host);
    h = mix(h, (uint64_t)c->rbp_ic); h = mix(h, c->pending);
    h = mix(h, c->rx_queue_len);    h = mix(h, emu->irq_pending);
    for (int i = 0; i < E_DEADLINE_COUNT; i++) {
	h = mix(h, c->deadline[i].armed);
	if (c->deadline[i].armed) {
	    h = mix(h, c->deadline[i].at - now);
	    h = mix(h, c->deadline[i].arg);
	}
    }

    h = mix(h, o.edge);
    h = mix(h, sending(false));
    for (unsigned id = 0; id < o.frames; id++)
	pend += (o.fate[id] == F_PENDING);
    h = mix(h, pend);
    for (int b = 0; b < 2; b++)
	h = mix(h, (o.in_buffer[b] < 0) ? 0xFF : o.fate[o.in_buffer[b]]);
    h = mix(h, o.completed - o.reported - o.dropped -
	       (dw.tx_consumed - o.consumed0));
    return h;
}

static const char *known(void);

static const struct xp_alphabet alphabet = {
    .n_host        = N_HOSTS,
    .n_input       = N_INPUTS,
    .host_name     = host_name,
    .input_name    = input_name,
    .host_offered  = host_offered,
    .input_offered = input_offered,
    .host_run      = host_run,
    .input_run     = input_run,
    .settle        = settle,
    .check         = check,
    .final         = final,
    .digest        = digest,
    .known         = known,
};


/*----------------------------------------------------------------------*/
/* Expected failures                                                    */
/*----------------------------------------------------------------------*/

/* Driver bugs HEAD shows and does not fix yet, each
 * recognised by its signature as it happens (the SPI wraps, h_off(),
 * h_poll_rx(), frame_reported()): a branch where one fired is counted
 * as expected and not walked further, whatever it would break next.
 * Each with a sequence that shows it (EXPLORE_CONFIG, EXPLORE_REPLAY);
 * P1, P4 and T1 need no landing.
 */
static const struct {
    const char *sig;
    const char *what;
    const char *example;
} expected[] = {
    { "W1", "W1: an RXENAB, or a TXSTRT with WAIT4RESP, written over a"
	    " receive event that landed after the driver's last SYS_STATUS"
	    " read",
      "double-noauto-keep-event-none rx,configure@good#1,rx@good#4" },
    { "W2P", "W2P: outside a pass (a polled acknowledgement), a SYS_STATUS"
	     " clear or an HRBPT over a receive event that landed after the"
	     " driver's last SYS_STATUS read",
      "single-auto-nokeep-poll-none rx_dly,~time,~pto,poll_rx@good#2" },
    { "W4", "W4: a frame that landed during a pass is left with no"
	    " interrupt owed (the swinging group held), never reported",
      "double-auto-keep-event-send"
      " tx_resp,configure,rx@good#2,~pto,pass@good#7" },
    { "E1P", "E1P: a polling host, a call other than dw1000_process_events()"
	     " writes RXENAB over a receive error or timeout standing (after"
	     " an acknowledgement, the chip's RXFCE record among them)",
      "double-noauto-keep-poll-none rx,rx@bad_fcs#4" },
    { "T1", "T1: single buffered, a response-expected send started over a"
	    " frame received and not reported: WAIT4RESP's receiver comes"
	    " up over it and the next frame overwrites it",
      "single-noauto-nokeep-event-none rx,~good,tx_resp,~tx_done,~good" },
    { "W3D", "W3D: a host's delayed dw1000_rx_start() writes its enable over"
	     " a receive event that landed during it, after its status read",
      "double-noauto-nokeep-event-none rx,~good,rx,rx_dly@fwto#2" },
    { "L1", "L1: a TRXOFF's clear of every receive event, not the host's"
	    " txrx_off nor an overrun's recovery nor dw1000_configure()'s"
	    " documented drop, over a frame received and not reported (a"
	    " delayed start found late)",
      "double-auto-keep-event-none rx,~good,rx,rx_dly@pto#2"
      " (W3D, its enable, is met first)" },
    { "P1", "P1: dw1000_rx_clear_status_done() books a state the chip is"
	    " not in (invariant.h (i) or (ii) at its exit)",
      "double-auto-nokeep-poll-none rx,~good,~fwto" },
    { "P3", "P3: dw1000_rx_clear_status_done() acknowledges an event that"
	    " landed after the host's own dw1000_rx_is_status_done()",
      "double-auto-keep-poll-none rx,configure@good#1,poll_rx@phy_err#1" },
    { "P4", "P4: dw1000_tx_clear_status_done() after a response the"
	    " polled receive ack took leaves the receiver rx_keep_on wants"
	    " down, nothing owed to bring it back",
      "single-auto-keep-poll-none tx_resp,rx,~tx_done,~good,poll_rx" },
    { "R1", "R1: dw1000_rx_clear_status_done() writes the receiver reset"
	    " with the receiver up (dw1000_emulation_rx_resets_exposed())",
      "single-noauto-keep-poll-none rx,rx@bad_fcs#4,tx_resp,~tx_done" },
    { "T1E", "T1E: a response-expected send started over a receive error"
	     " or timeout not reported: WAIT4RESP's enable clears it",
      "double-noauto-nokeep-event-none rx,rx@bad_fcs#4,tx_resp,~tx_done" },
};

static const char *
known(void)
{
    for (size_t i = 0; (o.known != NULL) &&
	 (i < sizeof(expected) / sizeof(expected[0])); i++)
	if (strcmp(o.known, expected[i].sig) == 0)
	    return expected[i].what;
    return NULL;
}

/* Bugs fixed since the explorer found them, each replayed in its
 * configuration before the walk (main()). */
static const struct {
    const char *id;
    const char *config;
    const char *seq;
} fixed[] = {
    { "E4", "double-noauto-keep-event-none",
      "off,tx_resp,~tx_done,rx@bad_fcs#1" },
    { "RE", "double-auto-nokeep-event-none",
      "off,tx_resp,~tx_done,~good,pass@good#1" },
    { "SF", "double-noauto-keep-event-none",
      "rx@good#1,spank_send@bad_fcs#2,~tx_done,pass" },
    { "SFM", "double-noauto-keep-event-none-masked",
      "rx@good#1,spank_send@bad_fcs#2,~tx_done,pass" },
    { "FA", "double-noauto-keep-event-none",
      "rx,~good,spank_send@bad_fcs#1,idle" },
    { "FAM", "double-noauto-keep-event-none-masked",
      "rx,~good,spank_send@bad_fcs#1,idle" },
    { "FB", "double-noauto-keep-event-send",
      "rx,~good,spank_send@bad_fcs#1" },
    { "FBM", "double-noauto-keep-event-send-masked",
      "rx,~good,spank_send@bad_fcs#1" },
    { "GB", "double-noauto-keep-event-none",
      "rx@good#1,rx,spank_send@bad_fcs#1" },
    { "GBM", "double-noauto-keep-event-send-masked",
      "rx@good#1,rx@bad_fcs#1,spank_send" },
    { "GD", "double-noauto-keep-event-none",
      "rx@good#1,rx,tx_dly@bad_fcs#1" },
    { "GDM", "double-noauto-keep-event-none-masked",
      "rx@good#1,rx@bad_fcs#1,tx_dly" },
};


/*----------------------------------------------------------------------*/
/* One configuration                                                    */
/*----------------------------------------------------------------------*/

static bool
node_start(void)
{
    if (sim != NULL)
	dw1000_emulation_sim_destroy(sim);
    sim = dw1000_emulation_sim_create(SIM_START);
    emu = dw1000_emulation_sim_node(sim, &air, NULL, line_cb, NULL);

    memset(&config, 0, sizeof(config));
    config.spi              = &spi;
    config.irq              = &irq_line;
    config.reset            = &reset_line;
    config.wakeup           = NULL;
    config.lde_loading      = 1;
    config.dblbuff          = cfg.dblbuff;
    config.rxauto           = cfg.rxauto;
    config.rx_keep_on       = cfg.keep;
    config.tx_antenna_delay = 16436;
    config.rx_antenna_delay = 16436;
    config.cb.tx_done       = cb_tx_done;
    config.cb.rx_ok         = cb_rx_ok;
    config.cb.rx_error      = cb_rx_error;
    config.cb.rx_timeout    = cb_rx_timeout;
    config.cb.tx_dropped    = cb_tx_dropped;
    irq_line.emulation   = emu;
    reset_line.emulation = emu;
    spi.emulation        = emu;

    memset(&o, 0, sizeof(o));
    o.in_buffer[0] = o.in_buffer[1] = -1;
    o.landed_frame = -1;

    dw1000_init(&dw, &config);
    dw1000_hardreset(&dw);
    if ((dw1000_initialise(&dw) != 0) ||
	(dw1000_configure(&dw, &radio) != 0)) {
	printf("FAIL: explore %s (the node does not start)\n", cfg.name);
	return false;
    }
    dw1000_rx_set_timeout(&dw, FWTO_US);
    dw1000_rx_set_timeout_preamble(&dw, PRETOC_PACS);
    host_mask = dw.sys_mask;
    settle();
    o.consumed0  = dw.tx_consumed;
    o.rx_resets0 = dw1000_emulation_rx_resets_exposed(emu);
    o.edge       = false;
    inv_violations = 0;
    inv_kinds      = 0;
    dw1000_emulation_gap_hook(emu, gap_hook, NULL);
    dw1000_emulation_read_hook(emu, read_hook, NULL);
    return true;
}

static unsigned
env(const char *name, unsigned dflt)
{
    const char *v = getenv(name);

    return ((v != NULL) && (*v != '\0')) ? (unsigned)strtoul(v, NULL, 0)
					 : dflt;
}

int
main(void)
{
    const char     *only   = getenv("EXPLORE_CONFIG");
    const char     *replay = getenv("EXPLORE_REPLAY");
    const char     *sample = getenv("EXPLORE_SAMPLE");
    const char     *masked = getenv("EXPLORE_MASKED");
    struct xp_bound bound  = {
	.depth        = env("EXPLORE_DEPTH", 4),
	.max_failures = env("EXPLORE_MAX_FAILURES", 3),
	.seed         = env("EXPLORE_SEED", 1),
	.num          = 1,
	.den          = 32,
    };
    const struct rlimit nocore = { 0, 0 };
    unsigned long states = 0, configs = 0;

    setvbuf(stdout, NULL, _IOLBF, 0);
    setrlimit(RLIMIT_CORE, &nocore);     /* a crashing branch aborts */
    if ((sample != NULL) &&
	(sscanf(sample, "%u/%u", &bound.num, &bound.den) != 2)) {
	fprintf(stderr, "explore: EXPLORE_SAMPLE is num/den\n");
	return 2;
    }
    if (replay != NULL)
	bound.den = 1;
    for (unsigned i = 0; i < PAYLOAD_LEN; i++)
	own[i] = (uint8_t)i;
    own[2] = (uint8_t)MAGIC_OWN;
    own[3] = (uint8_t)(MAGIC_OWN >> 8);

    /* n: bit 0 double, 1 rxauto, 2 keep; n / 8 % 4: event none, send,
     * rxstart, then poll; n / 32: masked, event configurations only. */
    for (unsigned n = 0; n < 64; n++) {
	struct xp_result r;
	char             what[256];
	int              x;

	cfg.dblbuff = (n & 1) != 0;
	cfg.rxauto  = (n & 2) != 0;
	cfg.keep    = (n & 4) != 0;
	cfg.poll    = (n / 8 % 4) == 3;
	cfg.cb      = cfg.poll ? CB_NONE : (enum cb_mode)(n / 8 % 4);
	cfg.masked  = (n / 32) != 0;
	if (cfg.masked && cfg.poll)
	    continue;
	cfg_name();
	if ((only != NULL) && (strcmp(only, cfg.name) != 0))
	    continue;
	if ((only == NULL) && cfg.masked &&
	    ((masked == NULL) || (*masked == '\0') ||
	     (strncmp(cfg.name, masked, strlen(masked)) != 0)))
	    continue;
	if (!node_start())
	    return 1;
	configs++;

	if (replay != NULL) {
	    printf("replay in %s: %s\n", cfg.name, replay);
	    return xp_replay(&alphabet, replay) == 0 ? 0 : 1;
	}

	/* The fixed bugs' sequences, each from a fresh node, the walk
	 * from another */
	for (size_t i = 0; i < sizeof(fixed) / sizeof(fixed[0]); i++) {
	    if (strcmp(fixed[i].config, cfg.name) != 0)
		continue;
	    printf("replay in %s: %s\n", cfg.name, fixed[i].seq);
	    x = xp_replay(&alphabet, fixed[i].seq);
	    snprintf(what, sizeof(what), "explore %s, %s replayed (%s)",
		     cfg.name, fixed[i].id, fixed[i].seq);
	    step(what, (x == 0) ? NULL : "it does not end clean");
	    if (!node_start())
		return 1;
	}

	/* A branch's output goes to stdout; the model's warnings would
	 * drown it. */
	if (env("EXPLORE_VERBOSE", 0) == 0)
	    if (freopen("/dev/null", "w", stderr) == NULL)
		return 2;
	x = xp_explore(&alphabet, cfg.name, &bound, &r);
	states += r.states;
	inv_violations = 0;
	inv_kinds      = 0;
	snprintf(what, sizeof(what), "explore %s, depth %u: %lu states, %lu"
		 " met before, %lu ended by a known bug, %lu landings sampled"
		 " out", cfg.name, r.depth, r.states, r.pruned, r.known,
		 r.sampled_out);
	step(what, (x == 0) ? NULL
		   : REASON("%lu failures, %lu crashes, shortest at depth %u",
			    r.failures, r.crashes, r.depth));
    }
    if (configs == 0) {
	printf("FAIL: explore (no configuration named %s)\n",
	       only ? only : "?");
	return 1;
    }
    printf("explore: %lu configurations, %lu states, depth %u, landings"
	   " %u/%u, seed %" PRIu64 "\n", configs, states, bound.depth,
	   bound.num, bound.den, bound.seed);
    return failures != 0;
}
