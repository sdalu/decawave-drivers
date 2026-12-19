/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * DW1000 probe: Linux/Raspberry Pi application.
 *
 * Where a board's shell offers the roles as `probe` commands, this
 * offers the same (twr init, twr resp, tx, rx, temperature, seq), the
 * dsend, spitime, check and rxclear roles, and the
 * same three read-backs (info, config, power) as one argv-driven run:
 * bring the radio up, run the selected role once, exit; the role's
 * lines, its END line last, are the report. Both drive the roles in probe/src, so what is left here is
 * choosing values: argv, defaults and the pin wiring. It is deliberately
 * not a daemon: there is no protocol running underneath needing a
 * long-lived process, no reset signal, no debug channel: one role, one
 * run, one exit code. The role runs on main()'s own thread, which owns
 * the chip for the run: the interrupt line only latches a wake-up, and
 * the role takes its events itself (<dw1000/probe/exchange.h>).
 *
 * Needs a Raspberry Pi with a DW1000 attached and the bitters GPIO/SPI
 * library, so it builds nowhere else; see probe/app/unix/build.sh,
 * which takes BITTERS= and reads both trees' manifests.
 */

/* glibc's extensions, gethostname() among them under a strict -std. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <pthread.h>
#include <sched.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/utsname.h>
#include <unistd.h>
#include <inttypes.h>
#include <limits.h>

#include <bitters.h>
#include <bitters/gpio.h>
#include <bitters/spi.h>
#include <bitters/rpi.h>
#include <bitters/version.h>

#include <dw1000/dw1000.h>
#include <dw1000/dw1000_send.h>
#include <dw1000/dw1000_state.h>
#include <dw1000/dw1000_version.h>
#include <dw1000/probe/rxclear.h>
#include <dw1000/probe/seq.h>
#include <dw1000/probe/callbacks.h>
#include <dw1000/probe/check.h>
#include <dw1000/probe/osal.h>
#include <dw1000/probe/record.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/run.h>
#include <dw1000/probe/exchange.h>
#include <dw1000/probe/radio.h>
#include <dw1000/probe/settle.h>
#include <dw1000/probe/solo.h>
#include <dw1000/probe/spitime.h>

/* The spitime role reports the driver's own SPI octet count: without
 * it the role is not built (spitime.h). */
#if !DW1000_WITH_SPI_COUNT
#error "probe-unix runs the spitime role, which needs DW1000_WITH_SPI_COUNT=1"
#endif

#include "config.h"

/* The optimisation build.sh compiled with (OPT), for spitime's banner */
#ifndef PROBE_BUILD_OPT
#define PROBE_BUILD_OPT NULL
#endif
#include "options.h"

/* --rt: the probe's threads on SCHED_FIFO, one level below bitters'
 * own. --cpu's stress goes one level above its caller, so it still
 * preempts the sender, and lands at bitters' level, below the kernel's
 * threaded interrupt handlers. */
#define PROBE_RT_PRIORITY (BITTERS_REDUCED_LATENCY_PRIORITY - 1)


/*======================================================================*/
/* GPIO / SPI wiring                                                    */
/*======================================================================*/

static bitters_gpio_pin_t
dw1000_reset = RPI_GPIO_PIN_INITIALIZER(DW1000_RESET);
static bitters_gpio_pin_t
dw1000_irq   = RPI_GPIO_PIN_INITIALIZER(DW1000_IRQ);
static bitters_gpio_pin_t
dw1000_wakeup = RPI_GPIO_PIN_INITIALIZER(DW1000_WAKEUP);
static bitters_spi_t
dw1000_spi   = RPI_SPI_INITIALIZER(DW1000_SPI, 0);

/* dw1000_wakeup IS driven here, high, as the Pi's radio stack does. The
 * driver only asserts it at init and never on the transmit path, and a
 * board has no such line. But on this HAT the pin exists and is an
 * input to the chip, and left unconfigured it floats. */

/* SPI: initialised at the low speed (required during dw1000_initialise()
 * and dw1000_hardreset()); the driver's own _dw1000_spi_high_speed()/
 * _dw1000_spi_low_speed() (port/unix/dw/osal) switch cfg.speed for the
 * rest of a transaction. */
static struct bitters_spi_cfg dw1000_spi_cfg = {
    .mode     = BITTERS_SPI_MODE_0,
    .transfer = BITTERS_SPI_TRANSFER_MSB,
    .word     = BITTERS_SPI_WORDSIZE(8),
    .speed    = 3000000,
};
static dw1000_spi_driver_t dw1000_spi_drv = {
    .dev        = &dw1000_spi,
    .config     = &dw1000_spi_cfg,
    .low_speed  = 3000000,
    .high_speed = 20000000,
};


/*======================================================================*/
/* Driver bring-up                                                      */
/*======================================================================*/

static const dw1000_config_t dw1000_config = {
    .spi              = &dw1000_spi_drv,
    .irq              = &dw1000_irq,
    .reset            = &dw1000_reset,
    .wakeup           = &dw1000_wakeup,
    /* As the Pi's radio stack has them. Not for the LEDs: the driver's LED block
     * is also where PMSC_CTRL0's GPDCE and KHZCLKEN get enabled, beside
     * the driver author's own note "XXX: seems to be mandatory?!", and
     * with leds == 0 that block is skipped entirely. Under test. */
    .leds             = DW1000_LED_ALL,
    .leds_blink_time  = 3,
    .lde_loading      = 1,
    .rxauto           = 0,     // A sender leaves the chip's re-enable off: see hw/drivers/dw1000/README.md
    /* Double buffered by default; --no-dblbuff gives the other mode to
     * compare against. Every combination of the two ends' buffering
     * resolves (120 of 120 each), and each single-buffered end moves
     * asym_mm by about 2 cm, about 5 cm with both (DW1000.md has the
     * table). Runs are compared in one mode. */
    .dblbuff          = PROBE_DBLBUFF_DEFAULT,
    .tx_antenna_delay = DW1000_METER_TO_CLOCK(PROBE_ANTENNA_DELAY_ROUNDTRIP_M) / 2,
    .rx_antenna_delay = DW1000_METER_TO_CLOCK(PROBE_ANTENNA_DELAY_ROUNDTRIP_M) / 2,
    /* The probe's own, and only these (<dw1000/probe/callbacks.h>). */
    .cb.tx_done       = dw1000_probe_cb_tx_done,
    .cb.rx_timeout    = dw1000_probe_cb_rx_timeout,
    .cb.rx_error      = dw1000_probe_cb_rx_error,
    .cb.rx_ok         = dw1000_probe_cb_rx_ok,
};

static dw1000_t dw0;

/* The origin `node=` every line carries: --node, or the host's name. */
static const char *p_node;

/* The radio itself is not written here: its defaults are the library's
 * (dw1000_probe_radio_default(), the same on a board), every field can
 * be changed from argv, and the antenna delays above are this platform's
 * defaults for the two it leaves to the shell. main() resolves the lot
 * through the driver's own validation before the chip is touched. */


/*======================================================================*/
/* Interrupt line                                                       */
/*======================================================================*/

/* THE ONE INVIOLABLE RULE: this callback does exactly one thing, latch
 * the wake-up, and nothing else; the role waiting on the latch takes the
 * chip's events itself. It runs on one of bitters' own GPIO IRQ threads
 * (see bitters_gpio_irq_callback()'s own doc comment), not inside a real
 * signal handler, so calling into dw1000_wake() (a pthread mutex/cond
 * under probe/port/posix/osal/src/osal.c) is safe here the same way it
 * is safe from any ordinary thread.
 */
static void
dw1000_irq_cb(bitters_gpio_pin_t *pin, void *args)
{
    (void)pin;
    (void)args;

    dw1000_wake();
}


/*======================================================================*/
/* Line buffering: see <dw1000/probe/exchange.h>'s note on why the      */
/* roles take a callback rather than owning a buffer of their own. A    */
/* Linux process has no RAM budget to protect the way the DWM1001 does, */
/* so this one grows as the run needs it and has no cap: a board refuses */
/* a run its fixed buffer cannot hold, this does not have to.           */
/*======================================================================*/

static char   *line_buf;
static size_t  line_buf_cap;    /* in lines */
static size_t  line_buf_used;
static size_t  line_buf_dropped;

static void
line_buf_append(const char *line)
{
    if (line_buf_used >= line_buf_cap) {
        /* Grown between frames only in the sense that a role calls this
         * at the end of a step, never inside a wait; a doubling makes it
         * rare, and a run of 64 lines never grows at all. */
        size_t cap = line_buf_cap ? 2 * line_buf_cap : 64;
        char  *buf = realloc(line_buf, cap * DW1000_PROBE_RECORD_MAX);

        if (buf == NULL) {
            line_buf_dropped++;
            return;
        }
        line_buf     = buf;
        line_buf_cap = cap;
    }

    char *slot = line_buf + line_buf_used * DW1000_PROBE_RECORD_MAX;
    strncpy(slot, line, DW1000_PROBE_RECORD_MAX - 1);
    slot[DW1000_PROBE_RECORD_MAX - 1] = '\0';
    line_buf_used++;
}

static void
line_buf_dump(void)
{
    size_t i;

    for (i = 0; i < line_buf_used; i++)
        dw1000_emit(line_buf + i * DW1000_PROBE_RECORD_MAX);
    if (line_buf_dropped > 0)
        WARN("%zu line(s) lost: out of memory", line_buf_dropped);
    line_buf_used    = 0;
    line_buf_dropped = 0;
}

/* A multi-line block (the driver's radio state, the probe's chip info)
 * one INFO line at a time. */
static void
print_lines(char *text)
{
    for (char *p = text, *nl; p; p = nl) {
        nl = strchr(p, '\n');
        if (nl) *nl++ = '\0';
        INFO("%s", p);
    }
}


/*======================================================================*/
/* Bring-up and tear-down                                                */
/*======================================================================*/

/* --rt if asked, then the scheduling as the kernel has it, into @p sched
 * as the SETUP line prints it (`fifo/48`, `rr/10`, `other`): whether
 * the run is real-time. */
static bool
set_scheduling(bool rt, char *sched, size_t len)
{
    bool realtime;

    /* --rt, before the first thread: bitters' GPIO thread, made when the
     * interrupt callback is registered, inherits the caller's
     * scheduling, and the role runs on the caller's thread. bitters_reduced_latency() locks the memory and
     * goes to SCHED_FIFO at its own level; the level is then lowered by
     * one (PROBE_RT_PRIORITY). */
    if (rt) {
        int err = bitters_reduced_latency();
        if (err < 0) {
            errno = -err;
            DIE_ERRNO("--rt: SCHED_FIFO or the memory lock was refused"
                      " (it wants root)");
        }
        const struct sched_param sp = { .sched_priority = PROBE_RT_PRIORITY };
        err = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
        if (err != 0) {
            errno = err;
            DIE_ERRNO("--rt: SCHED_FIFO %d was refused", PROBE_RT_PRIORITY);
        }
    }
    /* Every run says how it is scheduled, on its SETUP line, as the
     * kernel has it rather than as the options asked: a probe started
     * under chrt is real-time without --rt, and records from the two
     * instruments must not be mixed. Only --rt locks the memory, which
     * PARAMS's `rt=` says. */
    {
        struct sched_param cur;
        int policy;
        int err = pthread_getschedparam(pthread_self(), &policy, &cur);
        if (err != 0) {
            errno = err;
            DIE_ERRNO("unable to read this thread's scheduling");
        }
        realtime = (policy == SCHED_FIFO) || (policy == SCHED_RR);
        if (realtime)
            snprintf(sched, len, "%s/%d",
                     policy == SCHED_FIFO ? "fifo" : "rr",
                     cur.sched_priority);
        else
            snprintf(sched, len, "other");
    }
    return realtime;
}

/* The Pi (bitters, scheduling, pins, bus) and the chip, configured and
 * checked against the tx options: whether the run is real-time, its
 * scheduling as SETUP prints it into @p sched. Any failure DIEs. Not
 * const: dw1000_configure() takes the radio so. */
static bool
bring_up(struct probe_options *o, char *sched, size_t sched_len)
{
    bool realtime;

    INFO("probe (unix): dw1000 %s / bitters %s",
        DW1000_VERSION_FULL, bitters_version());
    INFO("PID = %d", getpid());
    INFO("Antenna delay tx=%u / rx=%u",
        o->params.radio.tx_antenna_delay, o->params.radio.rx_antenna_delay);

    if (bitters_init() < 0)
        DIE_ERRNO("bitters library initialisation failed");

    realtime = set_scheduling(o->params.rt, sched, sched_len);

    struct bitters_gpio_cfg reset_cfg = {
        .dir    = BITTERS_GPIO_DIR_OUTPUT,
        .mode   = BITTERS_GPIO_MODE_OPEN_DRAIN,
        .bias   = BITTERS_GPIO_BIAS_DISABLED, /* never pulled high */
        .defval = 1, /* released: RSTn floats, the chip holds it high */
        .label  = "dw1000-reset",
    };
    struct bitters_gpio_cfg irq_cfg = {
        .dir       = BITTERS_GPIO_DIR_INPUT,
        .interrupt = BITTERS_GPIO_INTERRUPT_RISING_EDGE,
        .label     = "dw1000-int",
    };
    struct bitters_gpio_cfg wakeup_cfg = {
        .dir    = BITTERS_GPIO_DIR_OUTPUT,
        .defval = 1,
        .label  = "dw1000-wakeup",
    };
    if (bitters_gpio_pin_enable(&dw1000_reset, &reset_cfg) < 0 ||
        bitters_gpio_pin_enable(&dw1000_wakeup, &wakeup_cfg) < 0 ||
        bitters_gpio_pin_enable(&dw1000_irq, &irq_cfg) < 0)
        DIE_ERRNO("unable to configure gpio for dw1000");

    if (bitters_spi_enable(&dw1000_spi, &dw1000_spi_cfg) < 0)
        DIE_ERRNO("unable to configure spi for dw1000");

    /* dw1000_init() keeps the pointer, so the copy the switch writes to
     * is static rather than automatic; the template above stays const. */
    static dw1000_config_t dw1000_config_run;
    dw1000_config_run                  = dw1000_config;
    dw1000_config_run.dblbuff          = o->params.dblbuff;
    dw1000_config_run.rxauto           = o->params.rxauto;
    dw1000_config_run.rx_rearm_stamp   = o->params.rearm_stamp;
    dw1000_config_run.tx_antenna_delay = o->params.radio.tx_antenna_delay;
    dw1000_config_run.rx_antenna_delay = o->params.radio.rx_antenna_delay;
    /* --io listens for the whole run, which is the driver's keep-on: the
     * dsend role refuses io without it. No other role sets it. */
    dw1000_config_run.rx_keep_on       = o->params.role ==
                                         DW1000_PROBE_ROLE_DSEND &&
                                         o->params.dsend.io ==
                                         DW1000_PROBE_IO_KEEP;

    dw1000_init(&dw0, &dw1000_config_run);
    /* init -> hardreset -> initialise, as every other host of this
     * driver brings the DW1000 up, the sniffer's included
     * (sniffer/app/unix/uwb_dw1000.c). The reset is the checked one: a
     * chip the reset line does not reach starts each run in whatever
     * state the last one left it, which no measurement may rest on. */
    /* check --force goes on past a failed bring-up, as a warning: it is
     * the role that diagnoses one, and its own reset check reports the
     * failure and runs the bus checks that need no identified chip. */
    const bool force = o->params.role == DW1000_PROBE_ROLE_CHECK &&
                       o->params.force;
    {
        uint32_t held_id = 0, after_id = 0;
        int      rc = dw1000_hardreset_check(&dw0, &held_id, &after_id);

        /* Nothing was read: without a reset line there is no check. */
        if (rc == -3 && !force)
            DIE("no reset line configured: the reset cannot be checked");
        if (rc != -3)
            INFO("reset: held DEV_ID=0x%08" PRIx32
                 " released DEV_ID=0x%08" PRIx32, held_id, after_id);
        if (rc == -1 && !force)
            DIE("the reset line does not reach the DW1000: it answered"
                " while held");
        if (rc == -2 && !force)
            DIE("DW1000 not identified after reset");
        if (rc < 0 && rc != -3 && force)
            WARN("reset check failed (%d): check runs on", rc);
    }
    if (dw1000_initialise(&dw0) < 0) {
        if (!force)
            DIE("DW1000 not identified");
        WARN("DW1000 not identified: check runs on");
        /* Never configured, the driver holds no radio, and check's reset
         * would have none to bring up a chip that answers by then: it is
         * given the probe's, as dw1000_configure() would have kept it. */
        dw0.radio = o->probe_radio;
    } else if (dw1000_configure(&dw0, &o->probe_radio) < 0) {
        if (!force)
            DIE("DW1000 radio configuration rejected");
        WARN("DW1000 radio configuration rejected: check runs on");
    }

    /* Only now is the airtime known, and a lead within it is one the
     * driver refuses for every frame. */
    if (o->params.role == DW1000_PROBE_ROLE_DSEND &&
        (DW1000_USEC_TO_CLOCK((uint64_t)o->params.dsend.lead_us) <=
         dw1000_tx_get_preamble_airtime(&dw0)))
        DIE("dsend: --lead=%" PRIu32 "us is not above the preamble airtime,"
            " %.0fus", o->params.dsend.lead_us,
            DW1000_CLOCK_TO_USEC(dw1000_tx_get_preamble_airtime(&dw0)));

    /* A reply time is bounded by the frame's airtime too: below by
     * POLL's tail and RESPONSE's preamble, above by the RESPONSE the
     * initiator's frame timeout has to cover. */
    if (o->params.role == DW1000_PROBE_ROLE_TWR_RESP) {
        uint32_t lo, hi;

        if (!dw1000_probe_twr_reply_range(&dw0, &o->params.twr, &lo, &hi))
            DIE("--reply-%s=%" PRIu32 "us is outside %" PRIu32 "us to %"
                PRIu32 "us: at least one frame's airtime plus the host's"
                " setup (%uus), at most the frame timeout (%" PRIu32 "us)"
                " less both", o->params.twr.reply == DW1000_PROBE_REPLY_LEAD
                         ? "lead" : "wait",
                o->params.twr.reply_us, lo, hi,
                DW1000_PROBE_TWR_REPLY_SETUP_US,
                o->params.twr.frame_timeout_us);
    }

    /* And a jitter past the gap less the frame's airtime would overlap
     * two frames, the second refused. */
    if (o->params.role == DW1000_PROBE_ROLE_TX &&
        o->params.jitter_us >
        dw1000_probe_tx_jitter_max_us(&dw0, o->params.gap_us,
                                      o->params.len))
        DIE("--jitter=%" PRIu32 "us is above %" PRIu32 "us, the gap less"
            " the frame's airtime", o->params.jitter_us,
            dw1000_probe_tx_jitter_max_us(&dw0, o->params.gap_us,
                                          o->params.len));

    return realtime;
}

/* Read back off the chip, not echoed from the config: the two are
 * the same only when the chip honoured what it was asked. Printed
 * once at start-up, never inside an exchange: it is SPI traffic.
 * The identical lines come out of a board shell's `probe info`,
 * `probe config` and `probe power`, so the two platforms diff
 * directly. A role run prints the configuration and the power, so
 * that every run's log says what the radio was; a read-back prints
 * what it was asked for and nothing else. */
static void
report_radio(enum action action)
{
    dw1000_radio_state_t st;
    char                 text[DW1000_PROBE_INFO_MAX > DW1000_RADIO_STATE_MAX
                              ? DW1000_PROBE_INFO_MAX
                              : DW1000_RADIO_STATE_MAX];

    if (action == ACTION_INFO) {
        dw1000_probe_info_format(text, sizeof(text), &dw0);
        print_lines(text);
    }
    if (action != ACTION_POWER) {
        dw1000_get_radio_state(&dw0, &st);
        dw1000_radio_state_format(text, sizeof(text), &st);
        print_lines(text);
    }
    if (action != ACTION_CONFIG) {
        dw1000_probe_power_format(text, sizeof(text), &dw0);
        INFO("%s", text);
    }
}

static void
tear_down(void)
{
    if (bitters_spi_disable(&dw1000_spi) < 0)
        WARN_ERRNO("unable to disable spi for dw1000");
    if (bitters_gpio_pin_disable(&dw1000_irq) < 0)
        WARN_ERRNO("unable to disable the irq pin for dw1000");
    if (bitters_gpio_pin_disable(&dw1000_wakeup) < 0)
        WARN_ERRNO("unable to disable the wakeup pin for dw1000");
    /* Release RSTn first: the line state after close is undefined. */
    if (bitters_gpio_pin_write(&dw1000_reset, 1) < 0)
        WARN_ERRNO("unable to release the reset pin for dw1000");
    if (bitters_gpio_pin_disable(&dw1000_reset) < 0)
        WARN_ERRNO("unable to disable the reset pin for dw1000");
}


/*======================================================================*/
/* The roles                                                             */
/*======================================================================*/

/* PROBE_TXTEST=N: N frames (100 when N is below 1), the rawest possible
 * transmit, bypassing the exchange, the receiver and the event pass
 * entirely: write, start, poll TXFRS. A listener that hears this and not the exchange indicts the
 * exchange's interaction; one that hears neither indicts bring-up. */
static void
txtest(void)
{
    uint8_t f[20];
    int     done = 0, started = 0;
    int     count = atoi(getenv("PROBE_TXTEST"));
    if (count < 1) count = 100;
    for (int i = 0; i < (int)sizeof f; i++) f[i] = (uint8_t)i;
    const uint32_t budget_us = 5000 + (uint32_t)
        ((dw1000_tx_get_frame_airtime(&dw0, sizeof f + 2) * 1000000u
          + DW1000_TIME_CLOCK_HZ - 1) / DW1000_TIME_CLOCK_HZ);
    for (int n = 0; n < count; n++) {
        dw1000_txrx_off(&dw0);
        dw1000_tx_write_frame_data(&dw0, f, sizeof f, 0);
        int rc = dw1000_tx_fctrl(&dw0, sizeof f + 2, 0,
                                 DW1000_TX_IMMEDIATE);
        if (rc == 0)
            rc = dw1000_tx_start(&dw0, DW1000_TX_IMMEDIATE);
        if (rc == 0) started++;
        /* Until the frame is reported out, or its airtime and 5 ms
         * more have gone: a slow radio setting outlasts a fixed wait. */
        uint32_t waited = 0;
        bool     sent;
        while (!(sent = dw1000_tx_is_status_done(&dw0)) &&
               waited < budget_us) {
            dw1000_sleep(100);
            waited += 100;
        }
        if (sent) done++;
        dw1000_tx_clear_status_done(&dw0);
        /* 200 ms pitch, so 100 frames span 20 s: a listener attached
         * remotely starts ~5 s late, and a 2 s burst at
         * 20 ms was caught only at its tail (11-30 of 100). At this
         * pitch: 99 of 100. Change it and the count means nothing. */
        dw1000_sleep(waited < 200000 ? 200000 - waited : 0);
    }
    printf("TXTEST: %d/%d started, %d saw TXFRS\n", started, count, done);
    dw1000_txrx_off(&dw0);
}

/* The roles print no summary: their END line, last of their lines, is
 * the report. What is said here is why a run was refused or failed,
 * on stderr, and the exit code. Every value a role is called with is
 * the params' (parse_args(), <dw1000/probe/args.h>), the values its PARAMS
 * line prints. */

static int
run_twr(const struct dw1000_probe_params *p)
{
    if (p->role == DW1000_PROBE_ROLE_TWR_RESP) {
        struct dw1000_probe_twr_resp_result result =
            dw1000_probe_twr_resp_run(&dw0, &p->twr, p_node, line_buf_append);
        if (result.failed)
            DIE("twr resp: the parameters were refused");
    } else {
        struct dw1000_probe_twr_init_result result =
            dw1000_probe_twr_init_run(&dw0, &p->twr, p_node, line_buf_append);
        if (result.failed)
            DIE("twr init: the warm-up was refused");
    }
    line_buf_dump();
    return EXIT_OK;
}

/* Why the tx or dsend role refused to run, one WARN line naming it. */
static void
tx_warn_refusal(const char *role, const struct dw1000_probe_tx_result *result)
{
    switch (result->refusal) {
    case DW1000_PROBE_TX_REFUSED_JITTER:
        WARN("%s: --jitter is above what the gap leaves room for", role);
        break;
    case DW1000_PROBE_TX_REFUSED_IO_KEEP:
        WARN("%s: --io=keep needs rx_keep_on in the radio"
             " configuration", role);
        break;
    case DW1000_PROBE_TX_REFUSED_IO_REARM:
        WARN("%s: --io=rearm needs rx_keep_on off in the radio"
             " configuration", role);
        break;
    case DW1000_PROBE_TX_REFUSED_STRESS_DUTY:
        WARN("%s: --cpu wants a busy time above 0 and below its"
             " period", role);
        break;
    case DW1000_PROBE_TX_REFUSED_STRESS_PIN:
        WARN("%s: --cpu could not pin the sender to its processor,"
             " so the stress would not run beside it", role);
        break;
    case DW1000_PROBE_TX_REFUSED_STRESS_CLOCK:
        if (result->stress_step_us == 0)
            WARN("%s: --cpu needs a host clock that moves, and it"
                 " did not", role);
        else
            WARN("%s: --cpu wants a period of at least two steps"
                 " of the host clock, %" PRIu32 " us each", role,
                 result->stress_step_us);
        break;
    case DW1000_PROBE_TX_REFUSED_IO_START:
        WARN("%s: --io could not start the receiver", role);
        break;
    case DW1000_PROBE_TX_REFUSED_INTERVAL:
        WARN("%s: the sampling interval is out of range", role);
        break;
    case DW1000_PROBE_TX_REFUSED_STRESS_THREAD:
    default:
        WARN("%s: the --cpu stress could not be started: it wants"
             " root, and one level above this process it must stay"
             " below SCHED_FIFO 50, the kernel's interrupt threads", role);
        break;
    }
}

static int
run_tx(const struct dw1000_probe_params *p)
{
    struct dw1000_probe_tx_result result =
        dw1000_probe_tx_run(&dw0, p->count, p->gap_us, p->jitter_us,
                            p->len, p->interval_ms, p_node,
                            line_buf_append);
    line_buf_dump();
    if (result.failed) {
        tx_warn_refusal("tx", &result);
        return EXIT_ERROR;
    }
    return EXIT_OK;
}

/* The delayed sends' latency is on the role's END line, its last: the
 * driver's counters and histogram figures as keys. */
static int
run_dsend(const struct dw1000_probe_params *p)
{
#if DW1000_WITH_EXTENDED_SEND
    struct dw1000_probe_tx_result result =
        dw1000_probe_dsend_run(&dw0, p->count, p->gap_us, &p->dsend,
                               p->interval_ms, p_node, line_buf_append);
    line_buf_dump();
    if (result.failed) {
        tx_warn_refusal("dsend", &result);
        return EXIT_ERROR;
    }
    return EXIT_OK;
#else
    /* Refused at parsing without the extended send. */
    (void)p;
    return EXIT_ERROR;
#endif
}

static int
run_rx(const struct dw1000_probe_params *p)
{
    struct dw1000_probe_rx_result result = p->settle
        ? dw1000_probe_rx_settle_run(&dw0, &p->settle_params, p_node,
                                     line_buf_append)
        : dw1000_probe_rx_run(&dw0, p->seconds, p->interval_ms, p_node,
                              line_buf_append);
    line_buf_dump();
    if (result.failed) {
        WARN("rx: failed to start the receiver");
        return EXIT_ERROR;
    }
    return EXIT_OK;
}

static int
run_temperature(const struct dw1000_probe_params *p)
{
    if (p->rxoff != 0)
        (void)dw1000_probe_temperature_rxoff_run(&dw0, p->rxoff,
                                                 p_node, line_buf_append);
    else if (p->settle)
        (void)dw1000_probe_temperature_settle_run(&dw0, &p->settle_params,
                                                  p_node, line_buf_append);
    else
        (void)dw1000_probe_temperature_run(&dw0, p->seconds, p->interval_ms,
                                           p_node, line_buf_append);
    line_buf_dump();
    return EXIT_OK;
}

static int
run_seq_send(const struct dw1000_probe_params *p)
{
    struct dw1000_probe_seq_send_result result =
        dw1000_probe_seq_send_run(&dw0, &p->seq, p_node, line_buf_append);

    line_buf_dump();
    if (result.failed) {
        WARN("seq send: %s",
             result.refusal == DW1000_PROBE_SEQ_REFUSED_LEAD
             ? "a lead is not above the preamble airtime"
             : result.refusal == DW1000_PROBE_SEQ_REFUSED_FORCE
             ? "the driver refused the forced blocks"
             : "the cycle's values cannot run");
        return EXIT_ERROR;
    }
    return EXIT_OK;
}

static int
run_seq_receive(const struct dw1000_probe_params *p)
{
    struct dw1000_probe_seq_receive_result result =
        dw1000_probe_seq_receive_run(&dw0, p->seconds, &p->seq, p_node,
                                     line_buf_append);

    line_buf_dump();
    if (result.failed) {
        WARN("seq receive: failed to start the receiver");
        return EXIT_ERROR;
    }
    return EXIT_OK;
}

/* The CPU frequency governor of the CPU the probe runs on, its first
 * word, in @p buf; NULL when it cannot be read. */
static const char *
cpu_governor(char *buf, size_t len)
{
    char  path[96];
    int   cpu = sched_getcpu();
    FILE *f;

    snprintf(path, sizeof(path),
             "/sys/devices/system/cpu/cpu%d/cpufreq/scaling_governor",
             cpu < 0 ? 0 : cpu);
    if ((f = fopen(path, "r")) == NULL)
        return NULL;
    const bool ok = fscanf(f, "%31s", buf) == 1 && len > 31;
    fclose(f);
    return ok ? buf : NULL;
}

static int
run_spitime(const struct dw1000_probe_params *p,
            const struct dw1000_probe_identity *id, bool realtime)
{
    struct dw1000_probe_spitime_params sp = p->spitime;

    /* The banner's own identity keys, beside SETUP's. */
    sp.opt      = PROBE_BUILD_OPT;
    sp.sched    = realtime ? "rt" : "other";
    sp.governor = id->governor;
    sp.app      = id->app;

    struct dw1000_probe_spitime_result result =
        dw1000_probe_spitime_run(&dw0, &sp, p_node, line_buf_append);
    line_buf_dump();
    if (result.failed) {
        WARN("spitime: the count is not from 1 to %u",
             DW1000_PROBE_SPITIME_COUNT_MAX);
        return EXIT_ERROR;
    }
    /* No sender: the run still times what needs none, so it says so
     * rather than fail. */
    if (sp.frame_wait_us > 0 && !result.framed)
        WARN("spitime: no frame before the operations (frame=0): is a "
             "sender on the air?");
    if (result.gave_up > 0)
        WARN("spitime: %" PRIu32 " operation(s) given up with no event "
             "(gave_up=%" PRIu32 ")", result.gave_up, result.gave_up);
    return EXIT_OK;
}

/* The checks, and the verdict as the exit code: EXIT_ERROR when one
 * failed. */
static int
run_check(const struct dw1000_probe_params *p)
{
    const struct dw1000_probe_check_result result =
        dw1000_probe_check_run(&dw0, &p->check, p_node, line_buf_append);
    line_buf_dump();
    if (result.refused) {
        WARN("check: the reads are not from 1 to %u",
             (unsigned)DW1000_PROBE_CHECK_READS_MAX);
        return EXIT_ERROR;
    }
    return result.failed == 0 ? EXIT_OK : EXIT_ERROR;
}

/* The parts, and EXIT_ERROR when the run measured nothing: single
 * buffered, RXAUTR set, or no sender on the air. */
static int
run_rxclear(void)
{
    const struct dw1000_probe_rxclear_result result =
        dw1000_probe_rxclear_run(&dw0, p_node, line_buf_append);
    line_buf_dump();
    switch (result.skip) {
    case DW1000_PROBE_RXCLEAR_SKIP_NONE:
        return EXIT_OK;
    case DW1000_PROBE_RXCLEAR_SKIP_SINGLE:
        WARN("rxclear: double buffered only, not with --no-dblbuff");
        break;
    case DW1000_PROBE_RXCLEAR_SKIP_RXAUTO:
        WARN("rxclear: not with RXAUTR set");
        break;
    case DW1000_PROBE_RXCLEAR_SKIP_NO_FRAMES:
        WARN("rxclear: no frame in %u ms: it wants a sender on the air",
             (unsigned)(DW1000_PROBE_RXCLEAR_WAIT_US / 1000u));
        break;
    }
    return EXIT_ERROR;
}

/* The role the params name, on the interrupt line, then the radio shut
 * down: the exit code. */
static int
run_role(const struct dw1000_probe_params *p,
         const struct dw1000_probe_identity *id, bool realtime)
{
    int rc = EXIT_OK;

    if (bitters_gpio_irq_callback(&dw1000_irq, dw1000_irq_cb, NULL) < 0)
        DIE_ERRNO("failed to attach DW1000 IRQ callback");

    if (getenv("PROBE_TXTEST") != NULL) {
        txtest();
        return rc;
    }

    switch (p->role) {
    case DW1000_PROBE_ROLE_TWR_RESP:
    case DW1000_PROBE_ROLE_TWR_INIT:
        rc = run_twr(p);
        break;
    case DW1000_PROBE_ROLE_TX:
        rc = run_tx(p);
        break;
    case DW1000_PROBE_ROLE_DSEND:
        rc = run_dsend(p);
        break;
    case DW1000_PROBE_ROLE_RX:
        rc = run_rx(p);
        break;
    case DW1000_PROBE_ROLE_TEMPERATURE:
        rc = run_temperature(p);
        break;
    case DW1000_PROBE_ROLE_SEQ_SEND:
        rc = run_seq_send(p);
        break;
    case DW1000_PROBE_ROLE_SEQ_RECEIVE:
        rc = run_seq_receive(p);
        break;
    case DW1000_PROBE_ROLE_SPITIME:
        rc = run_spitime(p, id, realtime);
        break;
    case DW1000_PROBE_ROLE_CHECK:
        rc = run_check(p);
        break;
    case DW1000_PROBE_ROLE_RXCLEAR:
        rc = run_rxclear();
        break;
    default:
        break;
    }

    /* Shut the radio down before tearing down the pins and the bus. No
     * event pass follows: the role that ran them has returned, and
     * nothing else runs one, so no callback can re-arm the receiver
     * after this. */
    dw1000_txrx_off(&dw0);
    return rc;
}


/*======================================================================*/
/* main                                                                  */
/*======================================================================*/

int
main(int argc, char *argv[])
{
    /* The command as typed, for the PARAMS lines. */
    static char          cmd[DW1000_PROBE_CMD_MAX];
    static struct dw1000_probe_run    run;
    static char          sched[16], governor[32], host[96];
    static struct probe_options o;
    struct utsname       uts;
    bool                 realtime;
    int                  rc;

    if (!probe_cmd_join(cmd, sizeof(cmd), argc, argv)) {
        fprintf(stderr, "%s: the command is longer than the %d octets"
                " a PARAMS line records\n", argv[0], DW1000_PROBE_CMD_MAX);
        return EXIT_USAGE;
    }
    rc = parse_args(argc, argv, &o);
    if (rc == PROBE_PARSE_VERSION) {
        printf("probe (unix): dw1000 %s / bitters %s\n",
               DW1000_VERSION_FULL, bitters_version());
        return EXIT_OK;
    }
    if (rc != PROBE_PARSE_GO_ON)
        return rc;

    realtime = bring_up(&o, sched, sizeof(sched));
    report_radio(o.action);

    /* The run as every line of it says: its id, the command, which
     * build on which host, and every value the role is given. */
    if (uname(&uts) == 0)
        snprintf(host, sizeof(host), "%s-%s", uts.sysname, uts.release);
    p_node       = o.node_name;
    run.run      = o.run_name;
    run.cmd      = cmd;
    run.id.app   = "probe-unix";
    run.id.bitters = bitters_version();
    run.id.host  = host;
    run.id.sched = sched;
    run.id.governor = cpu_governor(governor, sizeof(governor));
    run.params   = &o.params;
    dw1000_probe_run_set(&run);

    rc = o.action == ACTION_ROLE ? run_role(&o.params, &run.id, realtime)
                                 : EXIT_OK;

    tear_down();
    free(line_buf);

    return rc;
}
