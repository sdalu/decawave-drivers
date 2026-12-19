/*
 * Copyright (c) 2018-2024,2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_H
#define DW1000_H

/**
 * @file    dw1000.h
 * @brief   DW1000 low level driver header.
 *
 * @details Calling context and threading.
 *
 *          Every entry point that reads or writes the chip does SPI
 *          transfers through the port's SPI driver, so none is for an
 *          interrupt handler: dw1000_process_events() says so, and the
 *          same holds for dw1000_pending_interrupt(),
 *          dw1000_interrupt(), the register accessors and the send and
 *          receive starts. The one exception is dw1000_now(), which
 *          reads the host clock only (dw1000_time.h). The interrupt
 *          line is serviced by dw1000_process_events(), called from the
 *          host's own thread or loop.
 *
 *          The callbacks of dw1000_config_t run inside the call that
 *          found their event: rx_ok, tx_done, rx_timeout and rx_error
 *          inside dw1000_process_events(); tx_dropped inside whichever
 *          of dw1000_tx_send(), dw1000_tx_start(), dw1000_rx_start()
 *          or dw1000_process_events() found the lost send. They run
 *          in the context of that caller, never in an interrupt of
 *          their own. A callback may call the driver (the transmit
 *          completion is booked and its clock and mask released before
 *          tx_done runs, so tx_done may start the next send), with the
 *          limits each callback documents: tx_dropped does not send,
 *          and a double buffered rx_ok does not re-enable the receiver.
 *
 *          The driver takes no lock and keeps no state in atomics or
 *          volatile objects: dw1000_t is plain memory, and a chip
 *          operation is a sequence of SPI transfers that must not
 *          interleave with another. The host serialises every call on
 *          one dw1000_t, the event pass, the sends, the receiver
 *          starts, the configuration and the readers of its counters
 *          alike: one thread at a time, or its own lock around them
 *          all. A call from a second thread while another is inside
 *          the driver races on dw1000_t and on the bus.
 *
 * @addtogroup DW1000
 * @{
 */


#include "dw1000/osal.h"
#include "dw1000/dw1000_bswap.h"
#include "dw1000/dw1000_otp.h"
#include "dw1000/dw1000_reg.h"
#include "dw1000/dw1000_time.h"
#include "dw1000/dw1000_version.h"


/**
 * @name SPI error hook
 *
 * Optional, defined by the port's <dw1000/osal.h> beside its transfers,
 * which return nothing: DW1000_SPI_ERROR(spi) true when a transfer
 * failed since the last DW1000_SPI_ERROR_CLEAR(spi). A port without
 * them reports no error, as before. The driver clears it at the start
 * of dw1000_read_temp_vbat() and dw1000_tx_measure_lead(), and refuses
 * the reading when it is set at their end.
 * @{
 */
#ifndef DW1000_SPI_ERROR
#define DW1000_SPI_ERROR(spi)        ((void)(spi), false)
#define DW1000_SPI_ERROR_CLEAR(spi)  ((void)(spi))
#endif
/** @} */



/*===========================================================================*/
/* Compile time options                                                      */
/*===========================================================================*/

/**
 * \defgroup Config Compile time configuration
 */
/** @{ */

/**
 * @brief Add support for proprieray preamble length
 */
#if !defined(DW1000_WITH_PROPRIETARY_PREAMBLE_LENGTH) || defined(__DOXYGEN__)
#define DW1000_WITH_PROPRIETARY_PREAMBLE_LENGTH 1
#endif

/**
 * @brief Add support for proprietary SFD
 */
#if !defined(DW1000_WITH_PROPRIETARY_SFD) || defined(__DOXYGEN__)
#define DW1000_WITH_PROPRIETARY_SFD 0
#endif

/**
 * @brief Add support for proprietary long frame
 */
#if !defined(DW1000_WITH_PROPRIETARY_LONG_FRAME) || defined(__DOXYGEN__)
#define DW1000_WITH_PROPRIETARY_LONG_FRAME 0
#endif

/**
 * @brief Add support for user defined SFD timeout
 */
#if !defined(DW1000_WITH_SFD_TIMEOUT) || defined(__DOXYGEN__)
#define DW1000_WITH_SFD_TIMEOUT 0
#endif

/**
 * @brief Use default SFD timeout value instead of computed one
 */
#if !defined(DW1000_WITH_SFD_TIMEOUT_DEFAULT) || defined(__DOXYGEN__)
#define DW1000_WITH_SFD_TIMEOUT_DEFAULT 0
#endif

/**
 * @brief Keep the bench diagnostics
 *
 * @details Three things a measurement wants and a radio does not:
 *          the receiver enable placed inside the event pass
 *          (dw1000_config_t::rx_enable_early), the flags of a refused
 *          delayed send (dw1000_t::tx_late_flags) and the status word
 *          at three points of a pass (dw1000_t::dbg_pass). The last
 *          costs two SYS_STATUS reads per double buffered good frame.
 *          Off unless something is being measured; INVESTIGATE.md
 *          says what each is for.
 */
#if !defined(DW1000_WITH_DEBUG) || defined(__DOXYGEN__)
#define DW1000_WITH_DEBUG 0
#endif

/**
 * @brief Keep the host latency of delayed sends
 *
 * @details A histogram of the time each first attempt of
 *          @p dw1000_tx_extended_sendv() took from the read that dated
 *          it to the end of its TXSTRT, accepted or refused as too
 *          late (dw1000_tx_latency_t). It costs one system time read
 *          per first attempt, made once the transmit is started, and
 *          a 1 KiB table in @p dw1000_t. Separate from
 *          @p DW1000_WITH_DEBUG, whose status reads would weigh on the
 *          very latency measured.
 *
 * @note  Only @p DW1000_WITH_EXTENDED_SEND fills it. Without that
 *        option the table stays in @p dw1000_t, unfilled: the layout of
 *        @p dw1000_t cannot depend on an option only
 *        <dw1000/dw1000_send.h> knows.
 */
#if !defined(DW1000_WITH_PROFILING) || defined(__DOXYGEN__)
#define DW1000_WITH_PROFILING 0
#endif

/**
 * @brief Keep a second latency histogram, to the TXSTRT write
 *
 * @details With @p DW1000_WITH_PROFILING, a second histogram of the
 *          same samples (dw1000_tx_latency_t), each ended at a system
 *          time read taken right after the SYS_CTRL write that starts
 *          the transmit instead of at the closing read, to tell what
 *          part of the host latency comes before TXSTRT
 *          (@p dw1000_tx_get_latency_to_txstrt()). It costs one more
 *          system time read per delayed send, and 1048 bytes in
 *          @p dw1000_t (a 1040 byte table and the 8 byte read). That
 *          read lengthens every sample of the first histogram by one
 *          SPI access, and delays the cancel of a send the chip found
 *          too late by one read. Needs @p DW1000_WITH_PROFILING: set
 *          without it, the build stops.
 */
#if !defined(DW1000_WITH_PROFILING_TXSTRT) || defined(__DOXYGEN__)
#define DW1000_WITH_PROFILING_TXSTRT 0
#endif
#if DW1000_WITH_PROFILING_TXSTRT && !DW1000_WITH_PROFILING
#error "DW1000_WITH_PROFILING_TXSTRT needs DW1000_WITH_PROFILING"
#endif

/**
 * @brief Keep the SPI cost of a received frame, a sent one and a
 *        completion
 *
 * @details Times every SPI transfer on the host, counts it and its
 *          octets (SPI header and data), and adds all three to the path
 *          the transfer serves (dw1000_spi_profile_t). A transfer is
 *          one @p _dw1000_reg_read() or @p _dw1000_reg_write(), the one
 *          place the driver reaches the port's SPI. Time and count are
 *          kept apart: each access has a fixed host cost that the bus
 *          clock does not show.
 *
 *          | Path | Opens | Closes | Counts |
 *          |------|-------|--------|--------|
 *          | rx | @p dw1000_process_events() | its return | an event pass that reports a good frame (rx_ok): its SYS_STATUS read, the read-out, the status clear, the receiver re-arm (rx_keep_on, double buffered enable), and, as "callback", what rx_ok does |
 *          | tx | @p dw1000_tx_send(), @p dw1000_tx_sendv(), @p dw1000_tx_extended_vsendv() | its return | the whole call, from the idle check and the frame write to the SYS_CTRL that starts the send, retry included, when it returns 0 |
 *          | done | @p dw1000_process_events() | its return | an event pass that reports a send's completion (tx_done) and no good frame: every transfer of the pass, its SYS_STATUS read, the TX status clear and what tx_done does included |
 *
 *          A pass's transfers are held until the pass ends, its kind
 *          unknown before. One that reported both a good frame and a
 *          completion is an rx sample. One that reported neither (a
 *          timeout, an error) is dropped and counted in
 *          dw1000_spi_profile_t::other_passes. A send made inside a
 *          pass (rx_ok, tx_done) counts in the tx path only; the pass
 *          resumes when it returns. A send that fails is dropped and
 *          counted in dw1000_spi_profile_t::refused_sends. A transfer
 *          outside every path is not counted. Every transfer counts
 *          once. Passes do not nest, nor do sends.
 *
 *          The clock is the port's cycle clock (DW1000_CYCLE_CLOCK,
 *          @p _dw1000_cycles_get(), @p _dw1000_cycles_hz()); a port
 *          without one stops the build. Its resolution is the port's:
 *          Zephyr's timing API, on a Cortex-M the DWT cycle counter at
 *          the CPU clock (64 MHz on an nRF52840, 15.6 ns a step).
 *
 *          Cost: inside a path, two cycle clock reads and
 *          an add per transfer, about one read of which falls inside
 *          the time measured; outside them, a load and a branch. On the
 *          Unix and emulation ports' clock (clock_gettime() of
 *          CLOCK_MONOTONIC, FreeBSD 15.1, amd64, TSC), measured on the
 *          host: 130 ns per pair of reads, 60 ns of it inside the
 *          time. On an nRF52840: to be measured on the board. Also
 *          3408 bytes in @p dw1000_t on amd64: three 1112 byte paths
 *          and the frame in hand.
 */
#if !defined(DW1000_WITH_PROFILING_SPI) || defined(__DOXYGEN__)
#define DW1000_WITH_PROFILING_SPI 0
#endif

/**
 * @brief Build with the SPI octet count
 *
 * @details Every register access adds its octets, SPI header included,
 *          and one access to two counters in @p dw1000_t, read with
 *          @p dw1000_spi_count_get(): the octets a call puts on the bus,
 *          as the difference of two readings around it. Both wrap
 *          modulo 2^32.
 *
 *          Cost: two adds per access, and 8 bytes in @p dw1000_t. No
 *          clock is read.
 */
#if !defined(DW1000_WITH_SPI_COUNT) || defined(__DOXYGEN__)
#define DW1000_WITH_SPI_COUNT 0
#endif

/**
 * @brief Build with the event counters
 *
 * @details The diagnostic bank at register 0x2F (UM §7.2.48): PHY
 *          header errors, Reed-Solomon errors, good and bad CRCs,
 *          frames the filter rejected, overruns, the three timeouts,
 *          frames sent, and the two warnings. The chip counts them
 *          whether or not they are read, so the cost of building this
 *          in is the code alone, and the cost of enabling them at run
 *          time is a small amount of power (§7.2.48.1 says so).
 *          Counting cannot be turned back off once started, only
 *          cleared.
 */
#if !defined(DW1000_WITH_EVENT_COUNTERS) || defined(__DOXYGEN__)
#define DW1000_WITH_EVENT_COUNTERS 0
#endif

/**
 * @brief Build with the die temperature corrections
 *
 * @details Transmit power and channel bandwidth both drift with die
 *          temperature, and the driver otherwise reads the temperature
 *          without ever acting on it. Two independent halves, both
 *          needing a reference captured when the board was calibrated:
 *          @p dw1000_tx_power_temp_correction() is arithmetic on a
 *          power register, cheap and safe at any time, while
 *          @p dw1000_tx_calibrate_pg_delay() and
 *          @p dw1000_tx_get_pg_count() drive a calibration on the chip
 *          and demand an idle transceiver.
 */
#if !defined(DW1000_WITH_TEMP_COMPENSATION) || defined(__DOXYGEN__)
#define DW1000_WITH_TEMP_COMPENSATION 0
#endif

/**
 * @brief Build with the accumulator (CIR) read
 *
 * @details The channel impulse response the leading edge estimate was
 *          made from, at register 0x25 (UM §7.2.38). What separates a
 *          first path from a reflection, and so the one diagnostic that
 *          speaks to ranging accuracy rather than to link health. The
 *          whole accumulator is @p DW1000_LEN_ACC_MEM bytes, which is
 *          larger than most of the hosts this driver runs on care to
 *          spare, so the read is partial by design and the buffer is
 *          the caller's.
 */
#if !defined(DW1000_WITH_ACCUMULATOR) || defined(__DOXYGEN__)
#define DW1000_WITH_ACCUMULATOR 0
#endif

/**
 * @brief Build with the forced blocks, a test of the chip
 *
 * @details @p dw1000_test_force() holds the system clock, the receive
 *          clock, the PLLs or the regulators on until it is called
 *          again, the idle included: an experiment on what the chip's
 *          clock depends on, not a mode to run a node in. The
 *          transmitter's own enable is not offered: forced on outside
 *          a frame it could radiate.
 *
 *          Cost: the code, and one byte in @p dw1000_t.
 */
#if !defined(DW1000_WITH_TEST_FORCE) || defined(__DOXYGEN__)
#define DW1000_WITH_TEST_FORCE 0
#endif

/**
 * @brief Value for default SFD timeout
 *
 * @details Value can be between 1 and 65535, but useful values
 *          are usually between 120 and 4161.
 */
#if !defined(DW1000_SFD_TIMEOUT_DEFAULT) || defined(__DOXYGEN__)
#define DW1000_SFD_TIMEOUT_DEFAULT DW1000_SFD_TIMEOUT_MAX
#endif

/** @} */



/*===========================================================================*/
/* Host time                                                                 */
/*===========================================================================*/

/* The default of DW1000_HOST_CLOCK, documented with the contract in
 * <dw1000/dw1000_time.h>: applied here, once the port's header is read. */
#if !defined(DW1000_HOST_CLOCK)
#define DW1000_HOST_CLOCK 0
#endif

/* The cycle clock DW1000_WITH_PROFILING_SPI times transfers with: a port
 * that has one defines DW1000_CYCLE_CLOCK to 1 in its <dw1000/osal.h>,
 * with
 *
 *   uint32_t _dw1000_cycles_get(void)  a free-running count, wrapping
 *   uint32_t _dw1000_cycles_hz(void)   its rate, in Hz
 *
 * both callable from wherever the driver runs, the chip's interrupt
 * handler included; and DW1000_CYCLE_CLOCK_ELAPSED, 1 when the clock
 * counts elapsed time (it runs while the core sleeps), 0 when it counts
 * the CPU's own time only (a Cortex-M DWT, stopped in WFI). */
#if !defined(DW1000_CYCLE_CLOCK)
#define DW1000_CYCLE_CLOCK 0
#endif
#if DW1000_WITH_PROFILING_SPI && !DW1000_CYCLE_CLOCK
#error "DW1000_WITH_PROFILING_SPI needs the port's cycle clock: DW1000_CYCLE_CLOCK, _dw1000_cycles_get() and _dw1000_cycles_hz() in <dw1000/osal.h>"
#endif



/*===========================================================================*/
/* Constants                                                                 */
/*===========================================================================*/

/**
 * @brief Frequency of the clock used for timestamping (Hz)
 */
#define DW1000_TIME_CLOCK_HZ (499200000ull * 128)

/**
 * @brief Number of bits for the clock used for timestamping
 */
#define DW1000_TIME_CLOCK_BITS 40

/**
 * @brief Frequency of the clock used for timestamping (MHz)
 */
#define DW1000_TIME_CLOCK_MHZ 63897.6

/**
 * @brief Minimum clock time to be used in delayed transmit/receive
 * @see DW1000_CLOCK_ROUNDUP
 */
#define DW1000_CLOCK_MIN 512

/**
 * @brief Round up the clock value to be used in delayed transmit/receive
 * @details Computed on 64 bits whatever the argument's type, so that a
 *          32-bit one near its maximum does not wrap to 0.
 * @see DW1000_CLOCK_MIN
 */
#define DW1000_CLOCK_ROUNDUP(x)					\
    (((uint64_t)(x) + 511) & ~(uint64_t)0x1FF)

/**
 * @brief Convert µsec to DW1000 clock unit (rounded up)
 * @details By whole seconds and the microseconds left, so that the
 *          product with the clock stays inside 64 bits for any span
 *          whose ticks do: a single product passes 2^64 above 288 s.
 *          Evaluates @p x twice.
 */
#define DW1000_USEC_TO_CLOCK(x)					\
    ((((uint64_t)(x) / 1000000) * DW1000_TIME_CLOCK_HZ) +		\
     ((((uint64_t)(x) % 1000000) * DW1000_TIME_CLOCK_HZ) +		\
      (1000000-1)) / 1000000)

/**
 * @brief Convert DW1000 clock unit to µsec
 */
#define DW1000_CLOCK_TO_USEC(x)					\
    ((x) / DW1000_TIME_CLOCK_MHZ)

/**
 * @brief Convert msec to DW1000 clock unit (rounded up)
 * @details By whole seconds and the milliseconds left, as
 *          @p DW1000_USEC_TO_CLOCK(), so that the product with the
 *          clock stays inside 64 bits for any span whose ticks do: a
 *          single product passes 2^64 above about 2.9e8 ms.
 *          @p x is an integer count of milliseconds, converted to
 *          uint64_t: a fraction is dropped. Evaluates @p x twice.
 */
#define DW1000_MSEC_TO_CLOCK(x)					\
    ((((uint64_t)(x) / 1000) * DW1000_TIME_CLOCK_HZ) +		\
     ((((uint64_t)(x) % 1000) * DW1000_TIME_CLOCK_HZ) +		\
      (1000-1)) / 1000)

/**
 * @brief Convert DW1000 clock unit to msec
 */
#define DW1000_CLOCK_TO_MSEC(x)					\
    (DW1000_CLOCK_TO_USEC(x)/1000)

/**
 * @brief Speed of light, in metres per second
 *
 * As a double, because the two conversions below need it to be: see
 * @p DW1000_METER_TO_CLOCK().
 *
 * Definable from outside, and left alone if it already is, so that a
 * caller working to a propagation velocity other than this one (a
 * calibrated figure, or a medium that is not air) can set it once for
 * the whole build rather than avoid the conversions. Define it before
 * this header is reached, on the command line or in a configuration
 * header, and every use here follows.
 */
#if !defined(DW1000_SPEED_OF_LIGHT_MPS)
#define DW1000_SPEED_OF_LIGHT_MPS 299792458.0
#endif

/**
 * @brief Convert metres of flight to DW1000 clock unit
 *
 * One metre is about 213.1 ticks and one tick about 4.7 mm, which is why
 * this is floating point where @p DW1000_USEC_TO_CLOCK() is not: metres
 * as an integer would quantise to the nearest 213 ticks, and for the
 * antenna delays in use around here (154.2 m, 154.6 m of round trip)
 * writing 154 instead of 154.6 is 128 ticks out: 0.6 m of range.
 *
 * Meant for a compile-time constant, where it folds and no floating
 * point reaches the image:
 *
 * @code
 *     .tx_antenna_delay = DW1000_METER_TO_CLOCK(154.6) / 2,
 *     .rx_antenna_delay = DW1000_METER_TO_CLOCK(154.6) / 2,
 * @endcode
 *
 * Deliberately not rounded, unlike the µsec and msec conversions: every
 * caller so far halves the result, which would undo it.
 *
 * @note An antenna delay is a register field of 16 bits. Use
 *       @p dw1000_validate_antenna_delay() to convert one that came from
 *       a user, which range-checks it and says what is wrong.
 */
#define DW1000_METER_TO_CLOCK(x)				\
    (((x) * (double)DW1000_TIME_CLOCK_HZ) / DW1000_SPEED_OF_LIGHT_MPS)

/**
 * @brief Convert DW1000 clock unit to metres of flight
 *
 * The other direction, for turning a measured interval into a distance.
 */
#define DW1000_CLOCK_TO_METER(x)				\
    (((x) * DW1000_SPEED_OF_LIGHT_MPS) / (double)DW1000_TIME_CLOCK_HZ)

/**
 * @brief Length of CRC field
 */
#define DW1000_CRC_LENGTH 2

/**
 * @brief Frame maximum size
 */
#if DW1000_WITH_PROPRIETARY_LONG_FRAME
#define DW1000_FRAME_MAXSIZE 1023
#else
#define DW1000_FRAME_MAXSIZE 127
#endif

/**
 * @defgroup TxError Why a transmission was refused
 *
 * Every one is negative, so a caller testing the sign or comparing
 * against 0 is unaffected; only a caller that needs to tell the causes
 * apart has to look. @p DW1000_TX_ERR_TOO_LATE is -1, the value a
 * caller that names no cause tests for.
 *
 * The distinction worth making is what the caller should do next.
 * @p DW1000_TX_ERR_TOO_LATE and @p DW1000_TX_ERR_BUSY are transient: the
 * same call may succeed later, with more lead or once the transmitter is
 * free. @p DW1000_TX_ERR_LEAD is a configuration the host has to fix
 * (see @p dw1000_tx_set_default_delay()). @p DW1000_TX_ERR_SPI is
 * transient too: retry, and suspect the bus if it repeats. The rest
 * will fail identically however often they are retried.
 * @{
 */
/** The chip refused the programmed transmission time */
#define DW1000_TX_ERR_TOO_LATE      (-1)
/** A transmission is still in flight; its completion is not consumed */
#define DW1000_TX_ERR_BUSY          (-2)
/** The frame is longer than @p dw1000_tx_get_frame_maxsize() allows, or
 *  (@p dw1000_tx_fctrl()) its buffer offset is past what TXBOFFS holds */
#define DW1000_TX_ERR_FRAME_SIZE    (-3)
/** No lead is configured, or the one given is at or below the airtime */
#define DW1000_TX_ERR_LEAD          (-4)
/** @p tx_mode names no usable timestamp encoding, or asks to embed one
 *  in a frame whose FCS the caller computed (NO_AUTO_CRC) */
#define DW1000_TX_ERR_MODE          (-5)
/** The embedded timestamp does not fit inside the frame */
#define DW1000_TX_ERR_TIMESTAMP     (-6)
/** Errata 1.4 §3.2 (RX-1): too long while a received frame is held or
 *  stands unread in the other buffer */
#define DW1000_TX_ERR_BUFFER_HELD   (-7)
/** A register read returned a value the register cannot hold: an SPI fault */
#define DW1000_TX_ERR_SPI           (-8)
/** @} */

/**
 * @brief How delayed embedded-timestamp sends have fared
 *
 * @details Counted by @p dw1000_tx_extended_sendv(), read and zeroed
 *          through @p dw1000_tx_get_late_counters() and
 *          @p dw1000_tx_reset_late_counters(). Declared here, whatever
 *          @p DW1000_WITH_EXTENDED_SEND says, because @p dw1000_t holds
 *          one and that option is only known once
 *          <dw1000/dw1000_send.h> is included: a struct whose layout
 *          depended on it would differ between the files that include
 *          that header and those that do not.
 */
typedef struct {
    uint32_t sends;       /**< first attempts handed to the chip        */
    uint32_t late_first;  /**< of those, refused as too late            */
    uint32_t late_retry;  /**< retries refused as too late in their turn */
} dw1000_tx_late_counters_t;

#if DW1000_WITH_PROFILING || defined(__DOXYGEN__)
/** Buckets of the delayed-send latency histogram */
#define DW1000_TX_LATENCY_BUCKETS 256

/**
 * @brief Width of a latency bucket, as a shift of the system time
 *
 * @details 2^18 ticks of 15.65 ps is 4.103 us, so the 256 buckets
 *          cover 2^26 ticks, 1.050 ms.
 */
#define DW1000_TX_LATENCY_SHIFT   18

/**
 * @brief Host latency of delayed embedded-timestamp sends
 *
 * @details One sample per first attempt @p dw1000_tx_extended_sendv()
 *          handed to the chip, accepted or refused as too late, so
 *          @p samples follows dw1000_tx_late_counters_t::sends; the
 *          retries are not sampled. A sample is the system time read
 *          once @p dw1000_tx_start() has returned, less the read that
 *          dated the send (before DX_TIME's rounding), modulo the
 *          40-bit clock, in ticks of 15.65 ps. It falls into
 *          @p bucket[sample >> DW1000_TX_LATENCY_SHIFT], or into
 *          @p overflow past the last bucket. Read and zeroed with the
 *          late counters (@p dw1000_tx_get_latency(),
 *          @p dw1000_tx_reset_late_counters()).
 *          A second histogram of the same type, read by
 *          @p dw1000_tx_get_latency_to_txstrt(), takes the same
 *          samples (same buckets, same saturation, same attempts) but
 *          ends each at the system time read taken right after the
 *          SYS_CTRL write that starts the transmit. The first runs to
 *          the closing read, the second to that one, so their
 *          difference is the part after TXSTRT plus that read itself.
 *          Once @p samples reaches UINT32_MAX the histogram stops as a
 *          unit until the reset: a further sample is dropped and no
 *          field is updated, so the ranks stay those of the buckets,
 *          and @p samples no longer follows the sends.
 */
typedef struct {
    uint32_t samples;     /**< first attempts sampled                     */
    uint32_t min;         /**< smallest sample, ticks; UINT32_MAX if none  */
    uint32_t max;         /**< largest sample, ticks, saturating           */
    uint32_t overflow;    /**< samples past the last bucket                */
    uint32_t bucket[DW1000_TX_LATENCY_BUCKETS]; /**< samples per bucket   */
} dw1000_tx_latency_t;
#endif

#if DW1000_WITH_PROFILING_SPI || defined(__DOXYGEN__)
/** Buckets of a path's SPI time histogram */
#define DW1000_SPI_PROFILE_BUCKETS 256

/**
 * @brief Width of an SPI time bucket, as a shift of nanoseconds
 *
 * @details 2^13 ns is 8.192 us, so the 256 buckets cover 2^21 ns,
 *          2.097 ms: some 70 accesses at 30 us each.
 */
#define DW1000_SPI_PROFILE_SHIFT   13

/**
 * @brief The SPI cost of the frames of one path
 *
 * @details One sample per frame (DW1000_WITH_PROFILING_SPI says which
 *          transfers a frame takes): its transfers and their octets
 *          counted, and their time on the port's cycle clock, converted
 *          to nanoseconds once the frame is closed. A transfer's octets
 *          are its SPI header and its data. The time falls into
 *          @p bucket[ns >> DW1000_SPI_PROFILE_SHIFT], or into
 *          @p overflow past the last bucket. Once @p frames reaches
 *          UINT32_MAX the path stops as a unit until the reset.
 *          @p cb_count, @p cb_octets and @p cb_time are the part of the
 *          sums made inside rx_ok, the rest being the driver's; 0 for
 *          tx and done.
 */
typedef struct {
    uint32_t frames;      /**< frames sampled                             */
    uint32_t count_min;   /**< fewest transfers a frame took; UINT32_MAX if none */
    uint32_t count_max;   /**< most transfers a frame took                */
    uint32_t octets_min;  /**< fewest octets a frame took; UINT32_MAX if none */
    uint32_t octets_max;  /**< most octets a frame took                   */
    uint32_t psdu_min;    /**< shortest PSDU, octets, FCS included; UINT32_MAX if none */
    uint32_t psdu_max;    /**< longest PSDU                               */
    uint32_t time_max;    /**< longest frame, ns, saturating              */
    uint32_t overflow;    /**< frames past the last bucket                */
    uint64_t count;       /**< transfers, all frames                      */
    uint64_t octets;      /**< their octets                               */
    uint64_t time;        /**< their time, ns                             */
    uint64_t cb_count;    /**< of those transfers, made inside rx_ok      */
    uint64_t cb_octets;   /**< their octets                               */
    uint64_t cb_time;     /**< their time, ns                             */
    uint32_t bucket[DW1000_SPI_PROFILE_BUCKETS]; /**< frames per bucket   */
} dw1000_spi_path_t;

/**
 * @brief The SPI cost of a received frame, a sent one and a completion
 *
 * @details Read by @p dw1000_spi_profile_get(), zeroed by
 *          @p dw1000_spi_profile_reset() and by @p dw1000_init().
 */
typedef struct {
    dw1000_spi_path_t rx;   /**< event passes that reported a good frame */
    dw1000_spi_path_t tx;   /**< sends that returned 0: dw1000_tx_send(),
                                 dw1000_tx_sendv(),
                                 dw1000_tx_extended_vsendv()             */
    dw1000_spi_path_t done; /**< event passes that reported a send's
                                 completion and no good frame; the PSDU
                                 is the driver's last send's             */
    uint32_t other_passes;  /**< event passes that reported neither       */
    uint32_t refused_sends; /**< sends that returned an error             */
} dw1000_spi_profile_t;

/**
 * @internal
 * @brief The transfers of the frame in hand, on one part of a path
 */
typedef struct {
    uint64_t cycles;      /**< their time, on the port's cycle clock      */
    uint32_t count;       /**< transfers                                  */
    uint32_t octets;      /**< their octets, SPI headers included         */
} dw1000_spi_tally_t;

/**
 * @internal
 * @brief Where a transfer counts: the tally it is added to, plus one
 */
enum {
    DW1000_SPI_AT_NONE  = 0,  /**< outside every path: not counted       */
    DW1000_SPI_AT_PASS  = 1,  /**< an event pass, outside rx_ok          */
    DW1000_SPI_AT_RX_OK = 2,  /**< an event pass, inside rx_ok           */
    DW1000_SPI_AT_SEND  = 3,  /**< a send                                */
};
#endif

/**
 * @defgroup RxError Why a reception was refused
 * @{
 */
/** The programmed receive time had already passed, and
 *  @p DW1000_RX_IDLE_ON_DELAY_ERROR asked to stay idle rather than
 *  fall back to an immediate start */
#define DW1000_RX_ERR_TOO_LATE      (-1)
/** Never returned: a start over a transmission on the air is
 *  recorded and honoured at the completion (dw1000_rx_start()).
 *  Defined for a host that tests for it. */
#define DW1000_RX_ERR_BUSY          (-2)
/** @} */



#define DW1000_TX_POWER_FLG_MANUAL  0x80 /**< @internal */
/* 7 bits, so that a request above the 30.5dB ceiling lands outside the
 * usable range and is clamped by _dw1000_radio_tuning(), instead of
 * losing bit 6 to the gap between mask and flag and silently asking for
 * the *minimum* output power. */
#define DW1000_TX_POWER_MSK_MANUAL  0x7f /**< @internal */

/**
 * @brief Transmit power
 */
#define DW1000_TX_POWER_AUTO	0

/**
 * @brief Define the transmit power up to 30.5dB in 0.5db unit.
 * @note  UM 2.18 §7.2.31.1: the gain control range is 30.5dB (7 coarse
 *        steps of 2.5dB plus 32 fine steps of 0.5dB), ie 61 half-dB
 *        steps. Values above 61 are clamped to 61 (30.5dB); the argument
 *        must stay below 128 or the uint8_t encoding wraps.
 */
#define DW1000_TX_POWER_05DB(v)					\
    ((v) | DW1000_TX_POWER_FLG_MANUAL)
/**
 * @brief Define the transmit power up to 30.5dB in 0.5db step.
 * @note  Values above 30.5 are clamped to 30.5dB; the argument must stay
 *        below 64 or the uint8_t encoding wraps.
 */
#define DW1000_TX_POWER(v)					\
    DW1000_TX_POWER_05DB((uint8_t)(2 * (v)))



/*===========================================================================*/
/* Driver variables and types                                                */
/*===========================================================================*/

/**
 * @brief DW1000 RX info
 */
typedef struct dw1000_rxinfo {
    /**
     * @brief First path index
     */
    uint16_t first_path;
    /**
     * @brief Standard deviation of noise
     */
    uint16_t std_noise;
    /**
     * @brief LDE threshold
     */
    uint16_t max_noise;
} dw1000_rxinfo_t;


/**
 * @brief DW1000 receive diagnostics: the raw register values of a frame
 *
 * Each field is the register as the chip reports it, with no scaling, no
 * adjustment and no conversion; the units are the User Manual's, in the
 * section named beside each field. @p dw1000_rx_get_power_estimate()
 * computes its two estimates from six of them.
 */
typedef struct dw1000_rxdiag {
    /**
     * @brief RX_FINFO.RXPACC (UM §7.2.18), 12 bits, without the SFD
     *        adjustment @p dw1000_rx_get_power_estimate() applies
     */
    uint16_t rxpacc;
    /**
     * @brief DRX_RXPACC_NOSAT (DRX_CONF 0x27:2C)
     */
    uint16_t rxpacc_nosat;
    /**
     * @brief RX_TIME.FP_INDEX (UM §7.2.23)
     */
    uint16_t fp_index;
    /**
     * @brief RX_TIME.FP_AMPL1 (UM §7.2.23)
     */
    uint16_t fp_ampl1;
    /**
     * @brief RX_FQUAL.FP_AMPL2 (UM §7.2.20)
     */
    uint16_t fp_ampl2;
    /**
     * @brief RX_FQUAL.FP_AMPL3 (UM §7.2.20)
     */
    uint16_t fp_ampl3;
    /**
     * @brief RX_FQUAL.STD_NOISE (UM §7.2.20)
     */
    uint16_t std_noise;
    /**
     * @brief RX_FQUAL.CIR_PWR (UM §7.2.20)
     */
    uint16_t cir_pwr;
} dw1000_rxdiag_t;


/**
 * @brief DW1000 Radio Configuration
 */
typedef struct dw1000_radio {
    /**
     * @brief Channel number
     * @note  Possible channel values are: 1, 2, 3, 4, 5, 7
     */
    uint8_t    channel;
    /**
     * @brief Pulse Repetition Frequency
     * @note  @p DW1000_PRF_16MHZ or @p DW1000_PRF_64MHZ
     */
    uint8_t    prf;
    /**
     * @brief Acquisition Chunk Size (Relates to RX preamble length)
     */
    uint8_t    rx_pac;
    /**
     * @brief DW1000_PLEN_64..DW1000_PLEN_4096
     */
    uint8_t    tx_plen;
    /**
     * @brief TX preamble code
     */
    uint8_t    tx_pcode;
    /**
     * @brief RX preamble code
     */
    uint8_t    rx_pcode;
    /**
     * @brief Bit rate @p DW1000_BITRATE_110KBPS, @p DW1000_BITRATE_850KBPS
     *        or @p DW1000_BITRATE_6800KBPS
     */
    uint8_t    bitrate;
    /**
     * @brief Transmit power (max 30.5dB in 0.5db step).
     *        If not set, will default to maximal allowed regulation value
     *        according to channel and prf setting.
     */
    uint8_t    tx_power;

#if DW1000_WITH_SFD_TIMEOUT
    /**
     * @brief SFD timeout value (in symbols).
     * If 0, the computed one (1 + preamble + SFD - PAC), or
     * DW1000_SFD_TIMEOUT_DEFAULT with DW1000_WITH_SFD_TIMEOUT_DEFAULT
     */
    uint16_t   sfd_timeout;
#endif

#if DW1000_WITH_PROPRIETARY_SFD || DW1000_WITH_PROPRIETARY_LONG_FRAME
    struct {
#if DW1000_WITH_PROPRIETARY_LONG_FRAME
	/**
	 * @brief Support long frames, up to 1023 bytes
	 */
	uint8_t long_frames:1;
#endif
#if DW1000_WITH_PROPRIETARY_SFD
	/**
	 * @brief Use non standard SFD (improved performance)
	 */
	uint8_t sfd:1;
#endif
    } proprietary;
#endif
} *dw1000_radio_t;





/**
 * @brief DW1000 driver context
 */
typedef struct dw1000 dw1000_t;

/**
 * @brief DW1000 Configuration
 */
typedef struct dw1000_config {
    /**
     * @brief Use of double buffer (UM §4.3.3)
     *
     * When set, dw1000_process_events() re-enables the receiver as soon
     * as a good frame is reported, before calling the rx_ok callback,
     * so that the next frame lands in the other buffer while the
     * callback reads this one out; it toggles the host side buffer
     * pointer once the callback returns. Two obligations follow for the
     * rx_ok callback: it must NOT re-enable the receiver itself, and it
     * must read everything it needs from the frame (RX_BUFFER, RX_TIME,
     * RX_FQUAL, RX_TTCKI, RX_TTCKO) BEFORE returning. Once the pointer
     * has been toggled those registers show the other buffer, and a
     * host that defers the read-out to a later step gets the previous
     * frame's data with the current frame's length. A receiver overrun
     * (RXOVRR: both buffers held while a third frame arrived) is
     * recovered (transceiver off, receiver reset, pointers re-aligned)
     * and reported through the rx_error callback with RXOVRR set in the
     * status, which is expected to re-enable the receiver as for any
     * error. dw1000_initialise() unmasks the RXOVRR interrupt
     * (DW1000_FLG_SYS_MASK_MRXOVRR) along with the receive ones when
     * this flag is set; the recovery would otherwise run only when some
     * other event happened to bring the driver in. That callback is
     * required: the recovery re-arms nothing by itself, so
     * dw1000_initialise() refuses this flag without an rx_error
     * callback rather than leave the receiver to stop for good on the
     * first overrun.
     *
     * Errata 1.4 §3.2 (RX-1) applies to this mode and to no other: a
     * transmit whose payload passes index 127, issued while a frame is
     * still unread in the second receive buffer, corrupts that frame's
     * 129th octet. The send functions refuse such a transmit while a
     * frame is being read out or stands unread on the chip, and it
     * cannot arise at all without proprietary long frames. See
     * @p dw1000_tx_write_frame_data().
     */
    uint8_t    dblbuff:1;
    /**
     * @brief Loading of Leading Edge detection code
     *
     * Off, the LDE does not run (LDERUNE cleared) and no frame gets
     * LDEDONE; a good frame is still reported through rx_ok, since
     * without the run the missing LDEDONE is not the mark of a cut run.
     * Such a frame has no timestamp: its RX_STAMP, FP_INDEX and
     * FP_AMPL1 read 0.
     */
    uint8_t    lde_loading:1;
    /**
     * @brief Automatically re-eanbling of receiver (except for timeout)
     */
    uint8_t    rxauto:1;
    /**
     * @brief The driver keeps the receiver on
     *
     * Once dw1000_rx_start() has been called, dw1000_process_events()
     * ends every pass by enabling the receiver again if it should be on
     * and is not: after an error, a timeout, an overrun, a single
     * buffered good frame, and a completion whose send did not ask for
     * a response. It stays off only while a send is on the air, and
     * after dw1000_txrx_off(). The callbacks then re-arm nothing, and a
     * dw1000_rx_start() issued over a send is recorded and honoured at
     * its completion rather than refused. With TXFRS masked (no tx_done
     * callback, or the host's own dw1000_interrupt()), TXFRS is
     * unmasked (DW1000_FLG_SYS_MASK_MTXFRS) at a send made while the
     * receiver is owed a restart, so that its completion still raises
     * the interrupt whose pass makes it, and masked again once that
     * send is over; an unmask the host set itself is left alone.
     */
    uint8_t    rx_keep_on:1;
    /**
     * @brief Stamp the receiver's re-arm; its purpose is the probe
     *
     * Double buffered, the event pass enables the receiver again as
     * soon as it has sampled a good frame's single-instance registers,
     * before the read-out and rx_ok. Set, it reads SYS_TIME right after
     * that RXENAB write (none under RXAUTR, the chip's re-enable
     * its own) and keeps it for rx_ok
     * (dw1000_rx_get_rearm_time()), so that the probe can date the
     * re-arm against the frame's end. One SYS_TIME read more per such
     * frame, after the enable: it delays the read-out and rx_ok by one
     * SPI access, not the re-arm. Leave clear outside a measurement.
     */
    uint8_t    rx_rearm_stamp:1;
#if DW1000_WITH_DEBUG || defined(__DOXYGEN__)
    /**
     * @brief Bench knob: enable the receiver inside the event pass
     *
     * Double buffered, a good frame reported beside the host's own
     * completion has the receiver enabled at the end of the pass, once
     * the completion is booked. Set, it is enabled where the frame is
     * handled, before the read-out.
     * A bench knob (DW1000.md, "A buffer toggle
     * that moves the host off the chip's buffer under a live
     * receiver"); leave clear.
     */
    uint8_t    rx_enable_early:1;
#endif
    /**
     * @brief Define led blink time in 14ms unit
     */
    uint8_t    leds_blink_time;
    /**
     * @brief SPI driver
     * @note Config for low speed is <3MHz, for high speed < 20MHz
     */
    dw1000_spi_driver_t *spi;
    /**
     * @brief IRQ line
     */
    dw1000_ioline_t   irq;
    /**
     * @brief Reset line
     *
     * Pulled low, then released, never driven high: the port or
     * board must let the line float when released (open-drain or
     * input).
     */
    dw1000_ioline_t   reset;
    /**
     * @brief WakeUp line
     */
    dw1000_ioline_t   wakeup;
    /**
     * @brief Crystal trimming (optional): 0 for the OTP's value, else
     *        1 to 0x1F (FS_XTALT's 5 bits); above, dw1000_initialise()
     *        refuses the configuration
     */
    uint8_t    xtrim;
    /**
     * @brief Set of LED wired to DW1000
     */
    uint8_t    leds;
    /**
     * @brief Delay to take into account for antenna transmission
     */
    uint16_t   tx_antenna_delay;
    /**
     * @brief Delay to take into account for antenna reception
     */
    uint16_t   rx_antenna_delay;
    /**
     * @brief callbacks
     */
    struct {
	/**
	 * @brief Callback for TX done.
	 *
	 * The callback will be triggered for the following events
	 * (unless the default interuption mask is changed):
	 *     - Transmit frame sent (TXFRS)
	 *
	 * Default interruption mask: DW1000_FLG_SYS_MASK_MTXFRS
	 */
	void (*tx_done   )(dw1000_t *dw, uint32_t status);

	/**
	 * @brief Callback for RX timeout.
	 *
	 * The callback will be triggered for the following events
	 * (unless the default interuption mask is changed):
	 *     - Receive frame wait timeout (RXRFTO)
	 *     - Preamble detection timeout (RXPTO)
	 *
	 * Default interruption mask: DW1000_MSK_SYS_MASK_ALL_RX_TO
	 */
	void (*rx_timeout)(dw1000_t *dw, uint32_t status);

	/**
	 * @brief Callback for RX error.
	 *
	 * The callback will be triggered for the following events
	 * (unless the default interuption mask is changed):
	 *     - Receiver PHY header error (RXPHE)
	 *     - Receiver FCS Error (RXFCE)
	 *     - Receiver Reed Solomon frame sync (RXRFSL)
	 *     - Leading edge detection processing error (LDEERR)
	 *     - Receive SFD timeout (RXSFDTO)
	 *     - Automatic frame filtering rejection (AFFREJ)
	 *
	 * And, with @p status DW1000_FLG_SYS_STATUS_HPDWARN and no receive
	 * error bit, for a delayed dw1000_rx_start() recorded over a send
	 * whose DX_TIME had passed when the driver enabled the receiver for
	 * it, at that send's completion: the delay was dropped, the
	 * receiver listening at once, or down under
	 * DW1000_RX_IDLE_ON_DELAY_ERROR.
	 *
	 * Default interruption mask: DW1000_MSK_SYS_MASK_ALL_RX_ERR
	 */
	void (*rx_error  )(dw1000_t *dw, uint32_t status);

	/**
	 * @brief Callback for RX ok
	 *
	 * The callback will be triggered for the following events
	 * (unless the default interuption mask is changed):
	 *     - Receiver FCS Good (RXFCG)
	 *
	 * Default interruption mask: DW1000_FLG_SYS_MASK_MRXFCG
	 */
	void (*rx_ok     )(dw1000_t *dw, uint32_t status,
			   size_t length, bool ranging);
	/**
	 * @brief Callback for a frame that failed its CRC (optional)
	 *
	 * Called only when the pass's @p status has RXFCE: a frame whose
	 * PHR decoded and whose data failed its CRC. It runs before the
	 * error handling of that pass, so the receiver has not yet been
	 * reset or enabled again, and rx_error is then called exactly as
	 * it would be without this callback, with the same @p status.
	 * NULL changes nothing: no register is read for it.
	 *
	 * @p length is RX_FINFO's RXFLEN, in rx_ok's convention: the FCS
	 * is counted. Inside the callback the frame can be read with
	 * dw1000_rx_read_frame_data(), its stamp with
	 * dw1000_rx_get_rmarker_time() and its diagnostics with
	 * dw1000_rx_get_diagnostics(): the chip keeps the frame as it
	 * was received (DW1000.md), double buffered too. The callback
	 * does not enable the receiver; rx_error and the policy do,
	 * after it. Registering it unmasks RXFCE, so it is called whether
	 * or not rx_error is registered; it runs before the receive
	 * timeout's handling too, when one pass carries both.
	 */
	void (*rx_bad_frame)(dw1000_t *dw, uint32_t status, size_t length);
	/** A send that never began has been found out and cleared: the
	 *  transmitter is free again, and the host waiting for that send's
	 *  completion can stop. The transceiver is IDLE by then, a
	 *  receiver the start was written into turned off: rx_keep_on or
	 *  the host starts it again. Diagnosed on dw1000_tx_send(),
	 *  dw1000_tx_start(), dw1000_rx_start() and dw1000_process_events(),
	 *  from the chip's state read past the frame's airtime; optional.
	 *  It runs inside the call that found the send out, which then goes
	 *  on with its own send: do not send from it, note the loss and
	 *  retry after that call returns, or the retry's buffer write lands
	 *  under a frame on the air (Errata TX-2). */
	void (*tx_dropped)(dw1000_t *dw);
    } cb;
} dw1000_config_t;



/**
 * @brief DW1000 driver context
 */
struct dw1000 {
    const dw1000_config_t *config; // Borrowed: must outlive the driver
    struct dw1000_radio radio;     // Copied: caller keeps nothing alive
                                   //  prf == 0 until one has succeeded

    struct {
	uint32_t device;    // DEV_ID, checked against DW1000_ID_DEVICE
	uint32_t chip;      // OTP 0x006, assigned at production test
	uint32_t lot;       // OTP 0x007, foundry lot
    } id;

    uint8_t  xtrim;         // XTAL trim: OTP, config override, else 0x10
    uint8_t  otp_rev;       // OTP revision (OTP 0x01E, high byte)
    uint8_t  ref_vbat_33;   // SAR reading at 3.3V        (OTP 0x008)
    uint8_t  ref_vbat_37;   // SAR reading at 3.7V        (OTP 0x008)
    uint8_t  ref_temp_23;   // SAR reading at 23C         (OTP 0x009)
    uint8_t  ref_temp_ant;  // SAR at antenna calibration (OTP 0x009)

    // What was configured
    struct {
	uint32_t sys_cfg;   // Shadow of SYS_CFG,  UM 7.2.6
	uint32_t tx_fctrl;  // Shadow of TX_FCTRL, UM 7.2.10
    } reg;
    uint32_t tx_power;      // Encoded TX_POWER word (UM 7.2.31)
    uint32_t sleep_mode;    // Accumulated, never written: no sleep path
    int8_t   rxpacc_adj;    // RXPACC SFD correction (UM table 18)

    // The transceiver, and what the host asked of the receiver
    uint8_t  state;         // The transceiver as the driver knows it, one
                            //  of enum dw1000_state below: TX and TX_W4R
                            //  are a send in progress (Errata 1.4 3.3,
                            //  TX-2, refuses another), RX_W4R a receiver
                            //  the chip put up itself after a send that
                            //  expects a response
    uint8_t  rx_want;       // What the host has asked of the receiver,
                            //  one of enum dw1000_rx_want below: NONE,
                            //  ONCE (a dw1000_rx_start() that came over
                            //  a send on the air, honoured at the
                            //  completion's pass) or KEEP (rx_keep_on,
                            //  the host having asked to listen and not
                            //  to stop: dw1000_txrx_off)
    int8_t   rx_want_mode;  // The rx_mode of a dw1000_rx_start() that
                            //  came over a send on the air, for the
                            //  enable rx_want then owes: without it a
                            //  delayed start would listen at once
    uint64_t rx_want_dx;    // DX_TIME as that start found it, written
                            //  back for its enable when it is delayed
    uint8_t  rx_pass;       // dw1000_process_events() is running and has
                            //  not yet made its last receiver enable:
                            //  the receiver is the pass's to put back,
                            //  after its callbacks. Clear, nothing is
                            //  due to put it back, and whoever leaves
                            //  it down with rx_want set does so
                            //  (_dw1000_rx_restore())
    uint8_t  rx_held;       // Double buffered: a reported frame is still
                            //  in the host side buffer, being read out
                            //  by the rx_ok callback. Releasing it now
                            //  would hand it back to the chip mid-read.
    uint8_t  rx_irq_held;   // Double buffered: MRXDFR, MRXFCG, MRXFCE and
                            //  MLDEDONE are kept out of the SYS_MASK
                            //  written, the receiver being down: a buffer
                            //  released with its swinging bits set would
                            //  hold the IRQ line up until the next enable
    uint8_t  rx_reset_due;  // A receive error or timeout was handled
                            //  while a transmission was in flight, or
                            //  beside a frame reported, so the receiver
                            //  reset UM 4.1.6 asks for was put off: a
                            //  start applies it with no frame held,
                            //  dw1000_rx_start() or the completion of a
                            //  send expecting a response
                            //  (_dw1000_rx_reset_up())
    uint8_t  rx_delayed;    // Double buffered: a delayed receiver start
                            //  is written and the status word has not
                            //  shown it taken yet, so the chip's stale
                            //  record may stand without the receiver
                            //  being lost (_dw1000_rx_stale())
    uint8_t  rx_exposed;    // The receiver has been up since the
                            //  receive flags were last known clear
                            //  with the chip idle, so a frame (single
                            //  buffered), an error or a timeout may
                            //  stand unreported: a host's
                            //  dw1000_rx_start() asks the chip before
                            //  it enables over it
    uint8_t  rx_w4r_taken;  // The completion that booked RX_W4R was
                            //  taken outside the status word of a pass
                            //  (dw1000_tx_clear_status_done(), a send or
                            //  a start made over it): an RXFCG the next
                            //  pass reports may be a frame from before
                            //  the send, WAIT4RESP's receiver still up
    uint8_t  rx_w4r_alone;  // The response-expected send in hand was made
                            //  with no receiver up since the receive
                            //  flags were last known clear (rx_exposed
                            //  clear), RXAUTR and AUTOACK off: a frame
                            //  found after its completion came through
                            //  WAIT4RESP's receiver, the only one enabled
                            //  since (UM 5.4: AUTOACK re-enables it after
                            //  the ACK)
    uint8_t  rx_fce_handled; // Double buffered: an RXFCE was reported by
                            //  a pass or dropped by a TRXOFF's clear, and
                            //  no receiver has been enabled since, so an
                            //  RXFCE the chip shows with the pointers on
                            //  one buffer and no detect bit is its record
                            //  of that error, not a new one
                            //  (dw1000_process_events())

    // The frame being reported
    uint16_t rxpacc_nosat;  // Sampled for the frame being reported:
    uint16_t lde_thresh;    // none of the three is in the swinging set,
    int32_t  car_int;       //  UM table 7 (car_int sign-extended)
    uint8_t  rx_live_kept;  // Double buffered, RXAUTR clear: the three
                            //  above were sampled for the good frame
                            //  standing unreported, the last to land, as
                            //  the driver enabled the receiver over it;
                            //  its pass keeps them
    uint8_t  rx_enabled_over; // Double buffered, RXAUTR set: the driver
                            //  enabled the receiver over a good frame its
                            //  status read showed standing unreported, so
                            //  that frame's pass reports the three above
                            //  lost
    uint8_t  rx_live_lost;  // The three above are not the frame's: it
                            //  was reported with both buffers held, the
                            //  live registers already the newer frame's,
                            //  or after an enable over it under RXAUTR
                            //  (rx_enabled_over)
    uint32_t rx_off_status; // SYS_STATUS as the last TRXOFF's mask hold
                            //  read it, the receiver off (0: no read)

    // The send in progress
    uint16_t tx_length;    // Frame length of the send in progress, CRC
                            //  included, for its airtime
    uint64_t tx_airtime;    // Airtime of the send in progress, ticks
    uint8_t  tx_delayed;    // The send in progress waits for DX_TIME
#if DW1000_HOST_CLOCK
    dw1000_time_t tx_due;   // Host time at which a delayed send comes
                            //  due: its dating read's host time plus
                            //  the lead from that read to DX_TIME
#else
    uint64_t tx_armed;      // System time read once a delayed send was
                            //  armed, or the read that computed its
                            //  DX_TIME just before: it waits while the
                            //  clock runs from here to tx_due
    uint64_t tx_due;        // DX_TIME of a delayed send, as armed
#endif
    uint64_t tx_suspect;    // Time at which a send in progress was first
                            //  seen absent from the chip (no TX flag,
                            //  transceiver not in TX), host time with a
                            //  host clock, system time without, with
                            //  bit 63 set beside it; 0 otherwise.
                            //  Past the airtime it is a
                            //  dropped send.
    uint8_t  tx_clk_forced; // TX clock forced on (errata 1.4 3.1, TX-1)
#if DW1000_WITH_TEST_FORCE
    uint8_t  test_forced;   // DW1000_TEST_FORCE_* held by
                            //  dw1000_test_force(), 0 after a reset
#endif
    uint8_t  tx_kept;       // A TRXOFF keeping the events ended a send
                            //  in progress: its TXFRS may stand, no
                            //  send pending, until the next start
                            //  consumes it (_dw1000_tx_start())
    uint8_t  tx_wake;       // TXFRS unmasked by the driver, with no
                            //  tx_done callback, for a receiver restart
                            //  owed at the pending send's completion
    uint32_t sys_mask;      // SYS_MASK as the driver last wrote it: every
                            //  change and restore is made from this copy,
                            //  never from a read of the chip, so a read
                            //  the bus corrupts cannot widen the mask

    // Sends: their lead, and what became of them
    uint32_t tx_ton;        // Preamble+SFD airtime, ticks (APS022 5.4)
    uint32_t tx_delay;      // Whole delayed-send lead, tx_ton included,
    uint32_t tx_retry_delay; // and that of its retry; 0 until the host
                            //  sets dw1000_tx_set_default_delay()
    dw1000_tx_late_counters_t tx_late; // Delayed embedded-timestamp
                            //  sends and their too-late refusals;
                            //  guarded by whatever guards the send
    uint8_t  tx_trials;     // Set while dw1000_tx_measure_lead() runs
                            //  its trials, which are not sends: the
                            //  send path neither counts them in
                            //  tx_late nor samples their latency
#if DW1000_WITH_PROFILING
    dw1000_tx_latency_t tx_latency; // Their host latency, the same way
    uint64_t tx_latency_end; // The read that ended an attempt the chip
                            //  found too late, just after its TRXOFF
#if DW1000_WITH_PROFILING_TXSTRT
    dw1000_tx_latency_t tx_latency_to_txstrt; // The same samples, ended
                            //  at the read right after the TXSTRT write
    uint64_t tx_latency_txstrt; // That read, for the attempt in hand
#endif
#endif
    uint64_t rx_rearm_time; // SYS_TIME right after the in-pass RXENAB
                            //  of the frame in hand (config
                            //  rx_rearm_stamp), else
                            //  DW1000_RX_REARM_NONE
    uint32_t tx_consumed;   // Completions a send took over unreported:
                            //  a TXFRS standing when the next send
                            //  started, released with no tx_done. Wraps

#if DW1000_WITH_DEBUG
    uint32_t dbg_pass[3];   // Bench trace (DW1000_DUPLEX_TRACE): SYS_STATUS
                            //  as dw1000_process_events() read it on
                            //  entry, after the double buffered clear,
                            //  after the HRBPT toggle (0: not reached)
    uint16_t tx_late_flags; // Bytes 3..4 of SYS_STATUS at the last
                            //  too-late refusal (HPDWARN bit 3, TXPUTE
                            //  bit 10): kept for a probe, since the
                            //  TRXOFF of the refusal clears them
    uint32_t dbg_lde_cuts;  // How many frames dw1000_process_events()
                            //  reported through rx_error for having had
                            //  their LDE run cut by a TRXOFF (RXFCG set,
                            //  LDEDONE clear, LDE loaded): the bench
                            //  counts them
                            //  against the soak's deliveries
#endif
#if DW1000_WITH_PROFILING_SPI
    dw1000_spi_profile_t spi_profile; // The SPI cost per path
    dw1000_spi_tally_t spi_tally[3]; // The frame in hand: pass, rx_ok,
                            //  send (DW1000_SPI_AT_* less one)
    uint8_t  spi_at;        // Where the next transfer counts
                            //  (DW1000_SPI_AT_*)
    uint8_t  spi_rx_frame;  // The pass in hand reported a good frame
    uint16_t spi_rx_psdu;   //  of this length, FCS included
    uint8_t  spi_tx_done;   // The pass in hand reported a send's
    uint16_t spi_tx_psdu;   //  completion, of the last send's length
    uint8_t  spi_timed;     // A path is open: the one test a transfer
                            //  makes outside the paths
#endif
#if DW1000_WITH_SPI_COUNT
    uint32_t spi_octets;    // Octets on the bus, headers included,
                            //  modulo 2^32 (DW1000_WITH_SPI_COUNT)
    uint32_t spi_accesses;  // Register accesses, modulo 2^32
#endif
};

/**
 * @internal
 * @brief The transceiver, as far as the driver knows
 *
 * One state, so that every operation and every event is a cell of
 * one table (DESIGN.md, "One state, one table"). IDLE is the chip
 * doing nothing; RX the receiver up at the host's request or the
 * driver's; RX_W4R the receiver the
 * chip put up itself at the end of a send that expects a response; TX
 * a send on the air; TX_W4R one that will leave the receiver up.
 */
enum dw1000_state {
    DW1000_STATE_IDLE = 0,
    DW1000_STATE_RX,
    DW1000_STATE_RX_W4R,
    DW1000_STATE_TX,
    DW1000_STATE_TX_W4R,
};

/**
 * @internal
 * @brief What the host has asked of the receiver
 *
 * One field, the receive intent being one thing with three settings
 * (DESIGN.md, "The receiver policy, and the send the chip never
 * began"). NONE is
 * nothing asked for; ONCE a single start, recorded over a send on the
 * air and spent when the receiver goes back up; KEEP the rx_keep_on
 * policy's standing ask, which no enable consumes and which only
 * dw1000_txrx_off() (or a soft reset) ends, or a delayed start refused
 * under DW1000_RX_IDLE_ON_DELAY_ERROR, the host having asked for the
 * receiver to stay down then.
 */
enum dw1000_rx_want {
    DW1000_RX_WANT_NONE = 0,
    DW1000_RX_WANT_ONCE,
    DW1000_RX_WANT_KEEP,
};

/** @internal A send is in progress: another is refused (Errata TX-2) */
static inline bool _dw1000_tx_pending(const dw1000_t *dw) {
    return (dw->state == DW1000_STATE_TX) || (dw->state == DW1000_STATE_TX_W4R);
}
/** @internal The receiver is up, by the host or by WAIT4RESP */
static inline bool _dw1000_rx_up(const dw1000_t *dw) {
    return (dw->state == DW1000_STATE_RX) || (dw->state == DW1000_STATE_RX_W4R);
}
/** @internal A response is expected: by a send on the air, or by the
 *  receiver it left up */
static inline bool _dw1000_w4r(const dw1000_t *dw) {
    return (dw->state == DW1000_STATE_TX_W4R) || (dw->state == DW1000_STATE_RX_W4R);
}
/** @internal Double buffered, RXFCG shown with the two buffer pointers
 *  on the same buffer and none of the detect bits set is not a frame:
 *  the swinging bits then read as the chip's record of its last
 *  reception, which no status write clears and the next receiver enable
 *  resets (DW1000.md, "With the buffer pointers aligned"). A frame read
 *  out with the receiver off leaves exactly that, and reported it would
 *  be the previous frame a second time. RXPRD, RXSFDD and RXPHD are
 *  single instances, cleared with every frame reported and set by any
 *  reception since, so their absence beside RXFCG is the mark. Nothing
 *  is cleared or toggled for it: the enable that ends the pass resets
 *  the flags. */
static inline bool _dw1000_rx_stale(uint32_t status) {
    return (status & DW1000_FLG_SYS_STATUS_RXFCG) &&
	   (((status & DW1000_FLG_SYS_STATUS_HSRBP) != 0) ==
	    ((status & DW1000_FLG_SYS_STATUS_ICRBP) != 0)) &&
	   ! (status & (DW1000_FLG_SYS_STATUS_RXPRD  |
			DW1000_FLG_SYS_STATUS_RXSFDD |
			DW1000_FLG_SYS_STATUS_RXPHD));
}

/*
 * The transitions: the only code that writes dw->state, one function
 * per cause, each the row of the table in DESIGN.md ("One state, one
 * table") it is named after. A source state is asserted where every
 * caller establishes it; where the chip may report an event in any
 * state, the transition says what it leaves alone.
 */

/** @internal The transceiver is off: a TRXOFF, a soft reset, or a send
 *  found never to have begun. IDLE, from anywhere. */
static inline void _dw1000_state_off(dw1000_t *dw) {
    dw->state = DW1000_STATE_IDLE;
    dw->rx_w4r_taken = 0;
}
/** @internal A send was started: TX, or TX_W4R when it will leave the
 *  receiver up. Never over a send in progress, which its callers have
 *  settled first (_dw1000_tx_on_air()). */
static inline void _dw1000_state_tx_started(dw1000_t *dw, bool w4r) {
    DW1000_ASSERT(! _dw1000_tx_pending(dw), "send over a send");
    dw->state = w4r ? DW1000_STATE_TX_W4R : DW1000_STATE_TX;
    dw->rx_w4r_taken = 0;
    dw->rx_w4r_alone = w4r && ! dw->rx_exposed && ! dw->config->rxauto &&
	! (dw->reg.sys_cfg & DW1000_FLG_SYS_CFG_AUTOACK);
    if (w4r)
	dw->rx_exposed = 1;             // WAIT4RESP's receiver, to come
}
/** @internal The send is over: IDLE, or the receiver WAIT4RESP put up.
 *  A state the good-frame branch of the same pass has already moved on
 *  (RX or RX_W4R, the receiver being up by then) is left where it is. */
static inline void _dw1000_state_tx_done(dw1000_t *dw) {
    if (dw->state == DW1000_STATE_TX)
	dw->state = DW1000_STATE_IDLE;
    else if (dw->state == DW1000_STATE_TX_W4R)
	dw->state = DW1000_STATE_RX_W4R;
}
/** @internal The send is over, its completion taken outside the status
 *  word of a pass: as _dw1000_state_tx_done(), and an RX_W4R booked this
 *  way is marked (dw->rx_w4r_taken). A frame that stood unreported from
 *  before the send is found by a later pass without the completion
 *  beside it, and that pass must not take it for the response. */
static inline void _dw1000_state_tx_taken(dw1000_t *dw) {
    _dw1000_state_tx_done(dw);
    dw->rx_w4r_taken = (dw->state == DW1000_STATE_RX_W4R);
}
/** @internal The receiver was enabled, by the host or by the driver:
 *  RX. Never over a send in progress: an RXENAB is not written on top
 *  of a frame on the air. */
static inline void _dw1000_state_rx_started(dw1000_t *dw) {
    DW1000_ASSERT(! _dw1000_tx_pending(dw), "receiver over a send");
    dw->state = DW1000_STATE_RX;
    dw->rx_exposed   = 1;
    dw->rx_w4r_taken = 0;
}
/** @internal The receiver the driver has just restarted stands in for
 *  the one WAIT4RESP had put up, the response still expected: RX_W4R,
 *  from the RX that restart left. */
static inline void _dw1000_state_rx_expects(dw1000_t *dw) {
    DW1000_ASSERT(dw->state == DW1000_STATE_RX, "no receiver restarted");
    dw->state = DW1000_STATE_RX_W4R;
}
/** @internal A good frame came through the receiver WAIT4RESP had put
 *  up, so nothing is waited for any more: RX_W4R to RX. Not beside the
 *  completion of this same pass (@p beside_completion): the RX_W4R is
 *  then the one that completion has just booked, for a receiver that
 *  went up after this frame, and it stays. */
static inline void _dw1000_state_rx_answered(dw1000_t *dw,
					     bool beside_completion) {
    if (! beside_completion && (dw->state == DW1000_STATE_RX_W4R))
	dw->state = DW1000_STATE_RX;
}
/** @internal Single buffered, the chip is idle once a good frame is in:
 *  IDLE. Not over a send still on the air, and not the RX_W4R the
 *  completion of this same pass has just booked (@p beside_completion),
 *  whose receiver the chip has up. */
static inline void _dw1000_state_rx_frame_in(dw1000_t *dw,
					     bool beside_completion) {
    if (! _dw1000_tx_pending(dw) &&
	! (beside_completion && (dw->state == DW1000_STATE_RX_W4R))) {
	dw->state = DW1000_STATE_IDLE;
	dw->rx_exposed = 0;     // the frame's flags are cleared, the chip idle
    }
}
/** @internal A frame reported beside a send's own completion is taken
 *  for the response that send expected, and the receiver is the
 *  driver's to put back: IDLE, so that the end of the pass starts it
 *  afresh (_dw1000_rx_reconcile()). */
static inline void _dw1000_state_rx_retake(dw1000_t *dw) {
    dw->state = DW1000_STATE_IDLE;
    dw->rx_w4r_taken = 0;
}



/**
 * @brief Maximum allowed delay for automatic activation of reception
 *        after transmission.
 */
#define DW1000_MAX_TX_RX_ACTIVATION_DELAY ((1<<20)-1)



#define DW1000_BITRATE_110KBPS  0
#define DW1000_BITRATE_850KBPS  1
#define DW1000_BITRATE_6800KBPS 2

#define DW1000_PRF_4MHZ      0  // Unsupported by DW1000 receiver
#define DW1000_PRF_16MHZ     1
#define DW1000_PRF_64MHZ     2


#define DW1000_XTRIM_MIDRANGE 0x10

// UM §7.2.10 (table 16) (careful with the table bit order: 19,18 21,20)
// Preamble Lenght (PLEN) value is encoded to map on (TXPSR | PE) of TX_FCTRL
#define DW1000_PLEN_64     0x1    //!   64 symbols preamble length
#define DW1000_PLEN_1024   0x2    //! 1024 symbols preamble length
#define DW1000_PLEN_4096   0x3    //! 4096 symbols preamble length
#if DW1000_WITH_PROPRIETARY_PREAMBLE_LENGTH
#define DW1000_PLEN_128    0x5    //!  128 symbols preamble length (proprietary)
#define DW1000_PLEN_256    0x9    //!  256 symbols preamble length (proprietary)
#define DW1000_PLEN_512    0xD    //!  512 symbols preamble length (proprietary)
#define DW1000_PLEN_1536   0x6    //! 1536 symbols preamble length (proprietary)
#define DW1000_PLEN_2048   0xA    //! 2048 symbols preamble length (proprietary)
#endif


/* Preamble Acquisition Chunk (PAC) size in symbols
 */
#define DW1000_PAC8        0   // PAC  8
#define DW1000_PAC16       1   // PAC 16
#define DW1000_PAC32       2   // PAC 32
#define DW1000_PAC64       3   // PAC 64



#define DW1000_SFD_TIMEOUT_MAX  (4096 + 64 + 1)


#define DW1000_LED_RXOK    (1 << 0) //<! Mask for RXOK led
#define DW1000_LED_SFD     (1 << 1) //<! Mask for SFD led
#define DW1000_LED_RX      (1 << 2) //<! Mask for RX led
#define DW1000_LED_TX      (1 << 3) //<! Mask for TX led

#define DW1000_LED_TXRX    (DW1000_LED_TX   | DW1000_LED_RX    )
#define DW1000_LED_STATUS  (DW1000_LED_SFD  | DW1000_LED_RXOK  )
#define DW1000_LED_ALL     (DW1000_LED_TXRX | DW1000_LED_STATUS)

#define DW1000_TX_IMMEDIATE           0x00
#define DW1000_TX_DELAYED_START       0x01
#define DW1000_TX_RESPONSE_EXPECTED   0x02
#define DW1000_TX_RANGING             0x04
#define DW1000_TX_NO_AUTO_CRC         0x08

#define DW1000_RX_IMMEDIATE           0x00
#define DW1000_RX_DELAYED_START       0x01
#define DW1000_RX_IDLE_ON_DELAY_ERROR 0x02
#define DW1000_RX_NO_DBLBUFF_SYNC     0x04

// Frame filtering
#define DW1000_FF_DISABLED         0
#define DW1000_FF_COORDINATOR      DW1000_FLG_SYS_CFG_FFBC
#define DW1000_FF_BEACON           DW1000_FLG_SYS_CFG_FFAB
#define DW1000_FF_DATA             DW1000_FLG_SYS_CFG_FFAD
#define DW1000_FF_ACK              DW1000_FLG_SYS_CFG_FFAA
#define DW1000_FF_MAC              DW1000_FLG_SYS_CFG_FFAM
#define DW1000_FF_RESERVED         DW1000_FLG_SYS_CFG_FFAR
#define DW1000_FF_TYPE_4           DW1000_FLG_SYS_CFG_FFA4
#define DW1000_FF_TYPE_5           DW1000_FLG_SYS_CFG_FFA5



/*===========================================================================*/
/* Registers (read/write)                                                    */
/*===========================================================================*/

/**
 * @internal
 * @brief Read data from the DW1000 register
 *
 * @param[in]  dw       driver context
 * @param[in]  reg      register to read [0x00..0x3F]
 * @param[in]  offset   read data from the offset [0x000..0x7FFF]
 * @param[out] data     will hold read data
 * @param[in]  length   length of data to read
 */
void _dw1000_reg_read(dw1000_t *dw,
	uint8_t reg, size_t offset, void* data, size_t length);


/**
 * @internal
 * @brief Write data to the DW1000 register
 *
 * @param[in]  dw       driver context
 * @param[in]  reg      register to write [0x00..0x3F]
 * @param[in]  offset   write data at the offset [0x000..0x7FFF]
 * @param[in]  data     data to be written
 * @param[in]  length   length of data to write
 */
void _dw1000_reg_write(dw1000_t *dw,
	uint8_t reg, size_t offset, void* data, size_t length);


#if DW1000_WITH_PROFILING_SPI || defined(__DOXYGEN__)
/*===========================================================================*/
/* SPI profile (DW1000_WITH_PROFILING_SPI)                                   */
/*===========================================================================*/

/**
 * @internal
 * @brief Open a path, or a part of one: the transfers count at @p at
 *
 * @details The tally of @p at starts from zero, and for
 *          @p DW1000_SPI_AT_PASS the rx_ok tally and the frame and
 *          completion marks too. The caller gives the answer back to
 *          the matching close.
 *
 * @return where transfers counted before, for the close
 */
uint8_t _dw1000_spi_profile_open(dw1000_t *dw, uint8_t at);

/**
 * @internal
 * @brief Close an event pass, back to @p outer
 *
 * @details A pass that reported a good frame is one rx sample, its
 *          pass and rx_ok tallies the driver and callback parts, a
 *          completion beside it included; one that reported a send's
 *          completion alone is one done sample; any other is dropped
 *          and counted in dw1000_spi_profile_t::other_passes.
 */
void _dw1000_spi_profile_close_pass(dw1000_t *dw, uint8_t outer);

/**
 * @internal
 * @brief Close a send, back to @p outer
 *
 * @details One tx sample when @p sent, of a PSDU of @p psdu octets;
 *          otherwise dropped and counted in
 *          dw1000_spi_profile_t::refused_sends.
 */
void _dw1000_spi_profile_close_send(dw1000_t *dw, uint8_t outer,
				    bool sent, size_t psdu);

/**
 * @internal
 * @brief The pass in hand reports a good frame of @p psdu octets
 *
 * @details Called just before rx_ok, whether or not one is
 *          registered: the transfers count in the callback part until
 *          @p _dw1000_spi_profile_rx_ok_done().
 */
static inline void
_dw1000_spi_profile_rx_ok(dw1000_t *dw, size_t psdu)
{
    dw->spi_rx_frame = 1;
    dw->spi_rx_psdu  = (psdu > UINT16_MAX) ? UINT16_MAX : (uint16_t)psdu;
    dw->spi_at       = DW1000_SPI_AT_RX_OK;
}

/**
 * @internal
 * @brief rx_ok has returned: the transfers count in the pass again
 */
static inline void
_dw1000_spi_profile_rx_ok_done(dw1000_t *dw)
{
    dw->spi_at = DW1000_SPI_AT_PASS;
}

/**
 * @internal
 * @brief The pass in hand reports a send's completion
 *
 * @details Called before tx_done, with the length of the driver's last
 *          send, FCS included: the done sample's PSDU.
 */
static inline void
_dw1000_spi_profile_tx_done(dw1000_t *dw, size_t psdu)
{
    dw->spi_tx_done = 1;
    dw->spi_tx_psdu = (psdu > UINT16_MAX) ? UINT16_MAX : (uint16_t)psdu;
}

/**
 * @brief Read the SPI cost per path
 *
 * @details Since @p dw1000_init() or the last
 *          @p dw1000_spi_profile_reset(); dw1000_spi_profile_t says
 *          what a sample is.
 *
 * @note  Read under whatever serialises the event passes and the
 *        sends: the copy is not atomic.
 *
 * @param dw   driver context
 * @param out  where the profile goes
 */
static inline void
dw1000_spi_profile_get(dw1000_t *dw, dw1000_spi_profile_t *out)
{
    *out = dw->spi_profile;
}

/**
 * @brief Zero the SPI cost per path
 *
 * @details Every count and histogram; the frame in hand, if any, is
 *          still added when its path closes.
 *
 * @note  Under the same terms as @p dw1000_spi_profile_get().
 *
 * @param dw   driver context
 */
static inline void
dw1000_spi_profile_reset(dw1000_t *dw)
{
    dw1000_spi_path_t *const paths[] = {
	&dw->spi_profile.rx, &dw->spi_profile.tx, &dw->spi_profile.done,
    };

    dw->spi_profile = (dw1000_spi_profile_t){ 0 };
    for (size_t i = 0 ; i < sizeof(paths) / sizeof(paths[0]) ; i++) {
	paths[i]->count_min  = UINT32_MAX;
	paths[i]->octets_min = UINT32_MAX;
	paths[i]->psdu_min   = UINT32_MAX;
    }
}

/**
 * @brief Format the SPI cost per path as one line
 *
 * @details The same bytes on every port, no floating point:
 *
 *          `SPI rx: N=n, psdu a-b B, accesses a-b, octets a-b,
 *          time p50/p95/p99/max a/b/c/d us (over 2097 us: k),
 *          total D+C=A acc, D+C=O B, D+C=T us; tx: N=n, psdu a-b B,
 *          accesses a-b, octets a-b, time p50/p95/p99/max a/b/c/d us
 *          (over 2097 us: k), total A acc, O B, T us; done: N=n, psdu
 *          a-b B, accesses a-b, octets a-b, time p50/p95/p99/max
 *          a/b/c/d us (over 2097 us: k), total A acc, O B, T us;
 *          other passes P, refused sends R`
 *
 *          on one line, no newline. Per frame: the PSDU range, the
 *          transfer count range, the octet range (SPI headers and
 *          data), and the time percentiles, which are bucket upper
 *          edges (8.2 us coarse), rounded up to the microsecond and
 *          never above the max; one whose rank falls past the last
 *          bucket is the max, the exact one, rounded up. Then the sums
 *          over the N frames, rx as driver (D) plus callback (C) equals
 *          all (A, O, T), times rounded to the nearest microsecond.
 *          With no frame a path reads `N=0` alone.
 *
 * @warning The time sums are printed as unsigned long: where a long is
 *          32 bits (a Cortex-M), a path's sum wraps past 2^32 us, about
 *          71 minutes of SPI time. Reset the profile
 *          (dw1000_spi_profile_reset()) before that.
 *
 *          The line grows with its figures' digits: 441 bytes in the
 *          emulation test, 988 with every figure at its type's maximum.
 *          A 1024 byte buffer holds any line.
 *
 *          The line is written straight into @p buf, so the stack it
 *          takes is one vsnprintf() and a few hundred bytes, whatever
 *          the line's length: a 2 KiB thread can call it.
 *
 * @param buf   where the line goes
 * @param len   size of @p buf
 * @param prof  the profile, from @p dw1000_spi_profile_get()
 *
 * @return what snprintf() returns
 */
int dw1000_spi_profile_format(char *buf, size_t len,
			      const dw1000_spi_profile_t *prof);
#else
/* Without DW1000_WITH_PROFILING_SPI a send opens and closes no sample:
 * the two the send functions call are no-ops, so that those functions
 * are written once whatever the option (dw1000_send.c). Macros, so that
 * the place, a DW1000_SPI_AT_* that exists only with the option, is not
 * evaluated. */
#define _dw1000_spi_profile_open(dw, at)				\
    ((void)(dw), (uint8_t)0)
#define _dw1000_spi_profile_close_send(dw, outer, sent, psdu)		\
    ((void)(dw), (void)(outer), (void)(sent), (void)(psdu))
#endif

#if DW1000_WITH_SPI_COUNT || defined(__DOXYGEN__)
/**
 * @brief The SPI octets and accesses so far (DW1000_WITH_SPI_COUNT)
 *
 * @details Both counted since dw1000_init(), modulo 2^32: what a call
 *          put on the bus is the difference of a reading before it and
 *          one after it, taken as unsigned.
 *
 * @note  On the thread that makes the calls counted, or under the lock
 *        that serialises them.
 *
 * @param[in]  dw        driver context
 * @param[out] octets    octets, SPI headers included, or NULL
 * @param[out] accesses  register accesses, or NULL
 */
static inline void
dw1000_spi_count_get(const dw1000_t *dw, uint32_t *octets,
		     uint32_t *accesses)
{
    if (octets)   *octets   = dw->spi_octets;
    if (accesses) *accesses = dw->spi_accesses;
}
#endif


/**
 * @internal
 * @brief Write a byte to DW1000 register
 *
 * @param[in]  dw       driver context
 * @param[in]  reg      register to write
 * @param[in]  offset   offset in the register
 * @param[in]  data     byte to write
 */
static inline void
_dw1000_reg_write8(dw1000_t *dw, uint8_t reg, size_t offset, uint8_t data)
{
    _dw1000_reg_write(dw, reg, offset, &data, sizeof(data));
}


/**
 * @internal
 * @brief Write a 16-bit word to DW1000 register
 *
 * @param[in]  dw       driver context
 * @param[in]  reg      register to write
 * @param[in]  offset   offset in the register
 * @param[in]  data     16-bit word to write
 */
static inline void
_dw1000_reg_write16(dw1000_t *dw, uint8_t reg, size_t offset, uint16_t data)
{
    data = dw1000_cpu_to_le16(data);
    _dw1000_reg_write(dw, reg, offset, &data, sizeof(data));
}


/**
 * @internal
 * @brief Write a 32-bit word to DW1000 register
 *
 * @param[in]  dw       driver context
 * @param[in]  reg      register to write
 * @param[in]  offset   offset in the register
 * @param[in]  data     32-bit word to write
 */
static inline void
_dw1000_reg_write32(dw1000_t *dw, uint8_t reg, size_t offset, uint32_t data)
{
    data = dw1000_cpu_to_le32(data);
    _dw1000_reg_write(dw, reg, offset, &data, sizeof(data));
}


/**
 * @internal
 * @brief Write a 64-bit word to DW1000 register
 *
 * @param[in]  dw       driver context
 * @param[in]  reg      register to write
 * @param[in]  offset   offset in the register
 * @param[in]  data     64-bit word to write
 */
static inline void
_dw1000_reg_write64(dw1000_t *dw, uint8_t reg, size_t offset, uint64_t data)
{
    data = dw1000_cpu_to_le64(data);
    _dw1000_reg_write(dw, reg, offset, &data, sizeof(data));
}


/**
 * @internal
 * @brief Read a byte from DW1000 register
 *
 * @param[in]  dw       driver context
 * @param[in]  reg      register to read
 * @param[in]  offset   offset in the register
 *
 * @return byte
 */
static inline uint8_t
_dw1000_reg_read8(dw1000_t *dw, uint8_t reg, size_t offset)
{
    uint8_t data;
    _dw1000_reg_read(dw, reg, offset, &data, sizeof(data));
    return data;
}


/**
 * @internal
 * @brief Read a 16-bit word from DW1000 register
 *
 * @param[in]  dw       driver context
 * @param[in]  reg      register to read
 * @param[in]  offset   offset in the register
 *
 * @return 16-bit word
 */
static inline uint16_t
_dw1000_reg_read16(dw1000_t *dw, uint8_t reg, size_t offset)
{
    uint16_t data;
    _dw1000_reg_read(dw, reg, offset, &data, sizeof(data));
    return dw1000_le16_to_cpu(data);
}


/**
 * @internal
 * @brief Read a 32-bit word from DW1000 register
 *
 * @param[in]  dw       driver context
 * @param[in]  reg      register to read
 * @param[in]  offset   offset in the register
 *
 * @return 32-bit word
 */
static inline uint32_t
_dw1000_reg_read32(dw1000_t *dw, uint8_t reg, size_t offset)
{
    uint32_t data;
    _dw1000_reg_read(dw, reg, offset, &data, sizeof(data));
    return dw1000_le32_to_cpu(data);
}


/**
 * @internal
 * @brief Read a 64-bit word from DW1000 register
 *
 * @param[in]  dw       driver context
 * @param[in]  reg      register to read
 * @param[in]  offset   offset in the register
 *
 * @return 64-bit word
 */
static inline uint64_t
_dw1000_reg_read64(dw1000_t *dw, uint8_t reg, size_t offset)
{
    uint64_t data;
    _dw1000_reg_read(dw, reg, offset, &data, sizeof(data));
    return dw1000_le64_to_cpu(data);
}



/*===========================================================================*/
/* OTP (read)                                                                */
/*===========================================================================*/

/**
 * @brief Read 32bit words from OTP memory
 *
 * @pre   The system clock need to be set to XTI
 *
 * @note  Assuming we have exclusive use of the OTP_CTRL.
 *
 * @param[in]  dw       driver context
 * @param[in]  address  address to read (11-bit) [0x0000..0x07FF]
 * @param[out] data     array of 32bit word
 * @param[in]  length   length of data to read
 */
void dw1000_otp_read(dw1000_t *dw,
		     uint16_t address, uint32_t *data, size_t length);


/**
 * @brief Get 32bit words from OTP memory
 *
 * @pre   The system clock need to be set to XTI
 *
 * @note  Assuming we have exclusive use of the OTP_CTRL,
 *
 * @param[in]  dw       driver context
 * @param[in]  address  address to read (11-bit)
 *
 * @return 32bit word from OTP memory
 */
static inline uint32_t
dw1000_otp_get(dw1000_t *dw, uint16_t address)
{
    uint32_t data;
    // dw1000_otp_read() already returns host-order words, so no further
    // endian conversion must be applied here.
    dw1000_otp_read(dw, address, &data, 1);
    return data;
}



/*===========================================================================*/
/* Setup helpers                                                             */
/*===========================================================================*/

/**
 * @brief Get information to help calibration process.
 *
 * @param[in]  channel    Channel (1, 2, 3, 4, 5, or 7)
 * @param[in]  prf        PRF (@p DW1000_PRF_16MHZ or @p DW1000_PRF_64MHZ)
 * @param[out] power      Power at receiver input (dBm/MHz)
 * @param[out] separation Antenna separation in centimeters
 */
bool dw1000_get_calibration(uint8_t channel, uint8_t prf,
			    uint8_t *power, uint16_t *separation);



/*===========================================================================*/
/* Initialisation                                                            */
/*===========================================================================*/

/**
 * @brief Initialize the DW1000 driver
 *
 * @note  @p cfg is held by pointer, not copied, and is read for as long
 *        as the driver is used: the callbacks on every event, and
 *        @p dblbuff on every received frame. It must outlive @p dw.
 *        Contrast @p dw1000_configure(), which copies.
 *
 * @param dw        driver context
 * @param cfg       driver configuration
 */
void dw1000_init(dw1000_t *dw, const dw1000_config_t *cfg);


/**
 * @brief Perform hard reset (if supported) of the DW1000
 *
 * @note Hard reset need to be supported by the hardware and
 *       configured in the software
 *
 * @note After the hardreset a new initialisation of the DW1000
 *       need to be performed by calling @p dw1000_initialise
 *
 * @details Perform a hard reset of the DW1000,
 *          if not supported this is a no-op. The reset line is
 *          pulled low, then released (datasheet §5.6.3.1); the port
 *          or board must let it float when released (open-drain
 *          or input).
 *
 * @param[in]  dw       driver context
 */
void dw1000_hardreset(dw1000_t *dw);


/**
 * @brief A hard reset that proves the reset line reaches the chip
 *
 * @details The reset line is pulled low and held 1 ms, and DEV_ID is
 *          read while it is held: the chip, in reset, must not answer.
 *          The line is then released, and DEV_ID read again 8 ms later:
 *          the chip must answer 0xDECA0130. On a Raspberry Pi with
 *          bitters, DEV_ID read 0xffffffff while held (measured
 *          2026-12-01 on one node, 3 of 3); that value is what was
 *          read there, not what the datasheet promises, which says
 *          nothing of the SPI interface in reset. Any value but
 *          0xDECA0130 is taken as no answer.
 *
 *          The chip is left as dw1000_hardreset() leaves it: reset,
 *          the wake-up line set, to be initialised with
 *          @p dw1000_initialise. The SPI bus is set to its low speed.
 *
 * @param[in]  dw        driver context
 * @param[out] held_id   DEV_ID as read while the line was held, or
 *                       NULL
 * @param[out] after_id  DEV_ID as read after release, or NULL
 *
 * @retval  0   held: no answer; released: the DW1000 answered
 * @retval -1   the chip answered while the line was held: the reset
 *              line does not reach it
 * @retval -2   the chip did not answer after the release
 * @retval -3   no reset line is configured; nothing was done
 */
int dw1000_hardreset_check(dw1000_t *dw, uint32_t *held_id,
			   uint32_t *after_id);


/**
 * @brief Perform initialisation/reset of the DW1000
 *
 * @note  The SPI bus frequency will be momentary set to
 *        the low speed.
 *
 * @param[in]  dw       driver context
 *
 * @retval  0           DW1000 successfully initialized
 * @retval -1           Chip not identified as DW1000, or @p dblbuff is
 *                      set with no rx_error callback to report a
 *                      receiver overrun to, which would leave the
 *                      receiver off for good on the first one, or
 *                      @p xtrim above 0x1F
 */
int dw1000_initialise(dw1000_t *dw);


/**
 * @brief Whether the DW1000 accepts a radio configuration
 *
 * The check @p dw1000_configure() makes before it writes anything, on
 * its own: every field in range, and the fields consistent with one
 * another: a preamble code that goes with the PRF (UM §10.5), and a
 * bit rate and preamble length that Table 32 gives a DRX_TUNE1b value
 * for (64 symbols at 6.8 Mbps, 128 to 1024 at 850 kbps and 6.8 Mbps,
 * above 1024 at 110 kbps; UM §7.2.40.4). No chip,
 * no driver context: a host that has to do something irreversible before
 * configuring (bring the chip up again to change an antenna delay, say)
 * asks here first, rather than keep a second copy of the rules.
 *
 * Says yes or no and not why. To say why to an operator, validate each
 * field with <dw1000/dw1000_validate.h> first; a configuration whose
 * fields all pass there and which this still refuses is refused for the
 * combination.
 *
 * @param radio     radio configuration (NULL is refused)
 *
 * @return true when @p dw1000_configure() would accept @p radio
 */
bool dw1000_radio_is_valid(dw1000_radio_t radio);

/**
 * @brief Configure the DW1000 driver
 *
 * @note  The configuration is validated in every build, not only where
 *        assertions are enabled. Each field indexes a tuning table, so an
 *        out of range value would be an out of range read.
 *
 * @warning On failure the chip is left untouched and @p dw keeps the
 *          configuration it already had (which on a first call is
 *          none at all). Transmitting or receiving after a failed
 *          configure is a programming error.
 *
 * @note  The configuration is copied into @p dw. Calling code keeps no
 *        version of it alive: build one on the stack, pass it, let it
 *        go; it needs neither @p static nor a lifetime beyond the
 *        call. That is why it is copied rather than borrowed, the
 *        driver reading it long afterwards
 *        (@p dw1000_rx_get_power_estimate(),
 *        @p dw1000_rx_power_correction(), and with long frames
 *        @p dw1000_rx_get_frame_info() on every received frame), which
 *        would make the natural spelling (a local in a setup function)
 *        a use after return.
 *
 * @note  The configuration ends on a TRXOFF. A frame received and not
 *        yet reported is dropped with it, with every receive event
 *        standing, as @p dw1000_txrx_off() drops them, and no callback
 *        runs for it: its report would use the new configuration's
 *        constants (the power estimate, the RXPACC adjustment, the
 *        carrier drift). Not from inside a callback, whose pass keeps
 *        its frames, nor double buffered with both buffers held, whose
 *        status clear does not take: those frames are still reported.
 *        A receive error or timeout standing alone is kept for its pass.
 *        One status read.
 *
 * @pre   @p dw1000_initialise() has been called: this function builds on
 *        the SYS_CFG shadow and on DIS_STXP that initialisation set up,
 *        and it caches the TX_FCTRL base that @p dw1000_tx_fctrl()
 *        needs.
 *
 * @param dw        driver context
 * @param radio     radio configuration
 *
 * @retval  0       DW1000 configured
 * @retval -1       Invalid or unsupported radio configuration
 *                  (@p dw1000_radio_is_valid() says false):
 *                  channel not one of 1, 2, 3, 4, 5, 7; unknown bitrate,
 *                  PAC or preamble length; preamble code outside 1..24
 *                  or not matching the PRF (1..8 for 16MHz, 9..24 for
 *                  64MHz); a bit rate and preamble length with no UM
 *                  Table 32 row (64 symbols at 6.8Mbps, 128 to 1024 at
 *                  850kbps and 6.8Mbps, above 1024 at 110kbps); PRF of
 *                  4MHz, which the receiver does not support; or
 *                  @p radio being NULL.
 */
int dw1000_configure(dw1000_t *dw, dw1000_radio_t radio);



/*===========================================================================*/
/* System                                                                    */
/*===========================================================================*/

/**
 * @brief Get system time
 *
 * @param[in]  dw        driver context
 *
 * @return system time (40-bit clock)
 */
static inline uint64_t
dw1000_get_system_time(dw1000_t *dw)
{
    uint64_t sys_time = 0;
    _dw1000_reg_read(dw, DW1000_REG_SYS_TIME, DW1000_OFF_NONE,
		    ((uint8_t *)(&sys_time)) + 0, 5);

    return dw1000_le64_to_cpu(sys_time);
}


/**
 * @brief Read temperature and battery voltage
 *
 * @param dw         driver context
 * @param[out] temp  temperature (in 1/100 °C, signed: can be below 0 °C)
 * @param[out] vbat  battery voltage in mV
 *
 * @note  It writes RF and calibration registers (UM §6.4). It refuses
 *        while a send is pending (@p dw1000_tx_is_pending()), its frame
 *        then waiting for DX_TIME or on the air: a read during a send
 *        has not been measured, and a send is not to be put at risk for
 *        a temperature sample. It refuses while the receiver is up
 *        (SYS_STATE PMSC_STATE RX or RX WAIT): a read then returns VBAT
 *        425 to 650 mV low (the same after 20 or 200 ms of receiver
 *        time) and the temperature 1.7 to 3.4 °C high, an offset that
 *        belongs to the chip. The caller takes the receiver down first
 *        (@p dw1000_txrx_off()).
 *
 * @note  The offset outlasts the receiver: a read soon after it stops
 *        can still be low. On one bench node VBAT read a median 393 mV
 *        low 6 us after the stop and within 100 mV after 205 us; from
 *        1 ms none was off. A value that is to measure the supply or
 *        the die is read at least 1 ms after the receiver stopped
 *        (DW1000.md).
 *
 * @retval true   read, @p temp and @p vbat set
 * @retval false  a send is pending, or the receiver is up: nothing
 *                written to the chip; or the
 *                SAR read failed: both TC_SARL bytes 0x00 (a failed
 *                read per the OSAL) or 0xFF (a bus returning all
 *                ones); or a transfer the port reports failed
 *                (DW1000_SPI_ERROR). @p temp and @p vbat are left as
 *                they were.
 */
bool dw1000_read_temp_vbat(dw1000_t *dw, int16_t *temp, uint16_t *vbat);

#if DW1000_WITH_TEST_FORCE || defined(__DOXYGEN__)
/** @brief PMSC_CTRL0 SYSCLKS at 2: the system clock on the 125 MHz PLL */
#define DW1000_TEST_FORCE_SYS  0x01u
/** @brief PMSC_CTRL0 RXCLKS at 2: the receive clock on the 125 MHz PLL */
#define DW1000_TEST_FORCE_RX   0x02u
/** @brief RF_CONF PLLFEN at 0x7: the clock PLL and the RF PLL on */
#define DW1000_TEST_FORCE_PLL  0x04u
/** @brief RF_CONF LDOFEN at 0x1F: every regulator on */
#define DW1000_TEST_FORCE_LDO  0x08u
/** @brief Every block dw1000_test_force() takes */
#define DW1000_TEST_FORCE_ALL  0x0Fu

/**
 * @brief Hold blocks of the chip on, the idle included
 *        (DW1000_WITH_TEST_FORCE)
 *
 * @details The fields of the blocks in @p force are set to the values
 *          the DW1000_TEST_FORCE_* flags give (UM §7.2.50.1 for
 *          PMSC_CTRL0, §7.2.41.1 for RF_CONF), and those of the others
 *          to 0, the sequencer's; the rest of both registers keeps its
 *          value. 0 gives every block back to the sequencer. The
 *          driver keeps the set: the accumulator read, which returns
 *          the receive clock to the sequencer, puts a forced one back,
 *          and the delayed send's TX clock (Errata TX-1) leaves both
 *          fields alone. A reset gives every block back.
 *
 * @note  Called with the transceiver idle: a block switched under a
 *        frame changes what the frame measures.
 *
 * @param[in]  dw       driver context
 * @param[in]  force    DW1000_TEST_FORCE_* or-ed, 0 for none
 *
 * @retval true   written
 * @retval false  a flag outside DW1000_TEST_FORCE_ALL, or a send is
 *                pending: nothing written
 */
bool dw1000_test_force(dw1000_t *dw, uint8_t force);

/**
 * @brief Read the two registers dw1000_test_force() writes
 *        (DW1000_WITH_TEST_FORCE)
 *
 * @param[in]  dw          driver context
 * @param[out] pmsc_ctrl0  PMSC_CTRL0's octet 0 (SYSCLKS, RXCLKS,
 *                         TXCLKS), or NULL
 * @param[out] rf_conf     RF_CONF's first four octets, or NULL
 */
void dw1000_test_force_read(dw1000_t *dw, uint8_t *pmsc_ctrl0,
			    uint32_t *rf_conf);
#endif


/**
 * @brief Blink a set of LEDs.
 *
 * @note  LEDs need to have been configured @p dw1000_config_t object.
 *
 * @param[in]  dw       driver context
 * @param[in]  leds     leds to blink using a led mask
 */
void dw1000_leds_blink(dw1000_t *dw, uint8_t leds);


/**
 * @brief Set the used EUI64 address.
 *
 * @note  This will be used by the Receive Frame Filtering function.
 *
 * @param[in]  dw       driver context
 * @param[in]  eui64    EUI64 address
 */
static inline
void dw1000_set_eui(dw1000_t *dw, uint64_t eui64)
{
    _dw1000_reg_write64(dw, DW1000_REG_EUI, DW1000_OFF_NONE, eui64);
}


/**
 * @brief Set the used PAN identifier.
 *
 * @note  This will be used by the Receive Frame Filtering function
 *        (UM §7.2.5). PANADR is left at 0 by the chip reset, so with
 *        frame filtering enabled and no PAN id set the DW1000 accepts
 *        only frames addressed to PAN id 0.
 *
 * @param[in]  dw       driver context
 * @param[in]  pan_id   PAN identifier
 */
static inline
void dw1000_set_pan_id(dw1000_t *dw, uint16_t pan_id)
{
    _dw1000_reg_write16(dw, DW1000_REG_PANADR,
			DW1000_OFF_PANADR_PAN_ID, pan_id);
}


/**
 * @brief Get the used PAN identifier.
 *
 * @param[in]  dw       driver context
 *
 * @return PAN identifier
 */
static inline
uint16_t dw1000_get_pan_id(dw1000_t *dw)
{
    return _dw1000_reg_read16(dw, DW1000_REG_PANADR,
			      DW1000_OFF_PANADR_PAN_ID);
}


/**
 * @brief Set the used short (16-bit) address.
 *
 * @note  This will be used by the Receive Frame Filtering function
 *        (UM §7.2.5). SHORT_ADDR is left at 0 by the chip reset, so with
 *        frame filtering enabled and no short address set, unicast data
 *        frames addressed to this node by its short address are rejected
 *        (AFFREJ); only broadcast and EUI-addressed frames get through.
 *
 * @param[in]  dw       driver context
 * @param[in]  addr     short address
 */
static inline
void dw1000_set_short_address(dw1000_t *dw, uint16_t addr)
{
    _dw1000_reg_write16(dw, DW1000_REG_PANADR,
			DW1000_OFF_PANADR_SHORT_ADDR, addr);
}


/**
 * @brief Get the used short (16-bit) address.
 *
 * @param[in]  dw       driver context
 *
 * @return short address
 */
static inline
uint16_t dw1000_get_short_address(dw1000_t *dw)
{
    return _dw1000_reg_read16(dw, DW1000_REG_PANADR,
			      DW1000_OFF_PANADR_SHORT_ADDR);
}


/**
 * @brief Get the used EUI64 address.
 *
 * @note  During DW1000 initialisation or upon waking up from sleep mode,
 *        the value is loaded from OTP memory area, the value will need to
 *        be overwritten later using dw1000_set_eui() if necessary.
 *
 * @param[in]  dw       driver context
 *
 * @return EUI64 address
 */
static inline
uint64_t dw1000_get_eui(dw1000_t *dw)
{
    return _dw1000_reg_read64(dw, DW1000_REG_EUI, DW1000_OFF_NONE);
}




/*===========================================================================*/
/* Interruption handling                                                     */
/*===========================================================================*/

/**
 * @brief Check if an interrupt is pending
 *
 * @param[in]  dw       driver context
 *
 * @return true if an interrupt is pending, false otherwise.
 */
static inline bool
dw1000_pending_interrupt(dw1000_t *dw)
{
    // UM §7.2.17: System Event Status Register
    //  => Status is a 5 bytes register (DW1000_REG_SYS_STATUS),
    //     we will use only the first 4 bytes to access
    return _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE) &
	     DW1000_FLG_SYS_STATUS_IRQS;
}


/**
 * @brief Set interrupt mask.
 *
 * @warning @p dw1000_process_events() only clears the status bits it
 *          reports on: RXFCG and the receive groups, TXFRS and the
 *          transmit group. Unmasking a bit it does not handle (CPLOCK,
 *          GPIOIRQ, TXBERR, RFPLL_LL, CLKPLL_LL, or an intermediate TX
 *          or RX bit without its terminal bit) leaves that bit set
 *          once it is raised, and so leaves the IRQ line asserted for
 *          good (UM §7.2.16). The mask @p dw1000_initialise() installs
 *          never does this; a caller widening it is on its own.
 *
 * @note  The driver keeps the mask it writes and changes that copy; it
 *        never reads SYS_MASK back from the chip, so an SPI read the
 *        bus corrupts cannot widen it. A host that writes SYS_MASK
 *        itself, around the driver, is overwritten at the driver's
 *        next change or restore of the mask.
 *
 * @note  A @p bitmask holding MTXFRS is the host's word on TXFRS: the
 *        driver's own unmask of it for a send whose completion owes a
 *        pass (the transmit wake) is dropped, and the completion leaves
 *        MTXFRS as the host set it. Masked during such a send, the
 *        completion raises no interrupt, and the receiver restart it
 *        owed waits for the next pass.
 *
 * @param dw        driver context
 * @param bitmask   interrupt bitmask
 *                  (from: @p DW1000_FLG_SYS_MASK_*, @p DW1000_MSK_SYS_MASK_*)
 * @param enable    type of operation to perform
 */
void dw1000_interrupt(dw1000_t *dw, uint32_t bitmask, bool enable);


/**
 * @brief Get the interrupt mask the driver installed.
 *
 * @details What @p dw1000_initialise() installed for the registered
 *          callbacks, as changed by @p dw1000_interrupt() since: a host
 *          that masks the interrupts around @p dw1000_process_events()
 *          reads it once rather than spelling a copy of its own. It is
 *          the driver's copy (see @p dw1000_interrupt()): no SPI access.
 *
 * @param[in]  dw       driver context
 *
 * @return the mask (from: @p DW1000_FLG_SYS_MASK_*)
 */
static inline uint32_t
dw1000_interrupt_get_mask(dw1000_t *dw)
{
    return dw->sys_mask;
}


/**
 * @brief To be used for interrupt processing
 *
 * Will perform basic low-level processing of the events and will
 * call the registered event handler (rx_ok, tx_done, rx_timeout, rx_error).
 *
 * In the case of rx_timeout and rx_error, the dw1000 is forcefully returned
 * to the IDLE state. For rx_ok and tx_done, it is left in the programmed
 * next step.
 *
 * @note  This *can't* be used in interrupt handler, due to SPI request
 *
 * @param dw        driver context
 *
 * @retval true     at least one event has been processed
 * @retval false    there was no event to process
 */
bool dw1000_process_events(dw1000_t *dw);



/*===========================================================================*/
/* Operations common to TX/RX                                                */
/*===========================================================================*/

/**
 * @brief Set time for delayed send or received time
 *
 * @note  The device time unit is 1 / (499.2e6 * 128) second
 * @note  The device assignable time unit is 512 (about 8ns),
 *        which means that the 9 lower bits of the given time are ignored.
 *
 * @note  For a delayed *send* this is the RMARKER, the end of the SFD,
 *        not the moment transmission starts. The chip has to be sending
 *        preamble @p dw1000_tx_get_preamble_airtime() before it (about
 *        138 us at a 128 symbol preamble, 4.2 ms at 4096) so a time
 *        less than that ahead of the present cannot be met however
 *        quickly the host follows with @p dw1000_tx_start(). Leave room
 *        for the host's own latency on top: the register writes between
 *        this call and TXSTRT, and the chip's transmit power-up.
 *        @p dw1000_tx_extended_sendv() sizes and checks all of that on
 *        the caller's behalf; a caller driving TXSTRT itself owns it.
 * @note  A delayed *receive* has no such floor (nothing is on the air
 *        before the receiver turns on) only the host latency up to
 *        @p dw1000_rx_start().
 *
 * @param dw        driver context
 * @param time      time for delayed send or received time
 */
void dw1000_txrx_set_time(dw1000_t *dw, uint64_t time);


/**
 * @internal
 * @brief Turn off transceiver, clearing the given event status bits
 *
 * Backs dw1000_txrx_off() and dw1000_txrx_idle(); the event processing
 * calls it directly to drop what the receiver raised without touching
 * what the transmitter did.
 *
 * @param dw        driver context
 * @param clear     event status bits to clear (none when 0)
 */
void _dw1000_txrx_off(dw1000_t *dw, uint32_t clear);

/** _dw1000_trxoff_tail(): SYS_MASK was written 0 before the TRXOFF */
#define _DW1000_TRXOFF_MASKED	0x01
/** _dw1000_trxoff_tail(): double buffered, hold the swinging group */
#define _DW1000_TRXOFF_HOLD	0x02

/**
 * @internal
 * @brief What follows a TRXOFF write
 *
 * The status clear of @p clear, with TXFRB, TXPRS and TXPHS when a send
 * is pending, and what it implies (the double buffer pointers
 * re-aligned, rx_exposed), the state off, the forced TX clock
 * and the transmit wake mask released, and per @p how the swinging
 * group held out of SYS_MASK and SYS_MASK restored. Shared by
 * _dw1000_txrx_off(), the late refusal of a delayed send, and the SFD
 * hotfix of dw1000_configure().
 *
 * @param dw        driver context
 * @param clear     event status bits to clear (none when 0)
 * @param how       _DW1000_TRXOFF_MASKED, _DW1000_TRXOFF_HOLD, or 0
 */
void _dw1000_trxoff_tail(dw1000_t *dw, uint32_t clear, unsigned how);

/**
 * @internal
 * @brief Whether the send in progress never began, clearing it if so
 *
 * @details A TXSTRT is dropped by the chip when written into a receiver
 *          locking onto a preamble (measured), and a delayed send can
 *          be dropped by Errata TX-1. Either leaves the send pending with
 *          no transmit flag ever raised. This looks at the chip: a TX
 *          flag, or PMSC in TX or TX_WAIT, means the send is real. Seen
 *          absent, the send is only suspected, the time noted; seen
 *          absent again past its airtime and a margin, it is dropped:
 *          the transceiver is taken to IDLE, a receiver the start was
 *          dropped into with it and the events kept
 *          (_dw1000_txrx_off()), the tx_dropped callback runs, and
 *          true is returned. No SPI on a send that is where it should be
 *          beyond the status word the caller already has. The times are
 *          the host clock's with DW1000_HOST_CLOCK, read with no SPI;
 *          the chip's system time without, read once per look.
 *
 * @param[in]  dw       driver context
 * @param[in]  status   SYS_STATUS, as just read
 * @return true when a dropped send was cleared
 */
bool _dw1000_tx_dropped(dw1000_t *dw, uint32_t status);

/**
 * @internal
 * @brief Book a completion the chip shows, without reporting it
 *
 * @details What the TXFRS branch of dw1000_process_events() records
 *          about a finished send, minus the callback: the transmitter
 *          is free, the forced TX clock released, and a WAIT4RESP send
 *          has left the receiver up, double buffered with the swinging
 *          group unmasked again. For a send that is over and
 *          unreported when the host sends again, which consumes it.
 *
 * @param[in]  dw       driver context
 */
void _dw1000_tx_release(dw1000_t *dw);

/**
 * @internal
 * @brief Whether a send is still on the air, settling one that is not
 *
 * @details The question every operation that needs the transmitter asks
 *          before it goes on. A free transmitter costs no SPI. A pending
 *          send is asked of the chip, one read of SYS_STATUS: a
 *          completion standing there is over and taken over unreported
 *          (_dw1000_tx_release()), a send with no flag may never have
 *          begun (_dw1000_tx_dropped()), and only a frame on the air
 *          answers true.
 *
 * @param[in]  dw       driver context
 * @return true when a frame is on the air or waiting for its DX_TIME
 */
bool _dw1000_tx_on_air(dw1000_t *dw);

/**
 * @internal
 * @brief  Return the transmitter clock to sequencing if this driver
 *         forced it on for a delayed send (Errata 1.4 §3.1, TX-1)
 *
 * @details Nothing when the clock is not forced. Called where a send is
 *          over: the TXFRS branch of dw1000_process_events(), and
 *          dw1000_tx_clear_status_done() for a host that polls.
 *
 * @param[in]  dw       driver context
 */
void _dw1000_tx_clock_release(dw1000_t *dw);

/**
 * @internal
 * @brief  Mask TXFRS again if this driver unmasked it for a receiver
 *         restart owed at a send's completion
 *
 * @details Nothing when the driver did not unmask it, so that a mask the
 *          host set itself is left as it is. Called where the send it
 *          was unmasked for is over, beside _dw1000_tx_clock_release():
 *          left unmasked, every later completion raises the interrupt
 *          of a host that asked for none.
 *
 * @param[in]  dw       driver context
 */
void _dw1000_tx_wake_release(dw1000_t *dw);

/**
 * @internal
 * @brief What a send's completion owes the chip
 *
 * The TX group of SYS_STATUS cleared (one write), the TX clock forced
 * on for a delayed send released (_dw1000_tx_clock_release()), and the
 * transmit wake mask (_dw1000_tx_wake_release()). The state is booked
 * by the caller: the TXFRS branch of dw1000_process_events(), and a
 * polling host's dw1000_tx_clear_status_done().
 *
 * @param dw        driver context
 */
void _dw1000_tx_complete(dw1000_t *dw);

/**
 * @internal
 * @brief  Double buffered: unmask the swinging group, the receiver up
 *
 * @details Nothing unless the group is held out of SYS_MASK
 *          (dw->rx_irq_held); one SYS_MASK write otherwise. Called after
 *          a receiver enable: the driver's own RXENAB, or WAIT4RESP's,
 *          where the send's completion is taken (the pass of
 *          dw1000_process_events(), dw1000_tx_clear_status_done()).
 *
 * @param[in]  dw       driver context
 */
void _dw1000_rx_irq_release(dw1000_t *dw);

/**
 * @internal
 * @brief Force the transmitter clock on, or return it to sequencing
 *        (Errata 1.4 3.1, TX-1; the definition says why)
 *
 * @param[in]  dw       driver context
 * @param[in]  force    true to force the clock on, false to release it
 */
void _dw1000_tx_clock_force(dw1000_t *dw, bool force);

/**
 * @internal
 * @brief Reset the DW1000 receiver
 *
 * @note  UM §4.1.6 asks for it after a receive error or timeout, or the
 *        next frame's timestamp may be wrong. Called by
 *        dw1000_process_events() and, for a host that polls,
 *        dw1000_rx_clear_status_done().
 *
 * @param[in]  dw       driver context
 */
void _dw1000_rx_reset(dw1000_t *dw);

/**
 * @internal
 * @brief Apply the UM 4.1.6 receiver reset to a receiver that is up
 *
 * @details For the completion of a send expecting a response, the
 *          receiver WAIT4RESP put up with a reset owed: the completion's
 *          pass, and a polling host's dw1000_tx_clear_status_done();
 *          and for the one RXAUTR enabled again after a failure
 *          (dw1000_rx_clear_status_done()). Taken down with a TRXOFF that
 *          keeps the events, reset and enabled again, as
 *          dw1000_rx_start() does over a listening receiver; the state
 *          is RX again, RX_W4R when it was. Three SPI writes for the
 *          TRXOFF, two for the reset, then the enable. SYS_STATUS is
 *          read once the receiver is off: when a frame, an error or a
 *          timeout landed after the caller's own read, or a frame is
 *          held (the start's own test), the receiver is left off, the
 *          state IDLE and the reset owed.
 *
 * @param[in]  dw       driver context, the state RX or RX_W4R
 *
 * @return false when the receiver was left off
 */
bool _dw1000_rx_reset_up(dw1000_t *dw);

/**
 * @internal
 * @brief Double buffered: release the buffer a polling host has read
 *
 * @details For dw1000_rx_clear_status_done() after a good frame: no pass
 *          follows to toggle the host onto the other buffer. The receive
 *          events are cleared inside the masked window UM §4.3.4 asks
 *          for, RXDFR, RXFCG and LDEDONE left out where the pass leaves
 *          them out (the receiver up under RXAUTR, or both buffers
 *          held), then HRBPT is issued, unless RXOVRR stands: the toggle
 *          would clear it, and the overrun is recovered instead
 *          (_dw1000_rx_overrun_recover()). The chip's stale record
 *          (RXFCG with the pointers aligned and no detect bit) is no
 *          frame: its flags are cleared, nothing toggled.
 *
 * @param[in]  dw       driver context
 * @param[in]  status   the SYS_STATUS word read, RXFCG set
 */
void _dw1000_rx_release_polled(dw1000_t *dw, uint32_t status);

/**
 * @internal
 * @brief Double buffered: recover an overrun (RXOVRR)
 *
 * @details UM §4.3.3/§4.3.5, for dw1000_process_events() and a polling
 *          host's dw1000_rx_clear_status_done(): both buffers dropped,
 *          the receiver taken down and reset (owed to the next start
 *          over a send on the air), HRBPT and the buffer pointers
 *          realigned, then rx_error with @p status. The state is IDLE;
 *          the caller puts back a receiver the host wants.
 *
 * @param[in]  dw       driver context
 * @param[in]  status   the SYS_STATUS word read, RXOVRR set
 */
void _dw1000_rx_overrun_recover(dw1000_t *dw, uint32_t status);

/**
 * @internal
 * @brief Read the carrier recovery integrator off the chip
 *
 * @param[in]  dw       driver context
 *
 * @return the 21-bit integrator, sign-extended
 */
int32_t _dw1000_rx_read_car_int(dw1000_t *dw);

/**
 * @internal
 * @brief The read a delayed send's DX_TIME was computed from
 */
typedef struct dw1000_tx_dated {
    uint64_t      time;     // System time, as read
    uint64_t      dx;       // DX_TIME, as set from it
#if DW1000_HOST_CLOCK
    dw1000_time_t host;     // dw1000_now(), read just after it
#endif
} dw1000_tx_dated_t;

/**
 * @internal
 * @brief Put back a receiver the host wants and no pass is due to
 *        bring up
 *
 * @details For a call that leaves the transceiver idle with no
 *          completion to come: a refused send, a delayed start
 *          cancelled as too late, dw1000_configure(), a polling host's
 *          dw1000_tx_clear_status_done() and
 *          dw1000_rx_clear_status_done(). Outside a pass, with the
 *          receiver the state has up still listening (WAIT4RESP's),
 *          a recorded start is spent, as the completion's pass spends
 *          it. Then nothing unless the state is IDLE with dw->rx_want
 *          set; nothing inside a pass, which makes the enable itself
 *          after its callbacks, unless @p own double buffered, and not
 *          then with both buffers held; nothing single buffered over a
 *          frame not yet reported. One status read where one of those
 *          tests needs it, then the enable.
 *          A delayed start recorded over a send and found late is
 *          reported through rx_error, HPDWARN alone.
 *
 * @param[in]  dw       driver context
 * @param[in]  own      the caller took down itself a receiver that
 *                      was up: under rx_keep_on, double buffered, it is
 *                      put back inside a pass too
 */
void _dw1000_rx_restore(dw1000_t *dw, bool own);

/**
 * @internal
 * @brief The receive events a TRXOFF of dw1000_configure() drops
 *
 * @details Called right after the TRXOFF, the receiver off and nothing
 *          more landing. A frame received and not yet reported
 *          (RXFCG, not the double buffer's stale record) would be
 *          reported with the new configuration's constants (the PRF's
 *          constant A, the RXPACC adjustment, the carrier drift): every
 *          receive event is then dropped with it, as dw1000_txrx_off()
 *          drops them. None inside a pass, whose frame is the host's
 *          to read. One status read, outside a pass.
 *
 *          A CRC error left standing instead, double buffered under
 *          the swinging group held out of the mask, has the group
 *          unmasked, so that its pass comes and the restore after the
 *          TRXOFF waits for it rather than enabling over it.
 *
 * @param[in]  dw       driver context
 *
 * @return the status bits for _dw1000_trxoff_tail() to clear, or 0
 */
uint32_t _dw1000_rx_configure_drops(dw1000_t *dw);

/**
 * @internal
 * @brief dw1000_tx_start(), with the start of a delayed send's wait
 *
 * @details For a caller that computed DX_TIME from a system time it read
 *          just before: that read dates the wait for the dropped-send
 *          check, in place of one more read after the command, and
 *          DX_TIME is taken from it rather than read back.
 *
 * @param[in]  dw       driver context
 * @param[in]  tx_mode  as for @p dw1000_tx_start()
 * @param[in]  armed    the read made before DX_TIME was set, or NULL
 *                      to read the system time and DX_TIME once the
 *                      send is accepted
 *
 * @return as @p dw1000_tx_start()
 */
int _dw1000_tx_start(dw1000_t *dw, int tx_mode,
		     const dw1000_tx_dated_t *armed);

/**
 * @internal
 * @brief An immediate send's start, its idle's TRXOFF written with it
 *
 * @details The TRXOFF dw1000_txrx_idle() would write, written right
 *          before the TXSTRT, no SPI access between the two: a receiver
 *          up listens until the transmitter starts. TX_FCTRL and
 *          TX_BUFFER are the caller's, written before, with the
 *          receiver running (UM 2.12 §3.5.2, p. 30). After the TXSTRT,
 *          what the idle's TRXOFF tail does: double buffered, one
 *          SYS_STATUS read for the swinging group's hold; then one
 *          SYS_MASK write, from the driver's copy.
 *
 * @pre   Immediate, the TX clock not forced, no transmit wake standing,
 *        no send pending (_dw1000_tx_on_air() said so).
 *
 * @param[in]  dw       driver context
 * @param[in]  tx_mode  as for @p dw1000_tx_start(), without
 *                      @p DW1000_TX_DELAYED_START
 *
 * @return 0
 */
int _dw1000_tx_start_off(dw1000_t *dw, int tx_mode);


/**
 * @brief Turn off transceiver, dropping the pending events
 *
 * The transceiver returns to IDLE and every event the transmitter or the
 * receiver had raised is cleared, whether it has been reported or not.
 * That is what makes it the right call for shutting the radio down or
 * abandoning an operation; when the pending events still matter, use
 * dw1000_txrx_idle().
 *
 * @param dw        driver context
 */
/** dw1000_txrx_stop(): leave the pending event status in place */
#define DW1000_TXRX_KEEP_EVENTS         (1 << 0)

/**
 * @brief Stop the transceiver
 *
 * The transceiver returns to IDLE, a send or a reception in progress
 * abandoned. Every event the transmitter or the receiver had raised goes
 * with it, reported or not, unless @p DW1000_TXRX_KEEP_EVENTS is among
 * @p flags. dw1000_txrx_off() and dw1000_txrx_idle() are the two
 * settings of that flag by name.
 *
 * @param dw        driver context
 * @param flags     0, or @p DW1000_TXRX_KEEP_EVENTS
 */
static inline void
dw1000_txrx_stop(dw1000_t *dw, int flags)
{
    if (! (flags & DW1000_TXRX_KEEP_EVENTS)) {
	// rx_keep_on: the host stops listening, and a start it recorded
	// over a send goes with it
	dw->rx_want      = DW1000_RX_WANT_NONE;
	dw->rx_want_mode = DW1000_RX_IMMEDIATE;
    }
    _dw1000_txrx_off(dw, (flags & DW1000_TXRX_KEEP_EVENTS) ? 0 :
			 (DW1000_MSK_SYS_STATUS_ALL_TX     |
			  DW1000_MSK_SYS_STATUS_ALL_RX_ERR |
			  DW1000_MSK_SYS_STATUS_ALL_RX_TO  |
			  DW1000_MSK_SYS_STATUS_ALL_RX_GOOD));
}

static inline void
dw1000_txrx_off(dw1000_t *dw)
{
    dw1000_txrx_stop(dw, 0);
}


/**
 * @brief Turn off transceiver, keeping the pending events
 *
 * The transceiver returns to IDLE, leaving the event status untouched:
 * a frame the receiver has already reported, or a transmission that has
 * just completed, is still there to be processed.
 *
 * Under rx_keep_on the receiver is not enabled again by this call, which
 * is how a host stops it before a send: it stays down until the next
 * dw1000_process_events() ends, or until a call that puts it back
 * returns (a refused send, dw1000_configure()). A host that idles and
 * then makes no such call enables it with dw1000_rx_start().
 *
 * @param dw        driver context
 */
static inline void
dw1000_txrx_idle(dw1000_t *dw)
{
    dw1000_txrx_stop(dw, DW1000_TXRX_KEEP_EVENTS);
}



/*===========================================================================*/
/* Transmission (TX)                                                         */
/*===========================================================================*/

/**
 * @brief Set the delay to automatically active reception after a transmission.
 *
 * @param [in]  dw      driver context
 * @param [in]  delay   delay in "UWB microsecond" units
 *                       (between 0 .. @p DW1000_MAX_TX_RX_ACTIVATION_DELAY)
 */
void dw1000_tx_set_rx_activation_delay(dw1000_t *dw, uint32_t delay);

/**
 * @brief Read the TX_POWER register back from the chip
 *
 * The applied transmit power: what @p DW1000_TX_POWER_AUTO resolved to
 * out of the calibration table, or what a manual setting was clamped and
 * encoded to. @p dw1000_tx_power_to_05db() decodes it.
 *
 * It is read from the chip rather than from @p dw->tx_power, the word the
 * driver last wrote, but do not read more into that than it carries.
 * TX_POWER is a plain read/write register with no status field, so it
 * returns what was written; and dw1000_configure() clamps, encodes and
 * resolves the automatic setting before caching, so the cache is already
 * the applied value and not the request. The chip is not a second opinion
 * here.
 *
 * What the read adds over the cache is one thing only: it is what would
 * notice the chip having reset since it was configured. The identity
 * check in dw1000_initialise() would not, a reset chip reporting the same
 * DEV_ID with every configuration register back at its default. Anything
 * else it could catch, a write that never landed or a chip that never
 * left reset, that identity check catches already and for every register.
 *
 * And it is a one field proxy even for that. A chip that reset has also
 * lost the channel, the PRF and the antenna delays, each of which
 * invalidates a measurement at least as thoroughly. A caller that needs
 * to know the chip still holds its configuration wants all of them
 * checked, not this one.
 *
 * @param dw   driver context
 * @return     the TX_POWER word (UM 2.18 7.2.31)
 */
uint32_t dw1000_tx_get_power(dw1000_t *dw);

/**
 * @brief Decode a TX_POWER word to half-dB steps
 *
 * The exact inverse of the encoding _dw1000_radio_tuning() applies: a
 * 3-bit coarse (DA gain) field holding (6 - coarse) and a 5-bit fine
 * (mixer gain) field, for 61 half-dB steps over 30.5 dB.
 *
 * Being the exact inverse, it cannot detect an error in that encoding:
 * a wrong encoder round-trips cleanly through this. It exists so that a
 * consumer needs no second copy of the field layout.
 *
 * A coarse field of 111 is the output turned off (UM 7.2.31.1), which has
 * no half-dB step: it decodes to UINT8_MAX, outside the 0 .. 61 range, so
 * a caller must test for it before scaling the result.
 *
 * Pure: it touches no chip, so it decodes a word from anywhere.
 *
 * @param txpower  a TX_POWER word
 * @return         applied power in half-dB steps, 0 .. 61, or UINT8_MAX
 *                 when the output is off
 */
uint8_t dw1000_tx_power_to_05db(uint32_t txpower);


/**
 * @brief Largest frame the chip can carry, CRC included
 *
 * @details 127 in standard mode, and 1023 only when the build has
 *          proprietary long frames AND the radio is configured for them
 *          (UM §7.2.10, §3.4). Both conditions, which is why this is a
 *          run time value and not @p DW1000_FRAME_MAXSIZE.
 *
 * @note  This is the whole frame. With the CRC appended automatically
 *        (that is, without @p DW1000_TX_NO_AUTO_CRC) the largest payload
 *        a caller may pass to the send functions is this less
 *        @p DW1000_CRC_LENGTH.
 *
 * @param[in]  dw       driver context
 *
 * @return the maximum frame length, in bytes
 */
static inline size_t
dw1000_tx_get_frame_maxsize(dw1000_t *dw)
{
#if DW1000_WITH_PROPRIETARY_LONG_FRAME
    if (dw->radio.proprietary.long_frames)
	return DW1000_FRAME_MAXSIZE;
#else
    (void)dw;
#endif
    return 127;
}


/**
 * @brief Set context for sending frame
 *
 * @details The length, is the total length of the frame (including
 *          the 2-byte CRC)
 *
 * @note In standard mode length can be up to 127 bytes,
 *       in proprietary long-frame-mode length can be up to 1023 bytes
 *       (@p dw1000_tx_get_frame_maxsize()): the standard PHR cannot
 *       carry more than 127 (UM §7.2.10, §3.4). A longer length is
 *       refused, and nothing is written; so is an offset past the
 *       10-bit TXBOFFS field (1023).
 *
 * @pre   @p dw1000_configure() has been called: the preamble, PRF and
 *        bitrate it cached in the TX_FCTRL base are written out again
 *        by this function.
 *
 * @param dw        driver context
 * @param length    frame length
 * @param offset    frame offset in DW TX buffer
 * @param tx_mode   use DW1000_TX_RANGING flag, to indicate a ranging frame
 *
 * @retval  0        TX_FCTRL written
 * @retval <0        Refused, TX_FCTRL left as it was:
 *                   @p DW1000_TX_ERR_FRAME_SIZE when @p length is past
 *                   @p dw1000_tx_get_frame_maxsize(), or @p offset past
 *                   what TXBOFFS holds (1023)
 */
int dw1000_tx_fctrl(dw1000_t *dw, size_t length, size_t offset, int tx_mode);

/**
 * @brief Write data to the DW TX buffer
 *
 * @note  DW TX buffer is 1024 bytes (UM §7.2.11).
 * @note  Data outside buffer will be silently discarded
 * @warning Errata 1.4 §3.2 (RX-1): writing here past index 127 and then
 *        issuing a send, while a double buffered frame sits unread in
 *        the second receive buffer, corrupts that frame's 129th octet.
 *        This function does NOT enforce it, having no way to refuse: it
 *        returns void, and it cannot know a send will follow. The send
 *        functions of <dw1000/dw1000_send.h> do refuse it. A caller
 *        driving the transmitter by hand, through this and
 *        @p dw1000_tx_fctrl() and @p dw1000_tx_start(), owns the
 *        constraint itself. It cannot arise without proprietary long
 *        frames, @p dw1000_tx_get_frame_maxsize() being 127 otherwise.
 *
 * @param dw        driver context
 * @param data      data to write
 * @param length    length of the data being written to buffer
 * @param offset    offset to write data to
 */
void dw1000_tx_write_frame_data(dw1000_t *dw,
				uint8_t *data, size_t length, size_t offset);


/**
 * @brief Start transmitting a frame
 *
 * @note   Data and frame context should have already been set by
 *         @p dw1000_tx_data and @p dw1000_tx_fctrl
 *
 * @note   If using @p DW1000_TX_DELAYED_START, the transmission time
 *         should have been previously set using @p dw1000_txrx_set_time
 * @note   This does not check that the programmed time is far enough ahead:
 *         doing so would cost a SYS_TIME read on the critical path.
 *         @p dw1000_txrx_set_time() says what "far enough" means; a time
 *         that is not comes back as HPDWARN, and returns -1.
 * @warning The transceiver must be IDLE, which this function does not
 *         reach itself. A completion standing over a previous send is
 *         consumed here, but one of a send made with
 *         @p DW1000_TX_RESPONSE_EXPECTED leaves the receiver WAIT4RESP
 *         put up listening, and a start written into a listening
 *         receiver is dropped by the chip: it is found out later and
 *         reported through tx_dropped. Idle the transceiver first
 *         (@p dw1000_txrx_idle()); the completion it keeps is consumed
 *         here all the same.
 *
 * @param dw         driver context
 * @param tx_mode    a set of the following flags are supported:
 *                   DW1000_TX_DELAYED_START, DW1000_TX_RESPONSE_EXPECTED,
 *                   DW1000_TX_NO_AUTO_CRC
 *
 * @retval  0        Transmission started
 * @retval <0        Refused; one of @ref TxError.
 *                   @p DW1000_TX_ERR_BUSY when a previous transmission
 *                   is still on the air (one that is over is consumed
 *                   here, one that never began is cleared first, its
 *                   tx_dropped callback run), and, with
 *                   @p DW1000_TX_DELAYED_START,
 *                   @p DW1000_TX_ERR_TOO_LATE when the chip found the
 *                   programmed time already past. The send is
 *                   cancelled, and outside an event pass a receiver
 *                   the host wants (rx_keep_on, or a start recorded
 *                   over a send) is enabled before the return: idle
 *                   the transceiver again before another start.
 */
int dw1000_tx_start(dw1000_t *dw, int tx_mode);



/**
 * @brief Check if currently expecting response.
 *
 * Following a transmitted frame with the @p DW1000_TX_RESPONSE_EXPECTED
 * flag set, the receiver will automatically turn on, so it won't be
 * necessary to explicitely turn it on.
 *
 * @param[in]  dw       driver context
 *
 * @retval true		Frame was sent with @p DW1000_TX_RESPONSE_EXPECTED
 *                      and no response received so far.
 * @retval false	Otherwise
 */
static inline bool
dw1000_tx_is_expecting_response(dw1000_t *dw) {
    return _dw1000_w4r(dw);
}


/**
 * @brief Check the status of TX done (ie: TXFRS flag)
 *
 * @details Everything that specified that the transmission is ended.
 *
 * @param[in]  dw       driver context
 */
static inline uint32_t dw1000_tx_is_status_done(dw1000_t *dw)
{
    // UM §7.2.17: System Event Status Register
    //  => Status is a 5 bytes register (DW1000_REG_SYS_STATUS),
    //     we will use only the first 4 bytes to access
    //     DW1000_FLG_SYS_STATUS_TXFRS (7)
    return _dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE) &
	DW1000_FLG_SYS_STATUS_TXFRS;
}


/**
 * @brief Clear/Acknowledge the TX done event (ie: TXFRS flag)
 *
 * @param dw        driver context
 */
static inline void
dw1000_tx_clear_status_done(dw1000_t *dw)
{
    // Acknowledging the completion is what releases the transmitter for
    // the next frame, for a host that polls instead of calling
    // dw1000_process_events(). Without this a polling host would see
    // every send after its first refused.
    _dw1000_state_tx_taken(dw);

    // What the completion owes the chip, as the TXFRS branch of
    // dw1000_process_events() pays it: the TX events cleared, all of
    // them (a TXFRB left standing would hide the next dropped send, and
    // every send after it would be refused DW1000_TX_ERR_BUSY), the TX
    // clock a delayed send forced on released, the transmit wake mask
    // too, or a polling host keeps them after the send is over.
    _dw1000_tx_complete(dw);

    // A receiver reset owed from an error handled over this send (UM
    // §4.1.6): the receiver WAIT4RESP put up listens without it, and no
    // pass has taken this completion to apply it. One status read, paid
    // only where the reset is owed: not once that receiver has stopped
    // on a frame, an error or a timeout, the enable being written over
    // the frame single buffered; the reset then stays owed to the next
    // start. One that lands after this read, before the TRXOFF, is
    // found by a second read with the receiver off, and spared the same
    // way (_dw1000_rx_reset_up()): the receiver is left off, the state
    // IDLE.
    if (dw->rx_reset_due && (dw->state == DW1000_STATE_RX_W4R) &&
	! (_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE) &
	   (DW1000_FLG_SYS_STATUS_RXFCG | DW1000_MSK_SYS_STATUS_ALL_RX_ERR |
	    DW1000_MSK_SYS_STATUS_ALL_RX_TO)))
	(void)_dw1000_rx_reset_up(dw);

    // The receiver WAIT4RESP put up is the chip's own enable, and no
    // pass has taken this completion: the swinging group held out of
    // the mask is unmasked here, or the response raises no line
    if (dw->state == DW1000_STATE_RX_W4R)
	_dw1000_rx_irq_release(dw);

    // The send is over for a polling host here, and no pass follows: a
    // receiver the policy keeps on, or a start recorded over the send,
    // is put back now, as the completion's pass would have
    _dw1000_rx_restore(dw, false);
}


/**
 * @brief Get the airtime preceding the RMARKER (Ton)
 *
 * @details The preamble and SFD of a frame are transmitted before the
 *          RMARKER, which is what a delayed send programs through
 *          @p dw1000_txrx_set_time(). The chip must therefore already be
 *          transmitting this much earlier than the programmed time
 *          (APS022 §5.4), so a delayed send commanded with a shorter
 *          lead than this cannot be honoured, whatever the host does.
 *
 * @note   Depends only on the preamble length, the SFD length and the
 *         PRF, so it changes with @p dw1000_configure() and not from
 *         frame to frame. Reads 0 before the first configuration.
 * @note   About 138 us at a 128 symbol preamble, 1.05 ms at 1024 and
 *         4.2 ms at 4096: a lead chosen without it is only safe for
 *         short preambles.
 *
 * @param[in]  dw        driver context
 *
 * @return airtime of the preamble and SFD, in @p DW1000_TIME_CLOCK_HZ
 *         ticks, as a lead time to compare or add to a delay
 */
static inline uint32_t dw1000_tx_get_preamble_airtime(dw1000_t *dw)
{
    return dw->tx_ton;
}

/**
 * @brief Get the airtime of a whole frame
 *
 * @details From the first preamble symbol to the last data bit: the
 *          preamble and SFD (@p dw1000_tx_get_preamble_airtime()), the
 *          PHY header, and the data with its Reed-Solomon parity, at
 *          the bit rate configured. Two sends closer together than this
 *          overlap, and the second is refused while the first is on the
 *          air. The count is not saturated: a long frame at 110 kbps
 *          is past what 32 bits of ticks hold (2^32 ticks, about
 *          67 ms; 1023 octets take about 77 ms).
 *
 * @note   The PHY header is counted as 21 bits, as UM 2.12 figure 10
 *         draws it; §10.4 counts 19. The longer is taken: the figure is
 *         a bound on how long the transmitter is busy.
 *
 * @param[in]  dw        driver context, its radio configured
 * @param[in]  length    frame length as the PHY header carries it, the
 *                       CRC included
 *
 * @return airtime of the frame, in @p DW1000_TIME_CLOCK_HZ ticks, as a
 *         uint64_t; a caller storing it in a uint32_t still compiles,
 *         and truncates the airtime of a frame longer than 67 ms
 */
uint64_t dw1000_tx_get_frame_airtime(dw1000_t *dw, size_t length);

/**
 * @brief Get how many completions a send took over unreported
 *
 * @details A send, or a dw1000_rx_start(), made while the previous
 *          send's completion stands unprocessed (TXFRS set, no
 *          dw1000_process_events() since) takes the transmitter over:
 *          the previous frame went out, and no tx_done is called for
 *          it. This counts those, since
 *          dw1000_initialise(), so that a host counting its tx_done
 *          calls can add them back: the two together are the frames
 *          that went out.
 *
 * @param[in]  dw        driver context
 *
 * @return the count, wrapping at 2^32
 */
uint32_t dw1000_tx_get_consumed(dw1000_t *dw);

/**
 * @brief Whether a send is pending
 *
 * @details From a send the chip accepted until the driver has seen it
 *          over: its completion reported or taken over by the next
 *          send, the send found dropped, or the transmitter stopped.
 *          Meanwhile the frame may be waiting for DX_TIME or on the
 *          air. Read under whatever guards the driver's other calls.
 *
 * @note  It reads the driver's record, not the chip, and the record
 *        ends only when the driver next sights the send: a send,
 *        @p dw1000_rx_start() or @p dw1000_process_events(). A dropped
 *        send raises no interrupt, and a completion raises one only
 *        with a @p tx_done callback, so a host that polls this with no
 *        other traffic calls @p dw1000_process_events() to have the
 *        send sighted.
 *
 * @param[in]  dw        driver context
 *
 * @return true while a send is pending
 */
static inline bool dw1000_tx_is_pending(const dw1000_t *dw)
{
    return _dw1000_tx_pending(dw);
}


/**
 * @brief Get frame transmission time
 *
 * @param[in]  dw        driver context
 *
 * @return RMARKER transmission time (40-bit clock)
 */
static inline uint64_t dw1000_tx_get_rmarker_time(dw1000_t *dw)
{
    uint64_t tx_time = 0;
    _dw1000_reg_read(dw, DW1000_REG_TX_TIME, DW1000_OFF_TX_TIME_TX_STAMP,
		    ((uint8_t *)(&tx_time)), 5);
    return dw1000_le64_to_cpu(tx_time);
}



/*===========================================================================*/
/* Reception (RX)                                                            */
/*===========================================================================*/

/**
 * @brief Set timeout value for preamble detection
 *
 * @note  This is not a hard deadline. UM 2.18 §7.2.40.9: "during the PTO
 *        timeout period occasionally in certain circumstances preamble
 *        may be detected and not confirmed. In this case the PTO
 *        countdown will be suspended (delaying the timeout) for a
 *        minimum of 1 PAC + 32 symbol times, but perhaps longer if
 *        preamble detections continue." The manual therefore advises
 *        backing it with the SFD timeout (@p dw1000_radio_t::sfd_timeout,
 *        set at configuration) and the frame wait timeout
 *        (@p dw1000_rx_set_timeout()), both of which do bound the wait.
 *
 * @param[in] dw        driver context
 * @param[in] timeout   timeout (0..65535) is expressed in PAC-size unit,
 *                      a value of 0 disable the timeout.
 */
static inline void
dw1000_rx_set_timeout_preamble(dw1000_t *dw, uint16_t timeout)
{
    _dw1000_reg_write16(dw, DW1000_REG_DRX_CONF, DW1000_OFF_DRX_PRETOC, timeout);
}


/**
 * @brief Set the reception timeout for the full frame
 *
 * @details The timeout value need to take in consideration the
 *          delay before transmission and the transmission time of
 *          the whole frame.
 *
 * @pre    The DW1000 is in IDLE state: UM §7.2.14 requires RX_FWTO to
 *         be written only while the receiver is off.
 *
 * @param [in] dw       driver context
 * @param [in] timeout  timeout in "UWB microsencond" units (between 0..65535),
 *                       a value of 0 disable the timeout
 */
void dw1000_rx_set_timeout(dw1000_t *dw, uint16_t timeout);


/**
 * @brief Enable/Disable frame filtering
 *
 * @param[in] dw        driver context
 * @param[in] bitmask   enabling filtering: DW1000_FF_DISABLED
 *                      or a combination of
 *      DW1000_FF_COORDINATOR    frames with no destination address
 *      DW1000_FF_BEACON         beacon frames
 *      DW1000_FF_DATA           data frames
 *      DW1000_FF_ACK            ack frames
 *      DW1000_FF_MAC            mac control frames
 *      DW1000_FF_RESERVED       reserved frame types
 *      DW1000_FF_TYPE_4         type-4 frames
 *      DW1000_FF_TYPE_5         type-5 frames
 */
void dw1000_rx_set_frame_filtering(dw1000_t *dw, uint16_t bitmask);

/**
 * @brief Enable/Disable automatic acknowledgement (AUTOACK)
 *
 * @details Sets or clears SYS_CFG's AUTOACK (UM §7.2.6) in the chip and
 *          in the driver's copy of SYS_CFG, which the driver tests and
 *          which its other SYS_CFG writers (@p dw1000_rx_set_timeout(),
 *          @p dw1000_configure()) write back whole. SYS_CFG is the
 *          driver's, as SYS_MASK is (@p dw1000_interrupt()): an AUTOACK
 *          a host writes to the chip itself is cleared by the next of
 *          those writes, and not seen by the driver until then. UM §5.3:
 *          an acknowledgement is sent only with frame filtering on
 *          (@p dw1000_rx_set_frame_filtering()).
 *
 * @param[in] dw        driver context
 * @param[in] enable    true to set AUTOACK, false to clear it
 */
void dw1000_rx_set_autoack(dw1000_t *dw, bool enable);



/**
 * @brief Start receiving
 *
 * @pre   With @p DW1000_RX_DELAYED_START, the reception time has been
 *        programmed with @p dw1000_txrx_set_time() (DX_TIME, UM §3.3):
 *        this function only arms RXDLYE, it does not set the time.
 *
 * @param dw        driver context
 * @param rx_mode   Receiving mode
 *                   - @p DW1000_RX_IDLE_ON_DELAY_ERROR
 *                   - @p DW1000_RX_DELAYED_START
 * @retval  1        Reception started, but delayed start was not
 *                   respected.
 * @retval  0        Reception started; or, with a transmission on the
 *                   air, recorded: the receiver comes up at the
 *                   completion's dw1000_process_events(), nothing
 *                   written now, whatever the policy. A recorded
 *                   @p DW1000_RX_DELAYED_START keeps its mode and the
 *                   DX_TIME it found, written back for that enable: the
 *                   receiver waits for that time. Should it have passed
 *                   by then, the delayed-start error is handled as here
 *                   (an immediate start, or none with
 *                   @p DW1000_RX_IDLE_ON_DELAY_ERROR), this call having
 *                   returned already, and the pass reports it through
 *                   the rx_error callback, its status
 *                   @p DW1000_FLG_SYS_STATUS_HPDWARN with no receive
 *                   error bit. Without an rx_error callback nothing
 *                   reports it. Recorded the same way single buffered
 *                   over a frame landed and not yet reported, which the
 *                   enable would receive over, and in both modes over a
 *                   receive error or timeout not yet reported, its
 *                   interrupt unmasked, whose pass would turn the
 *                   receiver off: the receiver comes up at the end of
 *                   the dw1000_process_events() that reports the event.
 *                   One SYS_STATUS read there, paid while the receiver
 *                   has been up since the last frame reported
 *                   (single buffered) or the last dw1000_txrx_off().
 *                   Over a receiver already listening (that read
 *                   clean, then PMSC_STATE RX or RX WAIT, one SYS_STATE
 *                   read) nothing is written: an RXENAB would clear a
 *                   frame, an error or a timeout landing after the
 *                   read. Unless the start must turn it on afresh (a
 *                   delayed start, one written before, RXWTOE set, a
 *                   receiver reset owed): then it is taken down first,
 *                   which cuts a reception in progress, the status read
 *                   again, and an event found is left to its pass as
 *                   above.
 * @retval <0        Refused, one of @ref RxError:
 *                   @p DW1000_RX_ERR_TOO_LATE when
 *                   @p DW1000_RX_DELAYED_START and
 *                   @p DW1000_RX_IDLE_ON_DELAY_ERROR are both set and
 *                   the programmed time had passed.
 */
int dw1000_rx_start(dw1000_t *dw, int8_t rx_mode);


/**
 * @brief Get frame length and ranging flag
 *
 * @param[in]  dw        driver context
 * @param[out] length    frame size (including CRC)
 * @param[out] ranging   indicate a ranging frame
 */
static inline void
dw1000_rx_get_frame_info(dw1000_t *dw, size_t *length, bool *ranging)
{
    const uint32_t rx_finfo =
	_dw1000_reg_read32(dw, DW1000_REG_RX_FINFO, DW1000_OFF_NONE);

    if (length) {
#if DW1000_WITH_PROPRIETARY_LONG_FRAME
	const uint32_t msk = dw->radio.proprietary.long_frames
	                   ? DW1000_MSK_RX_FINFO_RXFLE_RXFLEN
	                   : DW1000_MSK_RX_FINFO_RXFLEN;
#else
	const uint32_t msk = DW1000_MSK_RX_FINFO_RXFLEN;
#endif
	*length  = (rx_finfo & msk) >> DW1000_SFT_RX_FINFO_RXFLEN;
    }

    if (ranging) {
	*ranging = rx_finfo & DW1000_FLG_RX_FINFO_RNG;
    }
}


/**
 * @brief Get frame length
 *
 * @param[in]  dw        driver context
 *
 * @return frame size (including CRC)
 */
static inline size_t
dw1000_rx_get_frame_length(dw1000_t *dw)
{
    size_t length;
    dw1000_rx_get_frame_info(dw, &length, NULL);
    return length;
}


/**
 * @brief Read data from the DW RX buffer
 *
 * @note  DW RX buffer is 1024 bytes (UM §7.2.19).
 * @note  Trying to read data outside the buffer will be silently ignored
 *
 * @param dw        driver context
 * @param data      where to write data
 * @param length    length of the data being read from buffer
 * @param offset    offset to read data from
 */
void dw1000_rx_read_frame_data(dw1000_t *dw,
			       uint8_t *data, size_t length, size_t offset);


/**
 * @brief Read reception information
 *
 * @details Retrieve information about signal quality
 *          (first path, standard noise, ...)
 *
 * @note   In double buffered mode @p max_noise is the LDE_THRESH value
 *         sampled by @p dw1000_process_events() for the frame being
 *         reported, not a live read: LDE_THRESH is not part of the
 *         double buffered swinging set, and the receiver has been
 *         re-enabled by the time the rx_ok callback runs.
 *         A frame reported with both buffers held (a newer frame in
 *         the other, as after a burst under @p rxauto) has lost it:
 *         the live register already holds the newer frame's. So has,
 *         under @p rxauto, a frame over which the driver enabled the
 *         receiver before its pass: what an enable does to the
 *         register the manual does not say. Either way @p max_noise
 *         reads 0. With RXAUTR clear the driver samples the register
 *         at such an enable (a dw1000_rx_start(), the end of a pass),
 *         the frame standing being the last to land, and its pass
 *         reports that value.
 *
 * @param [in]  dw      driver context
 * @param [out] rxinfo  information about frame reception
 */
void dw1000_rx_get_info(dw1000_t *dw, dw1000_rxinfo_t *rxinfo);


/**
 * @brief Read the frame's receive diagnostics, raw
 *
 * @details The eight register values @p dw1000_rxdiag_t lists, as the
 *          chip reports them: the ones @p dw1000_rx_get_power_estimate()
 *          computes from, and FP_INDEX and STD_NOISE beside them.
 *
 * @note   In double buffered mode @p rxpacc_nosat is the value
 *         @p dw1000_process_events() sampled for the frame being
 *         reported, not a live read, for the reason
 *         @p dw1000_rx_get_info() gives for @p max_noise:
 *         DRX_RXPACC_NOSAT is not part of the double buffered swinging
 *         set. The other seven are.
 *         A frame reported with both buffers held (a newer frame in
 *         the other, as after a burst under @p rxauto) has lost it,
 *         and so has one the receiver was enabled over under
 *         @p rxauto (see dw1000_rx_get_info()): @p rxpacc_nosat reads
 *         0.
 *
 * @note   With @p rxauto set, double buffered, @p rxpacc_nosat reads 0
 *         on every frame: the chip's own re-enable clears the register
 *         before a host can read it (measured, DW1000.md, "RXAUTR
 *         clears DRX_RXPACC_NOSAT"), and the driver no longer reads it.
 *         Without it the SFD adjustment cannot be decided (UM §4.7.2),
 *         and dw1000_rx_get_power_estimate() reports both estimates
 *         -INFINITY.
 *
 * @param [in]  dw      driver context
 * @param [out] diag    the frame's register values
 */
void dw1000_rx_get_diagnostics(dw1000_t *dw, dw1000_rxdiag_t *diag);

/**
 * @brief Read the frame's LDE threshold, LDE_THRESH (UM §7.2.47.1)
 *
 * @details What @p dw1000_rx_get_info() gives as @p max_noise, without
 *          the other registers it reads: in double buffered mode the
 *          value dw1000_process_events() sampled for the frame, no SPI
 *          access; single buffered, one register read.
 *
 * @note   It is lost, and reads 0, as @p dw1000_rx_get_info() says of
 *         @p max_noise.
 *
 * @param [in]  dw      driver context
 *
 * @return LDE_THRESH, raw
 */
uint16_t dw1000_rx_get_lde_threshold(dw1000_t *dw);


/**
 * @brief Get the receiver's time tracking of the frame, raw
 *
 * @details RXTOFS over RXTTCKI (UM §7.2.21, §7.2.22), as the chip
 *          reports them. <code>offset/interval</code> is the local
 *          clock's offset from the transmitter's: positive when the
 *          LOCAL clock runs faster. That is the opposite of the sign
 *          the §7.2.22 worked example states, and it is measured:
 *          DW1000.md, "RXTOFS is positive when the receiver's clock runs
 *          fast". dw1000_rx_get_clock_drift() negates it.
 *
 * @note    Interval value is dependant of the radio configuration (PRF value),
 *          so it is not necessary to retrieve it everytime.
 *
 * @param[in]  dw       driver context
 * @param[out] offset   clock offset calculated during the interval
 * @param[out] interval time interval used to calculate the offset
 */
void dw1000_rx_get_time_tracking(dw1000_t *dw,
				 int32_t *offset, uint32_t *interval);


/**
 * @brief Compute the estimated received signal and/or firstpath power in dBm
 *
 * @note  Both are set to -INFINITY when the preamble accumulation count
 *        is 0, which leaves no usable estimate (a frame shorter than the
 *        SFD adjustment, or a failed SPI read), and in double buffered
 *        mode for a frame whose DRX_RXPACC_NOSAT was lost, which decides
 *        the SFD adjustment (see dw1000_rx_get_diagnostics()): so on
 *        every frame with @p rxauto set, double buffered. The raw
 *        values (dw1000_rx_get_diagnostics()) stay, for a caller that
 *        takes the saturation question on itself.
 *
 * @param[in]  dw         driver context
 * @param[out] signal     received signal power in dBm
 * @param[out] firstpath  received firstpath power in dBm
 */
void dw1000_rx_get_power_estimate(dw1000_t *dw,
				   double *signal, double *firstpath);


/**
 * @brief Correct received power reading (estimated vs actual)
 *
 * @note  See UM §4.7, fig 22: Estimated RX level versus actual RX level
 *
 * @param[in]  dw       driver context
 * @param[in]  p        estimated power
 *
 * @return "actual" power
 */
double dw1000_rx_power_correction(dw1000_t *dw, double p);


/**
 * @brief Check the status of RX done
 *
 * @details Everything that specified that the reception is ended:
 *           good (RXFCG), received with errors, or timeout.
 *
 * @param[in]  dw       driver context
 */
static inline uint32_t
dw1000_rx_is_status_done(dw1000_t *dw)
{
    // UM §7.2.17: System Event Status Register
    //  => Status is a 5 bytes register (DW1000_REG_SYS_STATUS),
    //     we will use only the first 4 bytes to access
    // We don't use the DW1000_MSK_SYS_STATUS_ALL_RX_GOOD,
    //  as it includes flags indicating the *good* intermediate states
    //  we will directly used the final good state: DW1000_FLG_SYS_STATUS_RXFCG
    uint32_t status =
	_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);

    // Double buffered, RXFCG with the pointers on one buffer and no
    // detect bit is the chip's record of its last reception, no frame
    // (_dw1000_rx_stale()): not shown, or the host reads a frame that is
    // not there. The next receiver enable resets it.
    if (dw->config->dblbuff && _dw1000_rx_stale(status))
	status &= ~DW1000_FLG_SYS_STATUS_RXFCG;
    return status &
	(DW1000_FLG_SYS_STATUS_RXFCG     |
	 DW1000_MSK_SYS_STATUS_ALL_RX_TO |
	 DW1000_MSK_SYS_STATUS_ALL_RX_ERR);
}


/**
 * @brief Clear/Acknowledge the RX done events (good, errors, timeout)
 *
 * @details A frame is read out before it is acknowledged here, as rx_ok
 *          reads it before its pass goes on: the acknowledgement can
 *          enable the receiver (rx_keep_on, a start recorded over a
 *          send), single buffered into the one buffer the frame is in,
 *          and double buffered it can hand the host's buffer back to
 *          the chip. A frame read after it may be the next one, or
 *          another buffer.
 *
 *          An error or a timeout among them is followed by the receiver
 *          reset UM §4.1.6 asks for, as dw1000_process_events() applies
 *          it: at once, or, while a transmission is in flight or beside
 *          a good frame acknowledged with it, owed to the next start,
 *          which writes it with no frame held. Under @p rxauto a
 *          receiver the chip has enabled again after the failure is
 *          turned off first, the events kept, then reset and enabled
 *          again.
 *
 *          Double buffered, a good frame's buffer is handed back to the
 *          chip: the host is toggled onto the other one (HRBPT), as the
 *          pass toggles it after rx_ok, so that the frame landed there,
 *          by @p rxauto's receiver, a start or a WAIT4RESP receiver, is
 *          the next one reported. Whatever @p rxauto, and over a send on
 *          the air too.
 *
 *          Double buffered, RXOVRR standing (a third frame landed with
 *          both buffers held) is recovered as dw1000_process_events()
 *          recovers it (UM §4.3.5): both buffers dropped, the receiver
 *          reset, rx_error called with the status word. The frame read
 *          out before the acknowledgement is the last one delivered; a
 *          receiver the host wants is then put back.
 *
 *          The reception is over for a polling host here, no pass
 *          following, so the state is booked from the status read: a
 *          good frame ends the wait for a response
 *          (dw1000_tx_is_expecting_response()), and a receiver the chip
 *          has stopped is said down. A receiver the host wants
 *          (rx_keep_on, a dw1000_rx_start() recorded over a send) is
 *          then put back: one status read more single buffered, and
 *          the enable.
 *
 * @param[in]  dw       driver context
 */
static inline
void dw1000_rx_clear_status_done(dw1000_t *dw) {
    uint32_t status =
	_dw1000_reg_read32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE);
    const bool rxautr = (dw->reg.sys_cfg & DW1000_FLG_SYS_CFG_RXAUTR) != 0;

    // Double buffered, a frame landed with both buffers held: only
    // HRBPT clears RXOVRR, and none comes from a polling host. With
    // RXAUTR a third frame needs nothing more; without it, a start made
    // over frames not yet read. Recovered as the pass recovers it, and
    // nothing of the receive side is left to book but the frame the
    // host has read, its state set by the recovery.
    if (dw->config->dblbuff && (status & DW1000_FLG_SYS_STATUS_RXOVRR)) {
	_dw1000_rx_overrun_recover(dw, status);
	status &= ~(DW1000_MSK_SYS_STATUS_ALL_RX_ERR |
		    DW1000_MSK_SYS_STATUS_ALL_RX_TO);
    } else if (dw->config->dblbuff &&
	       (status & DW1000_FLG_SYS_STATUS_RXFCG)) {
	// Double buffered, a good frame's buffer is the host's until a
	// toggle hands it back, as the pass toggles after rx_ok: without
	// one the host stays on it, the next frame lands in the other,
	// ICRBP comes back, and the registers read the old frame again,
	// both buffers held, the frame after that an overrun. Whatever
	// RXAUTR, and over a send on the air too.
	_dw1000_rx_release_polled(dw, status);
    } else {
	// Trigger clearing of RX frame received event by setting them to 1
	// UM §7.2.17: System Event Status Register
	_dw1000_reg_write32(dw, DW1000_REG_SYS_STATUS, DW1000_OFF_NONE,
			    DW1000_MSK_SYS_STATUS_ALL_RX);
    }

    // UM §4.1.6: without a receiver reset after an error or timeout
    // event, the next frame received can carry a wrong timestamp. Put
    // off over a send in flight, as the event pass puts it off. Under
    // RXAUTR the chip has the receiver up again after any failure but
    // RXRFTO, and the reset is applied to it turned off, as
    // dw1000_rx_start() applies an owed one.
    // A frame acknowledged beside the event owes the reset to the next
    // start, as the pass owes it (_dw1000_rx_down()): double buffered,
    // the toggle may have put the host on a newer frame, and the start
    // writes the reset with no frame held.
    if (status & (DW1000_MSK_SYS_STATUS_ALL_RX_TO |
		  DW1000_MSK_SYS_STATUS_ALL_RX_ERR)) {
	if (_dw1000_tx_pending(dw))
	    dw->rx_reset_due = 1;
	else if (rxautr && ! (status & DW1000_FLG_SYS_STATUS_RXRFTO) &&
		 _dw1000_rx_up(dw))
	    (void)_dw1000_rx_reset_up(dw);
	else if (status & DW1000_FLG_SYS_STATUS_RXFCG)
	    dw->rx_reset_due = 1;
	else
	    _dw1000_rx_reset(dw);
    }

    // No pass books this reception, so the state follows the status
    // here, or it says a receiver is up, or a response waited for, over
    // a chip that is idle. Under RXAUTR the chip enables the receiver
    // again by itself, after a good frame double buffered and after a
    // failure in both modes, the preamble detection timeout (RXPTO)
    // included, never after the frame wait timeout (RXRFTO): UM §7.2.6
    // (p. 73) excepts "a frame wait timeout" alone, and UM §4.1.5 (p. 34)
    // lists RXPTO among the "events indicating failure". The state then
    // keeps the receiver up. Nothing over a send on the air, whose
    // events these are not.
    //
    // A good frame after a completion taken outside a pass (RX_W4R,
    // rx_w4r_taken) may have stood from before the send, WAIT4RESP's
    // receiver up behind it: RX_W4R is kept, as the pass keeps it,
    // unless that receiver was the only one enabled since the flags
    // were known clear (rx_w4r_alone), or under rxauto, where every send
    // idles the transceiver first and a single buffered good frame
    // leaves the chip idle. The next frame is the response. With the
    // receiver wanted (rx_want), kept it would never come back: the
    // transceiver is taken down instead, the events kept, which leaves
    // the chip idle whichever frame it was, and the restore below
    // enables it.
    if (status & DW1000_FLG_SYS_STATUS_RXFCG) {
	const bool w4r_kept = dw->rx_w4r_taken &&
	    (dw->state == DW1000_STATE_RX_W4R) &&
	    ! dw->rx_w4r_alone && ! dw->config->rxauto;
	dw->rx_w4r_taken = 0;
	if (! w4r_kept) {
	    _dw1000_state_rx_answered(dw, false);
	    if (! (dw->config->dblbuff && rxautr))
		_dw1000_state_rx_frame_in(dw, false);
	} else if (dw->rx_want != DW1000_RX_WANT_NONE) {
	    _dw1000_txrx_off(dw, 0);
	}
    } else if ((status & (DW1000_MSK_SYS_STATUS_ALL_RX_TO |
			  DW1000_MSK_SYS_STATUS_ALL_RX_ERR)) &&
	       ! _dw1000_tx_pending(dw) &&
	       (! rxautr || (status & DW1000_FLG_SYS_STATUS_RXRFTO))) {
	_dw1000_state_off(dw);
    }

    // The receiver the policy keeps on, or a start recorded over a
    // send, is put back now, as the end of the pass would have
    _dw1000_rx_restore(dw, false);
}


/**
 * @brief No re-arm stamp for the frame in hand
 *        (@p dw1000_rx_get_rearm_time())
 */
#define DW1000_RX_REARM_NONE UINT64_MAX

/**
 * @brief Get the re-arm stamp of the frame in hand
 *
 * @details For the probe: with @p dw1000_config_t::rx_rearm_stamp set,
 *          the SYS_TIME read right after the RXENAB write by which the
 *          event pass enabled the receiver again for this frame. That
 *          read follows the write by one SPI access, so the stamp is
 *          an upper bound on the re-arm. Valid in rx_ok.
 *
 * @param[in]  dw        driver context
 *
 * @return system time (40-bit clock), or @p DW1000_RX_REARM_NONE when
 *         the setting is clear, the driver is single buffered, or the
 *         pass wrote no RXENAB for this frame (a frame beside the
 *         host's own completion, a send pending, or under RXAUTR, whose
 *         re-enable is the chip's own)
 */
static inline
uint64_t dw1000_rx_get_rearm_time(dw1000_t *dw) {
    return dw->rx_rearm_time;
}

/**
 * @brief Get frame reception time
 *
 * @param[in]  dw        driver context
 *
 * @return RMARKER reception time (40-bit clock)
 */
static inline
uint64_t dw1000_rx_get_rmarker_time(dw1000_t *dw) {
    uint64_t rx_time = 0;
    _dw1000_reg_read(dw, DW1000_REG_RX_TIME, DW1000_OFF_RX_TIME_RX_STAMP,
		    ((uint8_t *)(&rx_time)), 5);
    return dw1000_le64_to_cpu(rx_time);
}


/**
 * @brief Get (an estimation of) transmitter clock drift
 *
 * @details From the time tracking, <code>-offset/interval</code> of
 *          dw1000_rx_get_time_tracking(): the sign is the negation of
 *          what the chip reports (see there).
 *          If positive the transmitter clock is running faster,
 *          if negative the transmitter clock is running slower.
 *
 * @param[in]  dw       driver context
 */
static inline
double dw1000_rx_get_clock_drift(dw1000_t *dw) {
    int32_t  offset;
    uint32_t interval;
    dw1000_rx_get_time_tracking(dw, &offset, &interval);
    // RX_TTCKI reads 0 before the first frame has been demodulated, and
    // a failed SPI read zeroes the buffer too (the OSAL contract). Both
    // would give +/-inf or NaN, which the caller cannot tell from a
    // reading; report no drift instead, as the power estimate does for
    // the analogous case.
    if (interval == 0)
	return 0.0;
    return -(double)offset / (double)interval;
}


/**
 * @brief Get the carrier recovery integrator of the frame
 *
 * @details The receiver's other estimate of the transmitter's clock
 *          offset, from its carrier recovery loop rather than its
 *          timing tracking (UM §7.2.40.11). Positive when the local
 *          clock runs faster than the transmitter's, as the offset of
 *          dw1000_rx_get_time_tracking() is.
 *          dw1000_rx_get_carrier_drift() converts it.
 *
 * @note    Not in the double buffered swinging set (UM table 7). In
 *          double buffered mode the value is the one
 *          dw1000_process_events() sampled for the frame being
 *          reported, as for the preamble accumulation count.
 *          A frame reported with both buffers held (a newer frame in
 *          the other, as after a burst under @p rxauto) has lost it,
 *          and so has one the receiver was enabled over under
 *          @p rxauto (see dw1000_rx_get_info()): the value reads 0, and
 *          dw1000_rx_get_carrier_drift() reports NAN.
 *
 * @note    With @p rxauto set, double buffered, it reads 0: the chip's
 *          own re-enable clears it before a host can read it (measured,
 *          DW1000.md, "RXAUTR clears the carrier integrator").
 *          dw1000_rx_get_carrier_drift() reports NAN in that case.
 *
 * @param[in]  dw       driver context
 *
 * @return the 21-bit integrator, sign-extended
 */
int32_t dw1000_rx_get_carrier_integrator(dw1000_t *dw);


/**
 * @brief Get (an estimation of) transmitter clock drift, from the carrier
 *
 * @details The carrier integrator converted by UM §7.2.40.11 to a ratio,
 *          with the sign and unit of dw1000_rx_get_clock_drift():
 *          if positive the transmitter clock is running faster,
 *          if negative the transmitter clock is running slower.
 *          One step of the integrator is about 5.7e-10 on channel 5 and
 *          9.3e-10 on channel 2 (eight times less at 110 kbps), against
 *          about 3e-8 for one step of the time tracking offset.
 *
 * @note    Converted with the channel and bitrate of the radio as
 *          configured. NAN when @p rxauto and @p dblbuff are both set,
 *          the integrator then reading 0 whatever the offset (see
 *          dw1000_rx_get_carrier_integrator()); test with isnan().
 *          NAN too, double buffered, for a frame whose integrator was
 *          lost (see dw1000_rx_get_carrier_integrator()).
 *
 * @param[in]  dw       driver context
 */
double dw1000_rx_get_carrier_drift(dw1000_t *dw);


/*===========================================================================*/
/* Diagnostics and temperature corrections                                   */
/*===========================================================================*/

#if DW1000_WITH_EVENT_COUNTERS || defined(__DOXYGEN__)

/**
 * @brief The chip's own tally of what the receiver and transmitter saw
 *
 * @details Every field is a 12-bit count (UM §7.2.48). A counter wraps
 *          at 4096 rather than saturating, nothing being carried above
 *          bit 11, so a reading is unambiguous only while fewer than
 *          4096 of its event have happened since the last clear. The
 *          manual does not say so; DW1000.md does.
 */
typedef struct {
    uint16_t phe;	/**< PHY header errors                          */
    uint16_t rse;	/**< Reed-Solomon errors (frame sync loss)      */
    uint16_t fcg;	/**< frames received with a good FCS            */
    uint16_t fce;	/**< frames received with a bad FCS             */
    uint16_t ffr;	/**< frames the frame filter rejected           */
    uint16_t ovr;	/**< receiver overruns                          */
    uint16_t sto;	/**< SFD timeouts                               */
    uint16_t pto;	/**< preamble detection timeouts                */
    uint16_t fwto;	/**< frame wait timeouts                        */
    uint16_t txfs;	/**< frames sent                                */
    uint16_t hpw;	/**< half period warnings                       */
    uint16_t tpw;	/**< transmitter power-up warnings              */
} dw1000_event_counters_t;

/**
 * @brief Start counting events
 *
 * @note  There is no matching stop. UM §7.2.48.1 gives the control
 *        register no disable, only an enable and a clear, so once
 *        started the counters run until the chip is reset.
 *        @p dw1000_event_counters_clear() is the only way back to zero.
 *
 * @param[in]  dw       driver context
 */
void dw1000_event_counters_start(dw1000_t *dw);

/**
 * @brief Zero the counters, and leave them counting
 *
 * @param[in]  dw       driver context
 */
void dw1000_event_counters_clear(dw1000_t *dw);

/**
 * @brief Read all twelve counters
 *
 * @note  One SPI transaction, so the twelve values agree on when they
 *        were sampled. Reading does not clear them.
 *
 * @param[in]  dw       driver context
 * @param[out] evc      where to put the counts
 */
void dw1000_event_counters_read(dw1000_t *dw, dw1000_event_counters_t *evc);

#endif


#if DW1000_WITH_ACCUMULATOR || defined(__DOXYGEN__)

/**
 * @brief Read part of the accumulator (the channel impulse response)
 *
 * @details The CIR the leading edge estimate was made from: complex
 *          samples, a 16-bit real then a 16-bit imaginary part for each
 *          tap, four octets to a tap, one tap to a nanosecond. The span
 *          is one symbol, 992 taps at 16MHz PRF and 1016 at 64MHz
 *          (UM §7.2.38), so the whole accumulator is far larger than
 *          most hosts want to hold and this reads a window of it.
 *
 * @note    The chip emits a dummy octet at the head of every
 *          accumulator read, whatever sub-index it starts at. That
 *          octet is dropped here, so @p data[0] is the octet at
 *          @p index; it does cost one byte of @p size, which is why the
 *          return value is one less than the size asked for.
 *
 * @warning Only meaningful between a received frame and the next
 *          receiver enable: the accumulator is overwritten by the next
 *          reception.
 *
 * @param[in]  dw       driver context
 * @param[in]  index    first accumulator octet wanted,
 *                      0 to @p DW1000_LEN_ACC_MEM - 1
 * @param[out] data     buffer of @p size octets
 * @param[in]  size     size of @p data, at least 2
 *
 * @return  octets of accumulator placed in @p data, or 0 if @p index is
 *          past the end of the accumulator or @p size is below 2
 */
size_t dw1000_rx_read_accumulator(dw1000_t *dw, uint16_t index,
				  uint8_t *data, size_t size);

#endif


#if DW1000_WITH_TEMP_COMPENSATION || defined(__DOXYGEN__)

/**
 * @brief Correct a transmit power setting for a change in die temperature
 *
 * @details Transmit power droops as the die warms, near enough linearly:
 *          0.035 dB/°C on channel 2 and 0.065 dB/°C on channel 5
 *          (APS023 part 2 §5.3). This is arithmetic on a register
 *          value: it touches neither the chip nor @p dw, and is safe to
 *          call at any time. @p dw1000_tx_set_power() applies the
 *          result.
 *
 * @note    @p delta_temp is in hundredths of a degree, the unit
 *          @p dw1000_read_temp_vbat() reports, so the difference of two
 *          of its readings goes in unconverted.
 *
 * @note    Each of the register's four settings is moved on its own, and
 *          one whose output is off (coarse field 111) is left alone; 0x00
 *          is the 15 dB setting and is moved. The result is clamped to the
 *          part's range rather than allowed to wrap.
 *
 * @note    On channels other than 2 and 5 the reference is returned
 *          unchanged, no slope being published for them.
 *
 * @param[in]  dw          driver context, read for the configured channel
 * @param[in]  txpower     TX_POWER register value as measured at the
 *                         reference temperature, from
 *                         @p dw1000_tx_get_power()
 * @param[in]  delta_temp  current temperature minus the temperature the
 *                         reference was taken at, in 1/100 °C
 *
 * @return the corrected TX_POWER register value
 */
uint32_t dw1000_tx_power_temp_correction(dw1000_t *dw, uint32_t txpower,
					 int16_t delta_temp);

/**
 * @brief Set the transmit power
 *
 * @details Writes TX_POWER and records it, so that
 *          @p dw1000_tx_get_power() keeps agreeing with the chip.
 *
 * @warning The value is not validated: it is a register value, not a
 *          level in dB, and the only supported way to arrive at one is
 *          @p dw1000_tx_get_power() possibly through
 *          @p dw1000_tx_power_temp_correction(). A reconfigure
 *          overwrites it.
 *
 * @param[in]  dw       driver context
 * @param[in]  txpower  TX_POWER register value
 */
void dw1000_tx_set_power(dw1000_t *dw, uint32_t txpower);

/**
 * @brief Measure the pulse generator count for a given delay
 *
 * @details The reference half of the bandwidth correction. Taken once,
 *          when the board is calibrated and its temperature known, and
 *          kept; @p dw1000_tx_calibrate_pg_delay() later searches for
 *          the delay that reproduces this count at another temperature.
 *          Averaged over ten measurements, the count being noisy.
 *
 * @pre     The transceiver must be idle. The measurement stops the
 *          packet sequencer and drives the analog blocks by hand,
 *          putting everything back afterwards.
 *
 * @param[in]  dw        driver context
 * @param[in]  pg_delay  the TC_PGDELAY value to measure, normally the
 *                       one the configured channel uses
 *
 * @return the averaged pulse generator count
 */
uint16_t dw1000_tx_get_pg_count(dw1000_t *dw, uint8_t pg_delay);

/**
 * @brief Search for the pulse generator delay that restores the bandwidth
 *
 * @details Channel bandwidth drifts with die temperature; this finds the
 *          TC_PGDELAY that brings the pulse generator count back to the
 *          reference @p dw1000_tx_get_pg_count() recorded. A binary
 *          search over seven bits, so seven measurements.
 *
 * @pre     The transceiver must be idle, as for
 *          @p dw1000_tx_get_pg_count().
 *
 * @note    The result is not applied. Write it with
 *          @p _dw1000_reg_write8() to TC_PGDELAY, or hold it until the
 *          next configure.
 *
 * @param[in]  dw            driver context
 * @param[in]  target_count  the reference count to search towards
 *
 * @return the best TC_PGDELAY found, or 0 if no setting came within 300
 *         counts of @p target_count
 */
uint8_t dw1000_tx_calibrate_pg_delay(dw1000_t *dw, uint16_t target_count);

#endif

/** @} */

#endif
