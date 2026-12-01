/*
 * Copyright (c) 2018-2024
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_SEND_H
#define DW1000_SEND_H

/**
 * @file    dw1000_send.h
 * @brief   DW1000 send functions
 *
 * @addtogroup DW1000
 * @{
 */

#include <stdarg.h>

#include "dw1000/osal.h"
#include "dw1000.h"


/*===========================================================================*/
/* Compile time options                                                      */
/*===========================================================================*/

/**
 * \defgroup Config Compile time configuration
 */
/** @{ */

/**
 * @brief Build with extended send function
 */
#if !defined(DW1000_WITH_EXTENDED_SEND) || defined(__DOXYGEN__)
#define DW1000_WITH_EXTENDED_SEND 1
#endif

/**
 * @brief Microseconds to ticks of the device clock (DW1000_TIME_CLOCK_HZ)
 *
 * @note  Usable in preprocessor conditionals (no cast): the result is an
 *        unsigned long long, to be assigned to a uint32_t delay (fits
 *        below ~67 ms).
 */
#define DW1000_TX_DELAYED_US(us)					\
    ((DW1000_TIME_CLOCK_HZ * (us)) / 1000000)

/** @} */






/*===========================================================================*/
/* Constants                                                                 */
/*===========================================================================*/


#if DW1000_WITH_EXTENDED_SEND

/**
 * @brief Specify an additional parameter for transmit delay
 * @note  The value is the lead to the RMARKER, used exactly as given,
 *        as the default set by @p dw1000_tx_set_default_delay() also is.
 *        It must therefore exceed @p dw1000_tx_get_preamble_airtime() on
 *        its own, or the send is refused with -1.
 */
#define DW1000_TX_DELAYED_DELAY					0x2000
/**
 * @brief Specify an additional parameter for tramist delay when retrying
 * @note  Used exactly as given, as @p DW1000_TX_DELAYED_DELAY is.
 */
#define DW1000_TX_DELAYED_RETRY_DELAY				0x4000

/**
 * @brief Embed timestamp in the trasmitted frame.
 * @note  Implies @p DW1000_TX_DELAYED_START: the embedded value is the
 *        programmed transmission time plus the antenna delay, which is
 *        only meaningful for a delayed send, so the extended send sets
 *        that flag whether or not the caller passed it.
 */
#define DW1000_TX_DELAYED_EMBED_TIMESTAMP			0x1000
/**
 * @brief Use big-endian encoding for timestamp
 */
#define DW1000_TX_DELAYED_EMBED_TIMESTAMP_BIG_ENDIAN		0x0100
/**
 * @brief Use little-endian encoding for timestamp
 */
#define DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN		0x0200
/**
 * @brief Use 40 bit encoding for timestamp
 */
#define DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT			0x0400
/**
 * @brief Use 64 bit encoding for timestamp
 */
#define DW1000_TX_DELAYED_EMBED_TIMESTAMP_64BIT 		0x0800

/**
 * Bitmask for endianess of embedded timestamp
 */
#define DW1000_TX_DELAYED_EMBED_TIMESTAMP_ENDIAN_MASK           0x0300
/**
 * Bitmask for size of embedded timestamp
 */
#define DW1000_TX_DELAYED_EMBED_TIMESTAMP_SIZE_MASK             0x0C00


#endif


/*===========================================================================*/
/* Send                                                                      */
/*===========================================================================*/

/**
 * @brief Set the default leads used by a delayed send
 *
 * @details @p dw1000_tx_extended_sendv() uses these whenever the caller
 *          passes no @p DW1000_TX_DELAYED_DELAY of its own, and uses
 *          them exactly as it uses that one: as the lead to the
 *          programmed RMARKER, with nothing added. A lead means the same
 *          thing here as it does per call.
 *
 * @note  Both are 0 until this is called, and 0 means "no default":
 *        @p dw1000_tx_extended_sendv() then refuses any send that does
 *        not carry its own @p DW1000_TX_DELAYED_DELAY. There is no build
 *        time default to fall back on; the lead is a property of the
 *        host, so the host states it.
 * @note  What to pass: the sum of three terms, all the caller's.
 *        @p dw1000_tx_get_preamble_airtime() is the airtime of the
 *        preamble and SFD, which the chip must have on the air before
 *        the programmed RMARKER (APS022 §5.4), about 138 us at a 128
 *        symbol preamble but 4.2 ms at 4096. On top of it goes the
 *        host's own latency: between the read of the system time and
 *        TXSTRT sit the DX_TIME write, the timestamp write and the
 *        SYS_CTRL write. Last comes an allowance for what no trial
 *        sees reliably: the chip's transmit power-up, and the host
 *        being preempted between the two.
 * @note  @p dw1000_tx_measure_lead() of <dw1000/dw1000_lead.h>
 *        reports the first term and the distribution of the second,
 *        measured on this host's own send path; the allowance is a
 *        choice. Measured on an nRF52840 the
 *        host term alone is a few hundred microseconds, one small
 *        register access costing 33 to 52 us over SPI.
 * @note  The airtime term is only known once @p dw1000_configure() has
 *        run, and it changes with the preamble: call this after the
 *        radio is configured, and again if it is reconfigured. A lead
 *        left over from a shorter preamble is refused, so the mistake
 *        shows up as -1 rather than as a lost frame.
 * @note  @p retry follows an attempt the chip called too late, so it must
 *        not be given less lead than that attempt had; one and a half
 *        times @p initial is a reasonable choice, and is the factor
 *        applied at run time to a caller-supplied delay that carries no
 *        retry of its own. A first attempt refused by a scheduling blip
 *        does not need its lead doubled, and every extra microsecond of
 *        lead is clock drift the frame carries.
 * @note  Only a @p DW1000_CLOCK_MIN rounded time is honoured.
 *
 * @param dw       driver context
 * @param initial  whole lead for the first attempt, airtime included.
 *                 0 leaves no default
 * @param retry    the same for the retry, not below @p initial. 0
 *                 disables the retry
 *
 * @retval  0   accepted
 * @retval -1   @p retry is shorter than @p initial, and neither is 0
 */
static inline int
dw1000_tx_set_default_delay(dw1000_t *dw, uint32_t initial, uint32_t retry)
{
    if ((initial != 0) && (retry != 0) && (retry < initial))
	return -1;
    dw->tx_delay       = initial;
    dw->tx_retry_delay = retry;
    return 0;
}


/**
 * @brief The retry lead for a given first-attempt lead
 *
 * @details One and a half times @p lead, saturating rather than
 *          wrapping: the rule @p dw1000_tx_extended_sendv() applies to a
 *          caller-supplied delay that carries no retry of its own, and
 *          the one to use for the pair given to
 *          @p dw1000_tx_set_default_delay().
 *
 * @param lead  first-attempt lead, ticks
 *
 * @return the retry lead, ticks
 */
static inline uint32_t
dw1000_tx_retry_lead(uint32_t lead)
{
    return (lead > (UINT32_MAX - UINT32_MAX / 3)) ? UINT32_MAX
						  : (lead + lead / 2);
}


#if DW1000_WITH_EXTENDED_SEND

/**
 * @brief Where a delayed-send lead came from
 */
typedef enum {
    DW1000_TX_LEAD_FIXED,     /**< given by hand: nothing measured        */
    DW1000_TX_LEAD_MEASURED,  /**< @p dw1000_tx_measure_lead() on this host */
} dw1000_tx_lead_source_t;

/**
 * @brief The retry of a fixed lead: the driver's rule
 *        (@p dw1000_tx_retry_lead())
 */
#define DW1000_TX_LEAD_RETRY_DEFAULT				(-1)

/**
 * @brief The retry of a fixed lead: none
 */
#define DW1000_TX_LEAD_RETRY_OFF				0

/**
 * @brief The longest lead, microseconds, that fits the 32-bit tick
 *        count a lead is programmed with (about 67 ms)
 */
#define DW1000_TX_LEAD_MAX_US						\
    ((uint32_t)(((uint64_t)UINT32_MAX * 1000000) / DW1000_TIME_CLOCK_HZ))

/**
 * @brief The lead of a delayed embedded-timestamp send, by term
 *
 * @details All in @p DW1000_TIME_CLOCK_HZ ticks. A lead has three terms
 *          (see @p dw1000_tx_set_default_delay()): the preamble and SFD
 *          airtime, the host's own latency from the system-time read
 *          that dates a send to its TXSTRT, and an allowance for what no
 *          measurement sees. @p lead and @p retry are the pair for
 *          @p dw1000_tx_set_default_delay(), or for a host's own sends.
 *
 *          @p dw1000_tx_lead_fixed() fills it from a lead given by hand,
 *          the host terms, the allowance and @p trials left 0;
 *          @p dw1000_tx_measure_lead() (<dw1000/dw1000_lead.h>) from a
 *          measurement on this host, @p lead being the airtime plus the
 *          host term's 99th percentile plus the allowance. The host
 *          fields are then the distribution of the time from the read
 *          that dates a send to the first read after the send returns,
 *          over @p trials trials; percentiles are nearest-rank.
 */
typedef struct {
    dw1000_tx_lead_source_t source; /**< fixed or measured           */
    uint32_t airtime;   /**< preamble and SFD,
			     @p dw1000_tx_get_preamble_airtime()  */
    uint32_t host_min;  /**< shortest host term                   */
    uint32_t host_p50;  /**< median host term                     */
    uint32_t host_p99;  /**< 99th percentile of the host term     */
    uint32_t host_max;  /**< longest host term                    */
    uint32_t allowance; /**< transmitter power-up and a preemption
			     no trial met                         */
    uint32_t lead;      /**< the whole lead, airtime included     */
    uint32_t retry;     /**< its retry, 0 for none                */
    size_t   trials;    /**< samples behind the host terms        */
} dw1000_tx_lead_t;

/**
 * @brief A lead given by hand
 *
 * @details Fills @p lead: the source fixed, the airtime of the radio as
 *          configured, @p lead_us and the retry in ticks, the rest 0.
 *          Microseconds go to ticks truncated, as the lead lines print
 *          them.
 *
 * @param dw        driver context, its radio configured
 * @param lead_us   the lead, airtime included
 * @param retry_us  the retry, @p DW1000_TX_LEAD_RETRY_DEFAULT,
 *                  @p DW1000_TX_LEAD_RETRY_OFF, or microseconds
 * @param lead      filled, even when @p dw1000_tx_lead_check() refuses
 *                  it (so that it can be reported), unless a value was
 *                  out of range
 *
 * @retval  0                    accepted
 * @retval  DW1000_TX_ERR_LEAD   a value above @p DW1000_TX_LEAD_MAX_US,
 *                               a @p retry_us below -1, or a lead
 *                               @p dw1000_tx_lead_check() refuses
 */
int dw1000_tx_lead_fixed(dw1000_t *dw, uint32_t lead_us, int32_t retry_us,
			 dw1000_tx_lead_t *lead);

/**
 * @brief Whether the radio can send with this lead
 *
 * @details Against the radio as configured now, not as it was when the
 *          lead was made: the lead must be above the preamble airtime
 *          (the chip refuses any send at or below it), and a retry,
 *          unless 0, not below the lead.
 *
 * @retval  0                    it can
 * @retval  DW1000_TX_ERR_LEAD   it cannot
 */
int dw1000_tx_lead_check(dw1000_t *dw, const dw1000_tx_lead_t *lead);

/**
 * @brief Make the lead the default of every delayed send
 *
 * @details @p dw1000_tx_set_default_delay() with @p lead and @p retry,
 *          once @p dw1000_tx_lead_check() has accepted them; the default
 *          is left as it was otherwise.
 *
 * @retval  0                    set
 * @retval  DW1000_TX_ERR_LEAD   refused by the check
 */
int dw1000_tx_lead_set_default(dw1000_t *dw, const dw1000_tx_lead_t *lead);

/**
 * @brief Format a measured lead's terms as one line
 *
 * @details The line every stack prints, so that logs compare byte for
 *          byte:
 *
 *          `Delayed send lead: airtime A us, host p50/p99/max x/y/z us,
 *          allowance B us, lead L us (N=n)`
 *
 *          on one line, no newline, every figure truncated to the
 *          microsecond. An empty line for a fixed lead, which has no
 *          terms.
 *
 * @param buf   where the line goes
 * @param len   size of @p buf
 * @param lead  the lead
 *
 * @return what snprintf() returns; 0 for a fixed lead
 */
int dw1000_tx_lead_format_terms(char *buf, size_t len,
				const dw1000_tx_lead_t *lead);

/**
 * @brief Format where a lead came from and what it is, as one line
 *
 * @details `Delayed send lead: <fixed|measured>, initial X us (N ticks),
 *          retry Y us (M ticks)`, or `..., retry off`, on one line, no
 *          newline, the microseconds truncated.
 *
 * @param buf   where the line goes
 * @param len   size of @p buf
 * @param lead  the lead
 *
 * @return what snprintf() returns
 */
int dw1000_tx_lead_format_summary(char *buf, size_t len,
				  const dw1000_tx_lead_t *lead);

/**
 * @brief Read how delayed embedded-timestamp sends have fared
 *
 * @details Since @p dw1000_init() or the last
 *          @p dw1000_tx_reset_late_counters(): the first attempts
 *          @p dw1000_tx_extended_sendv() handed to the chip, how many of
 *          those the chip refused as too late, and how many of the
 *          retries that followed were refused too.
 *
 * @note  No lock of its own: the counters are updated by the send path,
 *        under whatever serialises the sends, and are read under the
 *        same guard. A read from another thread without it races the
 *        update, which C leaves undefined; within the guard the
 *        fields agree.
 *
 * @param dw   driver context
 * @param out  where the counters go
 */
static inline void
dw1000_tx_get_late_counters(dw1000_t *dw, dw1000_tx_late_counters_t *out)
{
    *out = dw->tx_late;
}

/**
 * @brief Zero the delayed-send counters
 *
 * @details With @p DW1000_WITH_PROFILING, the latency histogram too, so
 *          that its samples follow the sends again, including after it
 *          stopped at UINT32_MAX samples.
 *
 * @note  Under the same terms as @p dw1000_tx_get_late_counters().
 *
 * @param dw   driver context
 */
static inline void
dw1000_tx_reset_late_counters(dw1000_t *dw)
{
    dw->tx_late = (dw1000_tx_late_counters_t){ 0 };
#if DW1000_WITH_PROFILING
    dw->tx_latency     = (dw1000_tx_latency_t){ 0 };
    dw->tx_latency.min = UINT32_MAX;
#if DW1000_WITH_PROFILING_TXSTRT
    dw->tx_latency_to_txstrt     = (dw1000_tx_latency_t){ 0 };
    dw->tx_latency_to_txstrt.min = UINT32_MAX;
#endif
#endif
}

#if DW1000_WITH_PROFILING || defined(__DOXYGEN__)
/**
 * @brief Read the host latency of delayed sends
 *
 * @details Since @p dw1000_init() or the last
 *          @p dw1000_tx_reset_late_counters(); dw1000_tx_latency_t says
 *          what a sample is.
 *
 * @note  Under the same terms as @p dw1000_tx_get_late_counters(): read
 *        under the guard that serialises the sends.
 *
 * @param dw   driver context
 * @param out  where the histogram goes
 */
static inline void
dw1000_tx_get_latency(dw1000_t *dw, dw1000_tx_latency_t *out)
{
    *out = dw->tx_latency;
}

#if DW1000_WITH_PROFILING_TXSTRT || defined(__DOXYGEN__)
/**
 * @brief Read the host latency of delayed sends, to the TXSTRT write
 *
 * @details The same samples as @p dw1000_tx_get_latency(), each ended
 *          instead at the system time read taken right after the
 *          SYS_CTRL write that starts the transmit. That histogram
 *          runs to the closing read, this one to the read after
 *          TXSTRT, so their difference is the part after TXSTRT plus
 *          that read itself. Zeroed with it.
 *
 * @note  Under the same terms as @p dw1000_tx_get_latency().
 *
 * @param dw   driver context
 * @param out  where the histogram goes
 */
static inline void
dw1000_tx_get_latency_to_txstrt(dw1000_t *dw, dw1000_tx_latency_t *out)
{
    *out = dw->tx_latency_to_txstrt;
}
#endif

/**
 * @brief Format the latency and the late counters as one line
 *
 * @details The line every stack prints, so that logs compare byte for
 *          byte:
 *
 *          `Delayed send latency: host p50/p95/p99/max a/b/c/d us
 *          (N=n, over 1050 us: k), sends S, late first F, late retry R`
 *
 *          on one line, no newline. The percentiles are bucket upper
 *          edges, so 4.1 us coarse, rounded up to the microsecond and
 *          never above the max; one whose rank falls past the last
 *          bucket is the max. The max is the exact one, rounded up.
 *          With no sample the four read `-`.
 *
 * @param buf   where the line goes
 * @param len   size of @p buf
 * @param lat   the histogram, from @p dw1000_tx_get_latency()
 * @param late  the counters, from @p dw1000_tx_get_late_counters()
 *
 * @return what snprintf() returns
 */
int dw1000_tx_latency_format(char *buf, size_t len,
			     const dw1000_tx_latency_t *lat,
			     const dw1000_tx_late_counters_t *late);

#if DW1000_WITH_PROFILING_TXSTRT || defined(__DOXYGEN__)
/**
 * @brief Format the latency to TXSTRT as one line
 *
 * @details The first part of @p dw1000_tx_latency_format()'s line,
 *          read from the histogram to TXSTRT:
 *
 *          `Delayed send latency: to TXSTRT p50/p95/p99/max a/b/c/d us
 *          (N=n, over 1050 us: k)`
 *
 *          on one line, no newline, with the same percentiles, max and
 *          `-` for no sample; the late counters are not part of it.
 *
 * @param buf   where the line goes
 * @param len   size of @p buf
 * @param lat   the histogram, from @p dw1000_tx_get_latency_to_txstrt()
 *
 * @return what snprintf() returns
 */
int dw1000_tx_latency_to_txstrt_format(char *buf, size_t len,
				       const dw1000_tx_latency_t *lat);
#endif
#endif

#endif


/**
 * @brief Send a frame
 *
 * @note   The send reaches IDLE itself, keeping the receiver's pending
 *         events; a transceiver already idle costs it nothing more. A
 *         completion of the previous send still standing is consumed by
 *         this one, unreported; only a frame on the air is refused.
 *         The transmitter half of that is enforced, not assumed: a send
 *         issued while a previous frame is still on the air (or armed
 *         and waiting for its DX_TIME) is refused, nothing being written
 *         to the chip. Errata 1.4 §3.3 (TX-2) is why, the buffer write
 *         corrupting the frame in flight. A send that is over is not an
 *         obstacle: its completion is consumed by this send, and no
 *         tx_done callback runs for it. A caller that wants that
 *         callback must let the completion be processed first, through
 *         @p dw1000_process_events() or @p dw1000_tx_clear_status_done(),
 *         or abandon the send with @p dw1000_txrx_idle().
 *         In double buffered mode, from inside the rx_ok callback, that
 *         call is dw1000_txrx_idle(): dw1000_txrx_off() also drops the
 *         receive status, which releases the buffer the callback is
 *         still reading out. The driver holds the buffer against it
 *         either way, so the frame survives; what is lost is the status
 *         of a frame already reported.
 *
 * @note   According to the @p DW1000_TX_NO_AUTO_CRC flag, if unset
 *         transmitted frame will have the CRC automatically computed
 *         and appended to the frame so transmitted frame will be length+2; if
 *         set, transmitted frame length will be of the specified length
 *         but a CRC-16-CCITT must be explicitely embedded in the frame data
 *
 * @note   If using @p DW1000_TX_DELAYED_START, the transmission time
 *         should have been previously set using @p dw1000_txrx_set_time
 *
 * @note   The frame must fit: with the CRC appended automatically the
 *         payload may be at most @p dw1000_tx_get_frame_maxsize() less
 *         @p DW1000_CRC_LENGTH, and the whole of it with
 *         @p DW1000_TX_NO_AUTO_CRC. A longer one is refused, not
 *         truncated.
 *
 * @param dw        driver context
 * @param data      data to send
 * @param length    length of the data
 * @param tx_mode   a set of the following flags are supported:
 *                  DW1000_TX_DELAYED_START, DW1000_TX_RESPONSE_EXPECTED,  
 *                  DW1000_TX_RANGING, DW1000_TX_NO_AUTO_CRC
 *
 * @retval  0        Transmission started
 * @retval <0        Refused, and nothing was handed to the chip to send.
 *                   The cause is one of @ref TxError, so a caller may
 *                   tell a transient refusal from one that will never
 *                   succeed: @p DW1000_TX_ERR_BUSY (an earlier frame is still
 *                   on the air or armed for its DX_TIME),
 *                   @p DW1000_TX_ERR_FRAME_SIZE,
 *                   @p DW1000_TX_ERR_BUFFER_HELD (Errata 1.4 §3.2), and
 *                   with @p DW1000_TX_DELAYED_START also
 *                   @p DW1000_TX_ERR_TOO_LATE.
 */
int dw1000_tx_send(dw1000_t *dw,
		   uint8_t *data, size_t length, int tx_mode);

/**
 * @brief Send a frame
 *
 * @note   The send reaches IDLE itself, keeping the receiver's pending
 *         events; a transceiver already idle costs it nothing more. A
 *         completion of the previous send still standing is consumed by
 *         this one, unreported; only a frame on the air is refused.
 *         The transmitter half of that is enforced, not assumed: a send
 *         issued while a previous one has not been reported done is
 *         refused, nothing being written to the chip. Errata 1.4 §3.3
 *         (TX-2) is why, the buffer write corrupting the frame in
 *         flight. So a caller must consume each completion before
 *         sending again, through @p dw1000_process_events() or
 *         @p dw1000_tx_clear_status_done(), or abandon it with
 *         @p dw1000_txrx_idle(). A caller that does none of those never
 *         learns its frames went out either.
 *         In double buffered mode, from inside the rx_ok callback, that
 *         call is dw1000_txrx_idle(): dw1000_txrx_off() also drops the
 *         receive status, which releases the buffer the callback is
 *         still reading out. The driver holds the buffer against it
 *         either way, so the frame survives; what is lost is the status
 *         of a frame already reported.
 *
 * @note   According to the @p DW1000_TX_NO_AUTO_CRC flag, if unset
 *         transmitted frame will have the CRC automatically computed
 *         and appended to the frame so transmitted frame will be length+2; if
 *         set, transmitted frame length will be of the specified length
 *         but a CRC-16-CCITT must be explicitely embedded in the frame data
 *
 * @note   If using @p DW1000_TX_DELAYED_START, the transmission time
 *         should have been previously set using @p dw1000_txrx_set_time
 *
 * @note   The frame must fit: with the CRC appended automatically the
 *         payload may be at most @p dw1000_tx_get_frame_maxsize() less
 *         @p DW1000_CRC_LENGTH, and the whole of it with
 *         @p DW1000_TX_NO_AUTO_CRC. A longer one is refused, not
 *         truncated.
 *
 * @param dw        driver context
 * @param iovec     io vector
 * @param iovcnt    number of elements in vector
 * @param tx_mode   a set of the following flags are supported:
 *                  DW1000_TX_DELAYED_START, DW1000_TX_RESPONSE_EXPECTED,  
 *                  DW1000_TX_RANGING, DW1000_TX_NO_AUTO_CRC
 *
 * @retval  0        Transmission started
 * @retval <0        Refused, and nothing was handed to the chip to send.
 *                   The cause is one of @ref TxError, so a caller may
 *                   tell a transient refusal from one that will never
 *                   succeed: @p DW1000_TX_ERR_BUSY (an earlier frame is still
 *                   on the air or armed for its DX_TIME),
 *                   @p DW1000_TX_ERR_FRAME_SIZE,
 *                   @p DW1000_TX_ERR_BUFFER_HELD (Errata 1.4 §3.2), and
 *                   with @p DW1000_TX_DELAYED_START also
 *                   @p DW1000_TX_ERR_TOO_LATE.
 */
int dw1000_tx_sendv(dw1000_t *dw,
		    struct iovec *iovec, int iovcnt, int tx_mode);


#if DW1000_WITH_EXTENDED_SEND

/**
 * @brief  Start sending a frame
 *
 * @note   The send reaches IDLE itself, keeping the receiver's pending
 *         events; a transceiver already idle costs it nothing more. A
 *         completion of the previous send still standing is consumed by
 *         this one, unreported; only a frame on the air is refused.
 *         The transmitter half of that is enforced, not assumed: a send
 *         issued while a previous one has not been reported done is
 *         refused, nothing being written to the chip. Errata 1.4 §3.3
 *         (TX-2) is why, the buffer write corrupting the frame in
 *         flight. So a caller must consume each completion before
 *         sending again, through @p dw1000_process_events() or
 *         @p dw1000_tx_clear_status_done(), or abandon it with
 *         @p dw1000_txrx_idle(). A caller that does none of those never
 *         learns its frames went out either.
 *         In double buffered mode, from inside the rx_ok callback, that
 *         call is dw1000_txrx_idle(): dw1000_txrx_off() also drops the
 *         receive status, which releases the buffer the callback is
 *         still reading out. The driver holds the buffer against it
 *         either way, so the frame survives; what is lost is the status
 *         of a frame already reported.
 *
 * @note   According to the @p DW1000_TX_NO_AUTO_CRC flag, if unset
 *         transmitted frame will have the CRC automatically computed
 *         and appended to the frame so transmitted frame will be length+2; if
 *         set, transmitted frame length will be of the specified length
 *         but a CRC-16-CCITT must be explicitely embedded in the frame data
 *
 * @note   If using @p DW1000_TX_DELAYED_START, without
 *         @p DW1000_TX_DELAYED_EMBED_TIMESTAMP the transmission time
 *         should have been previously set using dw1000_txrx_set_time().
 *         In this case fonction as the same behaviour as dw1000_tx_send().
 *
 * @note   If using @p DW1000_TX_DELAYED_START with
 *         @p DW1000_TX_DELAYED_EMBED_TIMESTAMP, the driver will perform
 *         a delayed send to automatically embed timestamp into the packet.
 *         An extra paramater is required @a ts_offset (@p size_t).
 *         The following @a tx_mode values specified how the timestamp
 *         shoud be encoded: DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN,
 *                           DW1000_TX_DELAYED_EMBED_TIMESTAMP_BIG_ENDIAN,
 *                           DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT,
 *                           DW1000_TX_DELAYED_EMBED_TIMESTAMP_64BIT.
 *         One byte order and one size must be given, or the send is
 *         refused with @p DW1000_TX_ERR_MODE. So is an embedded
 *         timestamp with @p DW1000_TX_NO_AUTO_CRC: the timestamp would
 *         rewrite bytes the caller's FCS covers.
 *         If specified @p DW1000_TX_DELAYED_DELAY and
 *         @p DW1000_TX_DELAYED_RETRY_DELAY additional
 *         parameter are used to set the necessary delay to perform
 *         frame encoding/processing before transmit, respectively
 *         @a delay (@p uint32_t) and @a retry_delay (@p uint32_t).
 *         Theses delay are highly system specific and should be choosen
 *         carrefully otherwise sending frame will fails.
 *
 * @note   The two forms mean the same thing: a lead to the programmed
 *         RMARKER, used as given. @a delay passed with
 *         @p DW1000_TX_DELAYED_DELAY applies to that send alone, the
 *         pair held by @p dw1000_tx_set_default_delay() to every send
 *         that carries none. Either way the caller owns the whole lead,
 *         the preamble and SFD airtime
 *         (@p dw1000_tx_get_preamble_airtime()) included, and a lead
 *         that cannot be honoured is refused with -1 rather than handed
 *         to the chip. With no default set and no @a delay passed, the
 *         send is refused.
 *
 *
 * @param dw        driver context
 * @param iovec     io vector
 * @param iovcnt    number of elements in vector
 * @param tx_mode   a set of the following flags/values are supported:
 *                  @p DW1000_TX_RESPONSE_EXPECTED,
 *                  @p DW1000_TX_RANGING,
 *                  @p DW1000_TX_NO_AUTO_CRC,
 *                  @p DW1000_TX_DELAYED_START,
 *                  @p DW1000_TX_DELAYED_DELAY,
 *                  @p DW1000_TX_DELAYED_RETRY_DELAY,
 *                  @p DW1000_TX_DELAYED_EMBED_TIMESTAMP,
 *                  @p DW1000_TX_DELAYED_EMBED_TIMESTAMP_BIG_ENDIAN,
 *                  @p DW1000_TX_DELAYED_EMBED_TIMESTAMP_LITTLE_ENDIAN,
 *                  @p DW1000_TX_DELAYED_EMBED_TIMESTAMP_40BIT,
 *                  @p DW1000_TX_DELAYED_EMBED_TIMESTAMP_64BIT
 * @param ts_offset Timestamp placement in the frame (size_t),
 *                  offset is specified from the start of the frame.
 *                  Encoding will be done according to @p tx_mode parameter.
 *                  The timestamp is written both in the chip's transmit
 *                  buffer and, at the same offset, in the caller's @p iovec
 *                  data: on return the caller's frame carries the exact
 *                  time the frame leaves (the value TX_STAMP will report,
 *                  antenna delay included), without waiting for the
 *                  completion. The caller's buffers must therefore be
 *                  writable.
 *                  (parameter only available if @p DW1000_TX_DELAYED_EMBED_TIMESTAMP is specified)
 * @param delay     Scheduling delay (uint32_t)
 *                  (parameter only available if @p DW1000_TX_DELAYED_DELAY is specified)
 * @param retry_delay Scheduling delay for second attempt (uint32_t)
 *                  (parameter only available if @p DW1000_TX_DELAYED_RETRY_DELAY is specified)
 * @param ap        variadic arguments (ts_offset, delay, retry_delay) as
 *                  described above, packed in a @p va_list
 *
 * @retval  0        Transmission started
 * @retval <0        Refused, and nothing was handed to the chip to send.
 *                   The cause is one of @ref TxError. As well as the
 *                   ones the plain sends report, this one can answer
 *                   @p DW1000_TX_ERR_LEAD (no lead configured, or one at
 *                   or below the preamble and SFD airtime that
 *                   @p dw1000_tx_get_preamble_airtime() reports),
 *                   @p DW1000_TX_ERR_MODE (no byte order or no size for
 *                   the timestamp, or a timestamp with
 *                   @p DW1000_TX_NO_AUTO_CRC) and
 *                   @p DW1000_TX_ERR_TIMESTAMP. Only
 *                   @p DW1000_TX_ERR_TOO_LATE is retried internally,
 *                   being the only one more lead time can cure.
 */
int dw1000_tx_extended_vsendv(dw1000_t *dw,
			      struct iovec *iovec, int iovcnt,
			      int tx_mode,
			      va_list ap);

static inline
int dw1000_tx_extended_sendv(dw1000_t *dw,
			     struct iovec *iovec, int iovcnt,
			     int tx_mode,
			     ...) {
    va_list ap;
    va_start(ap, tx_mode);
    int rc = dw1000_tx_extended_vsendv(dw, iovec, iovcnt, tx_mode, ap);
    va_end(ap);
    return rc;
}

static inline int
dw1000_tx_extended_send(dw1000_t *dw,
			uint8_t *data, size_t length, int tx_mode, ...) {
    struct iovec iovec = { .iov_base = data,
			   .iov_len  = length };
    va_list ap;
    va_start(ap, tx_mode);
    int rc = dw1000_tx_extended_vsendv(dw, &iovec, 1, tx_mode, ap);
    va_end(ap);
    return rc;
}

#endif


/** @} */

#endif
