/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __DW1000_TIME_H__
#define __DW1000_TIME_H__

/**
 * @file    dw1000_time.h
 * @brief   Host time: the type, and the clock a port may provide.
 *
 * @details Includes nothing of the port, so a consumer that wants the
 *          host clock and not the driver (the probe's chip-free layer)
 *          includes this alone.
 *
 *          A port with a host clock defines DW1000_HOST_CLOCK to 1 in
 *          its <dw1000/osal.h>, and defines dw1000_now(), with external
 *          linkage, in its own source (port/<port>/dw/osal/src), so a
 *          translation unit that sees only this header links against
 *          it. A port without one defines no dw1000_now(): a call to it
 *          then fails at link time, and the chip's own clock is the only
 *          time there is. The port decides at compile time; it is not a
 *          user option.
 *
 * @addtogroup DW1000
 * @{
 */

#include <stdint.h>

/**
 * @def DW1000_HOST_CLOCK
 * @brief 1 when the port provides dw1000_now(), 0 when it does not.
 *
 * @details Set by the port in its <dw1000/osal.h>. Left undefined, it
 *          means 0: <dw1000/dw1000.h> applies that default once it has
 *          read the port's header, which this one never sees, so it is
 *          not defined here.
 */
#if defined(__DOXYGEN__)
#define DW1000_HOST_CLOCK
#endif

/**
 * @brief Host time, in microseconds.
 *
 * @details Monotonic, and wide enough never to wrap in practice. Its
 *          epoch is the port's: only differences between two readings
 *          mean anything.
 */
typedef uint64_t dw1000_time_t;

/**
 * @brief Now, in host time.
 *
 * @details Provided by a port that defines DW1000_HOST_CLOCK to 1.
 *          Monotonic.
 *
 *          Callable from a thread and from an interrupt handler the OS
 *          manages, the chip's interrupt handler included: it never
 *          blocks or sleeps. Not from an interrupt above the kernel's priority (a
 *          zero-latency or fast interrupt), since a port may read its
 *          clock under the kernel's lock (Zephyr's uptime, ChibiOS's
 *          32-bit time stamp). A port says in its own source when the
 *          clock needs starting first (cf2: dw1000_initialise()).
 *
 * @return microseconds since the port's epoch
 */
dw1000_time_t dw1000_now(void);

/** @} */

#endif
