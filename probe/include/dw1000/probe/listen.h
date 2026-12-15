/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_PROBE_LISTEN_H
#define DW1000_PROBE_LISTEN_H

/**
 * @file    listen.h
 * @brief   A radio history before a frame: the receiver on, then off.
 *
 *     receiver on        idle            the frame
 *     |<- listen_us ->|<- idle_us ->|    TXSTRT
 *     RXENAB          TRXOFF
 *
 * The roles that send can put one before a frame (`--listen`): seq
 * before its L frame, twr before the frame of the exchange it names.
 * Free of <dw1000/dw1000.h>.
 *
 * @addtogroup PROBE
 * @{
 */

#include <stdint.h>

/**
 * @brief The history: @p listen_us of receiver, then @p idle_us of idle
 *        radio, then the frame. @p listen_us 0 is none, and then
 *        @p idle_us is 0 too.
 */
struct dw1000_probe_listen {
    uint32_t listen_us;     /**< the receiver on, microseconds           */
    uint32_t idle_us;       /**< then down, the radio idle, until the
                                 frame's send; 0 sends straight after    */
};

/** @} */

#endif
