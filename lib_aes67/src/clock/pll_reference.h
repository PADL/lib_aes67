// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#pragma once

#include "media_clock.h"

/*
 * The reference is output by timed port writes, each made just after the last took
 * effect. The port's counter has 16 bits, and half a period is less than that.
 */

typedef struct pll_reference {
    uint32_t edge;          // time of the last edge output, on our timer
    uint32_t edge_fraction; // Q32
    uint32_t port_offset;   // of the port's counter from our timer
    uint32_t level;
    uint32_t is_deferred;   // the next edge is too far ahead for the port's counter
    uint32_t missed;        // edges
} pll_reference_t;

// These return when to call pll_reference_output() next. It must be called within half a
// period less 2 us; if it is not, whole periods are left out.
uint32_t pll_reference_init(pll_reference_t &reference, out buffered port:32 p_fs);
uint32_t pll_reference_output(pll_reference_t &reference, const aes67_clock_servo_t &servo,
                              uint32_t now, out buffered port:32 p_fs);
