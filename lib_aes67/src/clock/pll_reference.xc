// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#include <xs1.h>
#include <string.h>

#include "pll_reference.h"

#define REFERENCE_EVENT_DELAY 50    // for the port to be done with the last
#define REFERENCE_MARGIN 200        // to make the next in time
#define REFERENCE_HORIZON 0xf000    // port times are 16 bits

static void
advance_reference(pll_reference_t &reference, const aes67_clock_servo_t &servo) {
    const uint32_t fraction = reference.edge_fraction + servo.half_period_fraction;

    reference.edge += servo.half_period + (fraction < reference.edge_fraction);
    reference.edge_fraction = fraction;
}

uint32_t
pll_reference_output(pll_reference_t &reference, const aes67_clock_servo_t &servo,
                     uint32_t now, out buffered port:32 p_fs) {
    if (!reference.is_deferred)
        advance_reference(reference, servo);
    reference.is_deferred = 0;
    // if we were kept from this, leave out whole periods, so that the phase is kept
    while ((int32_t)(reference.edge - now) < REFERENCE_MARGIN) {
        advance_reference(reference, servo);
        advance_reference(reference, servo);
        reference.missed += 2;
    }
    // which can put the next too far ahead for the port
    if ((int32_t)(reference.edge - now) > REFERENCE_HORIZON) {
        reference.is_deferred = 1;
        return reference.edge - servo.half_period + REFERENCE_EVENT_DELAY;
    }
    reference.level = ~reference.level;
    p_fs @ (reference.edge + reference.port_offset) & 0xffff <: reference.level;
    return reference.edge + REFERENCE_EVENT_DELAY;
}

uint32_t
pll_reference_init(pll_reference_t &reference, out buffered port:32 p_fs) {
    unsigned port_time;
    uint32_t now;
    timer t;

    p_fs <: 0 @ port_time;
    t :> now;
    memset(&reference, 0, sizeof(reference));
    // which edge of the grid is which does not matter: the servo measures what comes back
    reference.port_offset = port_time - now;
    reference.edge = now;
    return now + REFERENCE_EVENT_DELAY;
}
