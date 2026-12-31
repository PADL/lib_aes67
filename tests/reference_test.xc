// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

/*
 * The reference for the PLL, as it leaves its port: XS2A in xsim, whose LoopbackPort
 * connects the port to another.
 */

#include <stdio.h>
#include <stdlib.h>
#include <platform.h>
#include <xs1.h>

#include "pll_reference.h"

#define EDGES 15

#ifndef RATE
#define RATE 48000
#endif

on tile[0]: out buffered port:32 p_out = XS1_PORT_1A;
on tile[0]: in port p_in = XS1_PORT_1B;

// The speed changes at a third of the way, and the task is held up at two thirds.
static void
output(uint32_t rate) {
    aes67_clock_servo_t servo;
    pll_reference_t reference;
    uint32_t next, now;
    timer t;

    unsafe {
        aes67_clock_servo_init(&servo, rate);
    }
    const uint32_t nominal = servo.half_period;
    next = pll_reference_init(reference, p_out);
    for (int i = 0; i < EDGES;) {
        t when timerafter(next) :> now;
        if (i == EDGES / 3 && servo.half_period == nominal)
            servo.half_period += 5; // about 100 ppm
        if (i == 2 * EDGES / 3 && !reference.is_deferred)
            t when timerafter(now + 60000) :> now;
        next = pll_reference_output(reference, servo, now, p_out);
        // one too far ahead takes two calls
        if (!reference.is_deferred)
            i++;
    }
}

static void
measure(uint32_t rate, uint32_t half_period, int &failures) {
    uint32_t last, now;
    int level = 0, slower = 0, held_up = 0;
    timer t;

    p_in when pinseq(1) :> level;
    t :> last;
    for (int i = 1; i < EDGES; i++) {
        p_in when pinsneq(level) :> level;
        t :> now;
        const int extra = (int)(now - last) - (int)half_period;

        last = now;
        // the fraction of a tick, and the time to get here
        if (extra >= -2 && extra <= 2)
            continue;
        if (extra >= 3 && extra <= 7) {
            slower++;
        } else if (extra > 2 * (int)half_period - 5 && extra < 2 * (int)half_period + 25) {
            held_up++; // two edges left out
        } else {
            printf("FAILED %d Hz: edge %d is %d ticks from its time\n", rate, i, extra);
            failures++;
        }
    }
    printf("%d Hz: %d edges, %d of them slower, %d held up\n", rate, EDGES, slower, held_up);
    if (slower < EDGES / 2 || held_up != 1)
        failures++;
}

int
main(void) {
    int failures = 0;

    par {
        output(RATE);
        // 960 Hz or 882 Hz
        measure(RATE, RATE % 44100 ? 52083 : 56689, failures);
    }
    printf("%d failures\n", failures);
    return failures != 0;
}
