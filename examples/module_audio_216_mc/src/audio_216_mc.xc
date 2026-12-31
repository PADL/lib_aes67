// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#include <xs1.h>
#include <timer.h>
#include <xassert.h>

#include "audio_216_mc.h"

#define CS2100_ADDR 0x4e
#define CS4384_ADDR 0x18
#define CS5368_ADDR 0x4c

static void
write_reg(client interface i2c_master_if i2c, uint8_t device, uint8_t reg, uint8_t value) {
    if (i2c.write_reg(device, reg, value) != I2C_REGOP_SUCCESS)
        fail("no answer from a codec or the PLL");
}

void
pll_init(client interface i2c_master_if i2c) {
    // the reference has a period of 50 samples: 960 Hz for 48 kHz
    const uint32_t ratio = (AES67_PLL_REFERENCE_DIVIDER * MCLK_PER_SAMPLE) << 12;

    write_reg(i2c, CS2100_ADDR, 0x1e, 0x40); // Function 3: follow the reference with 16 Hz
    write_reg(i2c, CS2100_ADDR, 0x03, 0x05); // Device 1: the ratio as it is, and enable
    write_reg(i2c, CS2100_ADDR, 0x05, 0x01); // Global: enable
    write_reg(i2c, CS2100_ADDR, 0x16, 0x08); // Function 1: the crystal is 16 to 28 MHz
    write_reg(i2c, CS2100_ADDR, 0x17, 0x00); // Function 2: the ratio is 20.12
    write_reg(i2c, CS2100_ADDR, 0x06, ratio >> 24);
    write_reg(i2c, CS2100_ADDR, 0x07, ratio >> 16);
    write_reg(i2c, CS2100_ADDR, 0x08, ratio >> 8);
    write_reg(i2c, CS2100_ADDR, 0x09, ratio);
}

void
codecs_init(client interface i2c_master_if i2c, client output_gpio_if gpio[NUM_AUDIO_GPIO], codec_format_t format) {
    gpio[AUDIO_GPIO_DAC_RESET].output(0);
    gpio[AUDIO_GPIO_ADC_RESET].output(0);

    // the master clock is the CS2100's, not that of the oscillator with two frequencies
    gpio[AUDIO_GPIO_MCLK_SELECT].output(0);
    gpio[AUDIO_GPIO_PLL_SELECT].output(1);
    delay_milliseconds(2);

    gpio[AUDIO_GPIO_DAC_RESET].output(1);
    delay_milliseconds(1);
    // Mode Control 1: by registers, frozen, PCM, powered down
    write_reg(i2c, CS4384_ADDR, 0x02, 0b11000001);
    // PCM Control: the format, and find the speed
    write_reg(i2c, CS4384_ADDR, 0x03, format == CODEC_TDM ? 0b11000111 : 0b00010111);
    // Mode Control 1: powered up
    write_reg(i2c, CS4384_ADDR, 0x02, 0b10000000);

    gpio[AUDIO_GPIO_ADC_RESET].output(1);
    delay_milliseconds(1);
    // Global Mode Control: by registers, the master clock halved, the format, slave
    write_reg(i2c, CS5368_ADDR, 0x01, 0b10010011 | (format == CODEC_TDM ? 2 : 1) << 2);
    // Power Down: nothing
    write_reg(i2c, CS5368_ADDR, 0x06, 0);
}
