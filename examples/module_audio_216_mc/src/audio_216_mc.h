// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#pragma once

/*
 * What the examples share: XMOS's xCORE-200 Multichannel Audio Platform (XR-AUDIO-216-MC),
 * with its CS4384 DAC, CS5368 ADC and CS2100-CP PLL, and an application.
 */

#include <stdint.h>
#include <ethernet.h>
#include <gpio.h>
#include <i2c.h>
#include <otp_board_info.h>
#include <smi.h>

#include "aes67.h"

// 48000 or 44100
#ifndef EXAMPLE_SAMPLE_RATE
#define EXAMPLE_SAMPLE_RATE 48000
#endif

// The session to receive. That which we send is named EXAMPLE_NAME and the last three octets
// of our MAC address.
#ifndef EXAMPLE_SUBSCRIBE_TO
#define EXAMPLE_SUBSCRIBE_TO "AES67 example"
#endif
#ifndef EXAMPLE_NAME
#define EXAMPLE_NAME "XMOS"
#endif

#define EXAMPLE_CHANNELS 8

// what the CS2100 makes
#define MCLK_PER_SAMPLE 512

// of the port that p_audio_shared is
enum audio_gpio {
    AUDIO_GPIO_DAC_RESET,
    AUDIO_GPIO_ADC_RESET,
    AUDIO_GPIO_PLL_SELECT,
    AUDIO_GPIO_MCLK_SELECT,
    NUM_AUDIO_GPIO
};
#define AUDIO_GPIO_PIN_MAP { 1, 6, 5, 7 }

typedef enum codec_format {
    CODEC_I2S,
    CODEC_TDM
} codec_format_t;

// The PLL starts when aes67_io_task() outputs its reference.
void pll_init(client interface i2c_master_if i2c);
void codecs_init(client interface i2c_master_if i2c,
                 client output_gpio_if gpio[NUM_AUDIO_GPIO],
                 codec_format_t format);

// Runs the AR8035 PHY.
[[combinable]] void phy_driver(client interface smi_if smi,
                               client interface ethernet_cfg_if eth,
                               out port p_reset);

// Reads our MAC address, for lib_xtcp and the application. Call this on the tile they are on,
// before they start.
void example_read_mac_address(otp_ports_t &otp_ports);

// Receives a session, and sends another.
[[combinable]] void example_application(client interface aes67_interface aes67);
