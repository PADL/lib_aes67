// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

/*
 * AES67 to and from the codecs of the xCORE-200 Multichannel Audio Platform, by TDM: the
 * eight channels of a session are heard at its outputs, and its inputs are sent as another.
 *
 * Tile 1 has the Ethernet MAC, and tile 0 the rest.
 */

#include <platform.h>
#include <string.h>
#include <xs1.h>
#include <i2s.h>

#include "audio_216_mc.h"

on tile[0]: otp_ports_t otp_ports = OTP_PORTS_INITIALIZER;

on tile[1]: rgmii_ports_t rgmii_ports = RGMII_PORTS_INITIALIZER;
on tile[1]: port p_smi_mdio = XS1_PORT_1C;
on tile[1]: port p_smi_mdc = XS1_PORT_1D;
on tile[1]: out port p_eth_reset = XS1_PORT_4A;

on tile[0]: port p_i2c = XS1_PORT_4A;
on tile[0]: out port p_audio_shared = XS1_PORT_8C;
on tile[0]: out buffered port:32 p_pll_reference = XS1_PORT_1A;
on tile[0]: in port p_mclk = XS1_PORT_1F;
on tile[0]: out buffered port:32 p_fsync = XS1_PORT_1G;
on tile[0]: out port p_bclk = XS1_PORT_1H;
on tile[0]: in buffered port:32 p_din[1] = {XS1_PORT_1I};
on tile[0]: out buffered port:32 p_dout[1] = {XS1_PORT_1M};
on tile[0]: clock clk_bclk = XS1_CLKBLK_3;

enum ethernet_cfg_clients { CFG_TO_PHY, CFG_TO_XTCP, CFG_TO_MANAGER, CFG_TO_IO_TASK, CFG_TO_SENDER, NUM_CFG_CLIENTS };
enum xtcp_clients { XTCP_TO_MANAGER, XTCP_TO_IO_TASK, NUM_XTCP_CLIENTS };

static char gpio_pin_map[NUM_AUDIO_GPIO] = AUDIO_GPIO_PIN_MAP;

/*
 * There is a slot of 2.6 us for each sample, too little to do all that a frame needs in one.
 * The slots are, with lib_i2s receiving two behind what it sends:
 *
 *   send(0), restart_check(): the word clock's edge
 *   receive(7): the last of the frame before
 *   send(3): give that to the sender
 *   send(5): get the next frame from the receiver
 */
#pragma unsafe arrays
[[always_inline]] [[distributable]] static void
tdm_to_aes67(server tdm_callback_if tdm, client interface i2c_master_if i2c,
             client output_gpio_if gpio[NUM_AUDIO_GPIO]) {
    int32_t input[2][EXAMPLE_CHANNELS], output[2][EXAMPLE_CHANNELS];
    uint32_t in_frame = 0, out_frame = 0;

    memset(input, 0, sizeof(input));
    memset(output, 0, sizeof(output));
    pll_init(i2c);

    while (1) {
        select {
        case tdm.init(i2s_config_t &?i2s_config, tdm_config_t &?tdm_config):
            tdm_config.offset = -1;
            tdm_config.sync_len = 1;
            tdm_config.channels_per_frame = EXAMPLE_CHANNELS;
            codecs_init(i2c, gpio, CODEC_TDM);
            break;

        case tdm.restart_check() -> i2s_restart_t restart:
            timer t;
            uint32_t now;

            t :> now;
            aes67_media_clock_edge(now);
            restart = I2S_NO_RESTART;
            break;

        case tdm.receive(size_t index, int32_t sample):
            input[in_frame][index] = sample;
            if (index == EXAMPLE_CHANNELS - 1)
                in_frame ^= 1;
            break;

        case tdm.send(size_t index) -> int32_t sample:
            if (index == 0)
                out_frame ^= 1;
            sample = output[out_frame][index];
            if (index == 3) unsafe {
                aes67_submit_sender_samples(0, input[in_frame ^ 1], EXAMPLE_CHANNELS);
            }
            if (index == 5) unsafe {
                aes67_get_receiver_samples(0, output[out_frame ^ 1], EXAMPLE_CHANNELS);
            }
            break;
        }
    }
}

int
main(void) {
    ethernet_cfg_if i_eth_cfg[NUM_CFG_CLIENTS];
    ethernet_rx_if i_eth_rx[1];
    ethernet_tx_if i_eth_tx[1];
    streaming chan c_eth_rx_hp, c_eth_tx_hp, c_rgmii_cfg;
    smi_if i_smi;
    xtcp_if i_xtcp[NUM_XTCP_CLIENTS];
    interface aes67_interface i_aes67[1];
    interface aes67_media_control_if i_media;
    interface aes67_sender_control_if i_sender;
    i2c_master_if i_i2c[1];
    output_gpio_if i_gpio[NUM_AUDIO_GPIO];
    tdm_callback_if i_tdm;

    par {
        on tile[1]: rgmii_ethernet_mac(i_eth_rx, 1, i_eth_tx, 1, c_eth_rx_hp, c_eth_tx_hp, c_rgmii_cfg, rgmii_ports,
                                       ETHERNET_DISABLE_SHAPER);
        on tile[1].core[0]: rgmii_ethernet_mac_config(i_eth_cfg, NUM_CFG_CLIENTS, c_rgmii_cfg);
        on tile[1].core[0]: phy_driver(i_smi, i_eth_cfg[CFG_TO_PHY], p_eth_reset);
        on tile[1]: [[distribute]] smi(i_smi, p_smi_mdio, p_smi_mdc);

        on tile[0]: {
            xtcp_ipconfig_t ipconfig = {{0}, {0}, {0}}; // by DHCP

            example_read_mac_address(otp_ports);
            par {
                xtcp_lwip(i_xtcp, NUM_XTCP_CLIENTS, null, i_eth_cfg[CFG_TO_XTCP], i_eth_rx[0], i_eth_tx[0], ipconfig);
                aes67_manager(i_aes67, 1, i_xtcp[XTCP_TO_MANAGER], i_eth_cfg[CFG_TO_MANAGER], i_media, null);
                example_application(i_aes67[0]);
            }
        }
        on tile[0]: aes67_io_task(i_media, i_sender, p_pll_reference, i_eth_cfg[CFG_TO_IO_TASK],
                                  i_xtcp[XTCP_TO_IO_TASK], 0);
        on tile[0]: aes67_rtp_receiver(c_eth_rx_hp);
        on tile[0]: aes67_rtp_sender(i_sender, i_eth_cfg[CFG_TO_SENDER], c_eth_tx_hp);

        on tile[0]: [[distribute]] i2c_master_single_port(i_i2c, 1, p_i2c, 100, 0, 1, 0);
        on tile[0]: [[distribute]] output_gpio(i_gpio, NUM_AUDIO_GPIO, p_audio_shared, gpio_pin_map);
        on tile[0]: {
            configure_clock_src_divide(clk_bclk, p_mclk, MCLK_PER_SAMPLE / 256 / 2);
            configure_port_clock_output(p_bclk, clk_bclk);
            tdm_master(i_tdm, p_fsync, p_dout, 1, p_din, 1, clk_bclk);
        }
        on tile[0]: [[distribute]] tdm_to_aes67(i_tdm, i_i2c[0], i_gpio);
    }
    return 0;
}
