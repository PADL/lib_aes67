// SPDX-License-Identifier: MIT
// Copyright (c) 2025-2026 PADL Software Pty Ltd. All rights reserved.

#include <xs1.h>
#include <string.h>

#include "aes67_internal.h"

#if NUM_AES67_RECEIVERS != 0
void
aes67_rtp_receiver(streaming chanend c_eth_rx_hp) {
    union {
        uint32_t words[AES67_FRAME_BUFFER_WORDS];
        uint8_t octets[AES67_FRAME_BUFFER_WORDS * 4];
    } buffer;
    ethernet_packet_info_t packet_info;
    uint32_t poll_time;
    timer t;

    t :> poll_time;

    while (1) {
        select {
        case ethernet_receive_hp_packet(c_eth_rx_hp, &buffer.octets[2], packet_info):
            uint32_t now;

            t :> now;
            if (packet_info.type == ETH_DATA) unsafe {
                aes67_receivers_handle_frame(&buffer.octets[2], packet_info.len, now);
            }
            break;
        case t when timerafter(poll_time) :> uint32_t now:
            aes67_receivers_poll(now);
            poll_time = now + AES67_RECEIVER_POLL_TIME;
            break;
        }
    }
}
#endif

#if NUM_AES67_SENDERS != 0
void
aes67_rtp_sender(client interface aes67_sender_control_if i_control,
                 client interface ethernet_cfg_if i_eth_cfg,
                 streaming chanend c_eth_tx_hp) {
    union {
        uint32_t words[AES67_FRAME_BUFFER_WORDS];
        uint8_t octets[AES67_FRAME_BUFFER_WORDS * 4];
    } buffer;
    uint32_t versions[NUM_AES67_SENDERS];
    uint32_t poll_time, polls = 0;
    timer t;

    memset(versions, 0, sizeof(versions));
    t :> poll_time;

    while (1) {
        t when timerafter(poll_time) :> void;
        poll_time += AES67_SENDER_POLL_TIME;

        if (polls-- == 0) {
            aes67_clock_map_t map;
            uint32_t called, returned, server_now;

            polls = AES67_SENDER_CONTROL_POLLS;
            t :> called;
            server_now = i_control.get_clock(map);
            t :> returned;
            unsafe {
                aes67_sender_set_clock(&map, server_now, called, returned);
            }
            for (int32_t id = 0; id < NUM_AES67_SENDERS; id++) {
                aes67_core_session_t session;

                if (i_control.get_session(id, versions[id], session)) {
                    uint8_t mac_addr[MACADDR_NUM_BYTES];

                    i_eth_cfg.get_macaddr(0, mac_addr);
                    unsafe {
                        aes67_sender_configure(id, &session, mac_addr, returned);
                    }
                }
            }
        }

        for (int32_t id = 0; id < NUM_AES67_SENDERS; id++) {
            uint32_t length;

            do {
                unsafe {
                    length = aes67_sender_next_frame(id, &buffer.octets[2]);
                }
                if (length != 0)
                    ethernet_send_hp_packet(c_eth_tx_hp, &buffer.octets[2], length, ETHERNET_ALL_INTERFACES);
            } while (length != 0);
        }
    }
}
#endif
