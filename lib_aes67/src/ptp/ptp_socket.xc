// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#include <xs1.h>
#include <xassert.h>

#include "ptp_socket.h"

#define PTP_RECEIVE_MAX 192 // enough for the TLVs, which we skip

static const xtcp_ipaddr_t any_addr;
static const xtcp_ipaddr_t ptp_group = PTP_MULTICAST_ADDR;

// The offset is constant, the tiles' timers having one clock. Of a few readings, the one
// that took the least time is the closest.
static uint32_t
measure_timer_offset(client interface ethernet_cfg_if i_eth_cfg) {
    uint32_t offset = 0, shortest = 0xffffffff;
    timer t;

    for (int i = 0; i < 16; i++) {
        unsigned tile, theirs;
        uint32_t called, returned;

        t :> called;
        i_eth_cfg.get_tile_id_and_timer_value(tile, theirs);
        t :> returned;
        if (returned - called < shortest) {
            shortest = returned - called;
            offset = called + shortest / 2 - theirs;
        }
    }
    return offset;
}

static int32_t
open_receiver(client xtcp_if i_xtcp, uint16_t port_number) {
    const int32_t fd = i_xtcp.socket(XTCP_PROTOCOL_UDP);
    xtcp_error_code_t err;

    assert(fd >= 0);
    err = i_xtcp.listen(fd, port_number, any_addr);
    assert(err == XTCP_SUCCESS);
    return fd;
}

static int32_t
open_sender(client xtcp_if i_xtcp, uint16_t port_number, uint8_t dscp) {
    const int32_t fd = i_xtcp.socket(XTCP_PROTOCOL_UDP);
    uint8_t tos = dscp << 2;
    xtcp_error_code_t err;

    assert(fd >= 0);
    err = i_xtcp.connect(fd, port_number, ptp_group);
    assert(err == XTCP_SUCCESS);
    err = i_xtcp.setsockopt(fd, XTCP_SOCKET_LEVEL_IP, XTCP_IP_SOCKET_OPTION_TOS, &tos, 1);
    assert(err == XTCP_SUCCESS);
    return fd;
}

void
ptp_socket_init(ptp_socket_t &sockets,
                ptp_clock_t &ptp,
                client interface ethernet_cfg_if i_eth_cfg,
                client xtcp_if i_xtcp,
                int is_follower_only) {
    uint8_t mac_addr[MACADDR_NUM_BYTES];
    uint32_t now;
    timer t;

    sockets.timer_offset = measure_timer_offset(i_eth_cfg);

    i_xtcp.join_multicast_group(ptp_group);
    sockets.event_rx = open_receiver(i_xtcp, PTP_EVENT_PORT);
    sockets.general_rx = open_receiver(i_xtcp, PTP_GENERAL_PORT);
    sockets.event_tx = open_sender(i_xtcp, PTP_EVENT_PORT, DSCP_PTP_EVENT);
    sockets.general_tx = open_sender(i_xtcp, PTP_GENERAL_PORT, DSCP_PTP_GENERAL);

    i_eth_cfg.get_macaddr(0, mac_addr);
    t :> now;
    unsafe {
        ptp_init(&ptp, mac_addr, is_follower_only, now);
    }
}

void
ptp_socket_handle_event(const ptp_socket_t &sockets, ptp_clock_t &ptp, client xtcp_if i_xtcp) {
    uint8_t data[PTP_RECEIVE_MAX];
    xtcp_ipaddr_t source;
    uint16_t source_port;
    uint32_t ts, now;
    int32_t fd, length;
    timer t;

    switch (i_xtcp.get_event(fd)) {
    case XTCP_RECV_FROM_DATA:
        if (fd != sockets.event_rx && fd != sockets.general_rx)
            break;
        length = i_xtcp.recvfrom_timed(fd, data, sizeof(data), source, source_port, ts);
        if (length > 0) unsafe {
            ptp_receive(&ptp, data, length, ts + sockets.timer_offset);
        }
        break;
    case XTCP_IFUP:
        t :> now;
        unsafe {
            ptp_restart(&ptp, now);
        }
        break;
    default:
        break;
    }
}

void
ptp_socket_poll(const ptp_socket_t &sockets, ptp_clock_t &ptp, client xtcp_if i_xtcp) {
    ptp_message_t message;
    uint32_t now, ts;
    int32_t is_due;
    timer t;

    // one, as the reference for the PLL cannot wait for more
    t :> now;
    unsafe {
        is_due = ptp_poll(&ptp, now, &message);
    }
    if (!is_due)
        return;
    if (!message.is_event) {
        i_xtcp.send(sockets.general_tx, message.data, message.length);
    } else if (i_xtcp.send_timed(sockets.event_tx, message.data, message.length, ts) >= 0) unsafe {
        ptp_sent(&ptp, ts + sockets.timer_offset);
    }
}
