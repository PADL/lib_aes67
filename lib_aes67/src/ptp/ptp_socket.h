// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#pragma once

#include "aes67_internal.h"
#include "ptp.h"

/*
 * The PTP clock's sockets, and its timestamps, which are of the Ethernet MAC's tile.
 */
typedef struct _ptp_socket {
    int32_t event_rx;
    int32_t general_rx;
    int32_t event_tx;
    int32_t general_tx;
    uint32_t timer_offset;  // of our tile's timer from the MAC's
} ptp_socket_t;

#ifdef __XC__
void ptp_socket_init(ptp_socket_t &sockets, ptp_clock_t &ptp, client interface ethernet_cfg_if i_eth_cfg,
                     client xtcp_if i_xtcp, int is_follower_only);
void ptp_socket_handle_event(const ptp_socket_t &sockets, ptp_clock_t &ptp, client xtcp_if i_xtcp);
// sends what is due
void ptp_socket_poll(const ptp_socket_t &sockets, ptp_clock_t &ptp, client xtcp_if i_xtcp);
#endif
