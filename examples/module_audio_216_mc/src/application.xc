// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#include <string.h>
#include <debug_print.h>
#include <xassert.h>

#include "audio_216_mc.h"

static uint8_t mac_address[MACADDR_NUM_BYTES];

void
example_read_mac_address(otp_ports_t &otp_ports) {
    if (!otp_board_info_get_mac(otp_ports, 0, mac_address))
        fail("no MAC address in the OTP");
}

// lib_xtcp calls this
void
xtcp_configure_mac(unsigned netif_id, uint8_t address[MACADDR_NUM_BYTES]) {
    memcpy(address, mac_address, MACADDR_NUM_BYTES);
}

static void
make_session_name(aes67_session_name_t &name) {
    const char digits[] = "0123456789abcdef";
    size_t length = strlen(EXAMPLE_NAME);

    memcpy(name, EXAMPLE_NAME, length);
    name[length++] = ' ';
    for (size_t i = 3; i < 6; i++) {
        name[length++] = digits[mac_address[i] >> 4];
        name[length++] = digits[mac_address[i] & 0xf];
    }
    name[length] = '\0';
}

static void
print_stream(const char kind[], const aes67_stream_endpoint_info_t &info) {
    debug_printf("%s: state %d, %d channels at %d Hz, %d us, %d.%d.%d.%d:%d\n", kind, info.state, info.channel_count,
                 info.sample_rate, info.packet_time_us, info.dest_addr[0], info.dest_addr[1], info.dest_addr[2],
                 info.dest_addr[3], info.dest_port);
}

[[combinable]] void
example_application(client interface aes67_interface aes67) {
    // an administratively scoped group of our own
    uint8_t group[4] = {239, 69, mac_address[4], mac_address[5]};
    aes67_session_name_t name;
    aes67_status_t status;

    make_session_name(name);
    aes67.set_sample_rate(EXAMPLE_SAMPLE_RATE);

    // both wait for what they need: the first for the session to be announced
    status = aes67.subscribe(0, EXAMPLE_SUBSCRIBE_TO);
    debug_printf("receiving \"%s\": status %d\n", EXAMPLE_SUBSCRIBE_TO, status);
    status = aes67.advertise(0, name, group, 24, EXAMPLE_CHANNELS);
    debug_printf("sending \"%s\": status %d\n", name, status);

    while (1) {
        select {
        case aes67.event_ready():
            aes67_event_info_t event = aes67.get_event_info();

            switch (event.event_type) {
            case AES67_EVENT_TIME_SOURCE_INFO:
                debug_printf("PTP: %s\n", event.u.time_source_info.flags & AES67_TIME_SOURCE_INFO_PTP_LOCKED_FLAG
                                              ? "locked" : "not locked");
                break;
            case AES67_EVENT_MEDIA_CLOCK_INFO:
                debug_printf("media clock: %d Hz, locked %d times, unlocked %d\n", event.u.media_clock_info.rate,
                             event.u.media_clock_info.lock_counter, event.u.media_clock_info.unlock_counter);
                break;
            case AES67_EVENT_RECEIVER_INFO:
                print_stream("receiver", event.u.stream_endpoint_info.info);
                break;
            case AES67_EVENT_SENDER_INFO:
                print_stream("sender", event.u.stream_endpoint_info.info);
                break;
            case AES67_EVENT_NETWORK_INFO:
                debug_printf("network: link %d, address %d.%d.%d.%d\n", event.u.network_info.link_up,
                             event.u.network_info.ipaddr[0], event.u.network_info.ipaddr[1],
                             event.u.network_info.ipaddr[2], event.u.network_info.ipaddr[3]);
                break;
            case AES67_EVENT_SAP_ANNOUNCEMENT:
                debug_printf("%s \"%s\"\n",
                             event.u.sap_announcement.message_type == AES67_SAP_MESSAGE_ANNOUNCE ? "announced"
                                                                                                 : "withdrawn",
                             event.u.sap_announcement.session_name);
                break;
            default:
                break;
            }
            break;
        }
    }
}
