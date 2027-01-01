// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#include <xs1.h>
#include <string.h>

#include "aes67_internal.h"
#include "pll_reference.h"
#include "ptp_socket.h"

/*
 * PTP, the media clock and the reference for the PLL that makes the word clock. See
 * media_clock.h.
 */

#define CLOCK_PUBLISH_TIME (XS1_TIMER_KHZ * 10)
#define PTP_POLL_TIME (XS1_TIMER_KHZ / 4)

typedef struct sender_slot {
    uint32_t version;
    aes67_core_session_t session;
} sender_slot_t;

static uint32_t
publish_clock(const ptp_clock_t &ptp, uint32_t rate, int32_t &adjust, aes67_clock_map_t &map) {
    aes67_ptp_reference_t reference;
    uint32_t now;
    timer t;

    t :> now;
    unsafe {
        const int is_valid = ptp_is_valid(&ptp, now);

        ptp_get_reference(&ptp, &reference);
        // keep to the last speed known while there is no master
        if (is_valid)
            adjust = reference.adjust;
        aes67_clock_map_init(&map, &reference, rate, now, is_valid);
        aes67_media_clock_publish(aes67_media_clock_get(), &map);
    }
    return now;
}

void
aes67_io_task(server interface aes67_media_control_if i_media,
              server interface aes67_sender_control_if ?i_sender,
              out buffered port:32 p_fs,
              client interface ethernet_cfg_if i_eth_cfg,
              client xtcp_if i_xtcp,
              uint32_t flags) {
#if NUM_AES67_SENDERS != 0
    sender_slot_t senders[NUM_AES67_SENDERS];
#endif
    pll_reference_t reference;
    aes67_clock_servo_t servo;
    aes67_clock_map_t map;
    ptp_socket_t sockets;
    ptp_clock_t ptp;
    uint32_t rate = AES67_DEFAULT_SAMPLE_RATE;
    uint32_t reference_time, ptp_time, publish_time, servo_time;
    int32_t adjust = 0;
    timer reference_timer, ptp_timer;

#if NUM_AES67_SENDERS != 0
    memset(senders, 0, sizeof(senders));
#endif

    ptp_socket_init(sockets, ptp, i_eth_cfg, i_xtcp, flags & AES67_FLAG_PTP_FOLLOWER_ONLY);

    unsafe {
        aes67_clock_servo_init(&servo, rate);
    }
    ptp_time = publish_time = servo_time = publish_clock(ptp, rate, adjust, map);
    reference_time = pll_reference_init(reference, p_fs);

    while (1) {
#pragma ordered
        select {
        case reference_timer when timerafter(reference_time) :> uint32_t now:
            reference_time = pll_reference_output(reference, servo, now, p_fs);
            break;

        case i_xtcp.event_ready():
            ptp_socket_handle_event(sockets, ptp, i_xtcp);
            break;

        case ptp_timer when timerafter(ptp_time) :> uint32_t now:
            ptp_socket_poll(sockets, ptp, i_xtcp);
            ptp_time = now + PTP_POLL_TIME;
            if ((int32_t)(now - publish_time) >= 0) {
                publish_clock(ptp, rate, adjust, map);
                publish_time += CLOCK_PUBLISH_TIME;
            }
            if ((int32_t)(now - servo_time) >= 0) {
                unsafe {
                    aes67_clock_servo_update(&servo, aes67_media_clock_get(), adjust);
                }
                servo_time += AES67_SERVO_PERIOD;
            }
            break;

        case i_media.start_receiver(int32_t id, const aes67_core_session_t &session):
#if NUM_AES67_RECEIVERS != 0
            aes67_core_session_t local_session = session;

            if (is_valid_receiver_id(id)) unsafe {
                aes67_receiver_configure(id, &local_session);
            }
#endif
            break;
        case i_media.stop_receiver(int32_t id):
#if NUM_AES67_RECEIVERS != 0
            if (is_valid_receiver_id(id)) unsafe {
                aes67_receiver_configure(id, NULL);
            }
#endif
            break;
        case i_media.start_sender(int32_t id, const aes67_core_session_t &session):
#if NUM_AES67_SENDERS != 0
            if (is_valid_sender_id(id)) {
                senders[id].session = session;
                senders[id].version++;
            }
#endif
            break;
        case i_media.stop_sender(int32_t id):
#if NUM_AES67_SENDERS != 0
            if (is_valid_sender_id(id)) {
                memset(&senders[id].session, 0, sizeof(senders[id].session));
                senders[id].version++;
            }
#endif
            break;
        case i_media.get_receiver_state(int32_t id) -> uint8_t state:
            state = AES67_STREAM_STATE_DISABLED;
#if NUM_AES67_RECEIVERS != 0
            if (is_valid_receiver_id(id))
                state = aes67_receiver_state(id);
#endif
            break;
        case i_media.get_sender_state(int32_t id) -> uint8_t state:
            state = AES67_STREAM_STATE_DISABLED;
#if NUM_AES67_SENDERS != 0
            // as for a receiver, one without a clock is waiting
            if (is_valid_sender_id(id) && senders[id].session.sample_rate != 0)
                state = map.valid && senders[id].session.sample_rate == rate ? AES67_STREAM_STATE_ENABLED
                                                                             : AES67_STREAM_STATE_POTENTIAL;
#endif
            break;
        case i_media.set_sample_rate(uint32_t new_rate):
            if (new_rate != rate) {
                rate = new_rate;
                publish_clock(ptp, rate, adjust, map);
            }
            break;
        case i_media.set_link_offset(uint32_t link_offset_us):
#if NUM_AES67_RECEIVERS != 0
            aes67_receivers_set_link_offset(link_offset_us);
#endif
            break;
        case i_media.set_ptp_config(uint8_t domain, uint32_t ptp_flags):
            uint32_t now;

            ptp_timer :> now;
            unsafe {
                ptp_configure(&ptp, domain, ptp_flags & AES67_FLAG_PTP_FOLLOWER_ONLY, now);
            }
            publish_clock(ptp, rate, adjust, map);
            break;
        case i_media.get_media_clock_info(void) -> aes67_media_clock_info_t info:
            info.active = map.valid;
            info.rate = rate;
            info.lock_counter = servo.lock_counter;
            info.unlock_counter = servo.unlock_counter;
            break;
        case i_media.get_time_source_info(void) -> aes67_time_source_info_t info:
            uint8_t grandmaster[8];

            unsafe {
                ptp_get_grandmaster(&ptp, grandmaster);
            }
            memcpy(info.ptp_id, grandmaster, sizeof(info.ptp_id));
            info.ptp_domain = (uint16_t)ptp.domain;
            info.flags = map.valid ? AES67_TIME_SOURCE_INFO_PTP_LOCKED_FLAG : 0;
            info.reserved = 0;
            break;

        case !isnull(i_sender) => i_sender.get_clock(aes67_clock_map_t &out_map) -> uint32_t now:
            out_map = map;
            ptp_timer :> now;
            break;
        case !isnull(i_sender) => i_sender.get_session(int32_t id, uint32_t &version, aes67_core_session_t &session) -> int32_t is_changed:
            is_changed = 0;
#if NUM_AES67_SENDERS != 0
            if (is_valid_sender_id(id) && version != senders[id].version) {
                version = senders[id].version;
                session = senders[id].session;
                is_changed = 1;
            }
#endif
            break;
        }
    }
}
