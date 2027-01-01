// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#include <string.h>

#include "aes67_session.h"

aes67_status_t
aes67_session_check(const aes67_core_session_t *session) {
    if ((session->dest_addr[0] & 0xf0) != 224)
        return AES67_STATUS_INVALID_SDP_ADDRESS;
    if (session->sample_rate % 48000 && session->sample_rate % 44100)
        return AES67_STATUS_INVALID_SAMPLE_RATE;
    // without this the samples cannot be placed on our media clock
    if (!(session->flags & AES67_CORE_FLAG_DIRECT_CLOCK))
        return AES67_STATUS_INVALID_SESSION_DESCRIPTION;
    // the receiver could not keep up with several streams of shorter packets
    if (session->packet_time_us < AES67_PACKET_TIME_MIN_US ||
        session->frames_per_packet * session->channel_count * session->sample_size > AES67_FRAME_MAX)
        return AES67_STATUS_BAD_PACKET_LENGTH;
    return AES67_STATUS_OK;
}

aes67_status_t
aes67_session_parse(const char *sdp, uint32_t length, aes67_core_session_t *session) {
    switch (aes67_core_parse_sdp(sdp, length, session)) {
    case AES67_CORE_OK:
        return AES67_STATUS_OK;
    case AES67_CORE_UNKNOWN_ENCODING:
        return AES67_STATUS_UNKNOWN_RTP_ENCODING;
    default:
        return AES67_STATUS_INVALID_SESSION_DESCRIPTION;
    }
}

int32_t
aes67_session_is_same_stream(const aes67_core_session_t *a, const aes67_core_session_t *b) {
    aes67_core_session_t other = *b;

    memcpy(other.name, a->name, sizeof(other.name));
    memcpy(other.key, a->key, sizeof(other.key));
    other.session_id = a->session_id;
    other.session_version = a->session_version;
    memcpy(other.origin_addr, a->origin_addr, sizeof(other.origin_addr));
    other.ttl = a->ttl;
    // we follow our own master, whichever it says is its
    other.ptp_domain = a->ptp_domain;
    memcpy(other.gm_id, a->gm_id, sizeof(other.gm_id));
    return memcmp(a, &other, sizeof(other)) == 0;
}

// A millisecond, which every AES67 receiver supports (AES67-2018 Clause 7.2), or if such a
// packet would not fit in a frame, a quarter of one. The former is 48 samples at 44.1 kHz too.
static int32_t
set_packet_time(aes67_core_session_t *session) {
    static const uint8_t frames_at_48k[] = {48, 12};
    const uint32_t base_rate = session->sample_rate % 44100 == 0 ? 44100 : 48000;

    for (size_t i = 0; i < sizeof(frames_at_48k); i++) {
        const uint32_t frames = frames_at_48k[i] * (session->sample_rate / base_rate);

        if (frames * session->channel_count * session->sample_size > AES67_FRAME_MAX - AES67_CORE_HEADERS_MAX)
            continue;
        session->frames_per_packet = frames;
        session->packet_time_us = frames * 10000 / (session->sample_rate / 100);
        return 1;
    }
    return 0;
}

aes67_status_t
aes67_sender_slot_init(aes67_sender_slot_t *slot,
                       const char *name,
                       const uint8_t *dest_addr,
                       uint32_t sample_size,
                       uint32_t channel_count,
                       uint32_t sample_rate,
                       uint32_t session_id) {
    aes67_core_session_t *session = &slot->session;

    memset(slot, 0, sizeof(*slot));

    switch (sample_size) {
    case 16:
        session->encoding = AES67_CORE_L16;
        break;
    case 24:
        session->encoding = AES67_CORE_L24;
        break;
    case 32:
        session->encoding = AES67_CORE_L32;
        break;
    default:
        return AES67_STATUS_INVALID_SAMPLE_SIZE;
    }
    if (channel_count == 0 || channel_count > AES67_MAX_CHANNELS_PER_SENDER)
        return AES67_STATUS_INVALID_CHANNEL_COUNT;
    if ((dest_addr[0] & 0xf0) != 224)
        return AES67_STATUS_INVALID_SDP_ADDRESS;

    strncpy(session->name, name, sizeof(session->name) - 1);
    memcpy(session->dest_addr, dest_addr, sizeof(session->dest_addr));
    session->session_id = session_id;
    session->session_version = session_id;
    session->sample_size = (uint8_t)(sample_size / 8);
    session->channel_count = (uint16_t)channel_count;
    session->sample_rate = sample_rate;
    session->payload_type = (uint8_t)(96 + session_id % 32);
    session->dest_port = AES67_RTP_PORT;
    session->ttl = aes67_multicast_ttl(dest_addr);
    // the offset is always zero, which SMPTE ST 2110 requires
    session->flags = AES67_CORE_FLAG_DIRECT_CLOCK;
    if (!set_packet_time(session))
        return AES67_STATUS_BAD_PACKET_LENGTH;

    slot->is_advertising = 1;
    return AES67_STATUS_OK;
}

int32_t
aes67_sender_slot_update(aes67_sender_slot_t *slot,
                         uint32_t sample_rate,
                         const uint8_t *src_addr,
                         const aes67_time_source_info_t *time_source) {
    aes67_core_session_t *session = &slot->session;
    const aes67_core_session_t old = *session;

    session->sample_rate = sample_rate;
    set_packet_time(session);
    memcpy(session->src_addr, src_addr, sizeof(session->src_addr));
    memcpy(session->origin_addr, src_addr, sizeof(session->origin_addr));
    memcpy(session->gm_id, time_source->ptp_id, sizeof(session->gm_id));
    session->ptp_domain = (uint8_t)time_source->ptp_domain;

    if (memcmp(&old, session, sizeof(old)) == 0)
        return 0;
    session->session_version++;
    return 1;
}

void
aes67_session_to_endpoint_info(const aes67_core_session_t *session,
                               uint8_t state,
                               const char *name,
                               aes67_stream_endpoint_info_t *info) {
    memset(info, 0, sizeof(*info));
    info->state = state;
    info->sample_size = session->sample_size;
    info->channel_count = session->channel_count > AES67_MAX_CHANNELS_PER_RECEIVER ? AES67_MAX_CHANNELS_PER_RECEIVER
                                                                                    : (uint8_t)session->channel_count;
    info->payload_type = session->payload_type;
    info->sample_rate = session->sample_rate;
    info->packet_time_us = session->packet_time_us;
    memcpy(info->src_addr, session->src_addr, sizeof(info->src_addr));
    memcpy(info->dest_addr, session->dest_addr, sizeof(info->dest_addr));
    info->dest_port = session->dest_port;
    info->clock_offset = session->clock_offset;
    memcpy(info->gm_id, session->gm_id, sizeof(info->gm_id));
    strncpy(info->session_name, name, sizeof(info->session_name) - 1);
}

void
aes67_session_to_announcement(const aes67_core_session_t *session,
                              aes67_sap_message_type_t message_type,
                              aes67_sap_announcement_t *announcement) {
    memset(announcement, 0, sizeof(*announcement));
    announcement->message_type = (uint8_t)message_type;
    announcement->channel_count = (uint8_t)session->channel_count;
    announcement->sample_size = session->sample_size;
    announcement->payload_type = session->payload_type;
    announcement->sample_rate = session->sample_rate;
    announcement->packet_time_us = session->packet_time_us;
    memcpy(announcement->origin_addr, session->origin_addr, sizeof(announcement->origin_addr));
    memcpy(announcement->dest_addr, session->dest_addr, sizeof(announcement->dest_addr));
    announcement->dest_port = session->dest_port;
    announcement->ptp_domain = session->ptp_domain;
    announcement->clock_offset = session->clock_offset;
    memcpy(announcement->gm_id, session->gm_id, sizeof(announcement->gm_id));
    memcpy(announcement->session_name, session->name, sizeof(announcement->session_name));
}

/*
 * Fast connect
 */

static uint32_t
fast_connect_checksum(const aes67_fast_connect_image_t *image) {
    const uint8_t *p = (const uint8_t *)&image->link_offset_us, *end = (const uint8_t *)(image + 1);
    uint32_t hash = 2166136261; // FNV-1a

    while (p != end)
        hash = (hash ^ *p++) * 16777619;
    return hash;
}

void
aes67_fast_connect_save(const aes67_receiver_slot_t *slots, uint32_t link_offset_us,
                        aes67_fast_connect_image_t *image) {
    memset(image, 0, sizeof(*image));
    image->magic = AES67_FAST_CONNECT_MAGIC;
    image->size = sizeof(*image);
    image->link_offset_us = link_offset_us;
    for (size_t id = 0; id < NUM_AES67_RECEIVERS; id++) {
        if (!slots[id].has_session)
            continue;
        image->slots[id] = slots[id];
        // these are not the session's, and would only wear the flash
        image->slots[id].last_seen = 0;
        image->slots[id].is_joined = 0;
    }
    image->checksum = fast_connect_checksum(image);
}

void
aes67_fast_connect_set_link_offset(aes67_fast_connect_image_t *image, uint32_t link_offset_us) {
    image->link_offset_us = link_offset_us;
    image->checksum = fast_connect_checksum(image);
}

int32_t
aes67_fast_connect_is_valid(const aes67_fast_connect_image_t *image) {
    return image->magic == AES67_FAST_CONNECT_MAGIC && image->size == sizeof(*image) &&
           image->checksum == fast_connect_checksum(image);
}
