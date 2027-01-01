// SPDX-License-Identifier: MIT
// Copyright (c) 2025-2026 PADL Software Pty Ltd. All rights reserved.

#pragma once

/*
 * AES67 stack for XMOS
 */

#include <stdint.h>
#include <xccompat.h>
#include <ethernet.h>
#include <xtcp.h>
#include <quadflash.h>

#include "aes67_core.h"
#include "media_clock.h"

// compile time preprocessor defines

// AES67_DANTE_DSCP_COMPAT=1
// support Dante DSCP values

// AES67_FAST_CONNECT_ENABLED=1
// support for fast connect on startup of existing streams

// AES67_METERING=1
// enable metering API

// AES67_LINK_OFFSET_US=N
// the link offset to start with: how long after its packet is complete a sample is heard, a
// packet of less than 1 ms counting as 1 ms. it must exceed the network's delay and jitter

// AES67_RX_RING_FRAMES=N
// the size of each receiver's buffer, a power of two; a frame takes 32 octets. it limits the
// link offset: 1024, the default, allows 20 ms at 48 kHz, and 9.3 ms at 96 kHz

// NUM_AES67_RECEIVERS=N
// number of AES67 receivers

// NUM_AES67_SENDERS=M
// number of AES67 senders

#ifndef AES67_MAX_CHANNELS_PER_RECEIVER
#define AES67_MAX_CHANNELS_PER_RECEIVER 8
#endif

#ifndef NUM_AES67_RECEIVERS
#define NUM_AES67_RECEIVERS 4
#endif

#ifndef AES67_MAX_CHANNELS_PER_SENDER
#define AES67_MAX_CHANNELS_PER_SENDER 8
#endif

#ifndef NUM_AES67_SENDERS
#define NUM_AES67_SENDERS 2
#endif

#ifndef AES67_LINK_OFFSET_US
#define AES67_LINK_OFFSET_US 3000
#endif

// Of the streams received; what a session description does not say is 1 ms. We send packets of
// 1 ms, unless they would not fit in a frame.
#define AES67_PACKET_TIME_MIN_US 250

#ifndef AES67_NUM_MEDIA_OUTPUTS
#define AES67_NUM_MEDIA_OUTPUTS                                                \
    (AES67_MAX_CHANNELS_PER_RECEIVER * NUM_AES67_RECEIVERS)
#endif

#ifndef AES67_NUM_MEDIA_INPUTS
#define AES67_NUM_MEDIA_INPUTS                                                 \
    (AES67_MAX_CHANNELS_PER_SENDER * NUM_AES67_SENDERS)
#endif

typedef enum _aes67_status {
    AES67_STATUS_OK = 0,
    AES67_STATUS_INVALID_STREAM_ID,
    AES67_STATUS_ALREADY_SUBSCRIBED,
    AES67_STATUS_NOT_SUBSCRIBED,
    AES67_STATUS_NOT_IMPLEMENTED,
    AES67_STATUS_STREAM_NAME_MISMATCH,
    AES67_STATUS_SOCKET_ERROR,
    AES67_STATUS_UNSUPPORTED_RTP_VERSION,
    AES67_STATUS_UNKNOWN_RTP_ENCODING,
    AES67_STATUS_UNEXPECTED_RTP_PAYLOAD_TYPE,
    AES67_STATUS_BAD_PACKET_LENGTH,
    AES67_STATUS_RTP_PACKET_OUT_OF_SEQUENCE,
    AES67_STATUS_INVALID_SAMPLE_SIZE,
    AES67_STATUS_INVALID_CHANNEL_COUNT,
    AES67_STATUS_INVALID_SAMPLE_RATE,
    AES67_STATUS_INVALID_SDP_ADDRESS,
    AES67_STATUS_INVALID_SAP_PACKET,
    AES67_STATUS_INVALID_SESSION_DESCRIPTION,
    AES67_STATUS_OUT_OF_BUFFER_SPACE,
    AES67_STREAM_ALREADY_ADVERTISING,
    AES67_STREAM_NOT_ADVERTISED,
    AES67_STREAM_NOT_STREAMING,
    AES67_STREAM_INVALID_FRAME_COUNT,
    AES67_STATUS_INVALID_ETH_DEST_MAC,
    AES67_STATUS_INVALID_ETH_TYPE,
    AES67_STATUS_INVALID_IP_VERSION,
    AES67_STATUS_INVALID_IP_PROTOCOL,
    AES67_STATUS_INVALID_IP_SRC_ADDR,
    AES67_STATUS_INVALID_IP_DEST_ADDR,
    AES67_STATUS_INVALID_UDP_SRC_PORT,
    AES67_STATUS_INVALID_UDP_DEST_PORT,
    AES67_STATUS_INVALID_IP_CHECKSUM,
    AES67_STATUS_INVALID_PTP_ADDRESS,
    AES67_STATUS_RTP_PACKET_TOO_OLD,
    AES67_STATUS_INVALID_LINK_OFFSET,
    AES67_STATUS_INVALID_PTP_DOMAIN,
    AES67_STATUS_UNKNOWN_ERROR = 0xff
} aes67_status_t;

// for set_ptp_config() and aes67_io_task(): never be the PTP master
#define AES67_FLAG_PTP_FOLLOWER_ONLY 0x01
#define AES67_PTP_DOMAIN_MAX 127

#define AES67_TIME_SOURCE_INFO_PTP_LOCKED_FLAG 0x01

typedef struct _aes67_time_source_info {
    uint8_t ptp_id[8];
    uint16_t ptp_domain;
    uint8_t flags;
    uint8_t reserved;
} aes67_time_source_info_t;

typedef struct _aes67_media_clock_info {
    uint32_t active;         // there is a PTP clock to follow
    uint32_t rate;           // that set; a stream's is in its endpoint's info
    uint32_t lock_counter;   // times the word clock settled on the PTP clock
    uint32_t unlock_counter; // and lost it
} aes67_media_clock_info_t;

// of every receiver, as their streams may be mixed
typedef struct _aes67_link_offset_info {
    uint32_t link_offset_us;     // in effect: what was set, or the longest possible if that is less
    uint32_t max_link_offset_us; // at the media clock's rate
} aes67_link_offset_info_t;

#define AES67_SESSION_NAME_MAX 32
// the longest SDP string handled; hosts size their SDP transfers by it
#ifndef AES67_SDP_MAX_LEN
#define AES67_SDP_MAX_LEN (1024)
#endif
typedef char aes67_session_name_t[AES67_SESSION_NAME_MAX];

typedef enum _aes67_stream_state {
    // the stream is not sending or receiving
    AES67_STREAM_STATE_DISABLED = 0,
    // a receiver is taking up a new session, which the rest of the fields describe
    AES67_STREAM_STATE_UPDATING,
    // a receiver stream is configured but not yet streaming
    AES67_STREAM_STATE_POTENTIAL,
    // the stream is sending or receiving
    AES67_STREAM_STATE_ENABLED,
} aes67_stream_state_t;

/*
 * A receiver or sender slot as a host sees it: the session it is subscribed
 * to (or advertising) and the stream parameters in effect. The layout is
 * fixed so it can be carried over a serial link unchanged.
 */
typedef struct _aes67_stream_endpoint_info {
    uint8_t state;         // aes67_stream_state_t
    uint8_t sample_size;   // bytes per sample
    uint8_t channel_count;
    uint8_t payload_type;
    uint32_t sample_rate;
    uint32_t packet_time_us;
    uint8_t src_addr[4];
    uint8_t dest_addr[4];
    uint16_t dest_port;
    uint16_t reserved;
    uint32_t clock_offset;
    uint8_t gm_id[8];
    aes67_session_name_t session_name;
} aes67_stream_endpoint_info_t;

typedef struct _aes67_network_info {
    uint8_t ipaddr[4];
    uint8_t netmask[4];
    uint8_t gateway[4];
    uint8_t link_up;
    uint8_t reserved[3];
} aes67_network_info_t;

/*
 * A SAP announcement or deletion seen on the network, whether or not any
 * receiver is subscribed to it; hosts build their stream directories from these.
 */
typedef struct _aes67_sap_announcement {
    uint8_t message_type;  // aes67_sap_message_type_t
    uint8_t channel_count;
    uint8_t sample_size;   // bytes per sample
    uint8_t payload_type;
    uint32_t sample_rate;
    uint32_t packet_time_us;
    uint8_t origin_addr[4];
    uint8_t dest_addr[4];
    uint16_t dest_port;
    uint16_t ptp_domain;
    uint32_t clock_offset;
    uint8_t gm_id[8];
    aes67_session_name_t session_name;
} aes67_sap_announcement_t;

typedef enum _aes67_event_type {
    AES67_EVENT_NOOP = 0,
    AES67_EVENT_TIME_SOURCE_INFO,
    AES67_EVENT_MEDIA_CLOCK_INFO,
    AES67_EVENT_RECEIVER_INFO,
    AES67_EVENT_SENDER_INFO,
    AES67_EVENT_NETWORK_INFO,
    AES67_EVENT_SAP_ANNOUNCEMENT
} aes67_event_type_t;

typedef struct _aes67_event_info {
    aes67_event_type_t event_type;
    union {
        aes67_time_source_info_t time_source_info;
        aes67_media_clock_info_t media_clock_info;
        struct {
            int16_t id;
            int16_t reserved;
            aes67_stream_endpoint_info_t info;
        } stream_endpoint_info;
        aes67_network_info_t network_info;
        aes67_sap_announcement_t sap_announcement;
    } u;
} aes67_event_info_t;

typedef enum _aes67_sap_message_type {
    AES67_SAP_MESSAGE_ANNOUNCE = 0,
    AES67_SAP_MESSAGE_DELETE = 1
} aes67_sap_message_type_t;

#ifdef __XC__
interface aes67_interface {
    // receiver: a session is received once it has been announced
    aes67_status_t subscribe(int16_t id, const char session_name[]);
    aes67_status_t unsubscribe(int16_t id, const char session_name[]);

    // inject a SAP message, subscribing to/unsubscribe from stream
    aes67_status_t handle_sap_message(aes67_sap_message_type_t message_type, int16_t id, const char sdp_string[]);

    // sender
    aes67_status_t advertise(int16_t id,
                             const char session_name[],
                             uint8_t ip_addr[4],
                             uint32_t sample_size,   // bits per sample
                             uint32_t channel_count);
    aes67_status_t unadvertise(int16_t id);

    // control
    aes67_status_t get_time_source_info(aes67_time_source_info_t &info);
    aes67_status_t get_media_clock_info(aes67_media_clock_info_t &info);

    aes67_status_t set_sample_rate(uint32_t rate);
    // a change silences the receivers for about the new offset; fast connect remembers it
    aes67_status_t set_link_offset(uint32_t link_offset_us);
    aes67_status_t get_link_offset_info(aes67_link_offset_info_t &info);
    // the PTP domain, 0 to AES67_PTP_DOMAIN_MAX, and AES67_FLAG_PTP_FOLLOWER_ONLY or 0. AES67 uses domain 0, and
    // SMPTE ST 2059-2, for ST 2110, 127 by default. a new domain stops the audio until there is
    // a clock again; the same settings change nothing. they are not remembered
    aes67_status_t set_ptp_config(uint8_t domain, uint32_t flags);
    aes67_status_t get_receiver_info(int16_t id, aes67_stream_endpoint_info_t &info);
    aes67_status_t get_sender_info(int16_t id, aes67_stream_endpoint_info_t &info);
    // the SDP in effect for a subscribed receiver / advertising sender, else ""
    aes67_status_t get_receiver_sdp(int16_t id, char sdp[len], size_t len);
    aes67_status_t get_sender_sdp(int16_t id, char sdp[len], size_t len);
    aes67_status_t get_network_info(aes67_network_info_t &info);

    // events
    [[notification]] slave void event_ready();
    [[clears_notification]] aes67_event_info_t get_event_info();
};

/*
 * Tasks. These are, with the tiles they may run on:
 *
 *  - aes67_manager(): any. SAP, SDP and multicast groups; what a host talks to.
 *  - aes67_io_task(): that of the PLL reference port. PTP, the media clock and
 *    the PLL reference.
 *  - aes67_rtp_receiver(): that of aes67_io_task().
 *  - aes67_rtp_sender(): any.
 *
 * The task that sees the word clock which the PLL makes, on the tile of the receiver and
 * on that of the sender, calls aes67_media_clock_edge() at each edge of it, whether there
 * are streams or not. Then it reads or writes the samples of that edge's frame.
 */

// between aes67_manager() and aes67_io_task()
interface aes67_media_control_if {
    void start_receiver(int32_t id, const aes67_core_session_t &session);
    void stop_receiver(int32_t id);
    void start_sender(int32_t id, const aes67_core_session_t &session);
    void stop_sender(int32_t id);
    // aes67_stream_state_t
    uint8_t get_receiver_state(int32_t id);
    uint8_t get_sender_state(int32_t id);
    void set_sample_rate(uint32_t rate);
    void set_link_offset(uint32_t link_offset_us);
    void set_ptp_config(uint8_t domain, uint32_t flags);
    aes67_media_clock_info_t get_media_clock_info(void);
    aes67_time_source_info_t get_time_source_info(void);
};

// between aes67_rtp_sender() and aes67_io_task()
interface aes67_sender_control_if {
    // returns the server's timer
    uint32_t get_clock(aes67_clock_map_t &map);
    // false if it is still `version`; the session's sample rate is 0 if there is none
    int32_t get_session(int32_t id, uint32_t &version, aes67_core_session_t &session);
};

[[combinable]] void
aes67_manager(server interface aes67_interface i_aes67[num_aes67_clients],
              size_t num_aes67_clients,
              client xtcp_if i_xtcp,
              client interface ethernet_cfg_if i_eth_cfg,
              client interface aes67_media_control_if i_media,
              fl_QSPIPorts &?qspi_ports); // only required for fast connect

// p_fs outputs the reference for the PLL that makes the word clock: 960 Hz, or 882 Hz for
// multiples of 44.1 kHz
void aes67_io_task(server interface aes67_media_control_if i_media,
                   server interface aes67_sender_control_if ?i_sender,
                   out buffered port:32 p_fs,
                   client interface ethernet_cfg_if i_eth_cfg,
                   client xtcp_if i_xtcp,
                   uint32_t flags);

// depacketizer
void aes67_rtp_receiver(streaming chanend c_eth_rx_hp);

// packetizer
void aes67_rtp_sender(client interface aes67_sender_control_if i_control,
                      client interface ethernet_cfg_if i_eth_cfg,
                      streaming chanend c_eth_tx_hp);
#endif // __XC__

#ifdef __XC__
extern "C" {
#endif

// Call this at each word clock edge, with the tile's timer then. The clock is
// recovered from these, so this is needed even if there are no streams; it should not be
// called if the word clock is not made by the PLL that follows p_fs.
void aes67_media_clock_edge(uint32_t local_ts);

// Reads a receiver's samples for the latest edge, zeroing those it does not have. They
// are left justified. Returns the number of channels the stream has.
size_t aes67_get_receiver_samples(int32_t id, AES67_PTR(int32_t) samples, size_t len);

// Submits a sender's samples for the latest edge, one for each channel.
void aes67_submit_sender_samples(int32_t id, AES67_PTR(const int32_t) samples, size_t len);

#if AES67_METERING
enum aes67_meter_type_t {
    AES67_METER_INPUT = 0, // media input (sender/source)
    AES67_METER_OUTPUT = 1 // media output (receiver/sink)
};

void aes67_meter_init(enum aes67_meter_type_t type);
// the peak since the last call; of a receiver, from one frame in four
int aes67_meter_get(enum aes67_meter_type_t type, size_t index, REFERENCE_PARAM(int32_t, peak));
#endif

#ifdef __XC__
}
#endif
