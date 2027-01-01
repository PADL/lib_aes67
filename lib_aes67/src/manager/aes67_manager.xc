// SPDX-License-Identifier: MIT
// Copyright (c) 2025-2026 PADL Software Pty Ltd. All rights reserved.

#include <xassert.h>
#include <string.h>

#include "aes67_internal.h"
#include "aes67_session.h"

static const xtcp_ipaddr_t any_addr;
static const xtcp_ipaddr_t sap_mcast_group = {239, 255, 255, 255};
static const uint8_t all_hosts_mac[MACADDR_NUM_BYTES] = {0x01, 0x00, 0x5e, 0x00, 0x00, 0x01};

static uint32_t sample_rate = AES67_DEFAULT_SAMPLE_RATE;
static uint32_t link_offset = AES67_LINK_OFFSET_US;

/*
 * Event state for hosts: the last values handed out, so only changes are
 * reported, plus a small queue of SAP announcements. The IO task is polled
 * once a second; the UART only carries what changed.
 */
#define AES67_STATUS_POLL_TIME (XS1_TIMER_HZ) // 1 second
#define AES67_SAP_ANNOUNCEMENT_QUEUE_LEN 4

static uint32_t pending_events = 0;
static uint32_t pending_receiver_events = 0;
static uint32_t pending_sender_events = 0;
static aes67_time_source_info_t last_time_source_info;
static aes67_media_clock_info_t last_media_clock_info;
#if NUM_AES67_RECEIVERS != 0
static aes67_stream_endpoint_info_t last_receiver_info[NUM_AES67_RECEIVERS];
#endif
#if NUM_AES67_SENDERS != 0
static aes67_stream_endpoint_info_t last_sender_info[NUM_AES67_SENDERS];
#endif
static aes67_sap_announcement_t sap_announcement_queue[AES67_SAP_ANNOUNCEMENT_QUEUE_LEN];
static size_t sap_announcement_head = 0;
static size_t sap_announcement_count = 0;
static uint8_t network_link_up = 0;

/*
 * We don't cache the announcements of sessions that are not subscribed to, for want of
 * memory. A subscription therefore waits for the session's next announcement, except at
 * startup, when fast connect remembers it.
 */
#if NUM_AES67_RECEIVERS != 0
static aes67_receiver_slot_t receiver_slots[NUM_AES67_RECEIVERS];
#endif
#if NUM_AES67_SENDERS != 0
static aes67_sender_slot_t sender_slots[NUM_AES67_SENDERS];
#endif

// a SAP packet, or a session description on its way to or from a host
static uint8_t scratch[AES67_SAP_MAX_LEN];

/* Announcements are queued for the host. A queued message for the same session is
 * superseded rather than duplicated, and a full queue drops the oldest entry: SAP
 * repeats announcements but sends a deletion once. */
static void sap_enqueue_announcement(aes67_sap_message_type_t message_type,
                                     const aes67_core_session_t &session) {
    aes67_sap_announcement_t announcement;
    size_t slot, i;

    unsafe {
        aes67_session_to_announcement(&session, message_type, &announcement);
    }
    /* a session is identified by its SAP originating source and its name */
    for (i = 0; i < sap_announcement_count; i++) {
        slot = (sap_announcement_head + i) % AES67_SAP_ANNOUNCEMENT_QUEUE_LEN;
        if (memcmp(sap_announcement_queue[slot].origin_addr, announcement.origin_addr,
                   sizeof(announcement.origin_addr)) == 0 &&
            memcmp(sap_announcement_queue[slot].session_name, announcement.session_name,
                   sizeof(announcement.session_name)) == 0) {
            memcpy(&sap_announcement_queue[slot], &announcement, sizeof(announcement));
            pending_events |= BIT(AES67_EVENT_SAP_ANNOUNCEMENT);
            return;
        }
    }

    if (sap_announcement_count == AES67_SAP_ANNOUNCEMENT_QUEUE_LEN) {
        sap_announcement_head = (sap_announcement_head + 1) % AES67_SAP_ANNOUNCEMENT_QUEUE_LEN;
        sap_announcement_count--;
    }
    slot = (sap_announcement_head + sap_announcement_count) % AES67_SAP_ANNOUNCEMENT_QUEUE_LEN;
    memcpy(&sap_announcement_queue[slot], &announcement, sizeof(announcement));
    sap_announcement_count++;
    pending_events |= BIT(AES67_EVENT_SAP_ANNOUNCEMENT);
}

#if NUM_AES67_RECEIVERS != 0

/*
 * Multicast groups. lwIP joins, which makes the MAC pass the group's frames to it; we
 * move them to the high priority queue, which the receiver reads.
 */

static void multicast_filter(const uint8_t group[4], ethernet_macaddr_filter_t &filter) {
    filter.addr[0] = 0x01;
    filter.addr[1] = 0x00;
    filter.addr[2] = 0x5e;
    filter.addr[3] = group[1] & 0x7f;
    filter.addr[4] = group[2];
    filter.addr[5] = group[3];
    filter.appdata = 0;
}

// Whether a receiver other than `id` has joined the group, or, as 32 groups share each
// MAC address, one with the same address.
static int is_group_shared(int32_t id, const uint8_t group[4], int is_mac_enough) {
    for (int32_t i = 0; i < NUM_AES67_RECEIVERS; i++) {
        const aes67_receiver_slot_t &slot = receiver_slots[i];

        if (i == id || !slot.is_joined)
            continue;
        if (memcmp(slot.session.dest_addr, group, 4) == 0)
            return 1;
        if (is_mac_enough && ((slot.session.dest_addr[1] ^ group[1]) & 0x7f) == 0 &&
            memcmp(&slot.session.dest_addr[2], &group[2], 2) == 0)
            return 1;
    }
    return 0;
}

static void leave_group(client xtcp_if i_xtcp, client interface ethernet_cfg_if i_eth_cfg, int32_t id) {
    aes67_receiver_slot_t &slot = receiver_slots[id];
    ethernet_macaddr_filter_t filter;
    xtcp_ipaddr_t group;

    if (!slot.is_joined)
        return;

    slot.is_joined = 0;
    memcpy(group, slot.session.dest_addr, sizeof(group));
    if (!is_group_shared(id, group, 1)) {
        multicast_filter(group, filter);
        i_eth_cfg.del_macaddr_filter(0, 1, filter);
    }
    if (!is_group_shared(id, group, 0))
        i_xtcp.leave_multicast_group(group);
}

static void join_group(client xtcp_if i_xtcp, client interface ethernet_cfg_if i_eth_cfg, int32_t id) {
    aes67_receiver_slot_t &slot = receiver_slots[id];
    ethernet_macaddr_filter_t filter;
    xtcp_ipaddr_t group;

    memcpy(group, slot.session.dest_addr, sizeof(group));
    multicast_filter(group, filter);
    if (!is_group_shared(id, group, 0)) {
        i_xtcp.join_multicast_group(group);
        i_eth_cfg.del_macaddr_filter(0, 0, filter);
    }
    if (!is_group_shared(id, group, 1))
        i_eth_cfg.add_macaddr_filter(0, 1, filter);
    slot.is_joined = 1;
}

#if AES67_FAST_CONNECT_ENABLED
typedef union fast_connect_buffer {
    aes67_fast_connect_image_t image;
    uint8_t pages[AES67_FAST_CONNECT_PAGES][AES67_FLASH_PAGE_SIZE];
} fast_connect_buffer_t;

// false if nothing is stored
static int fast_connect_load(fast_connect_buffer_t &buffer) {
    int is_valid = 0;

    if (fl_getPageSize() != AES67_FLASH_PAGE_SIZE)
        return 0;
    for (uint32_t i = 0; i < AES67_FAST_CONNECT_PAGES; i++)
        if (fl_readDataPage(i, buffer.pages[i]) != 0)
            return 0;
    unsafe {
        is_valid = aes67_fast_connect_is_valid(&buffer.image);
    }
    return is_valid;
}

// A change of link offset keeps the sessions that are stored, as some may not have been started
// yet, or have gone until their sender returns.
static void fast_connect_store(int keeps_sessions) {
    fast_connect_buffer_t buffer;
    uint8_t stored[AES67_FLASH_PAGE_SIZE];
    uint32_t size = 0;
    int is_stored = 1;

    if (fl_getPageSize() != AES67_FLASH_PAGE_SIZE)
        return;

    if (keeps_sessions && fast_connect_load(buffer)) {
        if (buffer.image.link_offset_us == link_offset)
            return;
        unsafe {
            aes67_fast_connect_set_link_offset(&buffer.image, link_offset);
        }
    } else {
        memset(&buffer, 0, sizeof(buffer));
        unsafe {
            aes67_fast_connect_save(receiver_slots, link_offset, &buffer.image);
        }
    }
    // spare the flash what it has already
    for (uint32_t i = 0; i < AES67_FAST_CONNECT_PAGES && is_stored; i++)
        is_stored = fl_readDataPage(i, stored) == 0 && memcmp(buffer.pages[i], stored, sizeof(stored)) == 0;
    if (is_stored)
        return;

    for (uint32_t i = 0; size < sizeof(buffer); i++) {
        size += fl_getDataSectorSize(i);
        if (fl_eraseDataSector(i) != 0) {
            debug_printf("AES67 fast connect: could not erase sector %d\n", i);
            return;
        }
    }
    for (uint32_t i = 0; i < AES67_FAST_CONNECT_PAGES; i++) {
        if (fl_writeDataPage(i, buffer.pages[i]) != 0) {
            debug_printf("AES67 fast connect: could not write page %d\n", i);
            return;
        }
    }
}

static void link_offset_restore(client interface aes67_media_control_if i_media) {
    fast_connect_buffer_t buffer;

    if (!fast_connect_load(buffer))
        return;
    link_offset = buffer.image.link_offset_us;
    i_media.set_link_offset(link_offset);
}
#endif

static void receiver_stop(client xtcp_if i_xtcp,
                          client interface ethernet_cfg_if i_eth_cfg,
                          client interface aes67_media_control_if i_media,
                          int32_t id) {
    aes67_receiver_slot_t &slot = receiver_slots[id];

    if (!slot.has_session)
        return;

    i_media.stop_receiver(id);
    leave_group(i_xtcp, i_eth_cfg, id);
    slot.has_session = 0;
    slot.is_permanent = 0;
    memset(&slot.session, 0, sizeof(slot.session));
}

static void receiver_start(client xtcp_if i_xtcp,
                           client interface ethernet_cfg_if i_eth_cfg,
                           client interface aes67_media_control_if i_media,
                           int32_t id,
                           const aes67_core_session_t &session,
                           int is_permanent) {
    aes67_receiver_slot_t &slot = receiver_slots[id];

    debug_printf("receiver %d: %s at %d.%d.%d.%d:%d, %d channels of %d octets at %d Hz\n", id,
                 session.name, session.dest_addr[0], session.dest_addr[1], session.dest_addr[2],
                 session.dest_addr[3], session.dest_port, session.channel_count, session.sample_size,
                 session.sample_rate);

    leave_group(i_xtcp, i_eth_cfg, id);
    slot.session = session;
    slot.has_session = 1;
    slot.is_permanent = is_permanent;
    memcpy(slot.subscription, session.name, sizeof(slot.subscription));
    join_group(i_xtcp, i_eth_cfg, id);
    i_media.start_receiver(id, slot.session);
}

#if AES67_FAST_CONNECT_ENABLED
static void fast_connect_start(client xtcp_if i_xtcp,
                               client interface ethernet_cfg_if i_eth_cfg,
                               client interface aes67_media_control_if i_media,
                               uint32_t periods) {
    fast_connect_buffer_t buffer;

    // unless a host has got here first
    for (int32_t id = 0; id < NUM_AES67_RECEIVERS; id++)
        if (receiver_slots[id].has_session || receiver_slots[id].subscription[0] != '\0')
            return;
    if (!fast_connect_load(buffer))
        return;
    memcpy(receiver_slots, buffer.image.slots, sizeof(receiver_slots));
    for (int32_t id = 0; id < NUM_AES67_RECEIVERS; id++) {
        if (!receiver_slots[id].has_session)
            continue;
        aes67_core_session_t session = receiver_slots[id].session;

        receiver_slots[id].last_seen = periods;
        receiver_start(i_xtcp, i_eth_cfg, i_media, id, session, receiver_slots[id].is_permanent);
    }
}
#endif

static void receivers_expire(client xtcp_if i_xtcp,
                             client interface ethernet_cfg_if i_eth_cfg,
                             client interface aes67_media_control_if i_media,
                             uint32_t periods) {
    for (int32_t id = 0; id < NUM_AES67_RECEIVERS; id++) {
        const aes67_receiver_slot_t &slot = receiver_slots[id];

        // the subscription remains, should it be announced again
        if (slot.has_session && !slot.is_permanent && periods - slot.last_seen > AES67_SAP_TIMEOUT)
            receiver_stop(i_xtcp, i_eth_cfg, i_media, id);
    }
}

#endif // NUM_AES67_RECEIVERS != 0

static unsafe void sap_handle_packet(client xtcp_if i_xtcp,
                                     client interface ethernet_cfg_if i_eth_cfg,
                                     client interface aes67_media_control_if i_media,
                                     uint32_t length,
                                     uint32_t periods) {
    aes67_core_session_t session;
    aes67_core_sap_t sap;
    aes67_status_t status;
    int has_changed = 0;

    if (aes67_core_parse_sap(scratch, length, &sap) != AES67_CORE_OK)
        return;

    const char *unsafe sdp = (const char *unsafe)&scratch[sap.sdp_offset];

    status = aes67_session_parse(sdp, sap.sdp_length, &session);

    if (sap.is_deletion) {
        int is_known = status == AES67_STATUS_OK;

#if NUM_AES67_RECEIVERS != 0
        for (int32_t id = 0; id < NUM_AES67_RECEIVERS; id++) {
            aes67_receiver_slot_t &slot = receiver_slots[id];

            if (!slot.has_session || memcmp(slot.session.key, sap.key, sizeof(sap.key)) != 0)
                continue;
            if (!is_known) { // it may have only the o= line
                session = slot.session;
                is_known = 1;
            }
            if (!slot.is_permanent) {
                receiver_stop(i_xtcp, i_eth_cfg, i_media, id);
                has_changed = 1;
            }
        }
#endif
        if (is_known)
            sap_enqueue_announcement(AES67_SAP_MESSAGE_DELETE, session);
    } else if (status == AES67_STATUS_OK) {
        sap_enqueue_announcement(AES67_SAP_MESSAGE_ANNOUNCE, session);

#if NUM_AES67_RECEIVERS != 0
        for (int32_t id = 0; id < NUM_AES67_RECEIVERS; id++) {
            aes67_receiver_slot_t &slot = receiver_slots[id];

            if (slot.is_permanent || slot.subscription[0] == '\0' ||
                memcmp(slot.subscription, session.name, sizeof(slot.subscription)) != 0)
                continue;
            // the first of two sessions with the same name is kept
            if (slot.has_session && memcmp(slot.session.key, sap.key, sizeof(sap.key)) != 0)
                continue;
            slot.last_seen = periods;
            if (slot.has_session && aes67_session_is_same_stream(&slot.session, &session)) {
                slot.session = session;
                continue;
            }
            status = aes67_session_check(&session);
            if (status != AES67_STATUS_OK) {
                debug_printf("receiver %d: cannot receive %s: %d\n", id, session.name, status);
                continue;
            }
            receiver_start(i_xtcp, i_eth_cfg, i_media, id, session, 0);
            has_changed = 1;
        }
#endif
    } else {
        debug_printf("cannot use SAP announcement of %d octets: %d\n", length, status);
    }

#if NUM_AES67_RECEIVERS != 0 && AES67_FAST_CONNECT_ENABLED
    // a session that has gone may yet return after we restart
    if (has_changed && !sap.is_deletion)
        fast_connect_store(0);
#endif
}

#if NUM_AES67_SENDERS != 0

static unsafe void sender_announce(client xtcp_if i_xtcp, int32_t sap_tx_socket,
                                   const aes67_sender_slot_t &slot, int is_deletion) {
    char sdp[512]; // ours are short
    uint32_t length = aes67_core_write_sdp(&slot.session, sdp, sizeof(sdp));
    uint8_t ttl = slot.session.ttl;

    if (length != 0)
        length = aes67_core_write_sap(is_deletion, slot.session.origin_addr, sdp, length, scratch, sizeof(scratch));
    if (length == 0)
        return;

    // one socket announces every session, so its TTL is set for each
    if (i_xtcp.setsockopt(sap_tx_socket, XTCP_SOCKET_LEVEL_IP, XTCP_IP_SOCKET_OPTION_MULTICAST_TTL,
                          &ttl, 1) == XTCP_SUCCESS)
        i_xtcp.send(sap_tx_socket, scratch, length);
}

// Keeps what we send in step with our address, the grandmaster and the sample rate, and
// announces it if that changed or it is time to.
static void senders_refresh(client xtcp_if i_xtcp,
                            client interface aes67_media_control_if i_media,
                            int32_t sap_tx_socket,
                            int is_time) {
    int is_any = 0;

    for (int32_t id = 0; id < NUM_AES67_SENDERS; id++)
        is_any |= sender_slots[id].is_advertising;
    if (!is_any)
        return;

    aes67_time_source_info_t time_source = i_media.get_time_source_info();
    xtcp_ipconfig_t ipconfig = i_xtcp.get_netif_ipconfig(0);
    const int has_address = memcmp(ipconfig.ipaddr, any_addr, sizeof(any_addr)) != 0;

    for (int32_t id = 0; id < NUM_AES67_SENDERS; id++) unsafe {
        aes67_sender_slot_t &slot = sender_slots[id];
        int has_changed;

        if (!slot.is_advertising || !has_address)
            continue;
        has_changed = aes67_sender_slot_update(&slot, sample_rate, ipconfig.ipaddr, &time_source);
        if (has_changed || !slot.is_streaming) {
            i_media.start_sender(id, slot.session);
            slot.is_streaming = 1;
            has_changed = 1;
        }
        if (has_changed || is_time)
            sender_announce(i_xtcp, sap_tx_socket, slot, 0);
    }
}

#endif // NUM_AES67_SENDERS != 0

/*
 * Host-facing status
 */
static void get_receiver_info_internal(client interface aes67_media_control_if i_media,
                                       int32_t id,
                                       aes67_stream_endpoint_info_t &info) {
#if NUM_AES67_RECEIVERS != 0
    const aes67_receiver_slot_t &slot = receiver_slots[id];
    const uint8_t state = i_media.get_receiver_state(id);

    unsafe {
        aes67_session_to_endpoint_info(&slot.session, state, slot.subscription, &info);
    }
#endif
}

static void get_sender_info_internal(client interface aes67_media_control_if i_media,
                                     int32_t id,
                                     aes67_stream_endpoint_info_t &info) {
#if NUM_AES67_SENDERS != 0
    const aes67_sender_slot_t &slot = sender_slots[id];
    const uint8_t state = !slot.is_advertising ? AES67_STREAM_STATE_DISABLED
                          : slot.is_streaming  ? i_media.get_sender_state(id)
                                               : AES67_STREAM_STATE_POTENTIAL;

    unsafe {
        aes67_session_to_endpoint_info(&slot.session, state, slot.session.name, &info);
    }
#endif
}

static void get_network_info_internal(client xtcp_if i_xtcp, aes67_network_info_t &info) {
    xtcp_ipconfig_t ipconfig = i_xtcp.get_netif_ipconfig(0);
    memset(&info, 0, sizeof(info));
    memcpy(info.ipaddr, ipconfig.ipaddr, sizeof(info.ipaddr));
    memcpy(info.netmask, ipconfig.netmask, sizeof(info.netmask));
    memcpy(info.gateway, ipconfig.gateway, sizeof(info.gateway));
    info.link_up = network_link_up;
}

static int events_pending(void) {
    return pending_events != 0 || pending_receiver_events != 0 ||
           pending_sender_events != 0;
}

/* raised at the call sites so the interface array is not sliced */
#define NOTIFY_CLIENTS_IF_PENDING()                                            \
    do {                                                                       \
        if (events_pending())                                                  \
            for (size_t _i = 0; _i < num_aes67_clients; _i++)                  \
                i_aes67[_i].event_ready();                                     \
    } while (0)

/* interface array parameters cannot be handed to functions, so names are copied in place */
#define COPY_SESSION_NAME(out, in, status)                                     \
    do {                                                                       \
        size_t _n;                                                             \
        memset(out, 0, sizeof(out));                                           \
        for (_n = 0; _n < sizeof(out) - 1 && in[_n] != '\0'; _n++)             \
            out[_n] = in[_n];                                                  \
        status = in[_n] == '\0' ? AES67_STATUS_OK : AES67_STATUS_OUT_OF_BUFFER_SPACE; \
    } while (0)

#if NUM_AES67_RECEIVERS != 0
/*
 * Raises an event if this is news. What a host is told when it asks is news too: should the next
 * poll find the stream as it was at the last, the host would keep what it saw in between.
 */
static void note_receiver_info(int32_t id, const aes67_stream_endpoint_info_t &info) {
    if (info.state != AES67_STREAM_STATE_UPDATING && memcmp(&info, &last_receiver_info[id], sizeof(info)) != 0) {
        memcpy(&last_receiver_info[id], &info, sizeof(info));
        pending_receiver_events |= BIT(id);
    }
}
#endif

/* Once a second: pick up clock, time source and stream state changes from the IO task. */
static void poll_status(client interface aes67_media_control_if i_media) {
    aes67_media_clock_info_t media_clock_info = i_media.get_media_clock_info();
    aes67_time_source_info_t time_source_info = i_media.get_time_source_info();

    if (memcmp(&media_clock_info, &last_media_clock_info, sizeof(media_clock_info)) != 0) {
        memcpy(&last_media_clock_info, &media_clock_info, sizeof(media_clock_info));
        pending_events |= BIT(AES67_EVENT_MEDIA_CLOCK_INFO);
    }
    if (memcmp(&time_source_info, &last_time_source_info, sizeof(time_source_info)) != 0) {
        memcpy(&last_time_source_info, &time_source_info, sizeof(time_source_info));
        pending_events |= BIT(AES67_EVENT_TIME_SOURCE_INFO);
    }
#if NUM_AES67_RECEIVERS != 0
    for (int32_t id = 0; id < NUM_AES67_RECEIVERS; id++) {
        aes67_stream_endpoint_info_t info;

        get_receiver_info_internal(i_media, id, info);
        note_receiver_info(id, info);
    }
#endif
#if NUM_AES67_SENDERS != 0
    for (int32_t id = 0; id < NUM_AES67_SENDERS; id++) {
        aes67_stream_endpoint_info_t info;

        get_sender_info_internal(i_media, id, info);
        if (memcmp(&info, &last_sender_info[id], sizeof(info)) != 0) {
            memcpy(&last_sender_info[id], &info, sizeof(info));
            pending_sender_events |= BIT(id);
        }
    }
#endif
}

static int32_t first_set_bit(uint32_t bits) {
    for (int32_t i = 0; i < 32; i++)
        if (bits & BIT(i))
            return i;
    return -1;
}

[[combinable]] void
aes67_manager(server interface aes67_interface i_aes67[num_aes67_clients],
              size_t num_aes67_clients,
              client xtcp_if i_xtcp,
              client interface ethernet_cfg_if i_eth_cfg,
              client interface aes67_media_control_if i_media,
              fl_QSPIPorts &?qspi_ports) {
    timer sap_timer;
    int sap_timeout;
    int sap_rx_socket = -1;
    int sap_tx_socket = -1;
    xtcp_error_code_t err;
    timer status_timer;
    int status_timeout;
    uint32_t periods = 0;
    int has_fast_connected = 0;
    ethernet_macaddr_filter_t all_hosts_filter;

#if AES67_FAST_CONNECT_ENABLED
    if (isnull(qspi_ports)) {
        fail("Fast connect enabled, but QSPI ports null");
    } else if (fl_connect(qspi_ports)) {
        fail("Could not connect to flash");
    }
#if NUM_AES67_RECEIVERS != 0
    link_offset_restore(i_media);
#endif
#endif

    sap_timer :> sap_timeout;
    status_timer :> status_timeout;

    // PADL/lib_aes67#10: needed for IGMP
    memcpy(all_hosts_filter.addr, all_hosts_mac, sizeof(all_hosts_mac));
    all_hosts_filter.appdata = 0;
    i_eth_cfg.add_macaddr_filter(0, 0, all_hosts_filter);

    i_xtcp.join_multicast_group(sap_mcast_group);

    sap_rx_socket = i_xtcp.socket(XTCP_PROTOCOL_UDP);
    assert(sap_rx_socket >= 0);

    err = i_xtcp.listen(sap_rx_socket, AES67_SAP_PORT, any_addr);
    assert(err == XTCP_SUCCESS);

    sap_tx_socket = i_xtcp.socket(XTCP_PROTOCOL_UDP);
    assert(sap_tx_socket >= 0);

    err = i_xtcp.connect(sap_tx_socket, AES67_SAP_PORT, sap_mcast_group);
    assert(err == XTCP_SUCCESS);

    while (1) {
        select {
        case i_xtcp.event_ready():
            xtcp_event_type_t event;
            int32_t fd;

            event = i_xtcp.get_event(fd);
            switch (event) {
            case XTCP_RECV_FROM_DATA:
                xtcp_ipaddr_t ipaddr;
                uint16_t port_number;
                int32_t length;

                if (fd != sap_rx_socket)
                    break;
                length = i_xtcp.recvfrom(fd, scratch, sizeof(scratch), ipaddr, port_number);
                if (length > 0) unsafe {
                    sap_handle_packet(i_xtcp, i_eth_cfg, i_media, length, periods);
                }
                break;
            case XTCP_IFUP:
                network_link_up = 1;
                pending_events |= BIT(AES67_EVENT_NETWORK_INFO);
                if (!has_fast_connected) {
                    has_fast_connected = 1;
#if NUM_AES67_RECEIVERS != 0 && AES67_FAST_CONNECT_ENABLED
                    fast_connect_start(i_xtcp, i_eth_cfg, i_media, periods);
#endif
                }
#if NUM_AES67_SENDERS != 0
                senders_refresh(i_xtcp, i_media, sap_tx_socket, 1);
#endif
                break;
            case XTCP_IFDOWN:
                network_link_up = 0;
                pending_events |= BIT(AES67_EVENT_NETWORK_INFO);
                break;
            default:
                break;
            }
            NOTIFY_CLIENTS_IF_PENDING();
            break;

        case i_aes67[size_t i].subscribe(int16_t id, const char session_name[]) -> aes67_status_t status:
            status = AES67_STATUS_INVALID_STREAM_ID;
#if NUM_AES67_RECEIVERS != 0
            if (is_valid_receiver_id(id)) {
                aes67_receiver_slot_t &slot = receiver_slots[id];
                aes67_session_name_t name;

                COPY_SESSION_NAME(name, session_name, status);
                if (status != AES67_STATUS_OK)
                    break;
                // SAP will find the new one
                if (memcmp(slot.subscription, name, sizeof(name)) != 0) {
                    receiver_stop(i_xtcp, i_eth_cfg, i_media, id);
                    memcpy(slot.subscription, name, sizeof(name));
#if AES67_FAST_CONNECT_ENABLED
                    // lest the old one come back at the next start
                    fast_connect_store(0);
#endif
                }
                debug_printf("subscribing SAP session %s into receiver slot %d\n", slot.subscription, id);
            }
#endif
            break;

        case i_aes67[size_t i].unsubscribe(int16_t id, const char session_name[]) -> aes67_status_t status:
            status = AES67_STATUS_INVALID_STREAM_ID;
#if NUM_AES67_RECEIVERS != 0
            if (is_valid_receiver_id(id)) {
                receiver_stop(i_xtcp, i_eth_cfg, i_media, id);
                memset(receiver_slots[id].subscription, 0, sizeof(receiver_slots[id].subscription));
#if AES67_FAST_CONNECT_ENABLED
                fast_connect_store(0);
#endif
                status = AES67_STATUS_OK;
            }
#endif
            break;

        case i_aes67[size_t i].handle_sap_message(aes67_sap_message_type_t message_type, int16_t id, const char sdp_string[]) -> aes67_status_t status:
            status = AES67_STATUS_INVALID_STREAM_ID;
#if NUM_AES67_RECEIVERS != 0
            aes67_core_session_t session;
            uint32_t length;

            if (!is_valid_receiver_id(id))
                break;

#pragma unsafe arrays
            for (length = 0; length < AES67_SDP_MAX_LEN && sdp_string[length] != '\0'; length++)
                scratch[length] = sdp_string[length];
            if (length == AES67_SDP_MAX_LEN) {
                status = AES67_STATUS_OUT_OF_BUFFER_SPACE;
                break;
            }
            if (message_type == AES67_SAP_MESSAGE_DELETE) {
                receiver_stop(i_xtcp, i_eth_cfg, i_media, id);
                memset(receiver_slots[id].subscription, 0, sizeof(receiver_slots[id].subscription));
                status = AES67_STATUS_OK;
            } else unsafe {
                status = aes67_session_parse((const char *unsafe)scratch, length, &session);
                if (status == AES67_STATUS_OK)
                    status = aes67_session_check(&session);
                if (status == AES67_STATUS_OK &&
                    receiver_slots[id].has_session &&
                    aes67_session_is_same_stream(&receiver_slots[id].session, &session)) {
                    receiver_slots[id].session = session;
                    receiver_slots[id].is_permanent = 1;
                    memcpy(receiver_slots[id].subscription, session.name, sizeof(session.name));
                } else if (status == AES67_STATUS_OK) {
                    receiver_start(i_xtcp, i_eth_cfg, i_media, id, session, 1);
                }
            }
#if AES67_FAST_CONNECT_ENABLED
            if (status == AES67_STATUS_OK)
                fast_connect_store(0);
#endif
#endif
            break;

        case i_aes67[size_t i].advertise(int16_t id, const char session_name[], uint8_t ip_addr[4], uint32_t sample_size, uint32_t channel_count) -> aes67_status_t status:
            status = AES67_STATUS_INVALID_STREAM_ID;
#if NUM_AES67_SENDERS != 0
            aes67_session_name_t name;
            uint8_t group[4];
            uint32_t session_id;

            if (!is_valid_sender_id(id))
                break;
            if (sender_slots[id].is_advertising) {
                status = AES67_STREAM_ALREADY_ADVERTISING;
                break;
            }
            COPY_SESSION_NAME(name, session_name, status);
            if (status != AES67_STATUS_OK)
                break;
            memcpy(group, ip_addr, sizeof(group));
            sap_timer :> session_id;
            unsafe {
                status = aes67_sender_slot_init(&sender_slots[id], name, group, sample_size, channel_count,
                                                sample_rate, session_id);
            }
            if (status == AES67_STATUS_OK)
                senders_refresh(i_xtcp, i_media, sap_tx_socket, 0);
#endif
            break;

        case i_aes67[size_t i].unadvertise(int16_t id) -> aes67_status_t status:
            status = AES67_STATUS_INVALID_STREAM_ID;
#if NUM_AES67_SENDERS != 0
            if (!is_valid_sender_id(id))
                break;
            if (!sender_slots[id].is_advertising) {
                status = AES67_STREAM_NOT_ADVERTISED;
                break;
            }
            if (sender_slots[id].is_streaming) unsafe {
                sender_announce(i_xtcp, sap_tx_socket, sender_slots[id], 1);
                i_media.stop_sender(id);
            }
            memset(&sender_slots[id], 0, sizeof(sender_slots[id]));
            status = AES67_STATUS_OK;
#endif
            break;

        case i_aes67[size_t i].get_time_source_info(aes67_time_source_info_t &info) -> aes67_status_t status:
            info = i_media.get_time_source_info();
            status = AES67_STATUS_OK;
            break;

        case i_aes67[size_t i].get_media_clock_info(aes67_media_clock_info_t &info) -> aes67_status_t status:
            info = i_media.get_media_clock_info();
            status = AES67_STATUS_OK;
            break;

        case i_aes67[size_t i].set_sample_rate(uint32_t rate) -> aes67_status_t status:
            if (rate == 0 || ((rate % 48000) && (rate % 44100))) {
                status = AES67_STATUS_INVALID_SAMPLE_RATE;
                break;
            }
            sample_rate = rate;
            i_media.set_sample_rate(rate);
#if NUM_AES67_SENDERS != 0
            senders_refresh(i_xtcp, i_media, sap_tx_socket, 0);
#endif
            status = AES67_STATUS_OK;
            break;

        case i_aes67[size_t i].set_link_offset(uint32_t link_offset_us) -> aes67_status_t status:
            if (link_offset_us > aes67_rx_ring_max_link_offset(sample_rate)) {
                status = AES67_STATUS_INVALID_LINK_OFFSET;
                break;
            }
            status = AES67_STATUS_OK;
            link_offset = link_offset_us;
            i_media.set_link_offset(link_offset); // which ignores the same again
#if NUM_AES67_RECEIVERS != 0 && AES67_FAST_CONNECT_ENABLED
            fast_connect_store(1);
#endif
            break;

        case i_aes67[size_t i].set_ptp_config(uint8_t domain, uint32_t flags) -> aes67_status_t status:
            if (domain > AES67_PTP_DOMAIN_MAX) {
                status = AES67_STATUS_INVALID_PTP_DOMAIN;
                break;
            }
            i_media.set_ptp_config(domain, flags); // which ignores the same again
#if NUM_AES67_SENDERS != 0
            senders_refresh(i_xtcp, i_media, sap_tx_socket, 0);
#endif
            status = AES67_STATUS_OK;
            break;

        case i_aes67[size_t i].get_link_offset_info(aes67_link_offset_info_t &info) -> aes67_status_t status:
            const uint32_t max_link_offset = aes67_rx_ring_max_link_offset(sample_rate);

            info.link_offset_us = link_offset < max_link_offset ? link_offset : max_link_offset;
            info.max_link_offset_us = max_link_offset;
            status = AES67_STATUS_OK;
            break;

        case i_aes67[size_t i].get_receiver_info(int16_t id, aes67_stream_endpoint_info_t &info) -> aes67_status_t status:
            aes67_stream_endpoint_info_t local_info;
            if (!is_valid_receiver_id(id)) {
                status = AES67_STATUS_INVALID_STREAM_ID;
                break;
            }
            get_receiver_info_internal(i_media, id, local_info);
            info = local_info;
#if NUM_AES67_RECEIVERS != 0
            note_receiver_info(id, local_info);
            NOTIFY_CLIENTS_IF_PENDING();
#endif
            status = AES67_STATUS_OK;
            break;

        case i_aes67[size_t i].get_sender_info(int16_t id, aes67_stream_endpoint_info_t &info) -> aes67_status_t status:
            aes67_stream_endpoint_info_t local_info;
            if (!is_valid_sender_id(id)) {
                status = AES67_STATUS_INVALID_STREAM_ID;
                break;
            }
            get_sender_info_internal(i_media, id, local_info);
            info = local_info;
            status = AES67_STATUS_OK;
            break;

        case i_aes67[size_t i].get_receiver_sdp(int16_t id, char sdp[len], size_t len) -> aes67_status_t status:
            status = AES67_STATUS_INVALID_STREAM_ID;
#if NUM_AES67_RECEIVERS != 0
            uint32_t length = 0;

            if (!is_valid_receiver_id(id) || len == 0)
                break;
            if (receiver_slots[id].has_session) unsafe {
                length = aes67_core_write_sdp(&receiver_slots[id].session, (char *unsafe)scratch, sizeof(scratch));
            }
            if (length >= len) {
                sdp[0] = '\0';
                status = AES67_STATUS_OUT_OF_BUFFER_SPACE;
                break;
            }
#pragma unsafe arrays
            for (size_t n = 0; n < length; n++)
                sdp[n] = scratch[n];
            sdp[length] = '\0';
            status = AES67_STATUS_OK;
#endif
            break;

        case i_aes67[size_t i].get_sender_sdp(int16_t id, char sdp[len], size_t len) -> aes67_status_t status:
            status = AES67_STATUS_INVALID_STREAM_ID;
#if NUM_AES67_SENDERS != 0
            uint32_t length = 0;

            if (!is_valid_sender_id(id) || len == 0)
                break;
            if (sender_slots[id].is_advertising) unsafe {
                length = aes67_core_write_sdp(&sender_slots[id].session, (char *unsafe)scratch, sizeof(scratch));
            }
            if (length >= len) {
                sdp[0] = '\0';
                status = AES67_STATUS_OUT_OF_BUFFER_SPACE;
                break;
            }
#pragma unsafe arrays
            for (size_t n = 0; n < length; n++)
                sdp[n] = scratch[n];
            sdp[length] = '\0';
            status = AES67_STATUS_OK;
#endif
            break;

        case i_aes67[size_t i].get_network_info(aes67_network_info_t &info) -> aes67_status_t status:
            aes67_network_info_t local_info;
            get_network_info_internal(i_xtcp, local_info);
            info = local_info;
            status = AES67_STATUS_OK;
            break;

        case i_aes67[size_t i].get_event_info() -> aes67_event_info_t event_info:
            int32_t id;
            memset(&event_info, 0, sizeof(event_info));
            if (pending_events & BIT(AES67_EVENT_TIME_SOURCE_INFO)) {
                event_info.event_type = AES67_EVENT_TIME_SOURCE_INFO;
                event_info.u.time_source_info = last_time_source_info;
                pending_events &= ~BIT(AES67_EVENT_TIME_SOURCE_INFO);
            } else if (pending_events & BIT(AES67_EVENT_MEDIA_CLOCK_INFO)) {
                event_info.event_type = AES67_EVENT_MEDIA_CLOCK_INFO;
                event_info.u.media_clock_info = last_media_clock_info;
                pending_events &= ~BIT(AES67_EVENT_MEDIA_CLOCK_INFO);
            } else if (pending_events & BIT(AES67_EVENT_NETWORK_INFO)) {
                event_info.event_type = AES67_EVENT_NETWORK_INFO;
                get_network_info_internal(i_xtcp, event_info.u.network_info);
                pending_events &= ~BIT(AES67_EVENT_NETWORK_INFO);
#if NUM_AES67_RECEIVERS != 0
            } else if ((id = first_set_bit(pending_receiver_events)) >= 0) {
                event_info.event_type = AES67_EVENT_RECEIVER_INFO;
                event_info.u.stream_endpoint_info.id = (int16_t)id;
                event_info.u.stream_endpoint_info.info = last_receiver_info[id];
                pending_receiver_events &= ~BIT(id);
#endif
#if NUM_AES67_SENDERS != 0
            } else if ((id = first_set_bit(pending_sender_events)) >= 0) {
                event_info.event_type = AES67_EVENT_SENDER_INFO;
                event_info.u.stream_endpoint_info.id = (int16_t)id;
                event_info.u.stream_endpoint_info.info = last_sender_info[id];
                pending_sender_events &= ~BIT(id);
#endif
            } else if (sap_announcement_count != 0) {
                event_info.event_type = AES67_EVENT_SAP_ANNOUNCEMENT;
                event_info.u.sap_announcement = sap_announcement_queue[sap_announcement_head];
                sap_announcement_head = (sap_announcement_head + 1) % AES67_SAP_ANNOUNCEMENT_QUEUE_LEN;
                sap_announcement_count--;
                if (sap_announcement_count == 0)
                    pending_events &= ~BIT(AES67_EVENT_SAP_ANNOUNCEMENT);
            } else {
                event_info.event_type = AES67_EVENT_NOOP;
            }
            // one event per call; re-arm the client while more are waiting
            NOTIFY_CLIENTS_IF_PENDING();
            break;

        case status_timer when timerafter(status_timeout) :> void:
#if NUM_AES67_SENDERS != 0
            senders_refresh(i_xtcp, i_media, sap_tx_socket, 0);
#endif
            poll_status(i_media);
            NOTIFY_CLIENTS_IF_PENDING();
            status_timeout += AES67_STATUS_POLL_TIME;
            break;

        case sap_timer when timerafter(sap_timeout) :> void:
#if NUM_AES67_RECEIVERS != 0
            receivers_expire(i_xtcp, i_eth_cfg, i_media, periods);
#endif
#if NUM_AES67_SENDERS != 0
            senders_refresh(i_xtcp, i_media, sap_tx_socket, 1);
#endif
            sap_timeout += AES67_SAP_PERIODIC_TIME;
            periods++;
            break;
        }
    }
}
