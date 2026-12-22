#pragma once
#include <stdint.h>
#define MACADDR_NUM_BYTES 6
#define ETHERNET_MAX_PACKET_SIZE 1518
typedef struct { unsigned type, len, timestamp, src_ifnum, filter_data; } ethernet_packet_info_t;
