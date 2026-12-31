// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

#include <xs1.h>
#include <timer.h>

#include "audio_216_mc.h"

#define PHY_ADDR 4
#define LINK_POLL_TIME XS1_TIMER_HZ

#define MMD_CONTROL_REG 0x0d
#define MMD_DATA_REG 0x0e
#define PHY_STATUS_REG 0x11
#define SMART_SPEED_REG 0x14
#define DEBUG_ADDRESS_REG 0x1d
#define DEBUG_DATA_REG 0x1e

static void
write_mmd(client interface smi_if smi, uint16_t device, uint16_t reg, uint16_t value) {
    smi.write_reg(PHY_ADDR, MMD_CONTROL_REG, device);
    smi.write_reg(PHY_ADDR, MMD_DATA_REG, reg);
    smi.write_reg(PHY_ADDR, MMD_CONTROL_REG, 0x4000 | device);
    smi.write_reg(PHY_ADDR, MMD_DATA_REG, value);
}

[[combinable]] void
phy_driver(client interface smi_if smi, client interface ethernet_cfg_if eth, out port p_reset) {
    ethernet_link_state_t link_state = ETHERNET_LINK_DOWN;
    timer t;
    uint32_t poll_time;

    p_reset <: 0;
    delay_milliseconds(1);
    p_reset <: 0xf;

    // of the PHY, in nanoseconds: PTP needs these
    eth.set_ingress_timestamp_latency(0, LINK_1000_MBPS_FULL_DUPLEX, 200);
    eth.set_egress_timestamp_latency(0, LINK_1000_MBPS_FULL_DUPLEX, 200);
    eth.set_ingress_timestamp_latency(0, LINK_100_MBPS_FULL_DUPLEX, 350);
    eth.set_egress_timestamp_latency(0, LINK_100_MBPS_FULL_DUPLEX, 350);

    while (smi_phy_is_powered_down(smi, PHY_ADDR))
        ;

    // whatever saves power delays packets
    smi.write_reg(PHY_ADDR, SMART_SPEED_REG, 0x80c);
    smi.write_reg(PHY_ADDR, DEBUG_ADDRESS_REG, 0xb); // hibernation
    smi.write_reg(PHY_ADDR, DEBUG_DATA_REG, 0x3c40);
    write_mmd(smi, 3, 0x805d, 0x1000); // smart EEE
    write_mmd(smi, 7, 0x3c, 0);        // EEE is not advertised
    smi_configure(smi, PHY_ADDR, LINK_1000_MBPS_FULL_DUPLEX, SMI_ENABLE_AUTONEG);

    t :> poll_time;
    while (1) {
        select {
        case t when timerafter(poll_time) :> void:
            const ethernet_link_state_t new_state = smi_get_link_state(smi, PHY_ADDR);

            if (new_state != link_state) {
                ethernet_speed_t speed = LINK_1000_MBPS_FULL_DUPLEX;

                if (new_state == ETHERNET_LINK_UP)
                    speed = (ethernet_speed_t)(smi.read_reg(PHY_ADDR, PHY_STATUS_REG) >> 14);
                eth.set_link_state(0, new_state, speed);
                link_state = new_state;
            }
            poll_time += LINK_POLL_TIME;
            break;
        }
    }
}
