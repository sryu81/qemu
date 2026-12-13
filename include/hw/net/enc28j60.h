/*
 * Microchip ENC28J60 SPI Ethernet controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_ENC28J60_H
#define HW_NET_ENC28J60_H

#include "hw/ssi/ssi.h"
#include "net/net.h"
#include "qom/object.h"

#define TYPE_ENC28J60 "enc28j60"
OBJECT_DECLARE_SIMPLE_TYPE(ENC28J60State, ENC28J60)

#define ENC28J60_MEM_SIZE   0x2000    /* 8 KB buffer memory */

struct ENC28J60State {
    SSIPeripheral parent_obj;

    NICState *nic;
    NICConf conf;
    qemu_irq irq;                     /* INT pin, active low */

    uint8_t regs[4][32];              /* banks 0-3; 0x1B-0x1F live in bank 0 */
    uint16_t phy[32];
    uint8_t mem[ENC28J60_MEM_SIZE];

    /* SPI command in progress: opcode byte and byte index since CS low */
    uint8_t cmd;
    uint32_t pos;
};

#endif /* HW_NET_ENC28J60_H */
