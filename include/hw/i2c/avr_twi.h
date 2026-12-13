/*
 * AVR TWI (I2C) controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_I2C_AVR_TWI_H
#define HW_I2C_AVR_TWI_H

#include "hw/core/sysbus.h"
#include "hw/i2c/i2c.h"
#include "qom/object.h"

#define TYPE_AVR_TWI "avr-twi"
OBJECT_DECLARE_SIMPLE_TYPE(AVRTwiState, AVR_TWI)

typedef enum AVRTwiPhase {
    AVR_TWI_IDLE,       /* no transfer: bus free */
    AVR_TWI_ADDR,       /* START sent: next TWINT write sends TWDR as SLA+R/W */
    AVR_TWI_TX,         /* SLA+W ACKed: each TWINT write sends TWDR */
    AVR_TWI_RX,         /* SLA+R ACKed: each TWINT write receives into TWDR */
    AVR_TWI_HOLD,       /* NACK seen: only START or STOP may follow */
} AVRTwiPhase;

struct AVRTwiState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;   /* TWBR, TWSR, TWAR, TWDR, TWCR, TWAMR */
    I2CBus *bus;
    qemu_irq irq;

    uint8_t twbr, twsr, twar, twdr, twcr, twamr;
    uint8_t phase;        /* AVRTwiPhase */
    bool busy;            /* START sent and no STOP yet: next START is 0x10 */
    uint8_t addr;         /* 7-bit address of the open transfer */
};

#endif /* HW_I2C_AVR_TWI_H */
