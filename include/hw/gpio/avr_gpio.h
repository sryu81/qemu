/*
 * AVR GPIO port (ATmega PINx / DDRx / PORTx)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_GPIO_AVR_GPIO_H
#define HW_GPIO_AVR_GPIO_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_AVR_GPIO "avr-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(AVRGPIOState, AVR_GPIO)

#define AVR_GPIO_PINS 8

struct AVRGPIOState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;           /* PINx, DDRx, PORTx */
    qemu_irq out[AVR_GPIO_PINS];  /* pin levels, to the board */

    uint8_t ddr;
    uint8_t port;
    uint8_t ext_level;            /* level driven from outside */
    uint8_t ext_driven;           /* mask: pins driven from outside */
    uint8_t levels;               /* last computed pin levels */
    uint8_t port_name;            /* 'A'..'L', for trace lines */
};

#endif /* HW_GPIO_AVR_GPIO_H */
