/*
 * AVR SPI controller (ATmega SPCR/SPSR/SPDR)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SSI_AVR_SPI_H
#define HW_SSI_AVR_SPI_H

#include "hw/core/sysbus.h"
#include "hw/ssi/ssi.h"
#include "qom/object.h"

#define TYPE_AVR_SPI "avr-spi"
OBJECT_DECLARE_SIMPLE_TYPE(AVRSpiState, AVR_SPI)

struct AVRSpiState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;   /* SPCR, SPSR, SPDR */
    SSIBus *bus;
    qemu_irq irq;

    uint8_t spcr;
    uint8_t spsr;
    uint8_t spdr;         /* last byte received */
    bool spif_seen;       /* SPSR read with SPIF set: SPDR access clears */
};

#endif /* HW_SSI_AVR_SPI_H */
