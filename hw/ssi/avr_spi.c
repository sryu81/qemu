/*
 * AVR SPI controller (ATmega SPCR/SPSR/SPDR)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Controller (master) mode only, on a QEMU SSI bus named "ssi". A write to
 * SPDR clocks one byte out and one byte in at once, then SPIF is set and the
 * SPI interrupt is raised if SPIE is set. SPIF clears when SPSR is read with
 * SPIF set and SPDR is then accessed, or when the SPI vector runs. Chip
 * selects are GPIO pins wired by the board. Target (slave) mode is not
 * modelled.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/host-utils.h"
#include "hw/core/irq.h"
#include "hw/ssi/avr_spi.h"
#include "migration/vmstate.h"
#include "trace.h"

enum {
    AVR_SPI_SPCR = 0,
    AVR_SPI_SPSR = 1,
    AVR_SPI_SPDR = 2,
};

#define SPCR_SPIE   BIT(7)
#define SPCR_SPE    BIT(6)
#define SPCR_DORD   BIT(5)
#define SPCR_MSTR   BIT(4)

#define SPSR_SPIF   BIT(7)
#define SPSR_WCOL   BIT(6)
#define SPSR_SPI2X  BIT(0)        /* the only writable SPSR bit */

static void avr_spi_update_irq(AVRSpiState *s)
{
    qemu_set_irq(s->irq, (s->spcr & SPCR_SPIE) && (s->spsr & SPSR_SPIF));
}

/* SPDR accessed: clears SPIF if SPSR was read with SPIF set before. */
static void avr_spi_spdr_access(AVRSpiState *s)
{
    if (s->spif_seen) {
        s->spsr &= ~(SPSR_SPIF | SPSR_WCOL);
        s->spif_seen = false;
        avr_spi_update_irq(s);
    }
}

static void avr_spi_transfer(AVRSpiState *s, uint8_t out)
{
    uint8_t bus_out = out, in;

    if (!(s->spcr & SPCR_SPE)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: SPDR write with SPI off\n",
                      __func__);
        return;
    }
    if (!(s->spcr & SPCR_MSTR)) {
        qemu_log_mask(LOG_UNIMP, "%s: target (slave) mode\n", __func__);
        return;
    }
    if (s->spcr & SPCR_DORD) {          /* LSB first */
        bus_out = revbit8(out);
    }
    in = ssi_transfer(s->bus, bus_out);
    if (s->spcr & SPCR_DORD) {
        in = revbit8(in);
    }
    s->spdr = in;
    s->spsr |= SPSR_SPIF;
    trace_avr_spi_transfer(out, in);
    avr_spi_update_irq(s);
}

static uint64_t avr_spi_read(void *opaque, hwaddr addr, unsigned size)
{
    AVRSpiState *s = opaque;

    switch (addr) {
    case AVR_SPI_SPCR:
        return s->spcr;
    case AVR_SPI_SPSR:
        if (s->spsr & SPSR_SPIF) {
            s->spif_seen = true;
        }
        return s->spsr;
    case AVR_SPI_SPDR:
        avr_spi_spdr_access(s);
        return s->spdr;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: Bad offset 0x%" HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
}

static void avr_spi_write(void *opaque, hwaddr addr, uint64_t value,
                          unsigned size)
{
    AVRSpiState *s = opaque;
    uint8_t val = value;

    switch (addr) {
    case AVR_SPI_SPCR:
        trace_avr_spi_write(addr, value);
        s->spcr = val;
        avr_spi_update_irq(s);
        break;
    case AVR_SPI_SPSR:
        trace_avr_spi_write(addr, value);
        s->spsr = (s->spsr & ~SPSR_SPI2X) | (val & SPSR_SPI2X);
        break;
    case AVR_SPI_SPDR:
        /* Clear the old SPIF first: the transfer sets it again. */
        avr_spi_spdr_access(s);
        avr_spi_transfer(s, val);
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: Bad offset 0x%" HWADDR_PRIx "\n", __func__, addr);
    }
}

static const MemoryRegionOps avr_spi_ops = {
    .read = avr_spi_read,
    .write = avr_spi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static void avr_spi_int_ack(void *opaque, int n, int level)
{
    AVRSpiState *s = opaque;

    if (level) {
        s->spsr &= ~SPSR_SPIF;
        s->spif_seen = false;
        avr_spi_update_irq(s);
    }
}

static void avr_spi_reset(DeviceState *dev)
{
    AVRSpiState *s = AVR_SPI(dev);

    s->spcr = 0;
    s->spsr = 0;
    s->spdr = 0;
    s->spif_seen = false;
    avr_spi_update_irq(s);
}

static void avr_spi_init(Object *obj)
{
    AVRSpiState *s = AVR_SPI(obj);

    memory_region_init_io(&s->iomem, obj, &avr_spi_ops, s, TYPE_AVR_SPI, 3);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), avr_spi_int_ack, "int-ack", 1);
    s->bus = ssi_create_bus(DEVICE(obj), "ssi");
}

static const VMStateDescription vmstate_avr_spi = {
    .name = "avr-spi",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(spcr, AVRSpiState),
        VMSTATE_UINT8(spsr, AVRSpiState),
        VMSTATE_UINT8(spdr, AVRSpiState),
        VMSTATE_BOOL(spif_seen, AVRSpiState),
        VMSTATE_END_OF_LIST()
    }
};

static void avr_spi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, avr_spi_reset);
    dc->vmsd = &vmstate_avr_spi;
}

static const TypeInfo avr_spi_info = {
    .name          = TYPE_AVR_SPI,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AVRSpiState),
    .instance_init = avr_spi_init,
    .class_init    = avr_spi_class_init,
};

static void avr_spi_register_types(void)
{
    type_register_static(&avr_spi_info);
}

type_init(avr_spi_register_types)
