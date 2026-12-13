/*
 * AVR TWI (I2C) controller (ATmega TWBR/TWSR/TWAR/TWDR/TWCR/TWAMR)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Controller (master) mode only, on a QEMU I2C bus named "i2c". Software
 * starts each bus action by writing TWCR with TWINT = 1; the action (START,
 * address, data byte, STOP) completes at once, then TWINT is set, TWSR holds
 * the status code and the TWI interrupt is raised if TWIE is set. A STOP
 * leaves TWINT clear. Target (slave) mode is not modelled.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/i2c/avr_twi.h"
#include "migration/vmstate.h"
#include "trace.h"

enum {
    AVR_TWI_TWBR = 0,
    AVR_TWI_TWSR = 1,
    AVR_TWI_TWAR = 2,
    AVR_TWI_TWDR = 3,
    AVR_TWI_TWCR = 4,
    AVR_TWI_TWAMR = 5,
};

#define TWCR_TWIE   BIT(0)
#define TWCR_TWEN   BIT(2)
#define TWCR_TWWC   BIT(3)
#define TWCR_TWSTO  BIT(4)
#define TWCR_TWSTA  BIT(5)
#define TWCR_TWEA   BIT(6)
#define TWCR_TWINT  BIT(7)

#define TWSR_TWPS   0x03            /* prescaler bits, the only writable ones */

/* TWSR status codes, controller (master) mode, as in avr-libc util/twi.h */
#define TW_START        0x08
#define TW_REP_START    0x10
#define TW_MT_SLA_ACK   0x18
#define TW_MT_SLA_NACK  0x20
#define TW_MT_DATA_ACK  0x28
#define TW_MT_DATA_NACK 0x30
#define TW_MR_SLA_ACK   0x40
#define TW_MR_SLA_NACK  0x48
#define TW_MR_DATA_ACK  0x50
#define TW_MR_DATA_NACK 0x58
#define TW_NO_INFO      0xF8

static void avr_twi_update_irq(AVRTwiState *s)
{
    bool level = (s->twcr & (TWCR_TWINT | TWCR_TWIE | TWCR_TWEN)) ==
                 (TWCR_TWINT | TWCR_TWIE | TWCR_TWEN);

    qemu_set_irq(s->irq, level);
}

/* An action has finished: post its status and raise TWINT. */
static void avr_twi_done(AVRTwiState *s, uint8_t status)
{
    s->twsr = status | (s->twsr & TWSR_TWPS);
    s->twcr |= TWCR_TWINT;
    trace_avr_twi_status(status);
    avr_twi_update_irq(s);
}

static void avr_twi_stop(AVRTwiState *s)
{
    i2c_end_transfer(s->bus);
    s->busy = false;
    s->phase = AVR_TWI_IDLE;
    s->twcr &= ~TWCR_TWSTO;             /* self-clearing; Wire polls it */
    s->twsr = TW_NO_INFO | (s->twsr & TWSR_TWPS);
    /* no TWINT after a STOP */
}

static void avr_twi_start(AVRTwiState *s)
{
    uint8_t status = s->busy ? TW_REP_START : TW_START;

    s->busy = true;
    s->phase = AVR_TWI_ADDR;
    avr_twi_done(s, status);
}

/* TWINT written with neither START nor STOP: address, send or receive. */
static void avr_twi_step(AVRTwiState *s)
{
    switch (s->phase) {
    case AVR_TWI_ADDR: {
        uint8_t addr = s->twdr >> 1;
        bool recv = s->twdr & 1;

        /*
         * Repeated START to another address: the bus core would keep
         * talking to the old target (it only rescans an empty bus).
         */
        if (addr != s->addr) {
            i2c_end_transfer(s->bus);
        }
        s->addr = addr;
        if (i2c_start_transfer(s->bus, addr, recv)) {
            s->phase = AVR_TWI_HOLD;
            avr_twi_done(s, recv ? TW_MR_SLA_NACK : TW_MT_SLA_NACK);
        } else {
            s->phase = recv ? AVR_TWI_RX : AVR_TWI_TX;
            avr_twi_done(s, recv ? TW_MR_SLA_ACK : TW_MT_SLA_ACK);
        }
        break;
    }
    case AVR_TWI_TX:
        if (i2c_send(s->bus, s->twdr)) {
            s->phase = AVR_TWI_HOLD;
            avr_twi_done(s, TW_MT_DATA_NACK);
        } else {
            avr_twi_done(s, TW_MT_DATA_ACK);
        }
        break;
    case AVR_TWI_RX:
        s->twdr = i2c_recv(s->bus);
        if (s->twcr & TWCR_TWEA) {
            avr_twi_done(s, TW_MR_DATA_ACK);
        } else {
            i2c_nack(s->bus);           /* last byte: after the recv */
            s->phase = AVR_TWI_HOLD;
            avr_twi_done(s, TW_MR_DATA_NACK);
        }
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: TWINT write with no action, "
                      "phase %d\n", __func__, s->phase);
        break;
    }
}

static void avr_twi_write_twcr(AVRTwiState *s, uint8_t val)
{
    bool go = val & TWCR_TWINT;         /* writing 1 clears TWINT and acts */

    /* TWINT and TWWC: cleared by writing TWINT = 1, never set by software */
    s->twcr = (val & ~(TWCR_TWINT | TWCR_TWWC)) |
              (go ? 0 : s->twcr & (TWCR_TWINT | TWCR_TWWC));
    avr_twi_update_irq(s);

    if (!(s->twcr & TWCR_TWEN)) {       /* TWI off: drop any transfer */
        if (s->busy) {
            i2c_end_transfer(s->bus);
        }
        s->busy = false;
        s->phase = AVR_TWI_IDLE;
        return;
    }
    if (!go) {
        return;                         /* e.g. Wire.begin(): TWCR = 0x45 */
    }

    if (s->twcr & TWCR_TWSTO) {
        avr_twi_stop(s);                /* may be followed by a START */
    }
    if (s->twcr & TWCR_TWSTA) {
        avr_twi_start(s);
    } else if (!(val & TWCR_TWSTO)) {
        avr_twi_step(s);
    }
}

static uint64_t avr_twi_read(void *opaque, hwaddr offset, unsigned size)
{
    AVRTwiState *s = opaque;

    switch (offset) {
    case AVR_TWI_TWBR:
        return s->twbr;
    case AVR_TWI_TWSR:
        return s->twsr;
    case AVR_TWI_TWAR:
        return s->twar;
    case AVR_TWI_TWDR:
        return s->twdr;
    case AVR_TWI_TWCR:
        return s->twcr;
    case AVR_TWI_TWAMR:
        return s->twamr;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return 0;
    }
}

static void avr_twi_write(void *opaque, hwaddr offset, uint64_t val,
                          unsigned size)
{
    AVRTwiState *s = opaque;

    trace_avr_twi_write(offset, val);
    switch (offset) {
    case AVR_TWI_TWBR:
        s->twbr = val;                  /* bit rate: no effect in QEMU */
        break;
    case AVR_TWI_TWSR:
        s->twsr = (s->twsr & ~TWSR_TWPS) | (val & TWSR_TWPS);
        break;
    case AVR_TWI_TWAR:
        s->twar = val;
        break;
    case AVR_TWI_TWDR:
        if (s->twcr & TWCR_TWINT) {
            s->twdr = val;
        } else {
            s->twcr |= TWCR_TWWC;       /* write collision: byte in flight */
        }
        break;
    case AVR_TWI_TWCR:
        avr_twi_write_twcr(s, val);
        break;
    case AVR_TWI_TWAMR:
        s->twamr = val;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        break;
    }
}

static const MemoryRegionOps avr_twi_ops = {
    .read = avr_twi_read,
    .write = avr_twi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static void avr_twi_reset(DeviceState *dev)
{
    AVRTwiState *s = AVR_TWI(dev);

    if (s->busy) {
        i2c_end_transfer(s->bus);
    }
    s->twbr = 0;
    s->twsr = TW_NO_INFO;
    s->twar = 0xfe;
    s->twdr = 0xff;
    s->twcr = 0;
    s->twamr = 0;
    s->phase = AVR_TWI_IDLE;
    s->busy = false;
    s->addr = 0;
    avr_twi_update_irq(s);
}

static void avr_twi_init(Object *obj)
{
    AVRTwiState *s = AVR_TWI(obj);

    memory_region_init_io(&s->iomem, obj, &avr_twi_ops, s, TYPE_AVR_TWI, 6);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    s->bus = i2c_init_bus(DEVICE(obj), "i2c");
}

static const VMStateDescription vmstate_avr_twi = {
    .name = "avr-twi",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(twbr, AVRTwiState),
        VMSTATE_UINT8(twsr, AVRTwiState),
        VMSTATE_UINT8(twar, AVRTwiState),
        VMSTATE_UINT8(twdr, AVRTwiState),
        VMSTATE_UINT8(twcr, AVRTwiState),
        VMSTATE_UINT8(twamr, AVRTwiState),
        VMSTATE_UINT8(phase, AVRTwiState),
        VMSTATE_BOOL(busy, AVRTwiState),
        VMSTATE_UINT8(addr, AVRTwiState),
        VMSTATE_END_OF_LIST()
    }
};

static void avr_twi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, avr_twi_reset);
    dc->vmsd = &vmstate_avr_twi;
}

static const TypeInfo avr_twi_info = {
    .name          = TYPE_AVR_TWI,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AVRTwiState),
    .instance_init = avr_twi_init,
    .class_init    = avr_twi_class_init,
};

static void avr_twi_register_types(void)
{
    type_register_static(&avr_twi_info);
}

type_init(avr_twi_register_types)
