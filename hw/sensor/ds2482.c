/*
 * Maxim DS2482-100 I2C to 1-Wire bridge, with DS18B20 sensors on its bus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The bridge: commands Device Reset (F0), Set Read Pointer (E1), Write
 * Configuration (D2), 1-Wire Reset (B4), 1-Wire Single Bit (87), Write
 * Byte (A5), Read Byte (96), Triplet (78); the status, read data and
 * configuration registers behind the read pointer. 1-Wire operations are
 * instant: 1WB always reads 0.
 *
 * The 1-Wire bus is simulated one time slot at a time: in each slot the
 * master writes a bit and the bus reads the wired AND of that bit and
 * every device's output. A DS18B20 answers Read ROM, Match ROM, Skip ROM
 * and Search ROM, then Convert T (instant), Read / Write / Copy
 * Scratchpad, Recall E2 and Read Power Supply (externally powered).
 *
 * Properties: "sensors" (0..4, how many DS18B20 are on the bus), and per
 * sensor n "serial<n>" (the 48-bit serial number; ROM = family 0x28, the
 * serial LSB first, CRC) and "temp<n>" (milli-degrees C, settable at run
 * time with qom-set; the value a Convert T samples).
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/log.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_DS2482 "ds2482"
OBJECT_DECLARE_SIMPLE_TYPE(DS2482State, DS2482)

#define DS2482_MAX_SENSORS  4

/* Status register */
#define ST_1WB      0x01
#define ST_PPD      0x02
#define ST_SD       0x04
#define ST_LL       0x08
#define ST_RST      0x10
#define ST_SBR      0x20
#define ST_TSB      0x40
#define ST_DIR      0x80

/* Read pointer codes */
#define PTR_STATUS  0xf0
#define PTR_DATA    0xe1
#define PTR_CONFIG  0xc3

/* DS18B20 bus state */
enum {
    OW_IDLE,        /* waiting for a reset pulse */
    OW_ROM,         /* receiving the ROM command */
    OW_SEARCH,      /* Search ROM: bit, complement, direction */
    OW_MATCH,       /* Match ROM: receiving 64 bits */
    OW_FUNC,        /* selected: receiving the function command */
    OW_TX,          /* sending buf, bitpos / nbits */
    OW_RX,          /* Write Scratchpad: receiving 3 bytes */
    OW_ONES,        /* answering 1 to read slots (conversion done...) */
};

typedef struct DS18B20 {
    uint64_t serial;
    int32_t temp_mc;
    uint8_t rom[8];
    uint8_t scratch[9];
    uint8_t state;
    uint8_t shift;          /* bits being received */
    uint8_t buf[9];
    uint8_t bitpos;
    uint8_t nbits;
    uint8_t phase;          /* Search ROM: 0 bit, 1 complement, 2 dir */
} DS18B20;

struct DS2482State {
    I2CSlave parent_obj;

    uint8_t status;
    uint8_t config;
    uint8_t data;
    uint8_t ptr;
    uint8_t cmd;            /* command waiting for its parameter */
    bool have_cmd;

    uint8_t nsensors;
    DS18B20 dev[DS2482_MAX_SENSORS];
};

/* Dallas CRC-8 (x^8 + x^5 + x^4 + 1), LSB first */
static uint8_t ow_crc8(const uint8_t *p, int len)
{
    uint8_t crc = 0;

    while (len--) {
        uint8_t b = *p++;

        for (int i = 0; i < 8; i++) {
            uint8_t mix = (crc ^ b) & 1;

            crc >>= 1;
            if (mix) {
                crc ^= 0x8c;
            }
            b >>= 1;
        }
    }
    return crc;
}

static int ow_bit(const uint8_t *p, int n)
{
    return (p[n >> 3] >> (n & 7)) & 1;
}

static void ds18b20_init_rom(DS18B20 *d)
{
    d->rom[0] = 0x28;
    for (int i = 0; i < 6; i++) {
        d->rom[1 + i] = d->serial >> (8 * i);
    }
    d->rom[7] = ow_crc8(d->rom, 7);
}

static void ds18b20_power_on(DS18B20 *d)
{
    static const uint8_t por[8] = {
        0x50, 0x05,             /* +85 C until the first conversion */
        0x4b, 0x46,             /* TH, TL */
        0x7f,                   /* 12-bit resolution */
        0xff, 0x0c, 0x10,
    };

    memcpy(d->scratch, por, 8);
    d->scratch[8] = ow_crc8(d->scratch, 8);
    d->state = OW_IDLE;
}

/* Convert T: sample the temperature at the configured resolution */
static void ds18b20_convert(DS18B20 *d)
{
    int32_t mc = MIN(MAX(d->temp_mc, -55000), 125000);
    int16_t raw = mc * 16 / 1000;   /* 1/16 C */
    int res = (d->scratch[4] >> 5) & 3;     /* 0: 9 bits .. 3: 12 bits */

    raw &= ~((1 << (3 - res)) - 1);
    d->scratch[0] = raw;
    d->scratch[1] = raw >> 8;
    d->scratch[8] = ow_crc8(d->scratch, 8);
    trace_ds2482_convert(d->rom[1], mc, raw);
}

static void ds18b20_tx(DS18B20 *d, const uint8_t *p, int len)
{
    memcpy(d->buf, p, len);
    d->bitpos = 0;
    d->nbits = len * 8;
    d->state = OW_TX;
}

/* Collect a byte, LSB first; true when complete */
static bool ds18b20_rx_byte(DS18B20 *d, int bit)
{
    d->shift = (d->shift >> 1) | (bit << 7);
    return ++d->bitpos == 8;
}

/* One time slot: the master writes @bit; returns what the device drives */
static int ds18b20_slot(DS18B20 *d, int bit)
{
    int out = 1, rombit;

    switch (d->state) {
    case OW_ROM:
        if (!ds18b20_rx_byte(d, bit)) {
            break;
        }
        d->bitpos = 0;
        switch (d->shift) {
        case 0x33:              /* Read ROM */
            ds18b20_tx(d, d->rom, 8);
            break;
        case 0x55:              /* Match ROM */
            d->state = OW_MATCH;
            break;
        case 0xcc:              /* Skip ROM */
            d->state = OW_FUNC;
            break;
        case 0xf0:              /* Search ROM */
            d->state = OW_SEARCH;
            d->phase = 0;
            break;
        default:                /* Alarm Search: no alarm */
            d->state = OW_IDLE;
        }
        break;
    case OW_SEARCH:
        rombit = ow_bit(d->rom, d->bitpos);
        if (d->phase == 0) {
            out = rombit;
        } else if (d->phase == 1) {
            out = !rombit;
        } else if (bit != rombit) {
            d->state = OW_IDLE;     /* not on the chosen branch */
            break;
        } else if (++d->bitpos == 64) {
            d->bitpos = 0;
            d->state = OW_FUNC;
        }
        d->phase = (d->phase + 1) % 3;
        break;
    case OW_MATCH:
        if (bit != ow_bit(d->rom, d->bitpos)) {
            d->state = OW_IDLE;
        } else if (++d->bitpos == 64) {
            d->bitpos = 0;
            d->state = OW_FUNC;
        }
        break;
    case OW_FUNC:
        if (!ds18b20_rx_byte(d, bit)) {
            break;
        }
        d->bitpos = 0;
        switch (d->shift) {
        case 0x44:              /* Convert T */
            ds18b20_convert(d);
            d->state = OW_ONES; /* read slots: conversion done */
            break;
        case 0xbe:              /* Read Scratchpad */
            ds18b20_tx(d, d->scratch, 9);
            break;
        case 0x4e:              /* Write Scratchpad: TH, TL, config */
            d->state = OW_RX;
            d->nbits = 0;
            break;
        case 0xb4:              /* Read Power Supply: external */
        case 0x48:              /* Copy Scratchpad */
        case 0xb8:              /* Recall E2 */
            d->state = OW_ONES;
            break;
        default:
            d->state = OW_IDLE;
        }
        break;
    case OW_TX:
        if (d->bitpos < d->nbits) {
            out = ow_bit(d->buf, d->bitpos++);
        }
        break;
    case OW_RX:
        if (ds18b20_rx_byte(d, bit)) {
            d->bitpos = 0;
            d->scratch[2 + d->nbits] = d->shift;
            if (++d->nbits == 3) {
                d->scratch[4] = (d->shift & 0x60) | 0x1f;
                d->scratch[8] = ow_crc8(d->scratch, 8);
                d->state = OW_ONES;
            }
        }
        break;
    }
    return out;
}

/* One time slot on the bus: wired AND of master and devices */
static int ds2482_slot(DS2482State *s, int bit)
{
    int bus = bit;

    for (int i = 0; i < s->nsensors; i++) {
        bus &= ds18b20_slot(&s->dev[i], bit);
    }
    return bus;
}

static void ds2482_1w_reset(DS2482State *s)
{
    for (int i = 0; i < s->nsensors; i++) {
        s->dev[i].state = OW_ROM;
        s->dev[i].bitpos = 0;
    }
    s->status &= ~(ST_PPD | ST_SD | ST_SBR | ST_TSB | ST_DIR);
    if (s->nsensors) {
        s->status |= ST_PPD;
    }
}

static void ds2482_command(DS2482State *s, uint8_t cmd, uint8_t arg)
{
    int id, comp, dir;

    trace_ds2482_command(cmd, arg);
    switch (cmd) {
    case 0xf0:                  /* Device Reset */
        s->status = ST_RST | ST_LL;
        s->config = 0;
        s->ptr = PTR_STATUS;
        break;
    case 0xe1:                  /* Set Read Pointer */
        s->ptr = arg;
        break;
    case 0xd2:                  /* Write Configuration: low nibble, ~high */
        if ((((arg >> 4) ^ arg) & 0x0f) == 0x0f) {
            s->config = arg & 0x0f;
            s->status &= ~ST_RST;
        }
        s->ptr = PTR_CONFIG;
        break;
    case 0xb4:                  /* 1-Wire Reset */
        ds2482_1w_reset(s);
        s->ptr = PTR_STATUS;
        break;
    case 0x87:                  /* 1-Wire Single Bit */
        s->status &= ~ST_SBR;
        if (ds2482_slot(s, arg >> 7)) {
            s->status |= ST_SBR;
        }
        s->ptr = PTR_STATUS;
        break;
    case 0xa5:                  /* 1-Wire Write Byte */
        for (int i = 0; i < 8; i++) {
            ds2482_slot(s, (arg >> i) & 1);
        }
        s->ptr = PTR_STATUS;
        break;
    case 0x96:                  /* 1-Wire Read Byte */
        s->data = 0;
        for (int i = 0; i < 8; i++) {
            s->data |= ds2482_slot(s, 1) << i;
        }
        s->ptr = PTR_STATUS;
        break;
    case 0x78:                  /* 1-Wire Triplet */
        id = ds2482_slot(s, 1);
        comp = ds2482_slot(s, 1);
        if (id != comp) {
            dir = id;           /* all devices agree */
        } else {
            dir = id ? 1 : arg >> 7;    /* none, or a discrepancy */
        }
        ds2482_slot(s, dir);
        s->status &= ~(ST_SBR | ST_TSB | ST_DIR);
        s->status |= (id ? ST_SBR : 0) | (comp ? ST_TSB : 0) |
                     (dir ? ST_DIR : 0);
        s->ptr = PTR_STATUS;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "ds2482: unknown command 0x%02x\n",
                      cmd);
    }
}

static bool ds2482_has_arg(uint8_t cmd)
{
    return cmd == 0xe1 || cmd == 0xd2 || cmd == 0x87 || cmd == 0xa5 ||
           cmd == 0x78;
}

static int ds2482_event(I2CSlave *i2c, enum i2c_event event)
{
    DS2482State *s = DS2482(i2c);

    if (event == I2C_START_SEND) {
        s->have_cmd = false;
    }
    return 0;
}

static int ds2482_tx(I2CSlave *i2c, uint8_t data)
{
    DS2482State *s = DS2482(i2c);

    if (!s->have_cmd) {
        if (ds2482_has_arg(data)) {
            s->cmd = data;
            s->have_cmd = true;
        } else {
            ds2482_command(s, data, 0);
        }
    } else {
        s->have_cmd = false;
        ds2482_command(s, s->cmd, data);
    }
    return 0;
}

static uint8_t ds2482_rx(I2CSlave *i2c)
{
    DS2482State *s = DS2482(i2c);

    switch (s->ptr) {
    case PTR_DATA:
        return s->data;
    case PTR_CONFIG:
        return s->config;
    default:
        return s->status;
    }
}

static void ds2482_get_temp(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    DS18B20 *d = opaque;

    visit_type_int32(v, name, &d->temp_mc, errp);
}

static void ds2482_set_temp(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    DS18B20 *d = opaque;

    visit_type_int32(v, name, &d->temp_mc, errp);
}

static void ds2482_reset(DeviceState *dev)
{
    DS2482State *s = DS2482(dev);

    s->status = ST_RST | ST_LL;
    s->config = 0;
    s->data = 0;
    s->ptr = PTR_STATUS;
    s->have_cmd = false;
    for (int i = 0; i < DS2482_MAX_SENSORS; i++) {
        ds18b20_power_on(&s->dev[i]);
    }
}

static void ds2482_init(Object *obj)
{
    DS2482State *s = DS2482(obj);

    for (int i = 0; i < DS2482_MAX_SENSORS; i++) {
        g_autofree char *name = g_strdup_printf("temp%d", i);

        s->dev[i].temp_mc = 25000;
        object_property_add(obj, name, "int32", ds2482_get_temp,
                            ds2482_set_temp, NULL, &s->dev[i]);
    }
}

static void ds2482_realize(DeviceState *dev, Error **errp)
{
    DS2482State *s = DS2482(dev);

    if (s->nsensors > DS2482_MAX_SENSORS) {
        error_setg(errp, "ds2482: at most %d sensors", DS2482_MAX_SENSORS);
        return;
    }
    for (int i = 0; i < DS2482_MAX_SENSORS; i++) {
        ds18b20_init_rom(&s->dev[i]);
    }
}

static const VMStateDescription vmstate_ds18b20 = {
    .name = "ds18b20",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_INT32(temp_mc, DS18B20),
        VMSTATE_UINT8_ARRAY(scratch, DS18B20, 9),
        VMSTATE_UINT8(state, DS18B20),
        VMSTATE_UINT8(shift, DS18B20),
        VMSTATE_UINT8_ARRAY(buf, DS18B20, 9),
        VMSTATE_UINT8(bitpos, DS18B20),
        VMSTATE_UINT8(nbits, DS18B20),
        VMSTATE_UINT8(phase, DS18B20),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_ds2482 = {
    .name = TYPE_DS2482,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(status, DS2482State),
        VMSTATE_UINT8(config, DS2482State),
        VMSTATE_UINT8(data, DS2482State),
        VMSTATE_UINT8(ptr, DS2482State),
        VMSTATE_UINT8(cmd, DS2482State),
        VMSTATE_BOOL(have_cmd, DS2482State),
        VMSTATE_STRUCT_ARRAY(dev, DS2482State, DS2482_MAX_SENSORS, 1,
                             vmstate_ds18b20, DS18B20),
        VMSTATE_I2C_SLAVE(parent_obj, DS2482State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property ds2482_properties[] = {
    DEFINE_PROP_UINT8("sensors", DS2482State, nsensors, 0),
    DEFINE_PROP_UINT64("serial0", DS2482State, dev[0].serial, 1),
    DEFINE_PROP_UINT64("serial1", DS2482State, dev[1].serial, 2),
    DEFINE_PROP_UINT64("serial2", DS2482State, dev[2].serial, 3),
    DEFINE_PROP_UINT64("serial3", DS2482State, dev[3].serial, 4),
};

static void ds2482_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    k->event = ds2482_event;
    k->recv = ds2482_rx;
    k->send = ds2482_tx;
    dc->realize = ds2482_realize;
    dc->vmsd = &vmstate_ds2482;
    device_class_set_legacy_reset(dc, ds2482_reset);
    device_class_set_props(dc, ds2482_properties);
}

static const TypeInfo ds2482_info = {
    .name          = TYPE_DS2482,
    .parent        = TYPE_I2C_SLAVE,
    .instance_size = sizeof(DS2482State),
    .instance_init = ds2482_init,
    .class_init    = ds2482_class_init,
};

static void ds2482_register_types(void)
{
    type_register_static(&ds2482_info);
}

type_init(ds2482_register_types)
