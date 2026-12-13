/*
 * Texas Instruments ADS1115 16-bit delta-sigma ADC, I2C
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Four inputs AIN0..AIN3 (properties "ain0-mv" .. "ain3-mv", millivolts
 * against GND, settable at run time with qom-set), an input multiplexer
 * (four differential pairs, four single-ended inputs), the programmable
 * gain amplifier and the four 16-bit registers behind a pointer register:
 * conversion (0), config (1), Lo_thresh (2), Hi_thresh (3).
 *
 * Conversions are instant: in continuous mode the conversion register
 * follows the inputs, a single-shot conversion (OS written 1 in power-down
 * mode) is done when it is started, and OS reads 1 ("not converting").
 * The comparator and the ALERT/RDY pin are not modelled.
 */

#include "qemu/osdep.h"
#include "hw/i2c/i2c.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_ADS1115 "ads1115"
OBJECT_DECLARE_SIMPLE_TYPE(ADS1115State, ADS1115)

#define ADS1115_REG_CONV   0
#define ADS1115_REG_CONFIG 1
#define ADS1115_REG_LO     2
#define ADS1115_REG_HI     3

#define CONFIG_OS          (1 << 15)
#define CONFIG_MUX_SHIFT   12
#define CONFIG_PGA_SHIFT   9
#define CONFIG_MODE        (1 << 8)      /* 1: single-shot / power-down */

struct ADS1115State {
    I2CSlave parent_obj;

    uint8_t pointer;
    uint8_t buf[2];
    uint8_t len;
    uint16_t regs[4];
    uint32_t ain_mv[4];
};

/* Full-scale range in microvolts for PGA = 0..7 */
static const uint32_t ads1115_fsr_uv[8] = {
    6144000, 4096000, 2048000, 1024000, 512000, 256000, 256000, 256000,
};

/* Positive and negative input of each MUX setting (4 = GND) */
static const uint8_t ads1115_mux[8][2] = {
    { 0, 1 }, { 0, 3 }, { 1, 3 }, { 2, 3 },
    { 0, 4 }, { 1, 4 }, { 2, 4 }, { 3, 4 },
};

static int16_t ads1115_convert(ADS1115State *s)
{
    uint16_t cfg = s->regs[ADS1115_REG_CONFIG];
    unsigned mux = (cfg >> CONFIG_MUX_SHIFT) & 7;
    unsigned pga = (cfg >> CONFIG_PGA_SHIFT) & 7;
    int64_t p = s->ain_mv[ads1115_mux[mux][0]];
    int64_t n = ads1115_mux[mux][1] == 4 ? 0 : s->ain_mv[ads1115_mux[mux][1]];
    /* code = (Vp - Vn) / FSR x 32768, clipped to the 16-bit range */
    int64_t code = (p - n) * 1000 * 32768 / ads1115_fsr_uv[pga];

    code = MAX(MIN(code, INT16_MAX), INT16_MIN);
    trace_ads1115_convert(mux, pga, p - n, code);
    return code;
}

static void ads1115_write_reg(ADS1115State *s)
{
    uint16_t val = (s->buf[0] << 8) | s->buf[1];

    switch (s->pointer & 3) {
    case ADS1115_REG_CONFIG:
        /* OS reads 1 when idle; writing 1 in single-shot mode converts */
        s->regs[ADS1115_REG_CONFIG] = val | CONFIG_OS;
        if ((val & CONFIG_OS) && (val & CONFIG_MODE)) {
            s->regs[ADS1115_REG_CONV] = ads1115_convert(s);
        }
        break;
    case ADS1115_REG_LO:
    case ADS1115_REG_HI:
        s->regs[s->pointer & 3] = val;
        break;
    default:                        /* conversion register: read-only */
        break;
    }
}

static int ads1115_event(I2CSlave *i2c, enum i2c_event event)
{
    ADS1115State *s = ADS1115(i2c);

    if (event == I2C_START_RECV) {
        uint16_t val;

        if ((s->pointer & 3) == ADS1115_REG_CONV &&
            !(s->regs[ADS1115_REG_CONFIG] & CONFIG_MODE)) {
            /* continuous mode: the latest conversion of the inputs */
            s->regs[ADS1115_REG_CONV] = ads1115_convert(s);
        }
        val = s->regs[s->pointer & 3];
        s->buf[0] = val >> 8;
        s->buf[1] = val;
    }
    s->len = 0;
    return 0;
}

static uint8_t ads1115_rx(I2CSlave *i2c)
{
    ADS1115State *s = ADS1115(i2c);

    /* MSB first; further reads repeat the register, as on the chip */
    return s->buf[s->len++ & 1];
}

static int ads1115_tx(I2CSlave *i2c, uint8_t data)
{
    ADS1115State *s = ADS1115(i2c);

    if (s->len == 0) {
        s->pointer = data & 3;
    } else if (s->len <= 2) {
        s->buf[s->len - 1] = data;
        if (s->len == 2) {
            ads1115_write_reg(s);
        }
    }
    s->len++;
    return 0;
}

static void ads1115_reset(DeviceState *dev)
{
    ADS1115State *s = ADS1115(dev);

    s->pointer = 0;
    s->len = 0;
    s->regs[ADS1115_REG_CONV] = 0;
    s->regs[ADS1115_REG_CONFIG] = 0x8583;
    s->regs[ADS1115_REG_LO] = 0x8000;
    s->regs[ADS1115_REG_HI] = 0x7fff;
}

static void ads1115_init(Object *obj)
{
    ADS1115State *s = ADS1115(obj);

    for (int i = 0; i < 4; i++) {
        g_autofree char *name = g_strdup_printf("ain%d-mv", i);
        object_property_add_uint32_ptr(obj, name, &s->ain_mv[i],
                                       OBJ_PROP_FLAG_READWRITE);
    }
}

static const VMStateDescription vmstate_ads1115 = {
    .name = TYPE_ADS1115,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(pointer, ADS1115State),
        VMSTATE_UINT8_ARRAY(buf, ADS1115State, 2),
        VMSTATE_UINT8(len, ADS1115State),
        VMSTATE_UINT16_ARRAY(regs, ADS1115State, 4),
        VMSTATE_UINT32_ARRAY(ain_mv, ADS1115State, 4),
        VMSTATE_I2C_SLAVE(parent_obj, ADS1115State),
        VMSTATE_END_OF_LIST()
    }
};

static void ads1115_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    k->event = ads1115_event;
    k->recv = ads1115_rx;
    k->send = ads1115_tx;
    dc->vmsd = &vmstate_ads1115;
    device_class_set_legacy_reset(dc, ads1115_reset);
}

static const TypeInfo ads1115_info = {
    .name          = TYPE_ADS1115,
    .parent        = TYPE_I2C_SLAVE,
    .instance_size = sizeof(ADS1115State),
    .instance_init = ads1115_init,
    .class_init    = ads1115_class_init,
};

static void ads1115_register_types(void)
{
    type_register_static(&ads1115_info);
}

type_init(ads1115_register_types)
