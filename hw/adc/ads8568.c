/*
 * Texas Instruments ADS8568 8-channel 16-bit simultaneous-sampling ADC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Hardware mode, serial interface, as on the MPCI: a rising edge on
 * CONVST ("convst" gpio input) samples all eight channels and raises BUSY
 * ("busy" gpio output) for the conversion time; with CS low the results
 * leave on SDO_A as 16-bit words, MSB first, channel A0, A1, B0, B1, C0,
 * C1, D0, D1, then zeros. Codes are two's complement, full scale
 * +/- "range-mv" (RANGE pin: 4 x VREF = 10 V, or 2 x VREF = 5 V).
 *
 * Inputs: "ch0-mv" .. "ch7-mv" (signed millivolts), settable at run time
 * with qom-set.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/ssi/ssi.h"
#include "migration/vmstate.h"
#include "qemu/timer.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_ADS8568 "ads8568"
OBJECT_DECLARE_SIMPLE_TYPE(ADS8568State, ADS8568)

#define ADS8568_CH          8
#define ADS8568_CONV_NS     1400    /* tCONV, 400 kSPS part */

struct ADS8568State {
    SSIPeripheral parent_obj;

    qemu_irq busy;
    QEMUTimer *timer;

    int32_t in_mv[ADS8568_CH];
    uint16_t result[ADS8568_CH];
    uint8_t pos;            /* byte of the output stream */
    bool convst;
    bool busy_level;
    uint32_t range_mv;
};

static uint16_t ads8568_code(ADS8568State *s, int32_t mv)
{
    int64_t code = (int64_t)mv * 32768 / s->range_mv;

    return MIN(MAX(code, -32768), 32767);
}

static void ads8568_done(void *opaque)
{
    ADS8568State *s = opaque;

    s->busy_level = false;
    qemu_set_irq(s->busy, 0);
}

static void ads8568_convst(void *opaque, int n, int level)
{
    ADS8568State *s = opaque;

    if (level && !s->convst && !s->busy_level) {
        for (int i = 0; i < ADS8568_CH; i++) {
            s->result[i] = ads8568_code(s, s->in_mv[i]);
        }
        trace_ads8568_convert(s->result[0], s->result[1], s->result[2]);
        s->busy_level = true;
        qemu_set_irq(s->busy, 1);
        timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  ADS8568_CONV_NS);
    }
    s->convst = level;
}

static uint32_t ads8568_transfer(SSIPeripheral *dev, uint32_t val)
{
    ADS8568State *s = ADS8568(dev);
    unsigned word = s->pos / 2;
    uint8_t out = 0;

    if (word < ADS8568_CH) {
        out = s->result[word] >> (s->pos & 1 ? 0 : 8);
        s->pos++;
    }
    return out;
}

static int ads8568_set_cs(SSIPeripheral *dev, bool level)
{
    ADS8568State *s = ADS8568(dev);

    s->pos = 0;             /* each frame starts at channel A0 */
    return 0;
}

static void ads8568_get_mv(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    visit_type_int32(v, name, opaque, errp);
}

static void ads8568_set_mv(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    visit_type_int32(v, name, opaque, errp);
}

static void ads8568_reset(DeviceState *dev)
{
    ADS8568State *s = ADS8568(dev);

    timer_del(s->timer);
    memset(s->result, 0, sizeof(s->result));
    s->pos = 0;
    s->convst = false;
    s->busy_level = false;
    qemu_set_irq(s->busy, 0);
}

static void ads8568_realize(SSIPeripheral *dev, Error **errp)
{
    ADS8568State *s = ADS8568(dev);

    if (!s->range_mv) {
        error_setg(errp, "ads8568: range-mv must not be 0");
        return;
    }
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ads8568_done, s);
    qdev_init_gpio_in_named(DEVICE(dev), ads8568_convst, "convst", 1);
    qdev_init_gpio_out_named(DEVICE(dev), &s->busy, "busy", 1);
}

static void ads8568_init(Object *obj)
{
    ADS8568State *s = ADS8568(obj);

    for (int i = 0; i < ADS8568_CH; i++) {
        g_autofree char *name = g_strdup_printf("ch%d-mv", i);

        object_property_add(obj, name, "int32", ads8568_get_mv,
                            ads8568_set_mv, NULL, &s->in_mv[i]);
    }
}

static const VMStateDescription vmstate_ads8568 = {
    .name = TYPE_ADS8568,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_SSI_PERIPHERAL(parent_obj, ADS8568State),
        VMSTATE_INT32_ARRAY(in_mv, ADS8568State, ADS8568_CH),
        VMSTATE_UINT16_ARRAY(result, ADS8568State, ADS8568_CH),
        VMSTATE_UINT8(pos, ADS8568State),
        VMSTATE_BOOL(convst, ADS8568State),
        VMSTATE_BOOL(busy_level, ADS8568State),
        VMSTATE_TIMER_PTR(timer, ADS8568State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property ads8568_properties[] = {
    DEFINE_PROP_UINT32("range-mv", ADS8568State, range_mv, 10000),
};

static void ads8568_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(klass);

    k->realize = ads8568_realize;
    k->transfer = ads8568_transfer;
    k->set_cs = ads8568_set_cs;
    k->cs_polarity = SSI_CS_LOW;
    dc->vmsd = &vmstate_ads8568;
    device_class_set_legacy_reset(dc, ads8568_reset);
    device_class_set_props(dc, ads8568_properties);
}

static const TypeInfo ads8568_info = {
    .name          = TYPE_ADS8568,
    .parent        = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(ADS8568State),
    .instance_init = ads8568_init,
    .class_init    = ads8568_class_init,
};

static void ads8568_register_types(void)
{
    type_register_static(&ads8568_info);
}

type_init(ads8568_register_types)
