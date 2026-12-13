/*
 * AVR GPIO port (ATmega PINx / DDRx / PORTx)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * One instance per port. The register window is PINx, DDRx, PORTx. A pin
 * reads its PORTx bit when it is an output; as an input it reads the level
 * driven from outside (gpio-in line or the "pinN" property), else 1 when
 * the pull-up is on (PORTx bit set), else 0. Writing PINx toggles PORTx.
 *
 * Every pin level change is traced and sent on the pin's gpio-out line.
 * Reset clears DDRx and PORTx but keeps the external levels: a chip reset
 * does not change the wires connected to it.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/gpio/avr_gpio.h"
#include "migration/vmstate.h"
#include "trace.h"

enum {
    AVR_GPIO_PIN = 0,
    AVR_GPIO_DDR = 1,
    AVR_GPIO_PORT = 2,
};

static uint8_t avr_gpio_levels(AVRGPIOState *s)
{
    uint8_t in = ~s->ddr;

    return (s->ddr & s->port)
         | (in & s->ext_driven & s->ext_level)
         | (in & ~s->ext_driven & s->port);      /* pull-up */
}

/* Recompute the pin levels; trace and signal every pin that changed. */
static void avr_gpio_update(AVRGPIOState *s)
{
    uint8_t now = avr_gpio_levels(s);
    uint8_t changed = now ^ s->levels;

    s->levels = now;
    for (int n = 0; n < AVR_GPIO_PINS; n++) {
        if (changed & BIT(n)) {
            int level = !!(now & BIT(n));

            trace_avr_gpio_pin(s->port_name, n, level);
            qemu_set_irq(s->out[n], level);
        }
    }
}

static uint64_t avr_gpio_read(void *opaque, hwaddr offset, unsigned size)
{
    AVRGPIOState *s = opaque;

    switch (offset) {
    case AVR_GPIO_PIN:
        return avr_gpio_levels(s);
    case AVR_GPIO_DDR:
        return s->ddr;
    case AVR_GPIO_PORT:
        return s->port;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return 0;
    }
}

static void avr_gpio_write(void *opaque, hwaddr offset, uint64_t val,
                           unsigned size)
{
    AVRGPIOState *s = opaque;

    switch (offset) {
    case AVR_GPIO_PIN:
        s->port ^= val;         /* writing 1 to PINx toggles PORTx */
        break;
    case AVR_GPIO_DDR:
        s->ddr = val;
        break;
    case AVR_GPIO_PORT:
        s->port = val;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return;
    }
    trace_avr_gpio_write(s->port_name, offset, val);
    avr_gpio_update(s);
}

static const MemoryRegionOps avr_gpio_ops = {
    .read = avr_gpio_read,
    .write = avr_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

/* gpio-in line: another device or the board drives pin n. */
static void avr_gpio_set_input(void *opaque, int n, int level)
{
    AVRGPIOState *s = opaque;

    s->ext_driven |= BIT(n);
    s->ext_level = deposit32(s->ext_level, n, 1, !!level);
    avr_gpio_update(s);
}

static void avr_gpio_get_pin(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    AVRGPIOState *s = AVR_GPIO(obj);
    bool level = avr_gpio_levels(s) & BIT((uintptr_t)opaque);

    visit_type_bool(v, name, &level, errp);
}

static void avr_gpio_set_pin(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    bool level;

    if (!visit_type_bool(v, name, &level, errp)) {
        return;
    }
    avr_gpio_set_input(AVR_GPIO(obj), (uintptr_t)opaque, level);
}

static void avr_gpio_reset(DeviceState *dev)
{
    AVRGPIOState *s = AVR_GPIO(dev);

    s->ddr = 0;
    s->port = 0;
    avr_gpio_update(s);
}

static void avr_gpio_init(Object *obj)
{
    AVRGPIOState *s = AVR_GPIO(obj);

    memory_region_init_io(&s->iomem, obj, &avr_gpio_ops, s, TYPE_AVR_GPIO, 3);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_out(DEVICE(obj), s->out, AVR_GPIO_PINS);
    qdev_init_gpio_in(DEVICE(obj), avr_gpio_set_input, AVR_GPIO_PINS);

    for (uintptr_t n = 0; n < AVR_GPIO_PINS; n++) {
        g_autofree char *name = g_strdup_printf("pin%u", (unsigned int)n);

        object_property_add(obj, name, "bool", avr_gpio_get_pin,
                            avr_gpio_set_pin, NULL, (void *)n);
    }
}

static const VMStateDescription vmstate_avr_gpio = {
    .name = "avr-gpio",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(ddr, AVRGPIOState),
        VMSTATE_UINT8(port, AVRGPIOState),
        VMSTATE_UINT8(ext_level, AVRGPIOState),
        VMSTATE_UINT8(ext_driven, AVRGPIOState),
        VMSTATE_UINT8(levels, AVRGPIOState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property avr_gpio_properties[] = {
    DEFINE_PROP_UINT8("port", AVRGPIOState, port_name, 'A'),
};

static void avr_gpio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, avr_gpio_reset);
    dc->vmsd = &vmstate_avr_gpio;
    device_class_set_props(dc, avr_gpio_properties);
}

static const TypeInfo avr_gpio_info = {
    .name          = TYPE_AVR_GPIO,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AVRGPIOState),
    .instance_init = avr_gpio_init,
    .class_init    = avr_gpio_class_init,
};

static void avr_gpio_register_types(void)
{
    type_register_static(&avr_gpio_info);
}

type_init(avr_gpio_register_types)
