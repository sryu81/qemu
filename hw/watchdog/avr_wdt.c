/*
 * AVR watchdog timer (WDTCSR) and reset status (MCUSR)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The watchdog counts the 128 kHz watchdog oscillator; WDP3:0 select a
 * time-out of 2K (16 ms) to 1024K (8 s) cycles. The WDR instruction
 * restarts the count (the CPU pulses the "wdr" input). At time-out, by
 * WDE and WDIE:
 *
 *   WDE WDIE
 *    0   0    stopped
 *    0   1    interrupt mode: WDIF and the WDT interrupt, every period
 *    1   0    system reset mode: reset
 *    1   1    interrupt and reset: the first time-out sets WDIF; running
 *             the vector clears WDIE and WDIF (system reset mode); a
 *             time-out with WDIF still set resets
 *
 * Clearing WDE and changing WDP3:0 need the timed sequence: a write of
 * WDCE | WDE, then the new value in the next write (the chip allows four
 * cycles; here the next write to WDTCSR, whenever it comes, because
 * virtual time runs with the host when icount is off). WDE is forced on
 * while MCUSR.WDRF is set.
 *
 * A watchdog reset sets MCUSR.WDRF and asks for a system reset. MCUSR
 * reads PORF after power on, EXTRF after other resets.
 *
 * "bootloader": the Arduino Mega's stk500v2 boot loader starts after
 * every reset, saves and clears MCUSR, disables the watchdog and starts
 * the application. QEMU loads the application without it; with this
 * property set the device does what the boot loader would, so a firmware
 * that enables the watchdog late in setup() is not caught in a 16 ms
 * reset loop after a watchdog reset.
 *
 * Read-only property "resets" counts watchdog resets.
 *
 * Fault injection: while the run-time property "stall" is true, WDR
 * instructions are ignored, as if the firmware hung outside the code that
 * resets the watchdog; the next reset clears it, as the firmware starts
 * again.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/watchdog/avr_wdt.h"
#include "migration/vmstate.h"
#include "system/runstate.h"
#include "trace.h"

#define WDTCSR_WDP_LO   0x07
#define WDTCSR_WDE      0x08
#define WDTCSR_WDCE     0x10
#define WDTCSR_WDP3     0x20
#define WDTCSR_WDIE     0x40
#define WDTCSR_WDIF     0x80
#define WDTCSR_WDP      (WDTCSR_WDP3 | WDTCSR_WDP_LO)

#define MCUSR_PORF      0x01
#define MCUSR_EXTRF     0x02
#define MCUSR_WDRF      0x08
#define MCUSR_MASK      0x1f

#define WDT_OSC_HZ      128000

static unsigned avr_wdt_wdp(AVRWdtState *s)
{
    unsigned wdp = ((s->wdtcsr & WDTCSR_WDP3) >> 2) |
                   (s->wdtcsr & WDTCSR_WDP_LO);

    return MIN(wdp, 9);     /* 10..15 reserved */
}

static int64_t avr_wdt_period_ns(AVRWdtState *s)
{
    return muldiv64(2048ULL << avr_wdt_wdp(s), NANOSECONDS_PER_SECOND,
                    WDT_OSC_HZ);
}

static bool avr_wdt_running(AVRWdtState *s)
{
    return s->wdtcsr & (WDTCSR_WDE | WDTCSR_WDIE);
}

static void avr_wdt_update(AVRWdtState *s)
{
    if (s->mcusr & MCUSR_WDRF) {
        s->wdtcsr |= WDTCSR_WDE;
    }
    qemu_set_irq(s->irq, (s->wdtcsr & (WDTCSR_WDIF | WDTCSR_WDIE)) ==
                         (WDTCSR_WDIF | WDTCSR_WDIE));
    if (avr_wdt_running(s)) {
        timer_mod(s->timer, s->start_ns + avr_wdt_period_ns(s));
    } else {
        timer_del(s->timer);
    }
}

static void avr_wdt_timeout(void *opaque)
{
    AVRWdtState *s = opaque;

    s->start_ns += avr_wdt_period_ns(s);
    if ((s->wdtcsr & WDTCSR_WDIE) && !(s->wdtcsr & WDTCSR_WDIF)) {
        trace_avr_wdt_timeout("interrupt");
        s->wdtcsr |= WDTCSR_WDIF;
    } else if (s->wdtcsr & WDTCSR_WDE) {
        trace_avr_wdt_timeout("reset");
        s->fired = true;
        timer_del(s->timer);
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
        return;
    }
    avr_wdt_update(s);
}

/* WDR instruction */
static void avr_wdt_wdr(void *opaque, int n, int level)
{
    AVRWdtState *s = opaque;

    if (!level || s->stall) {
        return;
    }
    s->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    avr_wdt_update(s);
}

/* The CPU executed the WDT vector */
static void avr_wdt_int_ack(void *opaque, int n, int level)
{
    AVRWdtState *s = opaque;

    if (!level) {
        return;
    }
    s->wdtcsr &= ~WDTCSR_WDIF;
    if (s->wdtcsr & WDTCSR_WDE) {
        s->wdtcsr &= ~WDTCSR_WDIE;  /* on to system reset mode */
    }
    avr_wdt_update(s);
}

static uint64_t avr_wdt_read(void *opaque, hwaddr offset, unsigned size)
{
    AVRWdtState *s = opaque;

    trace_avr_wdt_read("WDTCSR", s->wdtcsr);
    return s->wdtcsr;
}

static void avr_wdt_write(void *opaque, hwaddr offset, uint64_t val64,
                          unsigned size)
{
    AVRWdtState *s = opaque;
    uint8_t val = val64;
    bool was_running = avr_wdt_running(s);
    uint8_t keep;

    trace_avr_wdt_write("WDTCSR", val);
    if (s->change_enable) {
        /* second step of the timed sequence: WDE and WDP3:0 writable */
        keep = WDTCSR_WDIF;
        s->change_enable = false;
    } else {
        /* WDE can be set, not cleared; WDP3:0 kept */
        keep = WDTCSR_WDIF | WDTCSR_WDP | (s->wdtcsr & WDTCSR_WDE);
        s->change_enable = (val & (WDTCSR_WDCE | WDTCSR_WDE)) ==
                           (WDTCSR_WDCE | WDTCSR_WDE);
    }
    s->wdtcsr = (s->wdtcsr & keep) |
                (val & ~keep & ~(WDTCSR_WDCE | WDTCSR_WDIF));
    if (val & WDTCSR_WDIF) {
        s->wdtcsr &= ~WDTCSR_WDIF;  /* write one to clear */
    }
    if (!was_running) {
        s->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    }
    avr_wdt_update(s);
    trace_avr_wdt_state(s->wdtcsr, avr_wdt_running(s) ?
                        avr_wdt_period_ns(s) / 1000000 : 0);
}

static uint64_t avr_wdt_mcusr_read(void *opaque, hwaddr offset,
                                   unsigned size)
{
    AVRWdtState *s = opaque;

    trace_avr_wdt_read("MCUSR", s->mcusr);
    return s->mcusr;
}

static void avr_wdt_mcusr_write(void *opaque, hwaddr offset, uint64_t val,
                                unsigned size)
{
    AVRWdtState *s = opaque;

    trace_avr_wdt_write("MCUSR", val);
    s->mcusr &= val;            /* flags are cleared by writing zero */
    avr_wdt_update(s);
}

static const MemoryRegionOps avr_wdt_ops = {
    .read = avr_wdt_read,
    .write = avr_wdt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static const MemoryRegionOps avr_wdt_mcusr_ops = {
    .read = avr_wdt_mcusr_read,
    .write = avr_wdt_mcusr_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static void avr_wdt_reset(DeviceState *dev)
{
    AVRWdtState *s = AVR_WDT(dev);

    if (s->fired) {
        s->mcusr |= MCUSR_WDRF;
        s->resets++;
    } else if (!s->powered) {
        s->mcusr = MCUSR_PORF;
    } else {
        s->mcusr |= MCUSR_EXTRF;
    }
    s->fired = false;
    s->stall = false;
    s->powered = true;
    s->wdtcsr = 0;
    s->change_enable = false;
    trace_avr_wdt_reset(s->mcusr, s->resets);
    if (s->bootloader) {
        /* stk500v2: MCUSR = 0; WDTCSR |= WDCE | WDE; WDTCSR = 0 */
        s->mcusr = 0;
    }
    s->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    avr_wdt_update(s);
}

static bool avr_wdt_get_stall(Object *obj, Error **errp)
{
    return AVR_WDT(obj)->stall;
}

static void avr_wdt_set_stall(Object *obj, bool value, Error **errp)
{
    AVR_WDT(obj)->stall = value;
}

static void avr_wdt_init(Object *obj)
{
    AVRWdtState *s = AVR_WDT(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->wdtcsr_iomem, obj, &avr_wdt_ops, s,
                          "avr-wdt", 1);
    memory_region_init_io(&s->mcusr_iomem, obj, &avr_wdt_mcusr_ops, s,
                          "avr-mcusr", 1);
    sysbus_init_mmio(sbd, &s->wdtcsr_iomem);
    sysbus_init_mmio(sbd, &s->mcusr_iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_in_named(DEVICE(s), avr_wdt_wdr, "wdr", 1);
    qdev_init_gpio_in_named(DEVICE(s), avr_wdt_int_ack, "int-ack", 1);
    object_property_add_uint32_ptr(obj, "resets", &s->resets,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_bool(obj, "stall", avr_wdt_get_stall,
                             avr_wdt_set_stall);
}

static void avr_wdt_realize(DeviceState *dev, Error **errp)
{
    AVRWdtState *s = AVR_WDT(dev);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, avr_wdt_timeout, s);
}

static const VMStateDescription vmstate_avr_wdt = {
    .name = "avr-wdt",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(wdtcsr, AVRWdtState),
        VMSTATE_UINT8(mcusr, AVRWdtState),
        VMSTATE_BOOL(change_enable, AVRWdtState),
        VMSTATE_INT64(start_ns, AVRWdtState),
        VMSTATE_BOOL(fired, AVRWdtState),
        VMSTATE_BOOL(powered, AVRWdtState),
        VMSTATE_UINT32(resets, AVRWdtState),
        VMSTATE_BOOL(stall, AVRWdtState),
        VMSTATE_TIMER_PTR(timer, AVRWdtState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property avr_wdt_properties[] = {
    DEFINE_PROP_BOOL("bootloader", AVRWdtState, bootloader, false),
};

static void avr_wdt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, avr_wdt_reset);
    dc->realize = avr_wdt_realize;
    dc->vmsd = &vmstate_avr_wdt;
    device_class_set_props(dc, avr_wdt_properties);
}

static const TypeInfo avr_wdt_info = {
    .name          = TYPE_AVR_WDT,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AVRWdtState),
    .instance_init = avr_wdt_init,
    .class_init    = avr_wdt_class_init,
};

static void avr_wdt_register_types(void)
{
    type_register_static(&avr_wdt_info);
}

type_init(avr_wdt_register_types)
