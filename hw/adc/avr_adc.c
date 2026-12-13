/*
 * AVR analog-to-digital converter (ATmega640/1280/2560, 48/88/168/328)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Successive-approximation ADC, 10 bits, single-ended inputs ADC0..ADC15.
 * The input voltages are properties "ch0-mv" .. "ch15-mv" in millivolts,
 * which a board sets at creation and anyone can change at run time
 * (qom-set). A conversion takes 13 ADC clock cycles (25 for the first one
 * after ADEN), the ADC clock being the CPU clock divided by the ADPS
 * prescaler; ADSC reads 1 until then, as firmware polls it (Arduino
 * analogRead()). Then ADIF and the ADC interrupt; the flag clears when the
 * vector runs ("int-ack") or by writing 1.
 *
 * Not modelled: differential and gain channels (they read 0, logged),
 * auto trigger sources other than free running, noise reduction sleep.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/adc/avr_adc.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "trace.h"

#define ADCSRA_ADEN  (1 << 7)
#define ADCSRA_ADSC  (1 << 6)
#define ADCSRA_ADATE (1 << 5)
#define ADCSRA_ADIF  (1 << 4)
#define ADCSRA_ADIE  (1 << 3)
#define ADCSRA_ADPS  0x07
#define ADCSRB_MUX5  (1 << 3)
#define ADCSRB_ADTS  0x07
#define ADMUX_REFS_SHIFT 6
#define ADMUX_ADLAR  (1 << 5)
#define ADMUX_MUX    0x1f

static void avr_adc_update_irq(AVRAdcState *s)
{
    qemu_set_irq(s->irq, (s->adcsra & ADCSRA_ADIF) &&
                         (s->adcsra & ADCSRA_ADIE));
}

/* Reference voltage selected by REFS1:0 */
static uint32_t avr_adc_vref_mv(AVRAdcState *s)
{
    switch (s->admux >> ADMUX_REFS_SHIFT) {
    case 0:
        return s->aref_mv;          /* external AREF pin */
    case 1:
        return s->avcc_mv;          /* AVCC */
    case 2:
        return 1100;                /* internal 1.1 V */
    default:
        return 2560;                /* internal 2.56 V */
    }
}

/* Input voltage of the selected channel, or -1 if not modelled */
static int64_t avr_adc_input_mv(AVRAdcState *s, unsigned *chan)
{
    unsigned mux = (s->admux & ADMUX_MUX) |
                   ((s->adcsrb & ADCSRB_MUX5) ? 0x20 : 0);

    *chan = mux;
    if (mux < MIN(s->channels, 8)) {
        return s->in_mv[mux];       /* ADC0..ADC7 */
    }
    if (mux >= 0x20 && mux < 0x28 && s->channels > 8) {
        *chan = mux - 0x18;         /* ADC8..ADC15 */
        return s->in_mv[*chan];
    }
    if (mux == 0x1e) {
        return 1100;                /* 1.1 V bandgap */
    }
    if (mux == 0x1f) {
        return 0;                   /* GND */
    }
    qemu_log_mask(LOG_UNIMP, "%s: differential channel MUX 0x%02x "
                  "not modelled, reads 0\n", __func__, mux);
    return -1;
}

static uint16_t avr_adc_convert(AVRAdcState *s)
{
    unsigned chan;
    int64_t mv = avr_adc_input_mv(s, &chan);
    uint32_t vref = avr_adc_vref_mv(s);
    uint64_t code;

    if (mv <= 0 || vref == 0) {
        code = 0;
    } else {
        /* ADC = Vin x 1024 / Vref, full scale 0x3ff */
        code = MIN((uint64_t)mv * 1024 / vref, 0x3ff);
    }
    trace_avr_adc_convert(chan, mv, vref, code);
    return code;
}

/* Length of the conversion now starting */
static int64_t avr_adc_conversion_ns(AVRAdcState *s)
{
    unsigned ps = s->adcsra & ADCSRA_ADPS;
    uint32_t div = ps ? 1u << ps : 2;
    uint32_t cycles = s->first ? 25 : 13;

    if (!s->cpu_freq_hz) {
        return 0;
    }
    return muldiv64((uint64_t)cycles * div, NANOSECONDS_PER_SECOND,
                    s->cpu_freq_hz);
}

static void avr_adc_start(AVRAdcState *s)
{
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                        avr_adc_conversion_ns(s));
    s->first = false;
}

/* End of a conversion: result, flag, next one when free running */
static void avr_adc_done(void *opaque)
{
    AVRAdcState *s = opaque;

    s->result = avr_adc_convert(s);
    s->adcsra |= ADCSRA_ADIF;
    if ((s->adcsra & ADCSRA_ADATE) && !(s->adcsrb & ADCSRB_ADTS)) {
        avr_adc_start(s);           /* free running: ADSC stays 1 */
    } else {
        s->adcsra &= ~ADCSRA_ADSC;
    }
    avr_adc_update_irq(s);
}

static uint64_t avr_adc_read(void *opaque, hwaddr addr, unsigned size)
{
    AVRAdcState *s = opaque;
    uint16_t r = s->result;
    uint64_t val = 0;

    if (s->admux & ADMUX_ADLAR) {
        r <<= 6;                    /* left adjusted */
    }
    switch (addr) {
    case AVR_ADC_ADCL:
        val = r & 0xff;
        break;
    case AVR_ADC_ADCH:
        val = r >> 8;
        break;
    case AVR_ADC_ADCSRA:
        val = s->adcsra;
        break;
    case AVR_ADC_ADCSRB:
        val = s->adcsrb;
        break;
    case AVR_ADC_ADMUX:
        val = s->admux;
        break;
    case AVR_ADC_DIDR2:
        val = s->didr[1];
        break;
    case AVR_ADC_DIDR0:
        val = s->didr[0];
        break;
    default:
        break;
    }
    trace_avr_adc_read(addr, val);
    return val;
}

static void avr_adc_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    AVRAdcState *s = opaque;
    uint8_t old;

    trace_avr_adc_write(addr, val);
    switch (addr) {
    case AVR_ADC_ADCSRA:
        old = s->adcsra;
        /* ADIF is cleared by writing 1; ADSC cannot be cleared by writing */
        s->adcsra = (val & ~(ADCSRA_ADIF | ADCSRA_ADSC)) |
                    (old & ADCSRA_ADIF & ~val) | (old & ADCSRA_ADSC);
        if (!(val & ADCSRA_ADEN)) {
            /* ADC off: a conversion in progress is aborted */
            timer_del(s->timer);
            s->adcsra &= ~ADCSRA_ADSC;
            s->first = true;
        } else if ((val & ADCSRA_ADSC) && !(old & ADCSRA_ADSC)) {
            s->adcsra |= ADCSRA_ADSC;
            avr_adc_start(s);
        }
        if (val & ADCSRA_ADATE && (s->adcsrb & ADCSRB_ADTS)) {
            qemu_log_mask(LOG_UNIMP, "%s: auto trigger source %d not "
                          "modelled\n", __func__, s->adcsrb & ADCSRB_ADTS);
        }
        avr_adc_update_irq(s);
        break;
    case AVR_ADC_ADCSRB:
        s->adcsrb = val & 0x4f;
        break;
    case AVR_ADC_ADMUX:
        s->admux = val;
        break;
    case AVR_ADC_DIDR2:
        s->didr[1] = val;
        break;
    case AVR_ADC_DIDR0:
        s->didr[0] = val;
        break;
    default:                        /* ADCL, ADCH are read-only */
        break;
    }
}

static const MemoryRegionOps avr_adc_ops = {
    .read = avr_adc_read,
    .write = avr_adc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

/* The CPU runs the ADC vector: ADIF clears (datasheet) */
static void avr_adc_int_ack(void *opaque, int n, int level)
{
    AVRAdcState *s = opaque;

    if (level) {
        s->adcsra &= ~ADCSRA_ADIF;
        avr_adc_update_irq(s);
    }
}

static void avr_adc_reset(DeviceState *dev)
{
    AVRAdcState *s = AVR_ADC(dev);

    timer_del(s->timer);
    s->adcsra = 0;
    s->adcsrb = 0;
    s->admux = 0;
    s->didr[0] = s->didr[1] = 0;
    s->result = 0;
    s->first = true;
    avr_adc_update_irq(s);
}

static void avr_adc_init(Object *obj)
{
    AVRAdcState *s = AVR_ADC(obj);

    memory_region_init_io(&s->iomem, obj, &avr_adc_ops, s, TYPE_AVR_ADC,
                          AVR_ADC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), avr_adc_int_ack, "int-ack", 1);

    /* Input voltages: settable before and after realize (qom-set) */
    for (int i = 0; i < AVR_ADC_CHANNELS; i++) {
        g_autofree char *name = g_strdup_printf("ch%d-mv", i);
        object_property_add_uint32_ptr(obj, name, &s->in_mv[i],
                                       OBJ_PROP_FLAG_READWRITE);
    }
}

static void avr_adc_realize(DeviceState *dev, Error **errp)
{
    AVRAdcState *s = AVR_ADC(dev);

    if (s->channels == 0 || s->channels > AVR_ADC_CHANNELS) {
        error_setg(errp, "\"channels\" must be 1 to %d", AVR_ADC_CHANNELS);
        return;
    }
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, avr_adc_done, s);
}

static const Property avr_adc_properties[] = {
    DEFINE_PROP_UINT64("cpu-frequency-hz", AVRAdcState, cpu_freq_hz, 0),
    DEFINE_PROP_UINT32("channels", AVRAdcState, channels, 16),
    DEFINE_PROP_UINT32("avcc-mv", AVRAdcState, avcc_mv, 5000),
    DEFINE_PROP_UINT32("aref-mv", AVRAdcState, aref_mv, 5000),
};

static const VMStateDescription vmstate_avr_adc = {
    .name = TYPE_AVR_ADC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(adcsra, AVRAdcState),
        VMSTATE_UINT8(adcsrb, AVRAdcState),
        VMSTATE_UINT8(admux, AVRAdcState),
        VMSTATE_UINT8_ARRAY(didr, AVRAdcState, 2),
        VMSTATE_UINT16(result, AVRAdcState),
        VMSTATE_BOOL(first, AVRAdcState),
        VMSTATE_UINT32_ARRAY(in_mv, AVRAdcState, AVR_ADC_CHANNELS),
        VMSTATE_TIMER_PTR(timer, AVRAdcState),
        VMSTATE_END_OF_LIST()
    }
};

static void avr_adc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = avr_adc_realize;
    dc->vmsd = &vmstate_avr_adc;
    device_class_set_legacy_reset(dc, avr_adc_reset);
    device_class_set_props(dc, avr_adc_properties);
}

static const TypeInfo avr_adc_info = {
    .name          = TYPE_AVR_ADC,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AVRAdcState),
    .instance_init = avr_adc_init,
    .class_init    = avr_adc_class_init,
};

static void avr_adc_register_types(void)
{
    type_register_static(&avr_adc_info);
}

type_init(avr_adc_register_types)
