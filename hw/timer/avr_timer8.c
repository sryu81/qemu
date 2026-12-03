/*
 * AVR 8-bit timer/counter (ATmega Timer0 / Timer2)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Models the counter, all waveform generation modes (normal, CTC, fast PWM,
 * phase correct PWM, TOP = 0xff or OCRnA) and the TOVn / OCFnA / OCFnB flags
 * and interrupts. Flags are cleared by writing 1 to TIFRn or, as on the
 * silicon, when the CPU executes the vector ("int-ack" gpio from the CPU).
 *
 * The counter is not ticked: its value is computed from QEMU_CLOCK_VIRTUAL
 * when read, and a QEMUTimer is armed only for the next event whose
 * interrupt is enabled. This is what Arduino's millis() / micros() / delay()
 * need (Timer0, fast PWM, clk/64, TOV0 interrupt).
 *
 * Not modelled: OC0A/OC0B/OC2A/OC2B pin output, FOCnx strobes, double
 * buffered OCRnx in PWM modes (OCRnx takes effect immediately), external
 * clock on T0, asynchronous operation of Timer2 (ASSR, TOSC crystal),
 * GTCCR prescaler reset / synchronization mode.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/timer/avr_timer8.h"
#include "migration/vmstate.h"
#include "trace.h"

/* Register offsets in the main block */
#define T8_CRA      0x0
#define T8_CRB      0x1
#define T8_CNT      0x2
#define T8_OCRA     0x3
#define T8_OCRB     0x4

#define T8_CRA_WGM10    0x03
#define T8_CRB_WGM2     0x08
#define T8_CRB_CS       0x07
#define T8_CRB_FOC      0xc0

/* TIMSKn / TIFRn bits, indexed by AVR_TIMER8_IRQ_* */
static const uint8_t t8_irq_bit[AVR_TIMER8_IRQ_COUNT] = {
    [AVR_TIMER8_IRQ_COMPA] = 0x02,  /* OCIEnA / OCFnA */
    [AVR_TIMER8_IRQ_COMPB] = 0x04,  /* OCIEnB / OCFnB */
    [AVR_TIMER8_IRQ_OVF]   = 0x01,  /* TOIEn / TOVn */
};
#define T8_INT_MASK     0x07

static const char *const t8_irq_name[AVR_TIMER8_IRQ_COUNT] = {
    "COMPA", "COMPB", "OVF"
};

static unsigned t8_wgm(AVRTimer8State *s)
{
    return ((s->crb & T8_CRB_WGM2) >> 1) | (s->cra & T8_CRA_WGM10);
}

/* Modes 1 and 5: phase correct PWM, counts up to TOP then down to 0 */
static bool t8_dual_slope(AVRTimer8State *s)
{
    unsigned wgm = t8_wgm(s);
    return wgm == 1 || wgm == 5;
}

static unsigned t8_top(AVRTimer8State *s)
{
    switch (t8_wgm(s)) {
    case 2: /* CTC */
    case 5: /* phase correct, TOP = OCRA */
    case 7: /* fast PWM, TOP = OCRA */
        return s->ocra;
    default:
        return 0xff;
    }
}

/* Length of one counting cycle in timer ticks */
static int64_t t8_cycle(AVRTimer8State *s)
{
    unsigned top = t8_top(s);

    if (t8_dual_slope(s)) {
        return top ? 2 * top : 1;
    }
    return top + 1;
}

static unsigned t8_cnt_of_phase(AVRTimer8State *s, int64_t phase)
{
    int64_t len = t8_cycle(s);

    if (t8_dual_slope(s) && phase > t8_top(s)) {
        return len - phase;
    }
    return phase;
}

static int64_t t8_phase_of_cnt(AVRTimer8State *s, unsigned cnt, bool down)
{
    int64_t len = t8_cycle(s);
    unsigned top = t8_top(s);

    if (t8_dual_slope(s)) {
        if (cnt >= top) {
            return top % len;
        }
        return (down && cnt > 0) ? len - cnt : cnt;
    }
    /*
     * The silicon counts on to 0xff and wraps when TCNT is above a new
     * TOP; here it is folded into the cycle.
     */
    return cnt % len;
}

static bool t8_running(AVRTimer8State *s)
{
    return s->enabled && s->freq_hz;
}

static int64_t t8_now_tick(AVRTimer8State *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!t8_running(s) || now <= s->ref_ns) {
        return s->ref_tick;
    }
    return s->ref_tick + muldiv64(now - s->ref_ns, s->freq_hz,
                                  NANOSECONDS_PER_SECOND);
}

/*
 * Phases of the cycle at which source @src sets its flag.
 * Returns the number of phases written to @ph (0..2).
 */
static int t8_event_phases(AVRTimer8State *s, int src, int64_t ph[2])
{
    unsigned top = t8_top(s);
    int64_t len = t8_cycle(s);
    unsigned ocr;

    if (src == AVR_TIMER8_IRQ_OVF) {
        /* CTC sets TOV only when counting through MAX */
        if (t8_wgm(s) == 2 && top != 0xff) {
            return 0;
        }
        ph[0] = 0;  /* wrap to BOTTOM (single slope) or BOTTOM (dual) */
        return 1;
    }

    ocr = src == AVR_TIMER8_IRQ_COMPA ? s->ocra : s->ocrb;
    if (ocr > top) {
        return 0;
    }
    ph[0] = ocr % len;
    if (t8_dual_slope(s) && ocr > 0 && ocr < top) {
        ph[1] = len - ocr;  /* match while counting down */
        return 2;
    }
    return 1;
}

/* Smallest tick > @from with tick % len == @phase */
static int64_t t8_next_tick(int64_t from, int64_t phase, int64_t len)
{
    int64_t d = (phase - from % len) % len;

    if (d <= 0) {
        d += len;
    }
    return from + d;
}

static void t8_update_irq(AVRTimer8State *s)
{
    for (int i = 0; i < AVR_TIMER8_IRQ_COUNT; i++) {
        qemu_set_irq(s->irq[i], !!(s->ifr & s->imsk & t8_irq_bit[i]));
    }
}

/* Apply the flags of every event in (last_tick, now]; returns now. */
static int64_t t8_sync(AVRTimer8State *s)
{
    int64_t now = t8_now_tick(s);
    int64_t len = t8_cycle(s);
    uint8_t old_ifr = s->ifr;

    if (now <= s->last_tick) {
        return now;
    }
    for (int i = 0; i < AVR_TIMER8_IRQ_COUNT; i++) {
        int64_t ph[2];
        int n = t8_event_phases(s, i, ph);

        for (int j = 0; j < n; j++) {
            if (t8_next_tick(s->last_tick, ph[j], len) <= now) {
                s->ifr |= t8_irq_bit[i];
            }
        }
    }
    s->last_tick = now;
    if (s->ifr != old_ifr) {
        trace_avr_timer8_flags(s->id, old_ifr, s->ifr);
        t8_update_irq(s);
    }
    return now;
}

/* Arm the QEMUTimer for the next event whose interrupt is pending-able */
static void t8_schedule(AVRTimer8State *s)
{
    int64_t len = t8_cycle(s);
    int64_t next = INT64_MAX;
    uint64_t ns;

    timer_del(s->timer);
    if (!t8_running(s)) {
        return;
    }
    for (int i = 0; i < AVR_TIMER8_IRQ_COUNT; i++) {
        int64_t ph[2];
        int n;

        if (!(s->imsk & t8_irq_bit[i]) || (s->ifr & t8_irq_bit[i])) {
            continue;
        }
        n = t8_event_phases(s, i, ph);
        for (int j = 0; j < n; j++) {
            next = MIN(next, t8_next_tick(s->last_tick, ph[j], len));
        }
    }
    if (next == INT64_MAX) {
        return;
    }
    /* ceil(ticks * 1e9 / freq): the alarm must not fire before the tick */
    next -= s->ref_tick;
    ns = muldiv64(next, NANOSECONDS_PER_SECOND, s->freq_hz);
    if (muldiv64(ns, s->freq_hz, NANOSECONDS_PER_SECOND) < next) {
        ns++;
    }
    trace_avr_timer8_alarm(s->id, s->ref_ns + ns -
                           qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    timer_mod(s->timer, s->ref_ns + ns);
}

static void t8_alarm(void *opaque)
{
    AVRTimer8State *s = opaque;

    t8_sync(s);
    t8_schedule(s);
}

static uint32_t t8_clk_freq(AVRTimer8State *s)
{
    static const uint16_t div_t0[8] = { 0, 1, 8, 64, 256, 1024, 0, 0 };
    static const uint16_t div_t2[8] = { 0, 1, 8, 32, 64, 128, 256, 1024 };
    unsigned cs = s->crb & T8_CRB_CS;
    unsigned div = s->timer2_prescaler ? div_t2[cs] : div_t0[cs];

    if (!div) {
        if (cs) {
            qemu_log_mask(LOG_UNIMP, "avr-timer8 %u: external clock on Tn "
                          "unsupported, timer stopped\n", s->id);
        }
        return 0;
    }
    return s->cpu_freq_hz / div;
}

/*
 * Configuration changes: t8_begin() applies the events up to now with the
 * old configuration and returns the counter; t8_end() restarts counting
 * from @cnt with the new configuration.
 */
static unsigned t8_begin(AVRTimer8State *s, bool *down)
{
    int64_t len = t8_cycle(s);
    int64_t phase = t8_sync(s) % len;

    *down = t8_dual_slope(s) && phase > t8_top(s);
    return t8_cnt_of_phase(s, phase);
}

static void t8_end(AVRTimer8State *s, unsigned cnt, bool down)
{
    uint32_t freq = t8_clk_freq(s);

    if (freq != s->freq_hz) {
        trace_avr_timer8_clock(s->id, freq);
    }
    s->freq_hz = freq;
    s->ref_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->ref_tick = t8_phase_of_cnt(s, cnt, down);
    s->last_tick = s->ref_tick;
    t8_update_irq(s);
    t8_schedule(s);
}

static uint64_t avr_timer8_read(void *opaque, hwaddr offset, unsigned size)
{
    AVRTimer8State *s = opaque;
    uint8_t val = 0;

    switch (offset) {
    case T8_CRA:
        val = s->cra;
        break;
    case T8_CRB:
        val = s->crb;
        break;
    case T8_CNT:
        val = t8_cnt_of_phase(s, t8_sync(s) % t8_cycle(s));
        break;
    case T8_OCRA:
        val = s->ocra;
        break;
    case T8_OCRB:
        val = s->ocrb;
        break;
    }
    trace_avr_timer8_read(s->id, offset, val);
    return val;
}

static void avr_timer8_write(void *opaque, hwaddr offset,
                             uint64_t val64, unsigned size)
{
    AVRTimer8State *s = opaque;
    uint8_t val = val64;
    bool down;
    unsigned cnt;

    trace_avr_timer8_write(s->id, offset, val);
    cnt = t8_begin(s, &down);
    switch (offset) {
    case T8_CRA:
        if (val & 0xf0) {
            qemu_log_mask(LOG_UNIMP, "avr-timer8 %u: OCnA/OCnB pin output "
                          "unsupported\n", s->id);
        }
        s->cra = val & 0xf3;
        break;
    case T8_CRB:
        if (val & T8_CRB_FOC) {
            qemu_log_mask(LOG_UNIMP, "avr-timer8 %u: force output compare "
                          "unsupported\n", s->id);
        }
        s->crb = val & (T8_CRB_WGM2 | T8_CRB_CS);
        break;
    case T8_CNT:
        /* Also blocks a compare match on the next tick, as on the chip */
        cnt = val;
        down = false;
        break;
    case T8_OCRA:
        s->ocra = val;
        break;
    case T8_OCRB:
        s->ocrb = val;
        break;
    }
    t8_end(s, cnt, down);
}

static uint64_t avr_timer8_imsk_read(void *opaque, hwaddr offset,
                                     unsigned size)
{
    AVRTimer8State *s = opaque;

    trace_avr_timer8_read(s->id, 0x10, s->imsk);
    return s->imsk;
}

static void avr_timer8_imsk_write(void *opaque, hwaddr offset,
                                  uint64_t val64, unsigned size)
{
    AVRTimer8State *s = opaque;

    trace_avr_timer8_write(s->id, 0x10, val64);
    t8_sync(s);
    s->imsk = val64 & T8_INT_MASK;
    t8_update_irq(s);
    t8_schedule(s);
}

static uint64_t avr_timer8_ifr_read(void *opaque, hwaddr offset,
                                    unsigned size)
{
    AVRTimer8State *s = opaque;

    t8_sync(s);
    trace_avr_timer8_read(s->id, 0x11, s->ifr);
    return s->ifr;
}

static void avr_timer8_ifr_write(void *opaque, hwaddr offset,
                                 uint64_t val64, unsigned size)
{
    AVRTimer8State *s = opaque;

    trace_avr_timer8_write(s->id, 0x11, val64);
    t8_sync(s);
    s->ifr &= ~(val64 & T8_INT_MASK);   /* write one to clear */
    t8_update_irq(s);
    t8_schedule(s);
}

static const MemoryRegionOps avr_timer8_ops = {
    .read = avr_timer8_read,
    .write = avr_timer8_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static const MemoryRegionOps avr_timer8_imsk_ops = {
    .read = avr_timer8_imsk_read,
    .write = avr_timer8_imsk_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static const MemoryRegionOps avr_timer8_ifr_ops = {
    .read = avr_timer8_ifr_read,
    .write = avr_timer8_ifr_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

/* The CPU executed the vector of source @n: the flag clears itself */
static void avr_timer8_int_ack(void *opaque, int n, int level)
{
    AVRTimer8State *s = opaque;

    if (!level) {
        return;
    }
    trace_avr_timer8_ack(s->id, t8_irq_name[n]);
    s->ifr &= ~t8_irq_bit[n];
    t8_update_irq(s);
    t8_schedule(s);
}

/* Power reduction (PRR0/PRR1 bit): the timer clock is gated off */
static void avr_timer8_pr(void *opaque, int n, int level)
{
    AVRTimer8State *s = opaque;
    bool down;
    unsigned cnt;

    if (s->enabled == !level) {
        return;
    }
    cnt = t8_begin(s, &down);
    s->enabled = !level;
    t8_end(s, cnt, down);
}

static void avr_timer8_reset(DeviceState *dev)
{
    AVRTimer8State *s = AVR_TIMER8(dev);

    s->cra = s->crb = s->ocra = s->ocrb = 0;
    s->imsk = s->ifr = 0;
    s->freq_hz = 0;
    s->ref_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->ref_tick = s->last_tick = 0;
    timer_del(s->timer);
    t8_update_irq(s);
}

static void avr_timer8_init(Object *obj)
{
    AVRTimer8State *s = AVR_TIMER8(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    for (int i = 0; i < AVR_TIMER8_IRQ_COUNT; i++) {
        sysbus_init_irq(sbd, &s->irq[i]);
    }
    memory_region_init_io(&s->iomem, obj, &avr_timer8_ops, s,
                          "avr-timer8", 5);
    memory_region_init_io(&s->imsk_iomem, obj, &avr_timer8_imsk_ops, s,
                          "avr-timer8-intmask", 1);
    memory_region_init_io(&s->ifr_iomem, obj, &avr_timer8_ifr_ops, s,
                          "avr-timer8-intflag", 1);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_mmio(sbd, &s->imsk_iomem);
    sysbus_init_mmio(sbd, &s->ifr_iomem);
    qdev_init_gpio_in(DEVICE(s), avr_timer8_pr, 1);
    qdev_init_gpio_in_named(DEVICE(s), avr_timer8_int_ack, "int-ack",
                            AVR_TIMER8_IRQ_COUNT);
}

static void avr_timer8_realize(DeviceState *dev, Error **errp)
{
    AVRTimer8State *s = AVR_TIMER8(dev);

    if (s->cpu_freq_hz == 0) {
        error_setg(errp, "AVR timer8: cpu-frequency-hz property must be set");
        return;
    }
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, t8_alarm, s);
    s->enabled = true;
}

static const VMStateDescription vmstate_avr_timer8 = {
    .name = "avr-timer8",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(cra, AVRTimer8State),
        VMSTATE_UINT8(crb, AVRTimer8State),
        VMSTATE_UINT8(ocra, AVRTimer8State),
        VMSTATE_UINT8(ocrb, AVRTimer8State),
        VMSTATE_UINT8(imsk, AVRTimer8State),
        VMSTATE_UINT8(ifr, AVRTimer8State),
        VMSTATE_INT64(ref_ns, AVRTimer8State),
        VMSTATE_INT64(ref_tick, AVRTimer8State),
        VMSTATE_INT64(last_tick, AVRTimer8State),
        VMSTATE_UINT32(freq_hz, AVRTimer8State),
        VMSTATE_BOOL(enabled, AVRTimer8State),
        VMSTATE_TIMER_PTR(timer, AVRTimer8State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property avr_timer8_properties[] = {
    DEFINE_PROP_UINT8("id", AVRTimer8State, id, 0),
    DEFINE_PROP_UINT64("cpu-frequency-hz", AVRTimer8State, cpu_freq_hz, 0),
    DEFINE_PROP_BOOL("timer2-prescaler", AVRTimer8State, timer2_prescaler,
                     false),
};

static void avr_timer8_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, avr_timer8_reset);
    dc->realize = avr_timer8_realize;
    dc->vmsd = &vmstate_avr_timer8;
    device_class_set_props(dc, avr_timer8_properties);
}

static const TypeInfo avr_timer8_info = {
    .name          = TYPE_AVR_TIMER8,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AVRTimer8State),
    .instance_init = avr_timer8_init,
    .class_init    = avr_timer8_class_init,
};

static void avr_timer8_register_types(void)
{
    type_register_static(&avr_timer8_info);
}

type_init(avr_timer8_register_types)
