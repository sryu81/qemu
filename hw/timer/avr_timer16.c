/*
 * AVR 16-bit timer
 *
 * Copyright (c) 2018 University of Kent
 * Author: Ed Robbins
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, see
 * <http://www.gnu.org/licenses/lgpl-2.1.html>
 */

/*
 * AVR 16-bit timer/counter (ATmega2560 Timer1/3/4/5, ATmega328 Timer1)
 *
 * Models the counter in all waveform generation modes (normal, CTC with
 * OCRnA or ICRn as TOP, fast PWM, phase correct and phase and frequency
 * correct PWM with TOP = 0xff/0x1ff/0x3ff, OCRnA or ICRn), the 16-bit
 * register access through the shared TEMP byte, the TOVn / OCFnA..C /
 * ICFn flags and interrupts. Flags are cleared by writing 1 to TIFRn or,
 * as on the silicon, when the CPU executes the vector ("int-ack").
 *
 * The counter is not ticked: its value is computed from QEMU_CLOCK_VIRTUAL
 * when read, and a QEMUTimer is armed only for the next event whose
 * interrupt is enabled (same scheme as avr_timer8.c).
 *
 * The output compare pins are not toggled: a PWM at 25 kHz would cost a
 * QEMUTimer event every 20 us. The waveform each OCnx pin would carry is
 * computed from the mode, COMnx, OCRnx and TOP and published as read-only
 * properties: "oc-a", "oc-b", "oc-c" (duty cycle in ppm, -1 when COMnx
 * leaves the pin to the port) and "period-ns" (0 when stopped). Board
 * models and tools read these.
 *
 * Not modelled: input capture from the ICPn pin, external clock on Tn,
 * FOCnx strobes, double buffered OCRnx in PWM modes (OCRnx takes effect
 * immediately), GTCCR prescaler reset.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/timer/avr_timer16.h"
#include "migration/vmstate.h"
#include "trace.h"

/* Register offsets in the main block */
#define T16_CRA     0x0
#define T16_CRB     0x1
#define T16_CRC     0x2
#define T16_CNTL    0x4
#define T16_CNTH    0x5
#define T16_ICRL    0x6
#define T16_ICRH    0x7
#define T16_OCRAL   0x8     /* OCRnB at 0xa, OCRnC at 0xc */
#define T16_OCRCH   0xd

#define T16_CRA_WGM10   0x03
#define T16_CRB_WGM32   0x18
#define T16_CRB_CS      0x07
#define T16_CRB_ICES    0x40
#define T16_CRB_ICNC    0x80

/* TIMSKn / TIFRn bits, indexed by AVR_TIMER16_IRQ_* */
static const uint8_t t16_irq_bit[AVR_TIMER16_IRQ_COUNT] = {
    [AVR_TIMER16_IRQ_CAPT]  = 0x20, /* ICIEn / ICFn */
    [AVR_TIMER16_IRQ_COMPA] = 0x02, /* OCIEnA / OCFnA */
    [AVR_TIMER16_IRQ_COMPB] = 0x04, /* OCIEnB / OCFnB */
    [AVR_TIMER16_IRQ_COMPC] = 0x08, /* OCIEnC / OCFnC */
    [AVR_TIMER16_IRQ_OVF]   = 0x01, /* TOIEn / TOVn */
};
#define T16_INT_MASK    0x2f

static const char *const t16_irq_name[AVR_TIMER16_IRQ_COUNT] = {
    "CAPT", "COMPA", "COMPB", "COMPC", "OVF"
};

static unsigned t16_wgm(AVRTimer16State *s)
{
    return ((s->crb & T16_CRB_WGM32) >> 1) | (s->cra & T16_CRA_WGM10);
}

/* Modes 1-3, 8-11: count up to TOP then down to BOTTOM */
static bool t16_dual_slope(AVRTimer16State *s)
{
    unsigned wgm = t16_wgm(s);

    return (wgm >= 1 && wgm <= 3) || (wgm >= 8 && wgm <= 11);
}

/* Modes 5-7, 14, 15 */
static bool t16_fast_pwm(AVRTimer16State *s)
{
    unsigned wgm = t16_wgm(s);

    return (wgm >= 5 && wgm <= 7) || wgm >= 14;
}

/* Modes 8, 10, 12, 14: ICRn is TOP, and ICFn is set at TOP */
static bool t16_icr_top(AVRTimer16State *s)
{
    unsigned wgm = t16_wgm(s);

    return wgm == 8 || wgm == 10 || wgm == 12 || wgm == 14;
}

static unsigned t16_top(AVRTimer16State *s)
{
    switch (t16_wgm(s)) {
    case 1:
    case 5:
        return 0xff;
    case 2:
    case 6:
        return 0x1ff;
    case 3:
    case 7:
        return 0x3ff;
    case 4:
    case 9:
    case 11:
    case 15:
        return s->ocr[0];
    case 8:
    case 10:
    case 12:
    case 14:
        return s->icr;
    default:            /* 0 normal, 13 reserved */
        return 0xffff;
    }
}

/* Length of one counting cycle in timer ticks */
static int64_t t16_cycle(AVRTimer16State *s)
{
    unsigned top = t16_top(s);

    if (t16_dual_slope(s)) {
        return top ? 2 * top : 1;
    }
    return top + 1;
}

static unsigned t16_cnt_of_phase(AVRTimer16State *s, int64_t phase)
{
    int64_t len = t16_cycle(s);

    if (t16_dual_slope(s) && phase > t16_top(s)) {
        return len - phase;
    }
    return phase;
}

static int64_t t16_phase_of_cnt(AVRTimer16State *s, unsigned cnt, bool down)
{
    int64_t len = t16_cycle(s);
    unsigned top = t16_top(s);

    if (t16_dual_slope(s)) {
        if (cnt >= top) {
            return top % len;
        }
        return (down && cnt > 0) ? len - cnt : cnt;
    }
    /*
     * The silicon counts on to 0xffff and wraps when TCNT is above a new
     * TOP; here it is folded into the cycle.
     */
    return cnt % len;
}

static bool t16_running(AVRTimer16State *s)
{
    return s->enabled && s->freq_hz;
}

static int64_t t16_now_tick(AVRTimer16State *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!t16_running(s) || now <= s->ref_ns) {
        return s->ref_tick;
    }
    return s->ref_tick + muldiv64(now - s->ref_ns, s->freq_hz,
                                  NANOSECONDS_PER_SECOND);
}

/*
 * Phases of the cycle at which source @src sets its flag.
 * Returns the number of phases written to @ph (0..2).
 */
static int t16_event_phases(AVRTimer16State *s, int src, int64_t ph[2])
{
    unsigned wgm = t16_wgm(s);
    unsigned top = t16_top(s);
    int64_t len = t16_cycle(s);
    unsigned ocr;

    switch (src) {
    case AVR_TIMER16_IRQ_OVF:
        /* CTC sets TOV only when counting through MAX */
        if ((wgm == 4 || wgm == 12) && top != 0xffff) {
            return 0;
        }
        ph[0] = 0;      /* TOP -> BOTTOM (single slope), BOTTOM (dual) */
        return 1;
    case AVR_TIMER16_IRQ_CAPT:
        /* no ICPn input: ICFn only marks TOP when ICRn is TOP */
        if (!t16_icr_top(s)) {
            return 0;
        }
        ph[0] = top % len;
        return 1;
    default:
        ocr = s->ocr[src - AVR_TIMER16_IRQ_COMPA];
        if (ocr > top) {
            return 0;
        }
        ph[0] = ocr % len;
        if (t16_dual_slope(s) && ocr > 0 && ocr < top) {
            ph[1] = len - ocr;  /* match while counting down */
            return 2;
        }
        return 1;
    }
}

/* Smallest tick > @from with tick % len == @phase */
static int64_t t16_next_tick(int64_t from, int64_t phase, int64_t len)
{
    int64_t d = (phase - from % len) % len;

    if (d <= 0) {
        d += len;
    }
    return from + d;
}

static void t16_update_irq(AVRTimer16State *s)
{
    for (int i = 0; i < AVR_TIMER16_IRQ_COUNT; i++) {
        qemu_set_irq(s->irq[i], !!(s->ifr & s->imsk & t16_irq_bit[i]));
    }
}

/* Apply the flags of every event in (last_tick, now]; returns now. */
static int64_t t16_sync(AVRTimer16State *s)
{
    int64_t now = t16_now_tick(s);
    int64_t len = t16_cycle(s);
    uint8_t old_ifr = s->ifr;

    if (now <= s->last_tick) {
        return now;
    }
    for (int i = 0; i < AVR_TIMER16_IRQ_COUNT; i++) {
        int64_t ph[2];
        int n = t16_event_phases(s, i, ph);

        for (int j = 0; j < n; j++) {
            if (t16_next_tick(s->last_tick, ph[j], len) <= now) {
                s->ifr |= t16_irq_bit[i];
            }
        }
    }
    s->last_tick = now;
    if (s->ifr != old_ifr) {
        trace_avr_timer16_flags(s->id, old_ifr, s->ifr);
        t16_update_irq(s);
    }
    return now;
}

/* Arm the QEMUTimer for the next event whose interrupt is enabled */
static void t16_schedule(AVRTimer16State *s)
{
    int64_t len = t16_cycle(s);
    int64_t next = INT64_MAX;
    uint64_t ns;

    timer_del(s->timer);
    if (!t16_running(s)) {
        return;
    }
    for (int i = 0; i < AVR_TIMER16_IRQ_COUNT; i++) {
        int64_t ph[2];
        int n;

        if (!(s->imsk & t16_irq_bit[i]) || (s->ifr & t16_irq_bit[i])) {
            continue;
        }
        n = t16_event_phases(s, i, ph);
        for (int j = 0; j < n; j++) {
            next = MIN(next, t16_next_tick(s->last_tick, ph[j], len));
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
    trace_avr_timer16_alarm(s->id, s->ref_ns + ns -
                            qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    timer_mod(s->timer, s->ref_ns + ns);
}

static void t16_alarm(void *opaque)
{
    AVRTimer16State *s = opaque;

    t16_sync(s);
    t16_schedule(s);
}

static uint32_t t16_clk_freq(AVRTimer16State *s)
{
    static const uint16_t div[8] = { 0, 1, 8, 64, 256, 1024, 0, 0 };
    unsigned cs = s->crb & T16_CRB_CS;

    if (!div[cs]) {
        if (cs) {
            qemu_log_mask(LOG_UNIMP, "avr-timer16 %u: external clock on Tn "
                          "unsupported, timer stopped\n", s->id);
        }
        return 0;
    }
    return s->cpu_freq_hz / div[cs];
}

/*
 * Waveform of output compare pin @ch: duty cycle in ppm, or -1 when COMnx
 * disconnects the pin from the timer.
 */
static int32_t t16_wave_duty(AVRTimer16State *s, int ch)
{
    unsigned com = (s->cra >> (6 - 2 * ch)) & 3;
    unsigned wgm = t16_wgm(s);
    unsigned top = t16_top(s);
    unsigned ocr = s->ocr[ch];
    int64_t len = t16_cycle(s);
    int64_t high;

    if (!com) {
        return -1;
    }
    if (t16_fast_pwm(s)) {
        if (com == 1) {
            /* mode 15 toggles OCnA on match; otherwise disconnected */
            return wgm == 15 && ch == 0 ? 500000 : -1;
        }
        /* non-inverting: set at BOTTOM, cleared after the match */
        high = MIN(ocr, top) + 1;
    } else if (t16_dual_slope(s)) {
        if (com == 1) {
            return (wgm == 9 || wgm == 11) && ch == 0 ? 500000 : -1;
        }
        /* non-inverting: high while TCNT < OCRnx */
        high = top ? 2 * MIN(ocr, top) : 0;
    } else {
        /* normal, CTC: toggle, clear or set on match */
        if (com == 1) {
            return ocr <= top ? 500000 : 0;
        }
        return com == 3 ? 1000000 : 0;
    }
    high = muldiv64(high, 1000000, len);
    return com == 3 ? 1000000 - high : high;
}

/* Period of the waveforms in ns (toggle modes: half a pin period) */
static uint64_t t16_period_ns(AVRTimer16State *s)
{
    if (!t16_running(s)) {
        return 0;
    }
    return muldiv64(t16_cycle(s), NANOSECONDS_PER_SECOND, s->freq_hz);
}

static void t16_trace_wave(AVRTimer16State *s)
{
    uint64_t period = t16_period_ns(s);

    for (int ch = 0; ch < AVR_TIMER16_OC_COUNT; ch++) {
        int32_t duty = t16_wave_duty(s, ch);

        if (duty != s->wave_duty[ch] || period != s->wave_period) {
            trace_avr_timer16_wave(s->id, 'A' + ch, duty, period);
            s->wave_duty[ch] = duty;
        }
    }
    s->wave_period = period;
}

/*
 * Configuration changes: t16_begin() applies the events up to now with the
 * old configuration and returns the counter; t16_end() restarts counting
 * from @cnt with the new configuration.
 */
static unsigned t16_begin(AVRTimer16State *s, bool *down)
{
    int64_t len = t16_cycle(s);
    int64_t phase = t16_sync(s) % len;

    *down = t16_dual_slope(s) && phase > t16_top(s);
    return t16_cnt_of_phase(s, phase);
}

static void t16_end(AVRTimer16State *s, unsigned cnt, bool down)
{
    uint32_t freq = t16_clk_freq(s);

    if (freq != s->freq_hz) {
        trace_avr_timer16_clock(s->id, freq);
    }
    s->freq_hz = freq;
    s->ref_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->ref_tick = t16_phase_of_cnt(s, cnt, down);
    s->last_tick = s->ref_tick;
    t16_update_irq(s);
    t16_schedule(s);
    t16_trace_wave(s);
}

static uint64_t avr_timer16_read(void *opaque, hwaddr offset, unsigned size)
{
    AVRTimer16State *s = opaque;
    unsigned cnt;
    uint8_t val = 0;

    switch (offset) {
    case T16_CRA:
        val = s->cra;
        break;
    case T16_CRB:
        val = s->crb;
        break;
    case T16_CNTL:
        /* reading the low byte latches the high byte into TEMP */
        cnt = t16_cnt_of_phase(s, t16_sync(s) % t16_cycle(s));
        s->temp = cnt >> 8;
        val = cnt;
        break;
    case T16_ICRL:
        s->temp = s->icr >> 8;
        val = s->icr;
        break;
    case T16_CNTH:
    case T16_ICRH:
        val = s->temp;
        break;
    case T16_OCRAL ... T16_OCRCH:
        /* OCRnx are read directly */
        val = s->ocr[(offset - T16_OCRAL) / 2] >> (offset & 1 ? 8 : 0);
        break;
    }
    trace_avr_timer16_read(s->id, offset, val);
    return val;
}

static void avr_timer16_write(void *opaque, hwaddr offset,
                              uint64_t val64, unsigned size)
{
    AVRTimer16State *s = opaque;
    uint8_t val = val64;
    bool down;
    unsigned cnt;

    trace_avr_timer16_write(s->id, offset, val);
    if (offset & 1 && offset >= T16_CNTH) {
        /* high byte of a 16-bit register: buffered until the low byte */
        s->temp = val;
        return;
    }
    cnt = t16_begin(s, &down);
    switch (offset) {
    case T16_CRA:
        s->cra = val;
        break;
    case T16_CRB:
        if (val & (T16_CRB_ICNC | T16_CRB_ICES)) {
            qemu_log_mask(LOG_UNIMP, "avr-timer16 %u: input capture "
                          "unsupported\n", s->id);
        }
        s->crb = val & 0xdf;
        break;
    case T16_CRC:
        if (val) {
            qemu_log_mask(LOG_UNIMP, "avr-timer16 %u: force output compare "
                          "unsupported\n", s->id);
        }
        break;
    case T16_CNTL:
        /* Also blocks a compare match on the next tick, as on the chip */
        cnt = (s->temp << 8) | val;
        down = false;
        break;
    case T16_ICRL:
        s->icr = (s->temp << 8) | val;
        break;
    case T16_OCRAL:
    case T16_OCRAL + 2:
    case T16_OCRAL + 4:
        s->ocr[(offset - T16_OCRAL) / 2] = (s->temp << 8) | val;
        break;
    }
    t16_end(s, cnt, down);
}

static uint64_t avr_timer16_imsk_read(void *opaque, hwaddr offset,
                                      unsigned size)
{
    AVRTimer16State *s = opaque;

    trace_avr_timer16_read(s->id, 0x10, s->imsk);
    return s->imsk;
}

static void avr_timer16_imsk_write(void *opaque, hwaddr offset,
                                   uint64_t val64, unsigned size)
{
    AVRTimer16State *s = opaque;

    trace_avr_timer16_write(s->id, 0x10, val64);
    t16_sync(s);
    s->imsk = val64 & T16_INT_MASK;
    t16_update_irq(s);
    t16_schedule(s);
}

static uint64_t avr_timer16_ifr_read(void *opaque, hwaddr offset,
                                     unsigned size)
{
    AVRTimer16State *s = opaque;

    t16_sync(s);
    trace_avr_timer16_read(s->id, 0x11, s->ifr);
    return s->ifr;
}

static void avr_timer16_ifr_write(void *opaque, hwaddr offset,
                                  uint64_t val64, unsigned size)
{
    AVRTimer16State *s = opaque;

    trace_avr_timer16_write(s->id, 0x11, val64);
    t16_sync(s);
    s->ifr &= ~(val64 & T16_INT_MASK);  /* write one to clear */
    t16_update_irq(s);
    t16_schedule(s);
}

static const MemoryRegionOps avr_timer16_ops = {
    .read = avr_timer16_read,
    .write = avr_timer16_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static const MemoryRegionOps avr_timer16_imsk_ops = {
    .read = avr_timer16_imsk_read,
    .write = avr_timer16_imsk_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static const MemoryRegionOps avr_timer16_ifr_ops = {
    .read = avr_timer16_ifr_read,
    .write = avr_timer16_ifr_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

/* The CPU executed the vector of source @n: the flag clears itself */
static void avr_timer16_int_ack(void *opaque, int n, int level)
{
    AVRTimer16State *s = opaque;

    if (!level) {
        return;
    }
    trace_avr_timer16_ack(s->id, t16_irq_name[n]);
    s->ifr &= ~t16_irq_bit[n];
    t16_update_irq(s);
    t16_schedule(s);
}

/* Power reduction (PRR0/PRR1 bit): the timer clock is gated off */
static void avr_timer16_pr(void *opaque, int n, int level)
{
    AVRTimer16State *s = opaque;
    bool down;
    unsigned cnt;

    if (s->enabled == !level) {
        return;
    }
    cnt = t16_begin(s, &down);
    s->enabled = !level;
    t16_end(s, cnt, down);
}

static void avr_timer16_get_oc(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    int32_t duty = t16_wave_duty(AVR_TIMER16(obj), (uintptr_t)opaque);

    visit_type_int32(v, name, &duty, errp);
}

static void avr_timer16_get_period(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    uint64_t period = t16_period_ns(AVR_TIMER16(obj));

    visit_type_uint64(v, name, &period, errp);
}

static void avr_timer16_reset(DeviceState *dev)
{
    AVRTimer16State *s = AVR_TIMER16(dev);

    s->cra = s->crb = s->temp = 0;
    memset(s->ocr, 0, sizeof(s->ocr));
    s->icr = 0;
    s->imsk = s->ifr = 0;
    s->freq_hz = 0;
    s->ref_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->ref_tick = s->last_tick = 0;
    for (int ch = 0; ch < AVR_TIMER16_OC_COUNT; ch++) {
        s->wave_duty[ch] = -1;
    }
    s->wave_period = 0;
    timer_del(s->timer);
    t16_update_irq(s);
}

static void avr_timer16_init(Object *obj)
{
    AVRTimer16State *s = AVR_TIMER16(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    for (int i = 0; i < AVR_TIMER16_IRQ_COUNT; i++) {
        sysbus_init_irq(sbd, &s->irq[i]);
    }
    memory_region_init_io(&s->iomem, obj, &avr_timer16_ops, s,
                          "avr-timer16", 0xe);
    memory_region_init_io(&s->imsk_iomem, obj, &avr_timer16_imsk_ops, s,
                          "avr-timer16-intmask", 1);
    memory_region_init_io(&s->ifr_iomem, obj, &avr_timer16_ifr_ops, s,
                          "avr-timer16-intflag", 1);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_mmio(sbd, &s->imsk_iomem);
    sysbus_init_mmio(sbd, &s->ifr_iomem);
    qdev_init_gpio_in(DEVICE(s), avr_timer16_pr, 1);
    qdev_init_gpio_in_named(DEVICE(s), avr_timer16_int_ack, "int-ack",
                            AVR_TIMER16_IRQ_COUNT);

    for (uintptr_t ch = 0; ch < AVR_TIMER16_OC_COUNT; ch++) {
        g_autofree char *name = g_strdup_printf("oc-%c", (int)('a' + ch));

        object_property_add(obj, name, "int32", avr_timer16_get_oc,
                            NULL, NULL, (void *)ch);
    }
    object_property_add(obj, "period-ns", "uint64", avr_timer16_get_period,
                        NULL, NULL, NULL);
}

static void avr_timer16_realize(DeviceState *dev, Error **errp)
{
    AVRTimer16State *s = AVR_TIMER16(dev);

    if (s->cpu_freq_hz == 0) {
        error_setg(errp, "AVR timer16: cpu-frequency-hz property must be set");
        return;
    }
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, t16_alarm, s);
    s->enabled = true;
}

static const VMStateDescription vmstate_avr_timer16 = {
    .name = "avr-timer16",
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(cra, AVRTimer16State),
        VMSTATE_UINT8(crb, AVRTimer16State),
        VMSTATE_UINT16_ARRAY(ocr, AVRTimer16State, AVR_TIMER16_OC_COUNT),
        VMSTATE_UINT16(icr, AVRTimer16State),
        VMSTATE_UINT8(temp, AVRTimer16State),
        VMSTATE_UINT8(imsk, AVRTimer16State),
        VMSTATE_UINT8(ifr, AVRTimer16State),
        VMSTATE_INT64(ref_ns, AVRTimer16State),
        VMSTATE_INT64(ref_tick, AVRTimer16State),
        VMSTATE_INT64(last_tick, AVRTimer16State),
        VMSTATE_UINT32(freq_hz, AVRTimer16State),
        VMSTATE_BOOL(enabled, AVRTimer16State),
        VMSTATE_TIMER_PTR(timer, AVRTimer16State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property avr_timer16_properties[] = {
    DEFINE_PROP_UINT8("id", AVRTimer16State, id, 0),
    DEFINE_PROP_UINT64("cpu-frequency-hz", AVRTimer16State, cpu_freq_hz, 0),
};

static void avr_timer16_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, avr_timer16_reset);
    dc->realize = avr_timer16_realize;
    dc->vmsd = &vmstate_avr_timer16;
    device_class_set_props(dc, avr_timer16_properties);
}

static const TypeInfo avr_timer16_info = {
    .name          = TYPE_AVR_TIMER16,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AVRTimer16State),
    .instance_init = avr_timer16_init,
    .class_init    = avr_timer16_class_init,
};

static void avr_timer16_register_types(void)
{
    type_register_static(&avr_timer16_info);
}

type_init(avr_timer16_register_types)
