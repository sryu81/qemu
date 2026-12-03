/*
 * AVR 8-bit timer/counter (ATmega Timer0 / Timer2)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_TIMER_AVR_TIMER8_H
#define HW_TIMER_AVR_TIMER8_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_AVR_TIMER8 "avr-timer8"
OBJECT_DECLARE_SIMPLE_TYPE(AVRTimer8State, AVR_TIMER8)

/* Interrupt sources, also the index of the sysbus irq and "int-ack" lines */
enum {
    AVR_TIMER8_IRQ_COMPA,
    AVR_TIMER8_IRQ_COMPB,
    AVR_TIMER8_IRQ_OVF,
    AVR_TIMER8_IRQ_COUNT
};

struct AVRTimer8State {
    /* <private> */
    SysBusDevice parent_obj;

    /* <public> */
    MemoryRegion iomem;         /* TCCRnA TCCRnB TCNTn OCRnA OCRnB */
    MemoryRegion imsk_iomem;    /* TIMSKn */
    MemoryRegion ifr_iomem;     /* TIFRn */
    QEMUTimer *timer;
    qemu_irq irq[AVR_TIMER8_IRQ_COUNT];

    /* registers */
    uint8_t cra;
    uint8_t crb;
    uint8_t ocra;
    uint8_t ocrb;
    uint8_t imsk;
    uint8_t ifr;

    /*
     * The counter is derived from QEMU_CLOCK_VIRTUAL: at ref_ns the
     * (unbounded) tick count was ref_tick; the phase in the counting
     * cycle is tick modulo the cycle length. last_tick is the last tick
     * whose events (flags) have been applied.
     */
    int64_t ref_ns;
    int64_t ref_tick;
    int64_t last_tick;
    uint32_t freq_hz;           /* 0: clock stopped */

    bool enabled;               /* false: held off by power reduction */
    bool timer2_prescaler;      /* CS values of Timer2 (clk/32, clk/128) */
    uint8_t id;
    uint64_t cpu_freq_hz;
};

#endif /* HW_TIMER_AVR_TIMER8_H */
