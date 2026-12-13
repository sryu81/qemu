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
 * 16-bit timer/counter of the 8-bit AVRs (ATmega2560 Timer1/3/4/5,
 * ATmega328 Timer1). See include/hw/timer/avr_timer16.h.
 */

#ifndef HW_TIMER_AVR_TIMER16_H
#define HW_TIMER_AVR_TIMER16_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_AVR_TIMER16 "avr-timer16"
OBJECT_DECLARE_SIMPLE_TYPE(AVRTimer16State, AVR_TIMER16)

/* Interrupt sources, also the index of the sysbus irq and "int-ack" lines */
enum {
    AVR_TIMER16_IRQ_CAPT,
    AVR_TIMER16_IRQ_COMPA,
    AVR_TIMER16_IRQ_COMPB,
    AVR_TIMER16_IRQ_COMPC,
    AVR_TIMER16_IRQ_OVF,
    AVR_TIMER16_IRQ_COUNT
};

/* Output compare units */
#define AVR_TIMER16_OC_COUNT 3

struct AVRTimer16State {
    /* <private> */
    SysBusDevice parent_obj;

    /* <public> */
    MemoryRegion iomem;         /* TCCRnA..C, TCNTn, ICRn, OCRnA..C */
    MemoryRegion imsk_iomem;    /* TIMSKn */
    MemoryRegion ifr_iomem;     /* TIFRn */
    QEMUTimer *timer;
    qemu_irq irq[AVR_TIMER16_IRQ_COUNT];

    /* registers */
    uint8_t cra;
    uint8_t crb;
    uint16_t ocr[AVR_TIMER16_OC_COUNT];
    uint16_t icr;
    uint8_t temp;               /* high byte buffer of 16-bit accesses */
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

    /* last reported waveform of each OCnx pin, for the trace */
    int32_t wave_duty[AVR_TIMER16_OC_COUNT];
    uint64_t wave_period;

    bool enabled;               /* false: held off by power reduction */
    uint8_t id;
    uint64_t cpu_freq_hz;
};

#endif /* HW_TIMER_AVR_TIMER16_H */
