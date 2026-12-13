/*
 * AVR analog-to-digital converter (ATmega640/1280/2560, 48/88/168/328)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ADC_AVR_ADC_H
#define HW_ADC_AVR_ADC_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_AVR_ADC "avr-adc"
OBJECT_DECLARE_SIMPLE_TYPE(AVRAdcState, AVR_ADC)

#define AVR_ADC_CHANNELS 16

/* Offsets from ADCL (data space 0x78) */
#define AVR_ADC_ADCL    0
#define AVR_ADC_ADCH    1
#define AVR_ADC_ADCSRA  2
#define AVR_ADC_ADCSRB  3
#define AVR_ADC_ADMUX   4
#define AVR_ADC_DIDR2   6
#define AVR_ADC_DIDR0   7
#define AVR_ADC_SIZE    8

struct AVRAdcState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer *timer;

    uint8_t adcsra;
    uint8_t adcsrb;
    uint8_t admux;
    uint8_t didr[2];
    uint16_t result;               /* right-adjusted, 10 bits */
    bool first;                    /* next conversion is the first: 25 cycles */

    /* Properties */
    uint64_t cpu_freq_hz;
    uint32_t channels;             /* 6 or 8 (48..328), 16 (640..2560) */
    uint32_t avcc_mv;
    uint32_t aref_mv;
    uint32_t in_mv[AVR_ADC_CHANNELS]; /* "ch<n>-mv", settable at run time */
};

#endif /* HW_ADC_AVR_ADC_H */
