/*
 * AVR watchdog timer (WDTCSR) and reset status (MCUSR)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_WATCHDOG_AVR_WDT_H
#define HW_WATCHDOG_AVR_WDT_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_AVR_WDT "avr-wdt"
OBJECT_DECLARE_SIMPLE_TYPE(AVRWdtState, AVR_WDT)

struct AVRWdtState {
    /* <private> */
    SysBusDevice parent_obj;

    /* <public> */
    MemoryRegion wdtcsr_iomem;
    MemoryRegion mcusr_iomem;
    QEMUTimer *timer;
    qemu_irq irq;

    uint8_t wdtcsr;
    uint8_t mcusr;
    bool change_enable;     /* last write was WDCE | WDE: timed sequence */
    int64_t start_ns;       /* last WDR, or the start of the period */

    bool fired;             /* a time-out requested the system reset */
    bool stall;             /* fault injection: ignore WDR */
    bool powered;           /* past the power-on reset */
    uint32_t resets;        /* watchdog resets so far */
    bool bootloader;        /* emulate the boot loader's WDT handling */
};

#endif /* HW_WATCHDOG_AVR_WDT_H */
