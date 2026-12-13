/*
 * AVR USART
 *
 * Copyright (c) 2018 University of Kent
 * Author: Sarah Harris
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

#include "qemu/osdep.h"
#include "hw/char/avr_usart.h"
#include "qemu/log.h"
#include "qemu/host-utils.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "trace.h"

static int avr_usart_can_receive(void *opaque)
{
    AVRUsartState *usart = opaque;

    if (usart->data_valid || !(usart->csrb & USART_CSRB_RXEN)) {
        return 0;
    }
    return 1;
}

static void avr_usart_receive(void *opaque, const uint8_t *buffer, int size)
{
    AVRUsartState *usart = opaque;
    assert(size == 1);
    assert(!usart->data_valid);
    usart->data = buffer[0];
    usart->data_valid = true;
    usart->csra |= USART_CSRA_RXC;
    if (usart->csrb & USART_CSRB_RXCIE) {
        qemu_set_irq(usart->rxc_irq, 1);
    }
}

static void update_char_mask(AVRUsartState *usart)
{
    uint8_t mode = ((usart->csrc & USART_CSRC_CSZ0) ? 1 : 0) |
        ((usart->csrc & USART_CSRC_CSZ1) ? 2 : 0) |
        ((usart->csrb & USART_CSRB_CSZ2) ? 4 : 0);
    switch (mode) {
    case 0:
        usart->char_mask = 0b11111;
        break;
    case 1:
        usart->char_mask = 0b111111;
        break;
    case 2:
        usart->char_mask = 0b1111111;
        break;
    case 3:
        usart->char_mask = 0b11111111;
        break;
    case 4:
        /* Fallthrough. */
    case 5:
        /* Fallthrough. */
    case 6:
        qemu_log_mask(
            LOG_GUEST_ERROR,
            "%s: Reserved character size 0x%x\n",
            __func__,
            mode);
        break;
    case 7:
        qemu_log_mask(
            LOG_GUEST_ERROR,
            "%s: Nine bit character size not supported (forcing eight)\n",
            __func__);
        usart->char_mask = 0b11111111;
        break;
    default:
        g_assert_not_reached();
    }
}

/*
 * Time one frame takes on the wire: start bit, data bits, parity bit,
 * stop bits, at the baud rate set by UBRR (datasheet: f / (16 (UBRR + 1)),
 * f / (8 (UBRR + 1)) with U2X).
 */
static int64_t avr_usart_frame_ns(AVRUsartState *usart)
{
    uint32_t ubrr = (usart->brrh << 8) | usart->brrl;
    uint32_t div = (usart->csra & USART_CSRA_U2X) ? 8 : 16;
    uint32_t bits = 1 + ctpop8(usart->char_mask) + 1;

    if (usart->csrc & USART_CSRC_PM1) {
        bits++;                         /* parity */
    }
    if (usart->csrc & USART_CSRC_USBS) {
        bits++;                         /* second stop bit */
    }
    if (!usart->cpu_freq_hz) {
        return 0;
    }
    return muldiv64((uint64_t)bits * (ubrr + 1) * div,
                    NANOSECONDS_PER_SECOND, usart->cpu_freq_hz);
}

/* Start shifting out a frame (the byte itself was sent when written) */
static void avr_usart_shift(AVRUsartState *usart, int64_t start)
{
    usart->tx_busy = true;
    usart->tx_end_ns = start + avr_usart_frame_ns(usart);
    timer_mod(usart->tx_timer, usart->tx_end_ns);
}

/* A frame has left the shift register */
static void avr_usart_tx_done(void *opaque)
{
    AVRUsartState *usart = opaque;

    if (usart->udr_full) {
        /* UDR moves to the shift register: UDR empty again */
        usart->udr_full = false;
        usart->csra |= USART_CSRA_DRE;
        if (usart->csrb & USART_CSRB_DREIE) {
            qemu_set_irq(usart->dre_irq, 1);
        }
        avr_usart_shift(usart, usart->tx_end_ns);
        return;
    }
    /* Nothing more to send: transmit complete */
    trace_avr_usart_txc();
    usart->tx_busy = false;
    usart->csra |= USART_CSRA_TXC;
    usart->txc_new = usart->udr_written;
    if (usart->csrb & USART_CSRB_TXCIE) {
        qemu_set_irq(usart->txc_irq, 1);
    }
}

/* The CPU executes the TXC vector: the flag clears (datasheet) */
static void avr_usart_int_ack(void *opaque, int n, int level)
{
    AVRUsartState *usart = opaque;

    if (!level) {
        return;
    }
    usart->csra &= ~USART_CSRA_TXC;
    qemu_set_irq(usart->txc_irq, 0);
}

static void avr_usart_reset(DeviceState *dev)
{
    AVRUsartState *usart = AVR_USART(dev);
    if (usart->tx_timer) {
        timer_del(usart->tx_timer);
    }
    usart->tx_busy = false;
    usart->udr_full = false;
    usart->udr_written = false;
    usart->txc_new = false;
    usart->tx_end_ns = 0;
    usart->data_valid = false;
    usart->csra = 0b00100000;
    usart->csrb = 0b00000000;
    usart->csrc = 0b00000110;
    usart->brrl = 0;
    usart->brrh = 0;
    update_char_mask(usart);
    qemu_set_irq(usart->rxc_irq, 0);
    qemu_set_irq(usart->txc_irq, 0);
    qemu_set_irq(usart->dre_irq, 0);
}

static uint64_t avr_usart_read(void *opaque, hwaddr addr, unsigned int size)
{
    AVRUsartState *usart = opaque;
    uint8_t data;
    assert(size == 1);

    if (!usart->enabled) {
        return 0;
    }

    switch (addr) {
    case USART_DR:
        if (!(usart->csrb & USART_CSRB_RXEN)) {
            /* Receiver disabled, ignore. */
            return 0;
        }
        if (usart->data_valid) {
            data = usart->data & usart->char_mask;
            usart->data_valid = false;
        } else {
            data = 0;
        }
        usart->csra &= 0xff ^ USART_CSRA_RXC;
        qemu_set_irq(usart->rxc_irq, 0);
        qemu_chr_fe_accept_input(&usart->chr);
        return data;
    case USART_CSRA:
        return usart->csra;
    case USART_CSRB:
        return usart->csrb;
    case USART_CSRC:
        return usart->csrc;
    case USART_BRRL:
        return usart->brrl;
    case USART_BRRH:
        return usart->brrh;
    default:
        qemu_log_mask(
            LOG_GUEST_ERROR,
            "%s: Bad offset 0x%"HWADDR_PRIx"\n",
            __func__,
            addr);
    }
    return 0;
}

static void avr_usart_write(void *opaque, hwaddr addr, uint64_t value,
                                unsigned int size)
{
    AVRUsartState *usart = opaque;
    uint8_t mask;
    uint8_t data;
    assert((value & 0xff) == value);
    assert(size == 1);

    if (!usart->enabled) {
        return;
    }

    switch (addr) {
    case USART_DR:
        if (!(usart->csrb & USART_CSRB_TXEN)) {
            /* Transmitter disabled, ignore. */
            return;
        }
        data = value;
        qemu_chr_fe_write_all(&usart->chr, &data, 1);
        /*
         * Flags as on the chip. An idle shift register takes the byte at
         * once (UDR stays empty); a busy one leaves it in UDR (DRE clear)
         * until the frame before it is out. TXC is set only when the
         * last frame has left: software clears it after writing UDR and
         * waits for it (Arduino Serial.flush(), RS485 direction switch).
         */
        if (!usart->tx_busy) {
            avr_usart_shift(usart, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
            /*
             * UDR is still empty: the DRE interrupt is a level on the
             * chip, but the CPU consumes it when it takes the vector, so
             * raise it again for the next byte.
             */
            if (usart->csrb & USART_CSRB_DREIE) {
                qemu_set_irq(usart->dre_irq, 1);
            }
        } else {
            if (usart->udr_full) {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "%s: UDR written while not empty\n", __func__);
            }
            usart->udr_full = true;
            usart->csra &= ~USART_CSRA_DRE;
            qemu_set_irq(usart->dre_irq, 0);
        }
        usart->udr_written = true;
        trace_avr_usart_tx(data, usart->udr_full);
        break;
    case USART_CSRA:
        /* U2X and MPCM are written; TXC is write-1-to-clear (below) */
        mask = USART_CSRA_U2X | USART_CSRA_MPCM;
        usart->csra = (value & mask) | (usart->csra & ~mask);
        /*
         * Writing 1 clears TXC. Software writes UDR and then clears TXC
         * (Arduino); on the chip the clear always comes long before that
         * frame ends, so it only clears older completions. Here the frame
         * timer runs on the host clock and can fire between the two
         * writes when the vCPU is descheduled: a completion of the frames
         * written since the last UCSRA write is not cleared.
         */
        if ((value & USART_CSRA_TXC) && !usart->txc_new) {
            usart->csra &= ~USART_CSRA_TXC;
            qemu_set_irq(usart->txc_irq, 0);
        }
        usart->udr_written = false;
        usart->txc_new = false;
        if (value & USART_CSRA_MPCM) {
            qemu_log_mask(
                LOG_GUEST_ERROR,
                "%s: MPCM not supported by USART\n",
                __func__);
        }
        break;
    case USART_CSRB:
        mask = 0b11111101;
        /* Mask read-only bits. */
        value = (value & mask) | (usart->csrb & (0xff ^ mask));
        usart->csrb = value;
        if (!(value & USART_CSRB_RXEN)) {
            /* Receiver disabled, flush input buffer. */
            usart->data_valid = false;
        }
        qemu_set_irq(usart->rxc_irq,
            ((value & USART_CSRB_RXCIE) &&
            (usart->csra & USART_CSRA_RXC)) ? 1 : 0);
        qemu_set_irq(usart->txc_irq,
            ((value & USART_CSRB_TXCIE) &&
            (usart->csra & USART_CSRA_TXC)) ? 1 : 0);
        qemu_set_irq(usart->dre_irq,
            ((value & USART_CSRB_DREIE) &&
            (usart->csra & USART_CSRA_DRE)) ? 1 : 0);
        update_char_mask(usart);
        break;
    case USART_CSRC:
        usart->csrc = value;
        if ((value & USART_CSRC_MSEL1) && (value & USART_CSRC_MSEL0)) {
            qemu_log_mask(
                LOG_GUEST_ERROR,
                "%s: SPI mode not supported by USART\n",
                __func__);
        }
        if ((value & USART_CSRC_MSEL1) && !(value & USART_CSRC_MSEL0)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: Bad USART mode\n", __func__);
        }
        if (!(value & USART_CSRC_PM1) && (value & USART_CSRC_PM0)) {
            qemu_log_mask(
                LOG_GUEST_ERROR,
                "%s: Bad USART parity mode\n",
                __func__);
        }
        update_char_mask(usart);
        break;
    case USART_BRRL:
        usart->brrl = value;
        break;
    case USART_BRRH:
        usart->brrh = value & 0b00001111;
        break;
    default:
        qemu_log_mask(
            LOG_GUEST_ERROR,
            "%s: Bad offset 0x%"HWADDR_PRIx"\n",
            __func__,
            addr);
    }
}

static const MemoryRegionOps avr_usart_ops = {
    .read = avr_usart_read,
    .write = avr_usart_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .impl = {.min_access_size = 1, .max_access_size = 1}
};

static const Property avr_usart_properties[] = {
    DEFINE_PROP_CHR("chardev", AVRUsartState, chr),
    DEFINE_PROP_UINT64("cpu-frequency-hz", AVRUsartState, cpu_freq_hz, 0),
};

static void avr_usart_pr(void *opaque, int irq, int level)
{
    AVRUsartState *s = AVR_USART(opaque);

    s->enabled = !level;

    if (!s->enabled) {
        avr_usart_reset(DEVICE(s));
    }
}

static void avr_usart_init(Object *obj)
{
    AVRUsartState *s = AVR_USART(obj);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->rxc_irq);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->dre_irq);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->txc_irq);
    memory_region_init_io(&s->mmio, obj, &avr_usart_ops, s, TYPE_AVR_USART, 7);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_in(DEVICE(s), avr_usart_pr, 1);
    qdev_init_gpio_in_named(DEVICE(s), avr_usart_int_ack, "int-ack", 1);
    s->enabled = true;
}

static void avr_usart_realize(DeviceState *dev, Error **errp)
{
    AVRUsartState *s = AVR_USART(dev);
    s->tx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, avr_usart_tx_done, s);
    qemu_chr_fe_set_handlers(&s->chr, avr_usart_can_receive,
                             avr_usart_receive, NULL, NULL,
                             s, NULL, true);
    avr_usart_reset(dev);
}

static void avr_usart_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, avr_usart_reset);
    device_class_set_props(dc, avr_usart_properties);
    dc->realize = avr_usart_realize;
}

static const TypeInfo avr_usart_info = {
    .name          = TYPE_AVR_USART,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AVRUsartState),
    .instance_init = avr_usart_init,
    .class_init    = avr_usart_class_init,
};

static void avr_usart_register_types(void)
{
    type_register_static(&avr_usart_info);
}

type_init(avr_usart_register_types)
