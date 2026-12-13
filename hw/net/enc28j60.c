/*
 * Microchip ENC28J60 SPI Ethernet controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * An SSI peripheral (chip select active low) with a QEMU NIC behind it.
 * Modelled: the SPI command set (RCR, RBM, WCR, WBM, BFS, BFC, SRC), the
 * four register banks, the PHY registers through MIREGADR/MICMD/MIWR/MIRD,
 * the 8 KB buffer with the receive ring, packet transmit with the status
 * vector, the receive filters (unicast, broadcast, multicast, pattern
 * match) and the DMA copy. Everything completes at once: MISTAT.BUSY and
 * ECON1.DMAST read 0, TXRTS clears as soon as it is set.
 * Not modelled: hash table and magic packet filters, DMA checksum, flow
 * control, power save, self-test, the LEDs.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/net/enc28j60.h"
#include "net/eth.h"
#include "migration/vmstate.h"
#include "trace.h"
#include <zlib.h> /* for crc32 */

/* SPI opcodes (first byte, bits 7:5) */
enum {
    OP_RCR = 0,     /* read control register */
    OP_RBM = 1,     /* read buffer memory, argument 0x1A */
    OP_WCR = 2,     /* write control register */
    OP_WBM = 3,     /* write buffer memory, argument 0x1A */
    OP_BFS = 4,     /* bit field set */
    OP_BFC = 5,     /* bit field clear */
    OP_SRC = 7,     /* system reset, argument 0x1F */
};

/* Registers present in every bank */
#define EIE         0x1B
#define EIR         0x1C
#define ESTAT       0x1D
#define ECON2       0x1E
#define ECON1       0x1F

/* Bank 0 */
#define ERDPTL      0x00
#define EWRPTL      0x02
#define ETXSTL      0x04
#define ETXNDL      0x06
#define ERXSTL      0x08
#define ERXSTH      0x09
#define ERXNDL      0x0A
#define ERXRDPTL    0x0C
#define ERXRDPTH    0x0D
#define ERXWRPTL    0x0E
#define ERXWRPTH    0x0F
#define EDMASTL     0x10
#define EDMANDL     0x12
#define EDMADSTL    0x14

/* Bank 1 */
#define EPMM0       0x08
#define EPMCSL      0x10
#define EPMCSH      0x11
#define EPMOL       0x14
#define ERXFCON     0x18
#define EPKTCNT     0x19

/* Bank 2 */
#define MACON1      0x00
#define MACON3      0x02
#define MACLCON1    0x08
#define MACLCON2    0x09
#define MAMXFLL     0x0A
#define MICMD       0x12
#define MIREGADR    0x14
#define MIWRL       0x16
#define MIWRH       0x17
#define MIRDL       0x18
#define MIRDH       0x19

/* Bank 3 */
#define MAADR5      0x00
#define MAADR6      0x01
#define MAADR3      0x02
#define MAADR4      0x03
#define MAADR1      0x04
#define MAADR2      0x05
#define MISTAT      0x0A
#define EREVID      0x12
#define ECOCON      0x15
#define EPAUSL      0x18
#define EPAUSH      0x19

/* PHY registers */
#define PHCON1      0x00
#define PHSTAT1     0x01
#define PHID1       0x02
#define PHID2       0x03
#define PHCON2      0x10
#define PHSTAT2     0x11
#define PHLCON      0x14

#define EIE_INTIE       BIT(7)
#define EIR_PKTIF       BIT(6)
#define EIR_DMAIF       BIT(5)
#define EIR_TXIF        BIT(3)
#define EIR_TXERIF      BIT(1)
#define EIR_RXERIF      BIT(0)
#define ESTAT_CLKRDY    BIT(0)
#define ECON2_AUTOINC   BIT(7)
#define ECON2_PKTDEC    BIT(6)
#define ECON1_TXRST     BIT(7)
#define ECON1_RXRST     BIT(6)
#define ECON1_DMAST     BIT(5)
#define ECON1_CSUMEN    BIT(4)
#define ECON1_TXRTS     BIT(3)
#define ECON1_RXEN      BIT(2)
#define ECON1_BSEL      0x03
#define ERXFCON_UCEN    BIT(7)
#define ERXFCON_ANDOR   BIT(6)
#define ERXFCON_PMEN    BIT(4)
#define ERXFCON_MCEN    BIT(1)
#define ERXFCON_BCEN    BIT(0)
#define MICMD_MIIRD     BIT(0)
#define PHSTAT1_LLSTAT  BIT(2)
#define PHSTAT2_LSTAT   BIT(10)

#define ENC28J60_REVID  0x06            /* silicon rev. B7 */
#define ENC28J60_ADDR_MASK (ENC28J60_MEM_SIZE - 1)
#define ETH_MIN_FRAME   60              /* without CRC */
#define ETH_MAX_FRAME   1518            /* with CRC */
#define RX_HEADER       6               /* next pointer, count, status */
#define TSV_SIZE        7               /* transmit status vector */

/* ---- registers ---------------------------------------------------- */

static uint8_t *enc28j60_reg(ENC28J60State *s, int bank, uint8_t a)
{
    return a >= EIE ? &s->regs[0][a] : &s->regs[bank][a];
}

static int enc28j60_bank(ENC28J60State *s)
{
    return s->regs[0][ECON1] & ECON1_BSEL;
}

static uint16_t enc28j60_get16(ENC28J60State *s, int bank, uint8_t lo)
{
    return s->regs[bank][lo] | (s->regs[bank][lo + 1] << 8);
}

static void enc28j60_set16(ENC28J60State *s, int bank, uint8_t lo,
                           uint16_t v)
{
    s->regs[bank][lo] = v;
    s->regs[bank][lo + 1] = v >> 8;
}

/* MAC and MII registers answer RCR after a dummy byte */
static bool enc28j60_is_mac_mii(int bank, uint8_t a)
{
    if (a >= EIE) {
        return false;
    }
    return bank == 2 || (bank == 3 && (a <= MAADR2 || a == MISTAT));
}

static void enc28j60_update_irq(ENC28J60State *s)
{
    uint8_t eie = s->regs[0][EIE], eir = s->regs[0][EIR];
    bool active = (eie & EIE_INTIE) && (eie & eir & 0x7f);

    qemu_set_irq(s->irq, !active);      /* INT is active low */
}

static uint16_t enc28j60_phy_read(ENC28J60State *s, uint8_t r)
{
    bool link = !qemu_get_queue(s->nic)->link_down;

    switch (r) {
    case PHSTAT1:
        return 0x1800 | (link ? PHSTAT1_LLSTAT : 0);
    case PHSTAT2:
        return link ? PHSTAT2_LSTAT : 0;
    default:
        return s->phy[r & 0x1f];
    }
}

/* ---- buffer memory and the receive ring --------------------------- */

static bool enc28j60_in_rx_ring(ENC28J60State *s, uint16_t p)
{
    return p >= enc28j60_get16(s, 0, ERXSTL) &&
           p <= enc28j60_get16(s, 0, ERXNDL);
}

/* Next address after p: wraps from ERXND to ERXST inside the ring. */
static uint16_t enc28j60_next(ENC28J60State *s, uint16_t p)
{
    if (p == enc28j60_get16(s, 0, ERXNDL)) {
        return enc28j60_get16(s, 0, ERXSTL);
    }
    return (p + 1) & ENC28J60_ADDR_MASK;
}

/* Free bytes in the receive ring (datasheet equation 6-1) */
static uint16_t enc28j60_rx_free(ENC28J60State *s)
{
    uint16_t st = enc28j60_get16(s, 0, ERXSTL);
    uint16_t nd = enc28j60_get16(s, 0, ERXNDL);
    uint16_t rd = enc28j60_get16(s, 0, ERXRDPTL);
    uint16_t wr = enc28j60_get16(s, 0, ERXWRPTL);

    if (wr > rd) {
        return (nd - st) - (wr - rd);
    } else if (wr == rd) {
        return nd - st;
    }
    return rd - wr - 1;
}

static uint8_t enc28j60_rbm(ENC28J60State *s)
{
    uint16_t p = enc28j60_get16(s, 0, ERDPTL);
    uint8_t v = s->mem[p & ENC28J60_ADDR_MASK];

    if (s->regs[0][ECON2] & ECON2_AUTOINC) {
        enc28j60_set16(s, 0, ERDPTL, enc28j60_next(s, p));
    }
    return v;
}

static void enc28j60_wbm(ENC28J60State *s, uint8_t v)
{
    uint16_t p = enc28j60_get16(s, 0, EWRPTL);

    s->mem[p & ENC28J60_ADDR_MASK] = v;
    if (s->regs[0][ECON2] & ECON2_AUTOINC) {
        enc28j60_set16(s, 0, EWRPTL, (p + 1) & ENC28J60_ADDR_MASK);
    }
}

/* ---- transmit and DMA --------------------------------------------- */

static void enc28j60_transmit(ENC28J60State *s)
{
    uint16_t st = enc28j60_get16(s, 0, ETXSTL);
    uint16_t nd = enc28j60_get16(s, 0, ETXNDL);
    uint8_t buf[ETH_MAX_FRAME], tsv[TSV_SIZE] = { 0 };
    int len = ((nd - st) & ENC28J60_ADDR_MASK);   /* without control byte */

    if (len <= 0 || len > ETH_MAX_FRAME) {
        qemu_log_mask(LOG_GUEST_ERROR, "enc28j60: bad TX range 0x%04x-0x%04x\n",
                      st, nd);
        s->regs[0][EIR] |= EIR_TXERIF;
    } else {
        /* mem[st] is the per-packet control byte; the frame follows it */
        for (int i = 0; i < len; i++) {
            buf[i] = s->mem[(st + 1 + i) & ENC28J60_ADDR_MASK];
        }
        trace_enc28j60_tx(len);
        qemu_send_packet(qemu_get_queue(s->nic), buf, len);

        /* status vector after the frame: byte count, bit 23 "done" */
        stw_le_p(tsv, len);
        tsv[2] = 0x80;
        for (int i = 0; i < TSV_SIZE; i++) {
            s->mem[(nd + 1 + i) & ENC28J60_ADDR_MASK] = tsv[i];
        }
        s->regs[0][EIR] |= EIR_TXIF;
    }
    s->regs[0][ECON1] &= ~ECON1_TXRTS;
}

static void enc28j60_dma(ENC28J60State *s)
{
    uint16_t src = enc28j60_get16(s, 0, EDMASTL);
    uint16_t end = enc28j60_get16(s, 0, EDMANDL);
    uint16_t dst = enc28j60_get16(s, 0, EDMADSTL);
    bool ring = enc28j60_in_rx_ring(s, src);

    trace_enc28j60_dma(src, end, dst);
    if (s->regs[0][ECON1] & ECON1_CSUMEN) {
        qemu_log_mask(LOG_UNIMP, "enc28j60: DMA checksum\n");
    } else {
        for (int n = 0; n < ENC28J60_MEM_SIZE; n++) {
            s->mem[dst] = s->mem[src];
            if (src == end) {
                break;
            }
            src = ring ? enc28j60_next(s, src)
                       : (src + 1) & ENC28J60_ADDR_MASK;
            dst = (dst + 1) & ENC28J60_ADDR_MASK;
        }
    }
    s->regs[0][ECON1] &= ~ECON1_DMAST;
    s->regs[0][EIR] |= EIR_DMAIF;
}

/* ---- register writes and their side effects ----------------------- */

static void enc28j60_write_reg(ENC28J60State *s, int bank, uint8_t a,
                               uint8_t v)
{
    uint8_t *r = enc28j60_reg(s, bank, a);
    uint8_t old = *r;
    NetClientState *nc = qemu_get_queue(s->nic);

    trace_enc28j60_write(bank, a, v);

    /* read-only registers */
    if ((bank == 0 && (a == ERXWRPTL || a == ERXWRPTH)) ||
        (bank == 1 && a == EPKTCNT) ||
        (bank == 2 && (a == MIRDL || a == MIRDH)) ||
        (bank == 3 && (a == MISTAT || a == EREVID)) ||
        a == ESTAT) {
        return;
    }
    *r = v;

    switch (a) {
    case ECON1:
        if ((v & ECON1_DMAST) && !(old & ECON1_DMAST)) {
            enc28j60_dma(s);
        }
        if ((v & ECON1_TXRTS) && !(old & ECON1_TXRTS)) {
            enc28j60_transmit(s);
        }
        if ((v & ECON1_RXEN) && !(old & ECON1_RXEN)) {
            qemu_flush_queued_packets(nc);
        }
        break;
    case ECON2:
        if (v & ECON2_PKTDEC) {
            uint8_t *cnt = &s->regs[1][EPKTCNT];

            if (*cnt) {
                (*cnt)--;
            }
            if (!*cnt) {
                s->regs[0][EIR] &= ~EIR_PKTIF;
            }
            *r &= ~ECON2_PKTDEC;        /* reads as 0 */
        }
        break;
    case EIR:
        /* PKTIF follows EPKTCNT; software cannot clear it */
        *r = (*r & ~EIR_PKTIF) |
             (s->regs[1][EPKTCNT] ? EIR_PKTIF : 0);
        break;
    default:
        break;
    }

    if (bank == 0 && (a == ERXSTL || a == ERXSTH)) {
        /* writing ERXST also moves the hardware write pointer there */
        enc28j60_set16(s, 0, ERXWRPTL, enc28j60_get16(s, 0, ERXSTL));
    } else if (bank == 0 && a == ERXRDPTH) {
        qemu_flush_queued_packets(nc);  /* space may have been freed */
    } else if (bank == 2 && a == MIWRH) {
        s->phy[s->regs[2][MIREGADR] & 0x1f] = enc28j60_get16(s, 2, MIWRL);
    } else if (bank == 2 && a == MICMD && (v & MICMD_MIIRD)) {
        enc28j60_set16(s, 2, MIRDL,
                       enc28j60_phy_read(s, s->regs[2][MIREGADR] & 0x1f));
    }
    enc28j60_update_irq(s);
}

static uint8_t enc28j60_read_reg(ENC28J60State *s, int bank, uint8_t a)
{
    if (bank == 3 && a == EREVID) {
        return ENC28J60_REVID;
    }
    return *enc28j60_reg(s, bank, a);
}

/* ---- SPI ---------------------------------------------------------- */

static void enc28j60_soft_reset(ENC28J60State *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    enc28j60_set16(s, 0, ERDPTL, 0x05fa);
    enc28j60_set16(s, 0, ERXSTL, 0x05fa);
    enc28j60_set16(s, 0, ERXNDL, 0x1fff);
    enc28j60_set16(s, 0, ERXRDPTL, 0x05fa);
    s->regs[1][ERXFCON] = 0xa1;
    s->regs[2][MACLCON1] = 0x0f;
    s->regs[2][MACLCON2] = 0x37;
    enc28j60_set16(s, 2, MAMXFLL, 0x0600);
    s->regs[3][ECOCON] = 0x04;
    s->regs[3][EPAUSH] = 0x10;
    s->regs[0][ESTAT] = ESTAT_CLKRDY;
    s->regs[0][ECON2] = ECON2_AUTOINC;

    memset(s->phy, 0, sizeof(s->phy));
    s->phy[PHID1] = 0x0083;
    s->phy[PHID2] = 0x1400;
    s->phy[PHLCON] = 0x3422;
    enc28j60_update_irq(s);
}

static uint32_t enc28j60_transfer(SSIPeripheral *dev, uint32_t val)
{
    ENC28J60State *s = ENC28J60(dev);
    int bank = enc28j60_bank(s);
    uint8_t op = s->cmd >> 5, a = s->cmd & 0x1f;
    uint8_t out = 0;

    if (s->pos == 0) {                  /* the command byte */
        s->cmd = val;
        s->pos = 1;
        if (val == 0xff) {
            trace_enc28j60_reset();
            enc28j60_soft_reset(s);
        }
        return 0;
    }

    switch (op) {
    case OP_RCR:
        if (enc28j60_is_mac_mii(bank, a) && s->pos == 1) {
            break;                      /* dummy byte */
        }
        out = enc28j60_read_reg(s, bank, a);
        break;
    case OP_RBM:
        out = enc28j60_rbm(s);
        break;
    case OP_WCR:
        if (s->pos == 1) {
            enc28j60_write_reg(s, bank, a, val);
        }
        break;
    case OP_WBM:
        enc28j60_wbm(s, val);
        break;
    case OP_BFS:
    case OP_BFC:
        if (s->pos == 1) {
            uint8_t cur = *enc28j60_reg(s, bank, a);

            enc28j60_write_reg(s, bank, a,
                               op == OP_BFS ? cur | val : cur & ~val);
        }
        break;
    default:
        break;                          /* SRC: nothing after the opcode */
    }
    s->pos++;
    return out;
}

static int enc28j60_set_cs(SSIPeripheral *dev, bool level)
{
    ENC28J60State *s = ENC28J60(dev);

    s->pos = 0;                         /* every CS edge ends a command */
    return 0;
}


/* ---- receive ------------------------------------------------------ */

/* Pattern match filter: IP checksum over the bytes EPMM selects */
static bool enc28j60_pattern_match(ENC28J60State *s, const uint8_t *buf,
                                   size_t size)
{
    uint16_t off = enc28j60_get16(s, 1, EPMOL);
    uint32_t sum = 0;
    int n = 0;

    for (int i = 0; i < 64; i++) {
        if (!(s->regs[1][EPMM0 + i / 8] & BIT(i % 8))) {
            continue;
        }
        if (off + i >= size) {
            return false;
        }
        sum += (n++ & 1) ? buf[off + i] : buf[off + i] << 8;
    }
    while (sum >> 16) {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    return (uint16_t)~sum == enc28j60_get16(s, 1, EPMCSL);
}

static bool enc28j60_accept(ENC28J60State *s, const uint8_t *buf,
                            size_t size)
{
    uint8_t f = s->regs[1][ERXFCON];
    uint8_t mac[6] = {
        s->regs[3][MAADR1], s->regs[3][MAADR2], s->regs[3][MAADR3],
        s->regs[3][MAADR4], s->regs[3][MAADR5], s->regs[3][MAADR6],
    };
    bool is_bcast = is_broadcast_ether_addr(buf);

    if (!(f & (ERXFCON_UCEN | ERXFCON_PMEN | ERXFCON_MCEN |
               ERXFCON_BCEN))) {
        return true;                    /* no filter: promiscuous */
    }
    if (f & ERXFCON_ANDOR) {
        qemu_log_mask(LOG_UNIMP, "enc28j60: ERXFCON.ANDOR, using OR\n");
    }
    return ((f & ERXFCON_UCEN) && !memcmp(buf, mac, 6)) ||
           ((f & ERXFCON_BCEN) && is_bcast) ||
           ((f & ERXFCON_MCEN) && (buf[0] & 1) && !is_bcast) ||
           ((f & ERXFCON_PMEN) && enc28j60_pattern_match(s, buf, size));
}

static bool enc28j60_can_receive(NetClientState *nc)
{
    ENC28J60State *s = qemu_get_nic_opaque(nc);

    return s->regs[0][ECON1] & ECON1_RXEN;
}

static ssize_t enc28j60_receive(NetClientState *nc, const uint8_t *buf,
                                size_t size)
{
    ENC28J60State *s = qemu_get_nic_opaque(nc);
    uint8_t frame[ETH_MAX_FRAME], hdr[RX_HEADER];
    uint16_t wr, next;
    size_t len;

    if (!(s->regs[0][ECON1] & ECON1_RXEN) || size < 14) {
        return size;                    /* dropped */
    }
    if (!enc28j60_accept(s, buf, size)) {
        trace_enc28j60_rx_drop(size, "filter");
        return size;
    }
    if (size + 4 > MAX(ETH_MAX_FRAME, enc28j60_get16(s, 2, MAMXFLL))) {
        trace_enc28j60_rx_drop(size, "too long");
        return size;
    }

    /* pad to the Ethernet minimum and append the CRC, as on the wire */
    len = MAX(size, ETH_MIN_FRAME);
    memcpy(frame, buf, size);
    memset(frame + size, 0, len - size);
    stl_le_p(frame + len, crc32(0, frame, len));
    len += 4;

    if (RX_HEADER + len + 1 > enc28j60_rx_free(s) ||
        s->regs[1][EPKTCNT] == 0xff) {
        return 0;                       /* full: QEMU queues the packet */
    }

    /* next packet starts on an even address after this one */
    wr = enc28j60_get16(s, 0, ERXWRPTL);
    next = wr;
    for (size_t i = 0; i < RX_HEADER + len; i++) {
        next = enc28j60_next(s, next);
    }
    if (next & 1) {
        next = enc28j60_next(s, next);
    }

    stw_le_p(hdr, next);
    stw_le_p(hdr + 2, len);
    hdr[4] = 0x80;                      /* RSV bit 23: received OK */
    hdr[5] = is_broadcast_ether_addr(frame) ? 0x02 :     /* bit 25 */
             is_multicast_ether_addr(frame) ? 0x01 : 0;     /* bit 24 */
    for (int i = 0; i < RX_HEADER; i++) {
        s->mem[wr] = hdr[i];
        wr = enc28j60_next(s, wr);
    }
    for (size_t i = 0; i < len; i++) {
        s->mem[wr] = frame[i];
        wr = enc28j60_next(s, wr);
    }

    trace_enc28j60_rx(size, enc28j60_get16(s, 0, ERXWRPTL), next);
    enc28j60_set16(s, 0, ERXWRPTL, next);
    s->regs[1][EPKTCNT]++;
    s->regs[0][EIR] |= EIR_PKTIF;
    enc28j60_update_irq(s);
    return size;
}

static NetClientInfo net_enc28j60_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = enc28j60_can_receive,
    .receive = enc28j60_receive,
};

/* ---- device ------------------------------------------------------- */

static void enc28j60_realize(SSIPeripheral *dev, Error **errp)
{
    ENC28J60State *s = ENC28J60(dev);
    DeviceState *d = DEVICE(dev);

    qdev_init_gpio_out_named(d, &s->irq, "int", 1);
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&net_enc28j60_info, &s->conf,
                          object_get_typename(OBJECT(dev)), d->id,
                          &d->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);
}

static void enc28j60_reset(DeviceState *dev)
{
    ENC28J60State *s = ENC28J60(dev);

    memset(s->mem, 0, sizeof(s->mem));
    s->cmd = 0;
    s->pos = 0;
    enc28j60_soft_reset(s);
}

static const VMStateDescription vmstate_enc28j60 = {
    .name = "enc28j60",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_SSI_PERIPHERAL(parent_obj, ENC28J60State),
        VMSTATE_UINT8_2DARRAY(regs, ENC28J60State, 4, 32),
        VMSTATE_UINT16_ARRAY(phy, ENC28J60State, 32),
        VMSTATE_UINT8_ARRAY(mem, ENC28J60State, ENC28J60_MEM_SIZE),
        VMSTATE_UINT8(cmd, ENC28J60State),
        VMSTATE_UINT32(pos, ENC28J60State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property enc28j60_properties[] = {
    DEFINE_NIC_PROPERTIES(ENC28J60State, conf),
};

static void enc28j60_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(klass);

    k->realize = enc28j60_realize;
    k->transfer = enc28j60_transfer;
    k->set_cs = enc28j60_set_cs;
    k->cs_polarity = SSI_CS_LOW;
    device_class_set_legacy_reset(dc, enc28j60_reset);
    device_class_set_props(dc, enc28j60_properties);
    dc->vmsd = &vmstate_enc28j60;
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static const TypeInfo enc28j60_info = {
    .name          = TYPE_ENC28J60,
    .parent        = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(ENC28J60State),
    .class_init    = enc28j60_class_init,
};

static void enc28j60_register_types(void)
{
    type_register_static(&enc28j60_info);
}

type_init(enc28j60_register_types)
