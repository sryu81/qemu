/*
 * Multi-output power supply on PMBus (the BPC's Delta frame), I2C
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Models what the BPC firmwares use: PAGE (00), OPERATION (01),
 * CLEAR_FAULTS (03), FAN_COMMAND_1/2 (3B/3C), STATUS_BYTE (78),
 * STATUS_WORD (79), STATUS_CML (7E), STATUS_FANS_1_2 (81), READ_VOUT (8B)
 * and READ_IOUT (8C) per page, READ_TEMPERATURE_1 (8D),
 * READ_FAN_SPEED_1/2 (90/91), the manufacturer's IOUT limit (CC) and
 * firmware strings (C4 frame, C5 module, 16 bytes).
 *
 * Readings are little-endian 16-bit words in 0.1 V / 0.1 A / 0.1 C (fan
 * speeds in rpm), the format of this supply, not PMBus LINEAR11. Every
 * read is followed by the PEC byte (CRC-8, polynomial 0x07, over address,
 * command, address | 1 and the data); a write carrying a wrong PEC is
 * ignored, as the supply does, and counted in "pec-errors".
 *
 * Values are properties settable at run time with qom-set: "vout<n>-mv",
 * "iout<n>-ma" for pages n = 0..4, "temperature" (milli-C), "fan1-rpm",
 * "fan2-rpm", "status-word". OPERATION off (bit 7 clear) reads 0 V and
 * sets STATUS_WORD OFF (bit 6).
 *
 * gpio inputs "enable" (one per page, default on): a page whose module is
 * inhibited reads 0 V and 0 A. The board connects them to the modules'
 * inhibit circuits.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_PMBUS_PSU "pmbus-psu"
OBJECT_DECLARE_SIMPLE_TYPE(PMBusPsuState, PMBUS_PSU)

#define PSU_PAGES       5
#define PSU_WBUF        8
#define PSU_RBUF        17
#define STATUS_OFF      0x0040

struct PMBusPsuState {
    I2CSlave parent_obj;

    uint8_t wbuf[PSU_WBUF];
    uint8_t wlen;
    uint8_t rbuf[PSU_RBUF];
    uint8_t rlen;
    uint8_t rpos;

    uint8_t page;
    uint8_t operation;
    bool page_on[PSU_PAGES];
    uint16_t fan_cmd[2];
    uint16_t iout_max;

    uint32_t vout_mv[PSU_PAGES];
    uint32_t iout_ma[PSU_PAGES];
    uint32_t temp_mc;
    uint32_t fan_rpm[2];
    uint32_t status_word;
    uint32_t pec_errors;
    char *frame_fw;
    char *module_fw;
};

/* SMBus PEC: CRC-8, x^8 + x^2 + x + 1, MSB first */
static uint8_t psu_crc8(uint8_t crc, uint8_t b)
{
    crc ^= b;
    for (int i = 0; i < 8; i++) {
        crc = crc & 0x80 ? (crc << 1) ^ 0x07 : crc << 1;
    }
    return crc;
}

static uint8_t psu_addr(PMBusPsuState *s)
{
    return I2C_SLAVE(s)->address << 1;
}

static void psu_word(PMBusPsuState *s, uint32_t val)
{
    val = MIN(val, 0xffff);
    s->rbuf[s->rlen++] = val;
    s->rbuf[s->rlen++] = val >> 8;
}

static void psu_string(PMBusPsuState *s, const char *str)
{
    for (int i = 0; i < 16; i++) {
        s->rbuf[s->rlen++] = (str && i < strlen(str)) ? str[i] : ' ';
    }
}

static uint16_t psu_status(PMBusPsuState *s)
{
    return s->status_word | (s->operation & 0x80 ? 0 : STATUS_OFF);
}

/* Prepare the answer to read command @cmd, with its PEC */
static void psu_read(PMBusPsuState *s, uint8_t cmd)
{
    uint8_t pec = 0;
    unsigned p = MIN(s->page, PSU_PAGES - 1);
    bool on = (s->operation & 0x80) && s->page_on[p];

    s->rlen = 0;
    s->rpos = 0;
    switch (cmd) {
    case 0x00:
        s->rbuf[s->rlen++] = s->page;
        break;
    case 0x01:
        s->rbuf[s->rlen++] = s->operation;
        break;
    case 0x78:
        s->rbuf[s->rlen++] = psu_status(s);
        break;
    case 0x79:
        psu_word(s, psu_status(s));
        break;
    case 0x7e:                          /* STATUS_CML */
    case 0x81:                          /* STATUS_FANS_1_2 */
        s->rbuf[s->rlen++] = 0;
        break;
    case 0x8b:
        psu_word(s, on ? s->vout_mv[p] / 100 : 0);
        break;
    case 0x8c:
        psu_word(s, on ? s->iout_ma[p] / 100 : 0);
        break;
    case 0x8d:
        psu_word(s, s->temp_mc / 100);
        break;
    case 0x90:
    case 0x91:
        psu_word(s, s->fan_rpm[cmd - 0x90]);
        break;
    case 0xc4:
        psu_string(s, s->frame_fw);
        break;
    case 0xc5:
        psu_string(s, s->module_fw);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "pmbus-psu: read command 0x%02x\n", cmd);
        return;
    }
    pec = psu_crc8(pec, psu_addr(s));
    pec = psu_crc8(pec, cmd);
    pec = psu_crc8(pec, psu_addr(s) | 1);
    for (int i = 0; i < s->rlen; i++) {
        pec = psu_crc8(pec, s->rbuf[i]);
    }
    s->rbuf[s->rlen++] = pec;
    trace_pmbus_psu_read(s->page, cmd, s->rlen - 1);
}

/* Data bytes of write command @cmd, without PEC; -1 unknown */
static int psu_write_len(uint8_t cmd)
{
    switch (cmd) {
    case 0x03:
        return 0;
    case 0x00:
    case 0x01:
        return 1;
    case 0x3b:
    case 0x3c:
    case 0xcc:
        return 2;
    default:
        return -1;
    }
}

/* A write transaction ended: command, data, PEC in wbuf */
static void psu_write(PMBusPsuState *s)
{
    uint8_t cmd = s->wbuf[0];
    int len = psu_write_len(cmd);
    uint8_t pec = psu_crc8(0, psu_addr(s));
    uint16_t word;

    if (s->wlen < 2 || len < 0 || s->wlen < len + 1) {
        if (s->wlen > 1) {
            qemu_log_mask(LOG_UNIMP, "pmbus-psu: write command 0x%02x\n",
                          cmd);
        }
        return;
    }
    if (s->wlen == len + 2) {
        for (int i = 0; i <= len; i++) {
            pec = psu_crc8(pec, s->wbuf[i]);
        }
        if (pec != s->wbuf[len + 1]) {
            s->pec_errors++;
            trace_pmbus_psu_pec_error(cmd, s->wbuf[len + 1], pec);
            return;
        }
    }
    word = s->wbuf[1] | (s->wbuf[2] << 8);
    trace_pmbus_psu_write(cmd, word);
    switch (cmd) {
    case 0x00:
        s->page = s->wbuf[1];
        break;
    case 0x01:
        s->operation = s->wbuf[1];
        break;
    case 0x03:
        s->status_word = 0;
        break;
    case 0x3b:
    case 0x3c:
        s->fan_cmd[cmd - 0x3b] = word;
        break;
    case 0xcc:
        s->iout_max = word;
        break;
    }
}

static int psu_event(I2CSlave *i2c, enum i2c_event event)
{
    PMBusPsuState *s = PMBUS_PSU(i2c);

    switch (event) {
    case I2C_START_SEND:
        s->wlen = 0;
        break;
    case I2C_START_RECV:
        /* after the command byte (repeated START): its answer */
        if (s->wlen >= 1) {
            psu_read(s, s->wbuf[0]);
            s->wlen = 0;
        }
        break;
    case I2C_FINISH:
        psu_write(s);
        s->wlen = 0;
        break;
    default:
        break;
    }
    return 0;
}

static int psu_tx(I2CSlave *i2c, uint8_t data)
{
    PMBusPsuState *s = PMBUS_PSU(i2c);

    if (s->wlen < PSU_WBUF) {
        s->wbuf[s->wlen++] = data;
    }
    return 0;
}

static uint8_t psu_rx(I2CSlave *i2c)
{
    PMBusPsuState *s = PMBUS_PSU(i2c);

    return s->rpos < s->rlen ? s->rbuf[s->rpos++] : 0xff;
}

static void psu_reset(DeviceState *dev)
{
    PMBusPsuState *s = PMBUS_PSU(dev);

    s->wlen = s->rlen = s->rpos = 0;
    s->page = 0;
    s->operation = 0x80;
    s->fan_cmd[0] = s->fan_cmd[1] = 0;
    s->iout_max = 0;
}

static void psu_enable(void *opaque, int n, int level)
{
    PMBusPsuState *s = opaque;

    s->page_on[n] = level;
}

static void psu_init(Object *obj)
{
    PMBusPsuState *s = PMBUS_PSU(obj);

    for (int i = 0; i < PSU_PAGES; i++) {
        s->page_on[i] = true;
    }
    qdev_init_gpio_in_named(DEVICE(obj), psu_enable, "enable", PSU_PAGES);

    for (int i = 0; i < PSU_PAGES; i++) {
        g_autofree char *v = g_strdup_printf("vout%d-mv", i);
        g_autofree char *c = g_strdup_printf("iout%d-ma", i);

        object_property_add_uint32_ptr(obj, v, &s->vout_mv[i],
                                       OBJ_PROP_FLAG_READWRITE);
        object_property_add_uint32_ptr(obj, c, &s->iout_ma[i],
                                       OBJ_PROP_FLAG_READWRITE);
    }
    object_property_add_uint32_ptr(obj, "temperature", &s->temp_mc,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "fan1-rpm", &s->fan_rpm[0],
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "fan2-rpm", &s->fan_rpm[1],
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "status-word", &s->status_word,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "pec-errors", &s->pec_errors,
                                   OBJ_PROP_FLAG_READ);
}

static const VMStateDescription vmstate_psu = {
    .name = TYPE_PMBUS_PSU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(wbuf, PMBusPsuState, PSU_WBUF),
        VMSTATE_UINT8(wlen, PMBusPsuState),
        VMSTATE_UINT8_ARRAY(rbuf, PMBusPsuState, PSU_RBUF),
        VMSTATE_UINT8(rlen, PMBusPsuState),
        VMSTATE_UINT8(rpos, PMBusPsuState),
        VMSTATE_UINT8(page, PMBusPsuState),
        VMSTATE_UINT8(operation, PMBusPsuState),
        VMSTATE_BOOL_ARRAY(page_on, PMBusPsuState, PSU_PAGES),
        VMSTATE_UINT16_ARRAY(fan_cmd, PMBusPsuState, 2),
        VMSTATE_UINT16(iout_max, PMBusPsuState),
        VMSTATE_UINT32_ARRAY(vout_mv, PMBusPsuState, PSU_PAGES),
        VMSTATE_UINT32_ARRAY(iout_ma, PMBusPsuState, PSU_PAGES),
        VMSTATE_UINT32(temp_mc, PMBusPsuState),
        VMSTATE_UINT32_ARRAY(fan_rpm, PMBusPsuState, 2),
        VMSTATE_UINT32(status_word, PMBusPsuState),
        VMSTATE_UINT32(pec_errors, PMBusPsuState),
        VMSTATE_I2C_SLAVE(parent_obj, PMBusPsuState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property psu_properties[] = {
    DEFINE_PROP_STRING("frame-fw", PMBusPsuState, frame_fw),
    DEFINE_PROP_STRING("module-fw", PMBusPsuState, module_fw),
};

static void psu_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    k->event = psu_event;
    k->recv = psu_rx;
    k->send = psu_tx;
    dc->vmsd = &vmstate_psu;
    device_class_set_legacy_reset(dc, psu_reset);
    device_class_set_props(dc, psu_properties);
}

static const TypeInfo psu_info = {
    .name          = TYPE_PMBUS_PSU,
    .parent        = TYPE_I2C_SLAVE,
    .instance_size = sizeof(PMBusPsuState),
    .instance_init = psu_init,
    .class_init    = psu_class_init,
};

static void psu_register_types(void)
{
    type_register_static(&psu_info);
}

type_init(psu_register_types)
