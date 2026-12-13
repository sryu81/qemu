/*
 * ALS-U Arduino Mega 2560 boards: PDU, BPC, MPCI, QMUX
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * One machine type per unit. The MCU is created as on the Arduino Mega
 * 2560; the board around it (I2C chips, the SD card and its chip select)
 * comes from a table with one row per board model, selected with
 * -M alsu-<unit>,model=<model>. The SD card image is -drive if=sd.
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/core/boards.h"
#include "hw/core/qdev-properties.h"
#include "hw/i2c/i2c.h"
#include "hw/ssi/ssi.h"
#include "hw/sd/sd.h"
#include "hw/net/enc28j60.h"
#include "system/blockdev.h"
#include "atmega.h"
#include "boot.h"
#include "qom/object.h"

#define ALSU_I2C_MAX 8

typedef struct AlsuI2CChip {
    const char *type;              /* QOM type: "tmp105", "pcf8574", ... */
    uint8_t addr;
    const char *props;             /* "name=value,..." set before realize */
} AlsuI2CChip;

typedef struct AlsuPin {
    char port;                     /* 'A'..'L' */
    uint8_t bit;
} AlsuPin;

/* An ADS8568 on the SPI bus: chip select, CONVST and BUSY pins */
typedef struct AlsuAds8568 {
    AlsuPin cs;                    /* port 0: none */
    AlsuPin convst;
    AlsuPin busy;
    const char *props;
} AlsuAds8568;

#define ALSU_ADS8568_MAX 2

typedef struct AlsuBoard {
    const char *model;             /* the -M alsu-<unit>,model= value */
    AlsuPin sd_cs;                 /* SD card chip select */
    AlsuPin enc_cs;                /* ENC28J60 chip select */
    AlsuI2CChip i2c[ALSU_I2C_MAX]; /* ends at the first { NULL } */
    const char *adc;               /* ADC input voltages, "ch<n>-mv=..." */
    AlsuAds8568 ads8568[ALSU_ADS8568_MAX];
} AlsuBoard;

struct AlsuMachineState {
    MachineState parent_obj;

    AtmegaMcuState mcu;
    char *model;
};

struct AlsuMachineClass {
    MachineClass parent_class;

    const AlsuBoard *boards;       /* boards[0] is the default model */
    size_t nboards;
};

#define TYPE_ALSU_MACHINE MACHINE_TYPE_NAME("alsu")
OBJECT_DECLARE_TYPE(AlsuMachineState, AlsuMachineClass, ALSU_MACHINE)

/*
 * The tables. Chips not modelled yet are comments until their step.
 * Inputs (ADC pins, ADS1115 inputs, temperatures) start at the values of
 * a healthy unit at rest; qom-set changes them at run time.
 */

#define TEMP_25C "temperature=25000"

static const AlsuBoard pdu_boards[] = {
    { .model = "6201", .sd_cs = { 'K', 4 }, .enc_cs = { 'B', 0 },
      .i2c = {
        { "tmp105", 0x4a, TEMP_25C },  /* U16 */
        { "tmp105", 0x4e, TEMP_25C },  /* U14 */
        { "pcf8574", 0x27 },       /* LCD backpack */
        /* phase currents A, B, C: AIN0-AIN1, 0.8 V = 0 A .. 4 V = 100 A */
        { "ads1115", 0x48, "ain0-mv=800" },
        { "ads1115", 0x49, "ain0-mv=800" },
        { "ads1115", 0x4b, "ain0-mv=800" },
      },
      .adc = "ch9-mv=900" },       /* rear temperature, about 25 C */
};

/*
 * 1-Wire bridge with the two DS18B20s of the SD card's CONFIG.TXT
 * (28-01-.. and 28-02-..), and the Delta PSU frame (6101: two frames).
 */
#define BPC_DS2482 { "ds2482", 0x18, "sensors=2,temp0=25000,temp1=25000" }
#define BPC_PSU "vout0-mv=24000,vout1-mv=24000,vout2-mv=24000," \
                "vout3-mv=24000,vout4-mv=24000,temperature=30000," \
                "fan1-rpm=5000,fan2-rpm=5000," \
                "frame-fw=QEMU FRAME 1.00,module-fw=QEMU MODULE 1.00"
/* Hall sensors and Vout readbacks: 2.5 V (ADC 512) = 0 A */
#define BPC_ADC "ch0-mv=2500,ch1-mv=2500,ch2-mv=2500,ch3-mv=2500," \
                "ch4-mv=2500,ch5-mv=2500,ch6-mv=2500,ch7-mv=2500," \
                "ch8-mv=2500,ch9-mv=2500,ch10-mv=2500,ch11-mv=2500"
static const AlsuBoard bpc_boards[] = {
    { .model = "6201", .sd_cs = { 'H', 1 }, .enc_cs = { 'B', 0 },
      .i2c = { BPC_DS2482, { "pmbus-psu", 0x50, BPC_PSU } },
      .adc = BPC_ADC },
    { .model = "6101", .sd_cs = { 'H', 1 }, .enc_cs = { 'B', 0 },
      .i2c = { BPC_DS2482, { "pmbus-psu", 0x50, BPC_PSU },
               { "pmbus-psu", 0x51, BPC_PSU } },
      .adc = BPC_ADC },
    { .model = "6402", .sd_cs = { 'H', 1 }, .enc_cs = { 'B', 0 },
      .i2c = { BPC_DS2482, { "pmbus-psu", 0x50, BPC_PSU } },
      .adc = BPC_ADC },
};

static const AlsuBoard mpci_boards[] = {   /* no I2C */
    { .model = "6203", .sd_cs = { 'C', 7 }, .enc_cs = { 'B', 0 },
      /* supply dividers: +15 V, -15 V, +12 V, +5 V */
      .adc = "ch0-mv=3750,ch1-mv=2250,ch2-mv=3000,ch3-mv=3000",
      /*
       * U300 and U301: converter readbacks 0 V at rest; D0 is a
       * temperature sensor, 888 mV (code 2908) = 25 C
       */
      .ads8568 = {
        { .cs = { 'C', 2 }, .convst = { 'G', 0 }, .busy = { 'C', 0 },
          .props = "ch6-mv=888" },
        { .cs = { 'C', 3 }, .convst = { 'C', 4 }, .busy = { 'C', 1 },
          .props = "ch6-mv=888" },
      } },
};

static const AlsuBoard qmux_boards[] = {
    { .model = "6501", .sd_cs = { 'K', 0 }, .enc_cs = { 'B', 0 },
      .i2c = {
        { "tmp105", 0x48, TEMP_25C },
        { "tmp105", 0x4a, TEMP_25C },
        /* bank currents AIN0..AIN3: 2.5 V (20000) = 0 A */
        { "ads1115", 0x49,
          "ain0-mv=2500,ain1-mv=2500,ain2-mv=2500,ain3-mv=2500" },
      },
      /* supply dividers: +15 V, -15 V, +12 V, +5 V */
      .adc = "ch0-mv=3750,ch1-mv=3000,ch2-mv=3000,ch3-mv=3000" },
};

static const AlsuBoard *alsu_find_board(AlsuMachineClass *amc,
                                        const char *model)
{
    g_autoptr(GString) valid = g_string_new("");

    for (size_t i = 0; i < amc->nboards; i++) {
        if (!strcmp(amc->boards[i].model, model)) {
            return &amc->boards[i];
        }
        g_string_append_printf(valid, " %s", amc->boards[i].model);
    }
    error_report("unknown model '%s'; valid models:%s", model, valid->str);
    exit(1);
}

/* Set "name=value,..." on obj */
static void alsu_set_props(Object *obj, const char *props)
{
    g_auto(GStrv) list = g_strsplit(props ? props : "", ",", -1);

    for (char **p = list; *p && **p; p++) {
        g_auto(GStrv) kv = g_strsplit(*p, "=", 2);

        object_property_parse(obj, kv[0], kv[1] ? kv[1] : "", &error_fatal);
    }
}

/* Connect GPIO pin p of the MCU to input line in */
static void alsu_connect_pin(AlsuMachineState *s, AlsuPin p, qemu_irq in)
{
    qdev_connect_gpio_out(DEVICE(&s->mcu.gpio[p.port - 'A']), p.bit, in);
}

static void alsu_attach_sd(AlsuMachineState *s, const AlsuBoard *b)
{
    DeviceState *sd, *card;
    DriveInfo *dinfo = drive_get(IF_SD, 0, 0);

    sd = ssi_create_peripheral(s->mcu.spi.bus, "ssi-sd");
    alsu_connect_pin(s, b->sd_cs, qdev_get_gpio_in_named(sd, SSI_GPIO_CS, 0));

    card = qdev_new(TYPE_SD_CARD_SPI);
    qdev_prop_set_drive_err(card, "drive",
                            dinfo ? blk_by_legacy_dinfo(dinfo) : NULL,
                            &error_fatal);
    qdev_realize_and_unref(card, qdev_get_child_bus(sd, "sd-bus"),
                           &error_fatal);
}

/* ADS8568s, as /machine/ads8568-<n>; SPI bus index 2 + n */
static void alsu_attach_ads8568(AlsuMachineState *s, const AlsuBoard *b)
{
    MachineState *machine = MACHINE(s);

    for (int i = 0; i < ALSU_ADS8568_MAX && b->ads8568[i].cs.port; i++) {
        const AlsuAds8568 *a = &b->ads8568[i];
        DeviceState *adc = qdev_new("ads8568");
        g_autofree char *name = g_strdup_printf("ads8568-%d", i);
        AlsuPin busy = a->busy;

        object_property_add_child(OBJECT(machine), name, OBJECT(adc));
        qdev_prop_set_uint8(adc, "cs", 2 + i);
        alsu_set_props(OBJECT(adc), a->props);
        ssi_realize_and_unref(adc, s->mcu.spi.bus, &error_fatal);
        alsu_connect_pin(s, a->cs, qdev_get_gpio_in_named(adc,
                                                          SSI_GPIO_CS, 0));
        alsu_connect_pin(s, a->convst, qdev_get_gpio_in_named(adc,
                                                              "convst", 0));
        qdev_connect_gpio_out_named(adc, "busy", 0,
            qdev_get_gpio_in(DEVICE(&s->mcu.gpio[busy.port - 'A']),
                             busy.bit));
    }
}

/* The Ethernet chip: -nic options apply to it (default model enc28j60) */
static void alsu_attach_enc28j60(AlsuMachineState *s, const AlsuBoard *b)
{
    DeviceState *enc = qdev_new(TYPE_ENC28J60);

    qdev_prop_set_uint8(enc, "cs", 1);  /* bus index; the SD card is 0 */
    qemu_configure_nic_device(enc, true, NULL);
    ssi_realize_and_unref(enc, s->mcu.spi.bus, &error_fatal);
    alsu_connect_pin(s, b->enc_cs,
                     qdev_get_gpio_in_named(enc, SSI_GPIO_CS, 0));
}

static void alsu_machine_init(MachineState *machine)
{
    AlsuMachineClass *amc = ALSU_MACHINE_GET_CLASS(machine);
    AlsuMachineState *s = ALSU_MACHINE(machine);
    const AlsuBoard *b = alsu_find_board(amc, s->model);
    I2CBus *i2c;

    object_initialize_child(OBJECT(machine), "mcu", &s->mcu,
                            TYPE_ATMEGA2560_MCU);
    object_property_set_uint(OBJECT(&s->mcu), "xtal-frequency-hz",
                             16 * 1000 * 1000, &error_abort);
    /* the units run behind the Mega's stk500v2 boot loader */
    object_property_set_bool(OBJECT(&s->mcu), "bootloader", true,
                             &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(&s->mcu), &error_abort);

    if (machine->firmware &&
        !avr_load_firmware(&s->mcu.cpu, machine, &s->mcu.flash,
                           machine->firmware)) {
        exit(1);
    }

    alsu_set_props(OBJECT(&s->mcu.adc), b->adc);

    /* I2C chips, as /machine/<type>-<addr> for qom-set */
    i2c = I2C_BUS(qdev_get_child_bus(DEVICE(&s->mcu.twi), "i2c"));
    for (const AlsuI2CChip *c = b->i2c; c->type; c++) {
        I2CSlave *dev = i2c_slave_new(c->type, c->addr);
        g_autofree char *name = g_strdup_printf("%s-%02x", c->type, c->addr);

        object_property_add_child(OBJECT(machine), name, OBJECT(dev));
        alsu_set_props(OBJECT(dev), c->props);
        i2c_slave_realize_and_unref(dev, i2c, &error_fatal);
    }

    alsu_attach_sd(s, b);
    alsu_attach_enc28j60(s, b);
    alsu_attach_ads8568(s, b);
}

static char *alsu_get_model(Object *obj, Error **errp)
{
    return g_strdup(ALSU_MACHINE(obj)->model);
}

static void alsu_set_model(Object *obj, const char *value, Error **errp)
{
    AlsuMachineState *s = ALSU_MACHINE(obj);

    g_free(s->model);
    s->model = g_strdup(value);
}

static void alsu_machine_instance_init(Object *obj)
{
    AlsuMachineClass *amc = ALSU_MACHINE_GET_CLASS(obj);

    ALSU_MACHINE(obj)->model = g_strdup(amc->boards[0].model);
}

static void alsu_machine_instance_finalize(Object *obj)
{
    g_free(ALSU_MACHINE(obj)->model);
}

static void alsu_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->init = alsu_machine_init;
    mc->default_cpus = 1;
    mc->min_cpus = mc->default_cpus;
    mc->max_cpus = mc->default_cpus;
    mc->no_floppy = 1;
    mc->no_cdrom = 1;
    mc->no_parallel = 1;
    mc->default_nic = TYPE_ENC28J60;

    object_class_property_add_str(oc, "model", alsu_get_model,
                                  alsu_set_model);
    object_class_property_set_description(oc, "model", "board model");
}

#define ALSU_UNIT(unit, desc_)                                          \
static void alsu_##unit##_class_init(ObjectClass *oc, const void *data) \
{                                                                       \
    MachineClass *mc = MACHINE_CLASS(oc);                               \
    AlsuMachineClass *amc = ALSU_MACHINE_CLASS(oc);                     \
                                                                        \
    mc->desc = desc_;                                                   \
    amc->boards = unit##_boards;                                        \
    amc->nboards = ARRAY_SIZE(unit##_boards);                           \
}

ALSU_UNIT(pdu, "ALS-U power distribution unit (ATmega2560)")
ALSU_UNIT(bpc, "ALS-U bipolar power converter (ATmega2560)")
ALSU_UNIT(mpci, "ALS-U MPCI (ATmega2560)")
ALSU_UNIT(qmux, "ALS-U QMUX (ATmega2560)")

static const TypeInfo alsu_machine_types[] = {
    {
        .name          = MACHINE_TYPE_NAME("alsu-pdu"),
        .parent        = TYPE_ALSU_MACHINE,
        .class_init    = alsu_pdu_class_init,
    }, {
        .name          = MACHINE_TYPE_NAME("alsu-bpc"),
        .parent        = TYPE_ALSU_MACHINE,
        .class_init    = alsu_bpc_class_init,
    }, {
        .name          = MACHINE_TYPE_NAME("alsu-mpci"),
        .parent        = TYPE_ALSU_MACHINE,
        .class_init    = alsu_mpci_class_init,
    }, {
        .name          = MACHINE_TYPE_NAME("alsu-qmux"),
        .parent        = TYPE_ALSU_MACHINE,
        .class_init    = alsu_qmux_class_init,
    }, {
        .name              = TYPE_ALSU_MACHINE,
        .parent            = TYPE_MACHINE,
        .instance_size     = sizeof(AlsuMachineState),
        .instance_init     = alsu_machine_instance_init,
        .instance_finalize = alsu_machine_instance_finalize,
        .class_size        = sizeof(AlsuMachineClass),
        .class_init        = alsu_machine_class_init,
        .abstract          = true,
    }
};

DEFINE_TYPES(alsu_machine_types)
