/*
 * ALS-U Arduino Mega 2560 boards: PDU, BPC, MPCI, QMUX
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * One machine type per unit. The MCU is created as on the Arduino Mega
 * 2560; the board around it (I2C chips, the SD card and its chip select)
 * comes from a table with one row per board model, selected with
 * -M alsu-<unit>,model=<model>. The SD card image is -drive if=sd.
 *
 * Board circuits (step 10): fixed connections from an MCU output to an MCU
 * input (a module's power-good following its inhibit, a contactor's aux
 * contact following its relay) are "alsu-wire" devices,
 * /machine/wire-<name>; inputs driven from outside the board start at the
 * levels of a unit at rest. Pulse-train commands (the PSC's ON1, the
 * PDU's rear-panel commands) come from "alsu-pulse" sources,
 * /machine/pulse-<name>, idle until given a frequency; level commands
 * (the PSC's RESET) from "alsu-cmd" sources, /machine/cmd-<name>, low
 * until set. At run time: qom-set /machine/wire-<name> force 0|1|-1,
 * /machine/pulse-<name> freq-hz <n>|0, /machine/cmd-<name> level
 * true|false or press-ms <n>, /machine/mcu/gpio-<port> pin<n> true|false.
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
#include "qapi/visitor.h"
#include "hw/core/irq.h"
#include "hw/core/split-irq.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"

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

/* A fixed circuit from MCU output pin to MCU input pin */
typedef struct AlsuWireDef {
    const char *name;              /* NULL ends the list */
    AlsuPin from;
    AlsuPin to;
    bool invert;
    const char *chip;              /* also drives gpio "enable" of chip */
    uint8_t line;
} AlsuWireDef;

#define ALSU_WIRES_MAX 8

/* A pulse-train source into MCU input pin */
typedef struct AlsuPulseDef {
    const char *name;              /* NULL ends the list */
    AlsuPin to;
} AlsuPulseDef;

#define ALSU_PULSES_MAX 4

/* A command level from outside the board into MCU input pin */
typedef struct AlsuCmdDef {
    const char *name;              /* NULL ends the list */
    AlsuPin to;
} AlsuCmdDef;

#define ALSU_CMDS_MAX 8

typedef struct AlsuBoard {
    const char *model;             /* the -M alsu-<unit>,model= value */
    AlsuPin sd_cs;                 /* SD card chip select */
    AlsuPin enc_cs;                /* ENC28J60 chip select */
    AlsuI2CChip i2c[ALSU_I2C_MAX]; /* ends at the first { NULL } */
    const char *adc;               /* ADC input voltages, "ch<n>-mv=..." */
    AlsuAds8568 ads8568[ALSU_ADS8568_MAX];
    AlsuWireDef wires[ALSU_WIRES_MAX];
    AlsuPin wires_clk;             /* clock of the wires' latches; 0: none */
    AlsuPulseDef pulses[ALSU_PULSES_MAX];
    AlsuCmdDef cmds[ALSU_CMDS_MAX];
    bool hwwdt;                    /* external watchdog: OC5C in, PD7 out */
    const char *inputs;            /* external inputs at rest, "A3=1,..." */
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
 * alsu-wire: out = in (or !in with "invert"), unless "force" is 0 or 1.
 * "force" and "level" (the output) are run-time properties; "rises" counts
 * how often the output went high since power-up.
 *
 * With "clocked", in is a D flip-flop that takes the input pin at the
 * rising edge of gpio input "clk". It powers up high and keeps its state
 * over a system reset, which is a reset of the MCU, not a power cycle.
 */
#define TYPE_ALSU_WIRE "alsu-wire"
OBJECT_DECLARE_SIMPLE_TYPE(AlsuWireState, ALSU_WIRE)

struct AlsuWireState {
    SysBusDevice parent_obj;

    qemu_irq out[2];            /* to an MCU input, and optionally a chip */
    bool in;                    /* the pin, or the flip-flop's state */
    bool pin;
    bool clk;
    bool clocked;
    bool invert;
    int32_t force;              /* -1: follow the input */
    bool last;                  /* the level driven */
    uint32_t rises;
};

static void alsu_wire_drive(AlsuWireState *w);

static bool alsu_wire_level(AlsuWireState *w)
{
    return w->force >= 0 ? w->force : w->in ^ w->invert;
}

static void alsu_wire_in(void *opaque, int n, int level)
{
    AlsuWireState *w = opaque;

    w->pin = level;
    if (!w->clocked) {
        w->in = w->pin;
        alsu_wire_drive(w);
    }
}

static void alsu_wire_clk(void *opaque, int n, int level)
{
    AlsuWireState *w = opaque;
    bool rising = level && !w->clk;

    w->clk = level;
    if (w->clocked && rising) {
        w->in = w->pin;
        alsu_wire_drive(w);
    }
}

static void alsu_wire_get_force(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    visit_type_int32(v, name, &ALSU_WIRE(obj)->force, errp);
}

static void alsu_wire_set_force(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    AlsuWireState *w = ALSU_WIRE(obj);
    int32_t force;

    if (!visit_type_int32(v, name, &force, errp)) {
        return;
    }
    if (force < -1 || force > 1) {
        error_setg(errp, "force: -1 (follow), 0 or 1");
        return;
    }
    w->force = force;
    alsu_wire_drive(w);
}

static void alsu_wire_drive(AlsuWireState *w)
{
    bool level = alsu_wire_level(w);

    if (level && !w->last) {
        w->rises++;
    }
    w->last = level;
    qemu_set_irq(w->out[0], level);
    qemu_set_irq(w->out[1], level);
}

static bool alsu_wire_get_level(Object *obj, Error **errp)
{
    return alsu_wire_level(ALSU_WIRE(obj));
}

/* MCU pins are inputs, low, after reset: drive the input's level */
static void alsu_wire_reset(DeviceState *dev)
{
    AlsuWireState *w = ALSU_WIRE(dev);

    w->pin = false;
    w->clk = false;
    if (!w->clocked) {
        w->in = false;
    }
    alsu_wire_drive(w);
}

static void alsu_wire_realize(DeviceState *dev, Error **errp)
{
    AlsuWireState *w = ALSU_WIRE(dev);

    w->in = w->clocked;         /* power-up */
}

static void alsu_wire_init(Object *obj)
{
    AlsuWireState *w = ALSU_WIRE(obj);

    w->force = -1;
    qdev_init_gpio_in(DEVICE(obj), alsu_wire_in, 1);
    qdev_init_gpio_in_named(DEVICE(obj), alsu_wire_clk, "clk", 1);
    qdev_init_gpio_out(DEVICE(obj), w->out, 2);
    object_property_add(obj, "force", "int32", alsu_wire_get_force,
                        alsu_wire_set_force, NULL, NULL);
    object_property_add_bool(obj, "level", alsu_wire_get_level, NULL);
    object_property_add_uint32_ptr(obj, "rises", &w->rises,
                                   OBJ_PROP_FLAG_READ);
}

static const VMStateDescription vmstate_alsu_wire = {
    .name = TYPE_ALSU_WIRE,
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(in, AlsuWireState),
        VMSTATE_BOOL(pin, AlsuWireState),
        VMSTATE_BOOL(clk, AlsuWireState),
        VMSTATE_INT32(force, AlsuWireState),
        VMSTATE_BOOL(last, AlsuWireState),
        VMSTATE_UINT32(rises, AlsuWireState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property alsu_wire_properties[] = {
    DEFINE_PROP_BOOL("invert", AlsuWireState, invert, false),
    DEFINE_PROP_BOOL("clocked", AlsuWireState, clocked, false),
};

static void alsu_wire_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, alsu_wire_reset);
    dc->realize = alsu_wire_realize;
    dc->vmsd = &vmstate_alsu_wire;
    device_class_set_props(dc, alsu_wire_properties);
}

/*
 * alsu-pulse: a square wave at "freq-hz" (run-time; 0: idle low), as the
 * PSC sends ON commands.
 */
#define TYPE_ALSU_PULSE "alsu-pulse"
OBJECT_DECLARE_SIMPLE_TYPE(AlsuPulseState, ALSU_PULSE)

struct AlsuPulseState {
    SysBusDevice parent_obj;

    qemu_irq out;
    QEMUTimer *timer;
    uint32_t freq_hz;
    bool level;
};

static void alsu_pulse_tick(void *opaque)
{
    AlsuPulseState *p = opaque;

    if (!p->freq_hz) {
        p->level = false;
        qemu_set_irq(p->out, 0);
        return;
    }
    p->level = !p->level;
    qemu_set_irq(p->out, p->level);
    timer_mod(p->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              NANOSECONDS_PER_SECOND / 2 / p->freq_hz);
}

static void alsu_pulse_get_freq(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &ALSU_PULSE(obj)->freq_hz, errp);
}

static void alsu_pulse_set_freq(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    AlsuPulseState *p = ALSU_PULSE(obj);
    uint32_t freq;

    if (!visit_type_uint32(v, name, &freq, errp)) {
        return;
    }
    if (freq > 100000) {
        error_setg(errp, "freq-hz: at most 100000");
        return;
    }
    p->freq_hz = freq;
    if (p->timer) {
        alsu_pulse_tick(p);
    }
}

static void alsu_pulse_reset(DeviceState *dev)
{
    AlsuPulseState *p = ALSU_PULSE(dev);

    p->level = true;            /* the first tick starts low */
    alsu_pulse_tick(p);
}

static void alsu_pulse_realize(DeviceState *dev, Error **errp)
{
    AlsuPulseState *p = ALSU_PULSE(dev);

    p->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, alsu_pulse_tick, p);
}

static void alsu_pulse_init(Object *obj)
{
    AlsuPulseState *p = ALSU_PULSE(obj);

    qdev_init_gpio_out(DEVICE(obj), &p->out, 1);
    object_property_add(obj, "freq-hz", "uint32", alsu_pulse_get_freq,
                        alsu_pulse_set_freq, NULL, NULL);
}

static const VMStateDescription vmstate_alsu_pulse = {
    .name = TYPE_ALSU_PULSE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(freq_hz, AlsuPulseState),
        VMSTATE_BOOL(level, AlsuPulseState),
        VMSTATE_TIMER_PTR(timer, AlsuPulseState),
        VMSTATE_END_OF_LIST()
    }
};

static void alsu_pulse_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, alsu_pulse_reset);
    dc->realize = alsu_pulse_realize;
    dc->vmsd = &vmstate_alsu_pulse;
}

/*
 * alsu-cmd: a command level from outside the board (the PSC's RESET).
 * "level" sets it; writing "press-ms" makes it high for that long, in
 * firmware (virtual) time, then low. Low at power-up; a system reset does
 * not change it, as the PSC is not on the board.
 */
#define TYPE_ALSU_CMD "alsu-cmd"
OBJECT_DECLARE_SIMPLE_TYPE(AlsuCmdState, ALSU_CMD)

struct AlsuCmdState {
    SysBusDevice parent_obj;

    qemu_irq out;
    QEMUTimer *timer;           /* running: the end of a press */
    bool level;
};

static void alsu_cmd_release(void *opaque)
{
    AlsuCmdState *c = opaque;

    c->level = false;
    qemu_set_irq(c->out, 0);
}

static bool alsu_cmd_get_level(Object *obj, Error **errp)
{
    return ALSU_CMD(obj)->level;
}

static void alsu_cmd_set_level(Object *obj, bool level, Error **errp)
{
    AlsuCmdState *c = ALSU_CMD(obj);

    timer_del(c->timer);
    c->level = level;
    qemu_set_irq(c->out, level);
}

/* press-ms reads as the time left */
static void alsu_cmd_get_press(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    AlsuCmdState *c = ALSU_CMD(obj);
    uint32_t ms = 0;

    if (timer_pending(c->timer)) {
        int64_t left = timer_expire_time_ns(c->timer) -
                       qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

        ms = left > 0 ? DIV_ROUND_UP(left, SCALE_MS) : 0;
    }
    visit_type_uint32(v, name, &ms, errp);
}

static void alsu_cmd_set_press(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    AlsuCmdState *c = ALSU_CMD(obj);
    uint32_t ms;

    if (!visit_type_uint32(v, name, &ms, errp)) {
        return;
    }
    if (!ms) {
        error_setg(errp, "press-ms: at least 1");
        return;
    }
    c->level = true;
    qemu_set_irq(c->out, 1);
    timer_mod(c->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (int64_t)ms * SCALE_MS);
}

static void alsu_cmd_reset(DeviceState *dev)
{
    AlsuCmdState *c = ALSU_CMD(dev);

    qemu_set_irq(c->out, c->level);
}

static void alsu_cmd_init(Object *obj)
{
    AlsuCmdState *c = ALSU_CMD(obj);

    c->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, alsu_cmd_release, c);
    qdev_init_gpio_out(DEVICE(obj), &c->out, 1);
    object_property_add_bool(obj, "level", alsu_cmd_get_level,
                             alsu_cmd_set_level);
    object_property_add(obj, "press-ms", "uint32", alsu_cmd_get_press,
                        alsu_cmd_set_press, NULL, NULL);
}

static void alsu_cmd_finalize(Object *obj)
{
    timer_free(ALSU_CMD(obj)->timer);
}

static const VMStateDescription vmstate_alsu_cmd = {
    .name = TYPE_ALSU_CMD,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(level, AlsuCmdState),
        VMSTATE_TIMER_PTR(timer, AlsuCmdState),
        VMSTATE_END_OF_LIST()
    }
};

static void alsu_cmd_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, alsu_cmd_reset);
    dc->vmsd = &vmstate_alsu_cmd;
}

/*
 * alsu-hwwdt: the PDU's external watchdog. Its clock is a PWM output of
 * the MCU ("timer", "output": the OCnx waveform property of the timer);
 * when the waveform stops (duty not between 0 and 100 %) for
 * "timeout-ms", the timeout output goes low (active low) until the clock
 * runs again. "force" 0/1 overrides it.
 */
#define TYPE_ALSU_HWWDT "alsu-hwwdt"
OBJECT_DECLARE_SIMPLE_TYPE(AlsuHwWdtState, ALSU_HWWDT)

#define HWWDT_POLL_NS (10 * SCALE_MS)

struct AlsuHwWdtState {
    SysBusDevice parent_obj;

    qemu_irq out;
    QEMUTimer *timer;
    Object *clock;
    char *output;
    uint32_t timeout_ms;
    uint32_t stopped_ms;
    int32_t force;
    uint32_t trips;
};

static bool alsu_hwwdt_ok(AlsuHwWdtState *w)
{
    return w->force >= 0 ? w->force : w->stopped_ms < w->timeout_ms;
}

static void alsu_hwwdt_poll(void *opaque)
{
    AlsuHwWdtState *w = opaque;
    int64_t duty = object_property_get_int(w->clock, w->output, NULL);
    bool was_ok = alsu_hwwdt_ok(w);

    if (duty > 0 && duty < 1000000) {
        w->stopped_ms = 0;
    } else if (w->stopped_ms < w->timeout_ms) {
        w->stopped_ms += HWWDT_POLL_NS / SCALE_MS;
    }
    if (was_ok && !alsu_hwwdt_ok(w)) {
        w->trips++;
    }
    qemu_set_irq(w->out, alsu_hwwdt_ok(w));
    timer_mod(w->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + HWWDT_POLL_NS);
}

static void alsu_hwwdt_get_force(Object *obj, Visitor *v, const char *name,
                                 void *opaque, Error **errp)
{
    visit_type_int32(v, name, &ALSU_HWWDT(obj)->force, errp);
}

static void alsu_hwwdt_set_force(Object *obj, Visitor *v, const char *name,
                                 void *opaque, Error **errp)
{
    AlsuHwWdtState *w = ALSU_HWWDT(obj);
    int32_t force;

    if (!visit_type_int32(v, name, &force, errp)) {
        return;
    }
    if (force < -1 || force > 1) {
        error_setg(errp, "force: -1 (follow the clock), 0 or 1");
        return;
    }
    w->force = force;
    qemu_set_irq(w->out, alsu_hwwdt_ok(w));
}

static bool alsu_hwwdt_get_level(Object *obj, Error **errp)
{
    return alsu_hwwdt_ok(ALSU_HWWDT(obj));
}

/* The clock starts with the firmware: count from reset */
static void alsu_hwwdt_reset(DeviceState *dev)
{
    AlsuHwWdtState *w = ALSU_HWWDT(dev);

    w->stopped_ms = 0;
    qemu_set_irq(w->out, alsu_hwwdt_ok(w));
    timer_mod(w->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + HWWDT_POLL_NS);
}

static void alsu_hwwdt_realize(DeviceState *dev, Error **errp)
{
    AlsuHwWdtState *w = ALSU_HWWDT(dev);

    if (!w->clock || !w->output) {
        error_setg(errp, "alsu-hwwdt: clock and output must be set");
        return;
    }
    w->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, alsu_hwwdt_poll, w);
}

static void alsu_hwwdt_init(Object *obj)
{
    AlsuHwWdtState *w = ALSU_HWWDT(obj);

    w->force = -1;
    qdev_init_gpio_out(DEVICE(obj), &w->out, 1);
    object_property_add(obj, "force", "int32", alsu_hwwdt_get_force,
                        alsu_hwwdt_set_force, NULL, NULL);
    object_property_add_bool(obj, "level", alsu_hwwdt_get_level, NULL);
    object_property_add_uint32_ptr(obj, "trips", &w->trips,
                                   OBJ_PROP_FLAG_READ);
}

static const VMStateDescription vmstate_alsu_hwwdt = {
    .name = TYPE_ALSU_HWWDT,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(stopped_ms, AlsuHwWdtState),
        VMSTATE_INT32(force, AlsuHwWdtState),
        VMSTATE_UINT32(trips, AlsuHwWdtState),
        VMSTATE_TIMER_PTR(timer, AlsuHwWdtState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property alsu_hwwdt_properties[] = {
    DEFINE_PROP_LINK("clock", AlsuHwWdtState, clock, TYPE_OBJECT, Object *),
    DEFINE_PROP_STRING("output", AlsuHwWdtState, output),
    DEFINE_PROP_UINT32("timeout-ms", AlsuHwWdtState, timeout_ms, 1600),
};

static void alsu_hwwdt_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    device_class_set_legacy_reset(dc, alsu_hwwdt_reset);
    dc->realize = alsu_hwwdt_realize;
    dc->vmsd = &vmstate_alsu_hwwdt;
    device_class_set_props(dc, alsu_hwwdt_properties);
}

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
      .adc = "ch9-mv=900",         /* rear temperature, about 25 C */
      /* relay CHn high closes contactor Kn; its aux contact reads low */
      .wires = {
        { "aux1", { 'L', 0 }, { 'A', 7 }, true },
        { "aux2", { 'G', 4 }, { 'G', 2 }, true },
        { "aux3", { 'G', 3 }, { 'J', 6 }, true },
        { "aux4", { 'H', 7 }, { 'J', 5 }, true },
      },
      /* rear-panel pulse commands CMD2RP 1-4 */
      .pulses = {
        { "cmd2rp1", { 'H', 5 } }, { "cmd2rp2", { 'H', 4 } },
        { "cmd2rp3", { 'H', 3 } }, { "cmd2rp4", { 'H', 2 } },
      },
      .hwwdt = true,
      /* 3-phase monitors 1-4 good, front-panel permits CMD1 1-4 on (high) */
      .inputs = "A3=1,A4=1,A5=1,A6=1,E5=1,E4=1,E3=1,G5=1" },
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
/*
 * DC module n is good (high) while its inhibit is low; it is also the PSU
 * page the firmware pairs with it (mod1 page 4 .. mod4 page 1). The
 * inhibits go through flip-flops clocked by flipclk ("sts_mod[] show state
 * of flip flops"), which the main loop raises after it has set them: a cold
 * start is inhibited, and modules stay on over a reset of the MCU. The
 * edge and the power-up state are read off the firmware, not a schematic.
 */
#define BPC_4MOD_WIRES { \
        { "pgood1", { 'C', 7 }, { 'C', 5 }, true, "pmbus-psu-50", 4 }, \
        { "pgood2", { 'C', 4 }, { 'C', 2 }, true, "pmbus-psu-50", 3 }, \
        { "pgood3", { 'L', 5 }, { 'L', 3 }, true, "pmbus-psu-50", 2 }, \
        { "pgood4", { 'L', 2 }, { 'L', 0 }, true, "pmbus-psu-50", 1 }, \
    }
static const AlsuBoard bpc_boards[] = {
    { .model = "6201", .sd_cs = { 'H', 1 }, .enc_cs = { 'B', 0 },
      .i2c = { BPC_DS2482, { "pmbus-psu", 0x50, BPC_PSU } },
      .adc = BPC_ADC, .wires = BPC_4MOD_WIRES, .wires_clk = { 'H', 6 },
      /* PSC ON1 pulse trains */
      .pulses = { { "on1-ch1", { 'A', 0 } }, { "on1-ch2", { 'C', 1 } } },
      /* PSC levels; the firmwares never read the spares */
      .cmds = {
        { "reset-ch1", { 'A', 3 } }, { "spare-ch1", { 'A', 2 } },
        { "reset-ch2", { 'G', 2 } }, { "spare-ch2", { 'D', 7 } },
      } },
    { .model = "6101", .sd_cs = { 'H', 1 }, .enc_cs = { 'B', 0 },
      .i2c = { BPC_DS2482, { "pmbus-psu", 0x50, BPC_PSU },
               { "pmbus-psu", 0x51, BPC_PSU } },
      .adc = BPC_ADC,
      .wires = {
        /* mod8..5: 0x50 pages 4..1, mod4..1: 0x51 pages 4..1 */
        { "pgood1", { 'J', 0 }, { 'C', 7 }, true, "pmbus-psu-51", 1 },
        { "pgood2", { 'C', 6 }, { 'C', 5 }, true, "pmbus-psu-51", 2 },
        { "pgood3", { 'C', 4 }, { 'C', 3 }, true, "pmbus-psu-51", 3 },
        { "pgood4", { 'C', 2 }, { 'C', 1 }, true, "pmbus-psu-51", 4 },
        { "pgood5", { 'C', 0 }, { 'G', 1 }, true, "pmbus-psu-50", 1 },
        { "pgood6", { 'G', 0 }, { 'D', 7 }, true, "pmbus-psu-50", 2 },
        { "pgood7", { 'D', 6 }, { 'D', 5 }, true, "pmbus-psu-50", 3 },
        { "pgood8", { 'D', 4 }, { 'D', 3 }, true, "pmbus-psu-50", 4 },
      },
      .wires_clk = { 'J', 7 },
      .pulses = { { "on1-ch1", { 'D', 2 } } },
      .cmds = {
        { "reset-ch1", { 'L', 7 } }, { "spare-ch1", { 'L', 6 } },
      } },
    { .model = "6402", .sd_cs = { 'H', 1 }, .enc_cs = { 'B', 0 },
      .i2c = { BPC_DS2482, { "pmbus-psu", 0x50, BPC_PSU } },
      .adc = BPC_ADC, .wires = BPC_4MOD_WIRES, .wires_clk = { 'H', 6 },
      .pulses = {
        { "on1-ch1", { 'A', 0 } }, { "on1-ch2", { 'E', 2 } },
        { "on1-ch3", { 'C', 1 } }, { "on1-ch4", { 'J', 6 } },
      },
      .cmds = {
        { "reset-ch1", { 'A', 3 } }, { "spare-ch1", { 'A', 2 } },
        { "reset-ch2", { 'E', 6 } }, { "spare-ch2", { 'E', 7 } },
        { "reset-ch3", { 'G', 2 } }, { "spare-ch3", { 'D', 7 } },
        { "reset-ch4", { 'J', 5 } }, { "spare-ch4", { 'J', 4 } },
      } },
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
      },
      /* PSC ON1 / ON2 pulse trains (100 Hz) */
      .pulses = { { "on1", { 'L', 0 } }, { "on2", { 'L', 1 } } },
      /* converters 1-4 PSOK; PSC RESET idle (low) */
      .inputs = "K0=1,K1=1,K2=1,K3=1,L2=0" },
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

/* Board circuits, as /machine/wire-<name> */
static void alsu_attach_wires(AlsuMachineState *s, const AlsuBoard *b)
{
    DeviceState *clk = NULL;

    if (b->wires_clk.port) {
        clk = qdev_new(TYPE_SPLIT_IRQ);
        object_property_add_child(OBJECT(s), "wires-clk", OBJECT(clk));
        qdev_prop_set_uint16(clk, "num-lines", ALSU_WIRES_MAX);
        qdev_realize_and_unref(clk, NULL, &error_fatal);
        alsu_connect_pin(s, b->wires_clk, qdev_get_gpio_in(clk, 0));
    }
    for (int i = 0; i < ALSU_WIRES_MAX && b->wires[i].name; i++) {
        const AlsuWireDef *d = &b->wires[i];
        DeviceState *w = qdev_new(TYPE_ALSU_WIRE);
        g_autofree char *name = g_strdup_printf("wire-%s", d->name);

        object_property_add_child(OBJECT(s), name, OBJECT(w));
        qdev_prop_set_bit(w, "invert", d->invert);
        qdev_prop_set_bit(w, "clocked", clk != NULL);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(w), &error_fatal);
        alsu_connect_pin(s, d->from, qdev_get_gpio_in(w, 0));
        if (clk) {
            qdev_connect_gpio_out(clk, i,
                                  qdev_get_gpio_in_named(w, "clk", 0));
        }
        qdev_connect_gpio_out(w, 0,
            qdev_get_gpio_in(DEVICE(&s->mcu.gpio[d->to.port - 'A']),
                             d->to.bit));
        if (d->chip) {
            Object *chip = object_resolve_path_component(OBJECT(s), d->chip);

            if (!chip) {
                error_report("alsu: wire %s: no chip %s", d->name, d->chip);
                exit(1);
            }
            qdev_connect_gpio_out(w, 1,
                qdev_get_gpio_in_named(DEVICE(chip), "enable", d->line));
        }
    }
}

/* Pulse-train sources, as /machine/pulse-<name> */
static void alsu_attach_pulses(AlsuMachineState *s, const AlsuBoard *b)
{
    for (int i = 0; i < ALSU_PULSES_MAX && b->pulses[i].name; i++) {
        const AlsuPulseDef *d = &b->pulses[i];
        DeviceState *p = qdev_new(TYPE_ALSU_PULSE);
        g_autofree char *name = g_strdup_printf("pulse-%s", d->name);

        object_property_add_child(OBJECT(s), name, OBJECT(p));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(p), &error_fatal);
        qdev_connect_gpio_out(p, 0,
            qdev_get_gpio_in(DEVICE(&s->mcu.gpio[d->to.port - 'A']),
                             d->to.bit));
    }
}

/* Command levels, as /machine/cmd-<name> */
static void alsu_attach_cmds(AlsuMachineState *s, const AlsuBoard *b)
{
    for (int i = 0; i < ALSU_CMDS_MAX && b->cmds[i].name; i++) {
        const AlsuCmdDef *d = &b->cmds[i];
        DeviceState *c = qdev_new(TYPE_ALSU_CMD);
        g_autofree char *name = g_strdup_printf("cmd-%s", d->name);

        object_property_add_child(OBJECT(s), name, OBJECT(c));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(c), &error_fatal);
        qdev_connect_gpio_out(c, 0,
            qdev_get_gpio_in(DEVICE(&s->mcu.gpio[d->to.port - 'A']),
                             d->to.bit));
    }
}

/* The PDU's external watchdog, /machine/hwwdt: OC5C (PL5) in, PD7 out */
static void alsu_attach_hwwdt(AlsuMachineState *s, const AlsuBoard *b)
{
    DeviceState *w;

    if (!b->hwwdt) {
        return;
    }
    w = qdev_new(TYPE_ALSU_HWWDT);
    object_property_add_child(OBJECT(s), "hwwdt", OBJECT(w));
    object_property_set_link(OBJECT(w), "clock",
                             OBJECT(&s->mcu.timer[5]), &error_abort);
    qdev_prop_set_string(w, "output", "oc-c");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(w), &error_fatal);
    qdev_connect_gpio_out(w, 0,
                          qdev_get_gpio_in(DEVICE(&s->mcu.gpio['D' - 'A']), 7));
}

/* External inputs at rest: "A3=1,D7=0,..." (port letter, bit, level) */
static void alsu_set_inputs(AlsuMachineState *s, const char *inputs)
{
    g_auto(GStrv) list = g_strsplit(inputs ? inputs : "", ",", -1);

    for (char **p = list; *p && **p; p++) {
        char port;
        unsigned bit, level;
        g_autofree char *pin = NULL;

        if (sscanf(*p, "%c%u=%u", &port, &bit, &level) != 3 ||
            port < 'A' || port > 'L' || bit > 7) {
            error_report("alsu: bad input '%s'", *p);
            exit(1);
        }
        pin = g_strdup_printf("pin%u", bit);
        object_property_set_bool(OBJECT(&s->mcu.gpio[port - 'A']), pin,
                                 level, &error_fatal);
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
    alsu_attach_wires(s, b);
    alsu_attach_pulses(s, b);
    alsu_attach_cmds(s, b);
    alsu_attach_hwwdt(s, b);
    alsu_set_inputs(s, b->inputs);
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
        .name          = TYPE_ALSU_HWWDT,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(AlsuHwWdtState),
        .instance_init = alsu_hwwdt_init,
        .class_init    = alsu_hwwdt_class_init,
    }, {
        .name          = TYPE_ALSU_CMD,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(AlsuCmdState),
        .instance_init = alsu_cmd_init,
        .instance_finalize = alsu_cmd_finalize,
        .class_init    = alsu_cmd_class_init,
    }, {
        .name          = TYPE_ALSU_PULSE,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(AlsuPulseState),
        .instance_init = alsu_pulse_init,
        .class_init    = alsu_pulse_class_init,
    }, {
        .name          = TYPE_ALSU_WIRE,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(AlsuWireState),
        .instance_init = alsu_wire_init,
        .class_init    = alsu_wire_class_init,
    }, {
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
