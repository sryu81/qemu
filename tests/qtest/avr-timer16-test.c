/*
 * QTest for the AVR 16-bit timer (ATmega2560 Timer1/3/4/5)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qobject/qdict.h"

#define DATA        0x800000
#define TIFR1       (DATA + 0x36)
#define TIFR3       (DATA + 0x38)
#define TIFR4       (DATA + 0x39)
#define TIMER1      (DATA + 0x80)
#define TIMER3      (DATA + 0x90)
#define TIMER4      (DATA + 0xa0)
#define TIMER5      (DATA + 0x120)

#define CRA     0x0
#define CRB     0x1
#define CNTL    0x4
#define CNTH    0x5
#define ICRL    0x6
#define ICRH    0x7
#define OCRAL   0x8
#define OCRBL   0xa
#define OCRCL   0xc

#define TOV     0x01
#define OCFA    0x02
#define OCFB    0x04
#define ICF     0x20

/* 16 MHz board clock */
#define NS_DIV1     62.5
#define NS_DIV8     500
#define NS_DIV64    4000

static void write16(QTestState *s, uint64_t addr, uint16_t val)
{
    qtest_writeb(s, addr + 1, val >> 8);    /* high byte first: TEMP */
    qtest_writeb(s, addr, val);
}

static uint16_t read16(QTestState *s, uint64_t addr)
{
    uint16_t lo = qtest_readb(s, addr);     /* low byte first */

    return lo | (qtest_readb(s, addr + 1) << 8);
}

static int64_t qom_int(QTestState *s, const char *path, const char *prop)
{
    QDict *r = qtest_qmp(s, "{ 'execute': 'qom-get', 'arguments': {"
                         " 'path': %s, 'property': %s } }", path, prop);
    int64_t v = qdict_get_int(r, "return");

    qobject_unref(r);
    return v;
}

/* MPCI: Timer3 CTC (mode 4), clk/8, OCR3A 499: 4 kHz OCF3A */
static void test_ctc(void)
{
    QTestState *s = qtest_init("-machine arduino-mega-2560-v3");

    write16(s, TIMER3 + OCRAL, 499);
    qtest_writeb(s, TIMER3 + CRB, 0x0a);
    qtest_clock_step(s, 498 * NS_DIV8);
    g_assert_cmpuint(read16(s, TIMER3 + CNTL), ==, 498);
    g_assert_cmpuint(qtest_readb(s, TIFR3) & OCFA, ==, 0);
    qtest_clock_step(s, NS_DIV8);           /* TCNT3 = OCR3A: match */
    g_assert_cmpuint(qtest_readb(s, TIFR3) & OCFA, ==, OCFA);
    qtest_clock_step(s, 2 * NS_DIV8);       /* cleared to 0 after TOP */
    g_assert_cmpuint(read16(s, TIMER3 + CNTL), ==, 1);
    g_assert_cmpuint(qtest_readb(s, TIFR3) & TOV, ==, 0);
    qtest_writeb(s, TIFR3, OCFA);
    g_assert_cmpuint(qtest_readb(s, TIFR3) & OCFA, ==, 0);
    qtest_quit(s);
}

/* MPCI: Timer1 fast PWM mode 14, ICR1 2499, clk/64: 100 Hz on OC1B/C */
static void test_fast_pwm_icr(void)
{
    QTestState *s = qtest_init("-machine arduino-mega-2560-v3");

    qtest_writeb(s, TIMER1 + CRA, 0x20 | 0x08 | 0x02);    /* COM1B1 COM1C1 */
    qtest_writeb(s, TIMER1 + CRB, 0x18 | 0x03);
    write16(s, TIMER1 + ICRL, 2499);
    write16(s, TIMER1 + OCRBL, 1250);
    write16(s, TIMER1 + OCRCL, 1250);
    g_assert_cmpuint(read16(s, TIMER1 + ICRL), ==, 2499);

    g_assert_cmpint(qom_int(s, "/machine/mcu/timer1", "period-ns"), ==,
                    10000000);
    g_assert_cmpint(qom_int(s, "/machine/mcu/timer1", "oc-a"), ==, -1);
    g_assert_cmpint(qom_int(s, "/machine/mcu/timer1", "oc-b"), ==, 500400);
    g_assert_cmpint(qom_int(s, "/machine/mcu/timer1", "oc-c"), ==, 500400);

    /* TOV at TOP -> BOTTOM, ICF at TOP */
    qtest_clock_step(s, 2499 * NS_DIV64);
    g_assert_cmpuint(qtest_readb(s, TIFR1) & (TOV | ICF), ==, ICF);
    qtest_clock_step(s, NS_DIV64);
    g_assert_cmpuint(qtest_readb(s, TIFR1) & TOV, ==, TOV);
    g_assert_cmpuint(read16(s, TIMER1 + CNTL), ==, 0);

    /* firmware gates the output by clearing COM1B1 */
    qtest_writeb(s, TIMER1 + CRA, 0x08 | 0x02);
    g_assert_cmpint(qom_int(s, "/machine/mcu/timer1", "oc-b"), ==, -1);
    qtest_quit(s);
}

/* BPC: Timer4 phase correct mode 10, ICR4 320, clk/1: 25 kHz */
static void test_phase_correct_icr(void)
{
    QTestState *s = qtest_init("-machine arduino-mega-2560-v3");

    qtest_writeb(s, TIMER4 + CRA, 0xa8 | 0x02);  /* COM4A1 B1 C1, WGM41 */
    qtest_writeb(s, TIMER4 + CRB, 0x10 | 0x01);
    write16(s, TIMER4 + ICRL, 320);
    write16(s, TIMER4 + OCRAL, 160);
    write16(s, TIMER4 + OCRBL, 80);
    write16(s, TIMER4 + OCRCL, 0);
    g_assert_cmpint(qom_int(s, "/machine/mcu/timer4", "period-ns"), ==,
                    40000);
    g_assert_cmpint(qom_int(s, "/machine/mcu/timer4", "oc-a"), ==, 500000);
    g_assert_cmpint(qom_int(s, "/machine/mcu/timer4", "oc-b"), ==, 250000);
    g_assert_cmpint(qom_int(s, "/machine/mcu/timer4", "oc-c"), ==, 0);

    /* up to 320, then down: TCNT 300 again at tick 340 */
    qtest_clock_step(s, 340 * NS_DIV1);
    g_assert_cmpuint(read16(s, TIMER4 + CNTL), ==, 300);
    g_assert_cmpuint(qtest_readb(s, TIFR4) & (ICF | OCFA | OCFB | TOV), ==,
                     ICF | OCFA | OCFB);
    qtest_clock_step(s, 300 * NS_DIV1);     /* BOTTOM */
    g_assert_cmpuint(qtest_readb(s, TIFR4) & TOV, ==, TOV);
    qtest_quit(s);
}

/* PDU: analogWrite(44, 127) on Timer5 OC5C, Arduino's mode 1, clk/64 */
static void test_analog_write(void)
{
    QTestState *s = qtest_init("-machine arduino-mega-2560-v3");

    qtest_writeb(s, TIMER5 + CRB, 0x03);    /* init(): clk/64 */
    qtest_writeb(s, TIMER5 + CRA, 0x01);    /* init(): mode 1 */
    write16(s, TIMER5 + OCRCL, 127);
    qtest_writeb(s, TIMER5 + CRA, 0x01 | 0x08);  /* COM5C1 */
    g_assert_cmpint(qom_int(s, "/machine/mcu/timer5", "period-ns"), ==,
                    2040000);   /* 490 Hz */
    g_assert_cmpint(qom_int(s, "/machine/mcu/timer5", "oc-c"), ==, 498039);
    /* inverting */
    qtest_writeb(s, TIMER5 + CRA, 0x01 | 0x0c);
    g_assert_cmpint(qom_int(s, "/machine/mcu/timer5", "oc-c"), ==, 501961);
    qtest_quit(s);
}

/* 16-bit access goes through TEMP: high byte written first, read last */
static void test_temp(void)
{
    QTestState *s = qtest_init("-machine arduino-mega-2560-v3");

    write16(s, TIMER1 + CNTL, 0x1234);
    g_assert_cmpuint(read16(s, TIMER1 + CNTL), ==, 0x1234);
    /* a lone high byte write does not reach the register */
    qtest_writeb(s, TIMER1 + OCRAL + 1, 0x55);
    g_assert_cmpuint(read16(s, TIMER1 + OCRAL), ==, 0);
    qtest_writeb(s, TIMER1 + OCRAL, 0x66);
    g_assert_cmpuint(read16(s, TIMER1 + OCRAL), ==, 0x5566);
    qtest_quit(s);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/timer16/ctc", test_ctc);
    qtest_add_func("/timer16/fast-pwm-icr", test_fast_pwm_icr);
    qtest_add_func("/timer16/phase-correct-icr", test_phase_correct_icr);
    qtest_add_func("/timer16/analog-write", test_analog_write);
    qtest_add_func("/timer16/temp", test_temp);
    return g_test_run();
}
