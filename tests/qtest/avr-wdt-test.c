/*
 * QTest for the AVR watchdog (ATmega2560 WDTCSR, MCUSR)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qobject/qdict.h"

#define DATA        0x800000
#define MCUSR       (DATA + 0x54)
#define WDTCSR      (DATA + 0x60)

#define PORF        0x01
#define WDRF        0x08

#define WDE         0x08
#define WDCE        0x10
#define WDIE        0x40
#define WDIF        0x80
#define WDTO_2S     0x07

#define MS          (1000 * 1000LL)

static uint32_t resets(QTestState *s)
{
    QDict *r = qtest_qmp(s, "{ 'execute': 'qom-get', 'arguments': {"
                         " 'path': '/machine/mcu/wdt',"
                         " 'property': 'resets' } }");
    uint32_t n = qdict_get_int(r, "return");

    qobject_unref(r);
    return n;
}

static void wdr(QTestState *s)
{
    qtest_set_irq_in(s, "/machine/mcu/wdt", "wdr", 0, 1);
}

/* avr-libc wdt_enable() / wdt_disable() */
static void wdt_set(QTestState *s, uint8_t val)
{
    qtest_writeb(s, WDTCSR, WDCE | WDE);
    qtest_writeb(s, WDTCSR, val);
}

static void test_reset(void)
{
    QTestState *s = qtest_init("-machine arduino-mega-2560-v3");

    g_assert_cmpuint(qtest_readb(s, MCUSR), ==, PORF);
    wdt_set(s, WDE | WDTO_2S);
    g_assert_cmpuint(qtest_readb(s, WDTCSR), ==, WDE | WDTO_2S);

    /* without the timed sequence WDE cannot be cleared */
    qtest_writeb(s, WDTCSR, 0);
    g_assert_cmpuint(qtest_readb(s, WDTCSR), ==, WDE | WDTO_2S);

    /* wdt_reset() holds it off */
    qtest_clock_step(s, 1500 * MS);
    wdr(s);
    qtest_clock_step(s, 1500 * MS);
    g_assert_cmpuint(resets(s), ==, 0);

    /* 2.048 s after the last WDR: reset */
    qtest_clock_step(s, 600 * MS);
    g_assert_cmpuint(resets(s), ==, 1);
    g_assert_cmpuint(qtest_readb(s, MCUSR), ==, PORF | WDRF);
    /* WDRF forces WDE, with the 16 ms reset time-out */
    g_assert_cmpuint(qtest_readb(s, WDTCSR), ==, WDE);
    qtest_clock_step(s, 20 * MS);
    g_assert_cmpuint(resets(s), ==, 2);

    /* clear WDRF, then disable */
    qtest_writeb(s, MCUSR, 0);
    wdt_set(s, 0);
    g_assert_cmpuint(qtest_readb(s, WDTCSR), ==, 0);
    qtest_clock_step(s, 1000 * MS);
    g_assert_cmpuint(resets(s), ==, 2);
    qtest_quit(s);
}

static void test_interrupt(void)
{
    QTestState *s = qtest_init("-machine arduino-mega-2560-v3");

    /* interrupt mode, 16 ms: WDIF every period, no reset */
    qtest_writeb(s, WDTCSR, WDIE);
    qtest_clock_step(s, 15 * MS);
    g_assert_cmpuint(qtest_readb(s, WDTCSR) & WDIF, ==, 0);
    qtest_clock_step(s, 2 * MS);
    g_assert_cmpuint(qtest_readb(s, WDTCSR) & WDIF, ==, WDIF);
    qtest_clock_step(s, 100 * MS);
    g_assert_cmpuint(resets(s), ==, 0);
    qtest_writeb(s, WDTCSR, WDIE | WDIF);   /* write one to clear */
    g_assert_cmpuint(qtest_readb(s, WDTCSR) & WDIF, ==, 0);

    /* interrupt and reset: a time-out with WDIF pending resets */
    qtest_writeb(s, WDTCSR, WDIE | WDE);
    qtest_clock_step(s, 40 * MS);
    g_assert_cmpuint(resets(s), ==, 1);
    qtest_quit(s);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/wdt/reset", test_reset);
    qtest_add_func("/wdt/interrupt", test_interrupt);
    return g_test_run();
}
