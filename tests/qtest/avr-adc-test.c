/*
 * QTest for the AVR ADC (ATmega2560)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qobject/qdict.h"

#define DATA        0x800000
#define ADCL        (DATA + 0x78)
#define ADCH        (DATA + 0x79)
#define ADCSRA      (DATA + 0x7a)
#define ADCSRB      (DATA + 0x7b)
#define ADMUX       (DATA + 0x7c)

#define ADEN        0x80
#define ADSC        0x40
#define ADIF        0x10
#define ADPS_128    0x07
#define REFS_AVCC   0x40
#define ADLAR       0x20
#define MUX5        0x08

/* 16 MHz / 128 = 125 kHz ADC clock: 8 us per cycle */
#define NS_CYCLE    8000

static void set_mv(QTestState *s, int ch, int mv)
{
    g_autofree char *prop = g_strdup_printf("ch%d-mv", ch);
    QDict *r = qtest_qmp(s, "{ 'execute': 'qom-set', 'arguments': {"
                         " 'path': '/machine/mcu/adc', 'property': %s,"
                         " 'value': %d } }", prop, mv);

    g_assert(qdict_haskey(r, "return"));
    qobject_unref(r);
}

/* analogRead() as the Arduino core does it */
static unsigned convert(QTestState *s, uint8_t admux, uint8_t adcsrb,
                        unsigned cycles)
{
    unsigned lo;

    qtest_writeb(s, ADCSRB, adcsrb);
    qtest_writeb(s, ADMUX, admux);
    qtest_writeb(s, ADCSRA, ADEN | ADSC | ADPS_128);
    g_assert_cmpuint(qtest_readb(s, ADCSRA) & ADSC, ==, ADSC);
    qtest_clock_step(s, (cycles - 1) * NS_CYCLE);
    g_assert_cmpuint(qtest_readb(s, ADCSRA) & ADSC, ==, ADSC);
    qtest_clock_step(s, NS_CYCLE);
    g_assert_cmpuint(qtest_readb(s, ADCSRA) & (ADSC | ADIF), ==, ADIF);
    lo = qtest_readb(s, ADCL);
    return lo | (qtest_readb(s, ADCH) << 8);
}

static void test_single(void)
{
    QTestState *s = qtest_init("-machine arduino-mega-2560-v3");

    set_mv(s, 0, 2500);
    set_mv(s, 9, 900);
    /* first conversion after ADEN takes 25 cycles, then 13 */
    g_assert_cmpuint(convert(s, REFS_AVCC | 0, 0, 25), ==, 512);
    g_assert_cmpuint(convert(s, REFS_AVCC | 1, 0, 13), ==, 0);
    /* ADC9: MUX5 + MUX 1 */
    g_assert_cmpuint(convert(s, REFS_AVCC | 1, MUX5, 13), ==, 184);
    /* full scale clips; internal 1.1 V reference */
    set_mv(s, 2, 6000);
    g_assert_cmpuint(convert(s, REFS_AVCC | 2, 0, 13), ==, 0x3ff);
    set_mv(s, 3, 550);
    g_assert_cmpuint(convert(s, 0x80 | 3, 0, 13), ==, 512);
    /* left adjusted: ADCH holds the 8 high bits */
    g_assert_cmpuint(convert(s, REFS_AVCC | ADLAR | 0, 0, 13), ==,
                     512 << 6);
    /* ADIF clears by writing one */
    qtest_writeb(s, ADCSRA, ADEN | ADIF | ADPS_128);
    g_assert_cmpuint(qtest_readb(s, ADCSRA) & ADIF, ==, 0);
    qtest_quit(s);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/adc/single", test_single);
    return g_test_run();
}
