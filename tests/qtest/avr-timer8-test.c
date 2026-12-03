/*
 * QTest for the AVR 8-bit timer (ATmega2560 Timer0 / Timer2)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"

#define DATA        0x800000
#define TIFR0       (DATA + 0x35)
#define TIFR2       (DATA + 0x37)
#define TCCR0A      (DATA + 0x44)
#define TCCR0B      (DATA + 0x45)
#define TCNT0       (DATA + 0x46)
#define OCR0A       (DATA + 0x47)
#define OCR0B       (DATA + 0x48)
#define TCCR2A      (DATA + 0xb0)
#define TCCR2B      (DATA + 0xb1)
#define TCNT2       (DATA + 0xb2)

#define TOV     0x01
#define OCFA    0x02
#define OCFB    0x04

/* 16 MHz board clock */
#define NS_DIV8     500
#define NS_DIV64    4000

static QTestState *start(void)
{
    return qtest_init("-machine arduino-mega-2560-v3");
}

/* Arduino's Timer0 setup: fast PWM, clk/64, as used by millis() */
static void test_fast_pwm(void)
{
    QTestState *s = start();

    qtest_writeb(s, TCCR0A, 0x03);
    qtest_writeb(s, TCCR0B, 0x03);
    qtest_clock_step(s, 10 * NS_DIV64);
    g_assert_cmpuint(qtest_readb(s, TCNT0), ==, 10);
    g_assert_cmpuint(qtest_readb(s, TIFR0) & TOV, ==, 0);

    qtest_clock_step(s, 250 * NS_DIV64);    /* tick 260: wrapped */
    g_assert_cmpuint(qtest_readb(s, TCNT0), ==, 4);
    g_assert_cmpuint(qtest_readb(s, TIFR0) & TOV, ==, TOV);

    qtest_writeb(s, TIFR0, TOV);            /* write one to clear */
    g_assert_cmpuint(qtest_readb(s, TIFR0) & TOV, ==, 0);

    /* stopping the clock freezes the counter */
    qtest_writeb(s, TCCR0B, 0x00);
    qtest_clock_step(s, 100 * NS_DIV64);
    g_assert_cmpuint(qtest_readb(s, TCNT0), ==, 4);

    /* counting resumes from a written value */
    qtest_writeb(s, TCNT0, 200);
    qtest_writeb(s, TCCR0B, 0x03);
    qtest_clock_step(s, 55 * NS_DIV64);
    g_assert_cmpuint(qtest_readb(s, TCNT0), ==, 255);
    g_assert_cmpuint(qtest_readb(s, TIFR0) & TOV, ==, 0);
    qtest_clock_step(s, NS_DIV64);
    g_assert_cmpuint(qtest_readb(s, TCNT0), ==, 0);
    g_assert_cmpuint(qtest_readb(s, TIFR0) & TOV, ==, TOV);
    qtest_quit(s);
}

/* CTC: TOP = OCR0A, OCF0A at TOP, no TOV */
static void test_ctc(void)
{
    QTestState *s = start();

    qtest_writeb(s, OCR0A, 99);
    qtest_writeb(s, OCR0B, 50);
    qtest_writeb(s, TCCR0A, 0x02);
    qtest_writeb(s, TCCR0B, 0x02);          /* clk/8 */
    qtest_clock_step(s, 49 * NS_DIV8);
    g_assert_cmpuint(qtest_readb(s, TIFR0), ==, 0);
    qtest_clock_step(s, NS_DIV8);
    g_assert_cmpuint(qtest_readb(s, TIFR0), ==, OCFB);
    qtest_clock_step(s, 50 * NS_DIV8);      /* tick 100: cleared to 0 */
    g_assert_cmpuint(qtest_readb(s, TCNT0), ==, 0);
    g_assert_cmpuint(qtest_readb(s, TIFR0), ==, OCFA | OCFB);
    qtest_clock_step(s, 1000 * NS_DIV8);
    g_assert_cmpuint(qtest_readb(s, TIFR0) & TOV, ==, 0);
    qtest_quit(s);
}

/* Timer2 phase correct PWM (Arduino analogWrite setup), clk/64 */
static void test_phase_correct(void)
{
    QTestState *s = start();

    qtest_writeb(s, TCCR2A, 0x01);
    qtest_writeb(s, TCCR2B, 0x04);          /* Timer2: CS=4 is clk/64 */
    qtest_clock_step(s, 300 * NS_DIV64);    /* up to 255, down to 210 */
    g_assert_cmpuint(qtest_readb(s, TCNT2), ==, 210);
    g_assert_cmpuint(qtest_readb(s, TIFR2) & TOV, ==, 0);
    qtest_clock_step(s, 210 * NS_DIV64);    /* BOTTOM */
    g_assert_cmpuint(qtest_readb(s, TCNT2), ==, 0);
    g_assert_cmpuint(qtest_readb(s, TIFR2) & TOV, ==, TOV);
    qtest_quit(s);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/timer8/fast-pwm", test_fast_pwm);
    qtest_add_func("/timer8/ctc", test_ctc);
    qtest_add_func("/timer8/phase-correct", test_phase_correct);
    return g_test_run();
}
