/*
 * QTest for the RP1 PIO (through the RP1 firmware mailbox, as
 * drivers/misc/rp1-pio.c drives it), PWM and fan models on raspi5b
 *
 * Copyright (c) 2026 QEMU raspi5b contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"
#include "qobject/qdict.h"

/* RP1 as the firmware leaves it with pciex4_reset=0 */
#define RP1             0x1c00000000ULL
#define RP1_SRAM        (RP1 + 0x400000)
#define SYSINFO         (RP1 + 0x000000)
#define SYSCFG          (RP1 + 0x008000)
#define PWM0            (RP1 + 0x098000)
#define PWM1            (RP1 + 0x09c000)
#define IO_BANK0        (RP1 + 0x0d0000)    /* GPIO0..27 */
#define IO_BANK2        (RP1 + 0x0d8000)    /* GPIO34..53 */
#define PADS_BANK0      (RP1 + 0x0f0000)
#define PADS_BANK2      (RP1 + 0x0f8000)

#define SET             0x2000
#define CLR             0x3000

#define SYSCFG_PROC_EVENTS  0x08
#define SYSCFG_HOST_EVENTS  0x0c

#define SHMEM           (RP1_SRAM + 0xff00)

#define FW_GET_FEATURE  2

/* PIO firmware ops (op_base + n), rp1-fw-pio.h */
#define PIO_ADD_PROGRAM     1
#define PIO_SM_CLAIM        4
#define PIO_SM_INIT         7
#define PIO_SM_EXEC         9
#define PIO_SM_SET_ENABLED  14
#define PIO_SM_PUT          18
#define PIO_SM_GET          19
#define PIO_GPIO_SET_FUNCTION 22

#define RP1_GPIO_QOM    "/machine/soc/rp1/gpio"
#define RP1_QOM         "/machine/soc/rp1"

static uint32_t pio_op_base;

static QTestState *rp1_start(void)
{
    QTestState *qts = qtest_init("-M raspi5b "
                                "-global bcm2712-firmware.config=pciex4_reset=0");

    g_assert_cmphex(qtest_readl(qts, SYSINFO), ==, 0x20001927);
    return qts;
}

/*
 * One firmware call: header (op << 16 | length), arguments, doorbell 0;
 * the response is the length (or a negative errno) and data
 */
static int32_t fw_call(QTestState *qts, uint32_t op, const void *args,
                       size_t len, uint32_t *resp, size_t resp_words)
{
    int i;

    qtest_writel(qts, SHMEM, op << 16 | len);
    qtest_memwrite(qts, SHMEM + 4, args, len);
    qtest_writel(qts, SYSCFG + CLR + SYSCFG_HOST_EVENTS, 1);
    qtest_writel(qts, SYSCFG + SET + SYSCFG_PROC_EVENTS, 1);
    for (i = 0; i < 1000; i++) {
        if (qtest_readl(qts, SYSCFG + SYSCFG_HOST_EVENTS) & 1) {
            break;
        }
        /* blocking operations are answered later in virtual time */
        qtest_clock_step(qts, 10000);
    }
    g_assert_cmpint(i, <, 1000);
    for (i = 0; i < resp_words; i++) {
        resp[i] = qtest_readl(qts, SHMEM + 4 + 4 * i);
    }
    return qtest_readl(qts, SHMEM);
}

/* A PIO operation: returns the operation's result (first word) */
static int32_t pio_call(QTestState *qts, uint32_t op, const void *args,
                        size_t len, uint32_t *data)
{
    uint32_t resp[2];
    int32_t rlen;

    rlen = fw_call(qts, pio_op_base + op, args, len, resp, 2);
    g_assert_cmpint(rlen, >=, 4);
    if (data) {
        *data = resp[1];
    }
    return resp[0];
}

static void pio_setup(QTestState *qts)
{
    uint32_t fourcc = 'P' << 24 | 'I' << 16 | 'O' << 8 | ' '; /* "PIO " */
    uint32_t resp[2];

    g_assert_cmpint(fw_call(qts, FW_GET_FEATURE, &fourcc, 4, resp, 2), ==, 8);
    pio_op_base = resp[0];
    g_assert_cmphex(pio_op_base, !=, 0);
    /* the kernel uses interrupts only if INTERRUPT_CLEAR (37) exists */
    g_assert_cmpuint(resp[1], >, 37);
}

static uint16_t pio_add(QTestState *qts, const uint16_t *ins, int n)
{
    uint16_t a[2 + 32] = { n, 0xffff };

    memcpy(&a[2], ins, n * 2);
    return pio_call(qts, PIO_ADD_PROGRAM, a, sizeof(a), NULL);
}

static void pio_sm_init(QTestState *qts, int sm, uint16_t pc,
                        uint32_t clkdiv, uint32_t execctrl,
                        uint32_t shiftctrl, uint32_t pinctrl)
{
    struct QEMU_PACKED {
        uint16_t sm, pc;
        uint32_t clkdiv, execctrl, shiftctrl, pinctrl;
    } a = { sm, pc, clkdiv, execctrl, shiftctrl, pinctrl };
    uint16_t claim = 1 << sm;
    uint8_t en[4] = { 1 << sm, 0, 1, 0 };

    g_assert_cmpint(pio_call(qts, PIO_SM_CLAIM, &claim, 2, NULL), >=, 0);
    g_assert_cmpint(pio_call(qts, PIO_SM_INIT, &a, sizeof(a), NULL), ==, 0);
    g_assert_cmpint(pio_call(qts, PIO_SM_SET_ENABLED, en, 4, NULL), ==, 0);
}

static uint64_t gpio_pads(QTestState *qts)
{
    QDict *r = qtest_qmp(qts, "{ 'execute': 'qom-get', 'arguments': "
                         "{ 'path': %s, 'property': 'pad-level' } }",
                         RP1_GPIO_QOM);
    uint64_t v = qdict_get_uint(r, "return");

    qobject_unref(r);
    return v;
}

static uint64_t rp1_prop(QTestState *qts, const char *name)
{
    QDict *r = qtest_qmp(qts, "{ 'execute': 'qom-get', 'arguments': "
                         "{ 'path': %s, 'property': %s } }", RP1_QOM, name);
    uint64_t v = qdict_get_uint(r, "return");

    qobject_unref(r);
    return v;
}

/*
 * Sample pin @pin every @step ns, @n times: count rising edges and the
 * time it is high
 */
static void sample_pin(QTestState *qts, int pin, int64_t step, int n,
                       int *rises, int *high)
{
    bool last = (gpio_pads(qts) >> pin) & 1;

    *rises = *high = 0;
    for (int i = 0; i < n; i++) {
        bool v;

        qtest_clock_step(qts, step);
        v = (gpio_pads(qts) >> pin) & 1;
        *rises += v && !last;
        *high += v;
        last = v;
    }
}

/* echo with inversion: pull block; mov isr, ~osr; push block */
static void test_pio_fifo(void)
{
    static const uint16_t prog[] = { 0x80a0, 0xa0cf, 0x8020 };
    QTestState *qts = rp1_start();
    uint16_t off;

    pio_setup(qts);
    off = pio_add(qts, prog, ARRAY_SIZE(prog));
    g_assert_cmpuint(off, <=, 32 - ARRAY_SIZE(prog));
    /* wrap off+2 -> off */
    pio_sm_init(qts, 1, off, 1 << 16, (off + 2) << 12 | off << 7,
                0x000c0000, 0);

    for (uint32_t v = 0x12345678; v < 0x12345678 + 5 * 0x01010101;
         v += 0x01010101) {
        struct QEMU_PACKED {
            uint16_t sm;
            uint8_t blocking, rsvd;
            uint32_t data;
        } put = { 1, 1, 0, v }, get = { 1, 1, 0, 0 };
        uint32_t got;

        g_assert_cmpint(pio_call(qts, PIO_SM_PUT, &put, sizeof(put), NULL),
                        ==, 0);
        g_assert_cmpint(pio_call(qts, PIO_SM_GET, &get, sizeof(get), &got),
                        ==, 0);
        g_assert_cmphex(got, ==, ~v);
    }
    qtest_quit(qts);
}

/*
 * A square wave on GPIO5: set pins, 1 [31]; set pins, 0 [31] with a
 * clock divider of 100: 32 us period at 200 MHz
 */
static void test_pio_pins(void)
{
    static const uint16_t prog[] = { 0xff01, 0xff00 };
    QTestState *qts = rp1_start();
    struct QEMU_PACKED {
        uint16_t sm, instr;
        uint8_t blocking, rsvd;
    } ex = { 0, 0xe081 };    /* set pindirs, 1 */
    uint16_t fn[2] = { 5, 7 };     /* GPIO5: PIO, as pio_gpio_init() */
    uint16_t off;
    int rises, high;

    pio_setup(qts);
    g_assert_cmpint(pio_call(qts, PIO_GPIO_SET_FUNCTION, fn, 4, NULL), ==, 0);
    g_assert_cmphex(qtest_readl(qts, IO_BANK0 + 5 * 8 + 4) & 0x1f, ==, 7);
    off = pio_add(qts, prog, ARRAY_SIZE(prog));
    /* SET_BASE 5, SET_COUNT 1 */
    pio_sm_init(qts, 0, off, 100 << 16, (off + 1) << 12 | off << 7,
                0x000c0000, 1 << 26 | 5 << 5);
    g_assert_cmpint(pio_call(qts, PIO_SM_EXEC, &ex, sizeof(ex), NULL), ==, 0);

    /* 640 us: twenty periods, high half the time (+- half a period) */
    sample_pin(qts, 5, 1000, 640, &rises, &high);
    g_assert_cmpint(rises, >=, 19);
    g_assert_cmpint(rises, <=, 21);
    g_assert_cmpint(high, >=, 320 - 17);
    g_assert_cmpint(high, <=, 320 + 17);
    qtest_quit(qts);
}

/* PWM0 channel 2 on GPIO18: 25% duty over 200 us (range 10000 at 50 MHz) */
static void test_pwm(void)
{
    QTestState *qts = rp1_start();
    int rises, high;

    qtest_writel(qts, IO_BANK0 + 18 * 8 + 4, 3);    /* FUNCSEL PWM0 */
    qtest_writel(qts, PADS_BANK0 + 4 + 18 * 4, 0x52); /* IE, output on */
    qtest_writel(qts, PWM0 + 0x34, 0x101);          /* trailing edge */
    qtest_writel(qts, PWM0 + 0x38, 10000);
    qtest_writel(qts, PWM0 + 0x40, 2500);
    qtest_writel(qts, PWM0 + 0x00, 1u << 31 | 1 << 2);

    sample_pin(qts, 18, 2000, 1000, &rises, &high);  /* 2 ms */
    g_assert_cmpint(rises, >=, 9);
    g_assert_cmpint(rises, <=, 11);
    g_assert_cmpint(high, >=, 240);
    g_assert_cmpint(high, <=, 260);

    /* INVERT */
    qtest_writel(qts, PWM0 + 0x34, 0x109);
    sample_pin(qts, 18, 2000, 1000, &rises, &high);
    g_assert_cmpint(high, >=, 740);
    g_assert_cmpint(high, <=, 760);
    qtest_quit(qts);
}

/*
 * The fan on PWM1 channel 3 (GPIO45; the board inverts it): it runs while
 * the pin is low, its tach (GPIO29) is measured into PWM1 +0x3c
 */
static void test_fan(void)
{
    QTestState *qts = rp1_start();

    qtest_writel(qts, IO_BANK2 + (45 - 34) * 8 + 4, 0); /* FUNCSEL PWM1 */
    qtest_writel(qts, PADS_BANK2 + 4 + (45 - 34) * 4, 0x52);

    /*
     * channel disabled, not inverted: the pin is low, full speed; a Pi 5's
     * Active Cooler turns at 9000 rpm after 6 s (9640 once settled)
     */
    qtest_clock_step(qts, 6000000000LL);
    g_assert_cmpuint(rp1_prop(qts, "fan-rpm"), >=, 8900);
    g_assert_cmpuint(rp1_prop(qts, "fan-rpm"), <=, 9150);
    g_assert_cmpuint(qtest_readl(qts, PWM1 + 0x3c), >=, 8800);
    g_assert_cmpuint(qtest_readl(qts, PWM1 + 0x3c), <=, 9250);

    /* as pwm-fan at cooling state 0: inverted and disabled, fan stops */
    qtest_writel(qts, PWM1 + 0x44, 0x109);
    qtest_clock_step(qts, 6000000000LL);
    g_assert_cmpuint(rp1_prop(qts, "fan-rpm"), ==, 0);
    /* (the last second's measurement may catch the last turn) */
    g_assert_cmpuint(qtest_readl(qts, PWM1 + 0x3c), <=, 60);

    /* cooling level 125 of 255: 5550 rpm once settled */
    qtest_writel(qts, PWM1 + 0x48, 2078);           /* 41566 ns */
    qtest_writel(qts, PWM1 + 0x50, 2078 * 125 / 255);
    qtest_writel(qts, PWM1 + 0x00, 1u << 31 | 1 << 3);
    qtest_clock_step(qts, 6000000000LL);
    g_assert_cmpuint(rp1_prop(qts, "fan-rpm"), >=, 5200);
    g_assert_cmpuint(rp1_prop(qts, "fan-rpm"), <=, 5650);
    g_assert_cmpuint(qtest_readl(qts, PWM1 + 0x3c), >=, 5100);
    g_assert_cmpuint(qtest_readl(qts, PWM1 + 0x3c), <=, 5750);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    if (!qtest_has_machine("raspi5b")) {
        return g_test_run();
    }
    qtest_add_func("/rp1/pio/fifo", test_pio_fifo);
    qtest_add_func("/rp1/pio/pins", test_pio_pins);
    qtest_add_func("/rp1/pwm/duty", test_pwm);
    qtest_add_func("/rp1/fan", test_fan);
    return g_test_run();
}
