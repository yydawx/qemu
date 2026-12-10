/*
 * QTest testcase for the SpacemiT K3 I2C controllers
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <glib/gstdio.h>
#include "libqtest.h"

#define K3_S_APLIC_BASE               UINT64_C(0xe0804000)
#define K3_S_IMSIC_BASE               UINT64_C(0xe0400000)
#define K3_M_IMSIC_BASE               UINT64_C(0xf1000000)
#define K3_M_APLIC_BASE               UINT64_C(0xf1800000)

#define APLIC_DOMAINCFG               0x0000
#define APLIC_DOMAINCFG_IE            (1U << 8)
#define APLIC_SOURCECFG_BASE          0x0004
#define APLIC_SOURCECFG_D             (1U << 10)
#define APLIC_SOURCECFG_LEVEL_HIGH    0x6
#define APLIC_MMSICFGADDR             0x1bc0
#define APLIC_MMSICFGADDRH            0x1bc4
#define APLIC_SMSICFGADDR             0x1bc8
#define APLIC_SMSICFGADDRH            0x1bcc
#define APLIC_CLRIP_BASE              0x1d00
#define APLIC_SETIENUM                0x1edc
#define APLIC_TARGET_BASE             0x3004
#define APLIC_LHXS_SHIFT              20
#define APLIC_LHXW_SHIFT              12

#define I2C_ICR                      0x00
#define I2C_ISR                      0x04
#define I2C_ISAR                     0x08
#define I2C_IDBR                     0x0c
#define I2C_ILCR                     0x10
#define I2C_IWCR                     0x14
#define I2C_IRCR                     0x18
#define I2C_IBMR                     0x1c

#define I2C_ICR_START               (1U << 0)
#define I2C_ICR_STOP                (1U << 1)
#define I2C_ICR_ACKNAK              (1U << 2)
#define I2C_ICR_TB                  (1U << 3)
#define I2C_ICR_TXBEGIN             (1U << 4)
#define I2C_ICR_FIFOEN              (1U << 5)
#define I2C_ICR_DMA_EN              (1U << 7)
#define I2C_ICR_UR                  (1U << 10)
#define I2C_ICR_RSTREQ              (1U << 11)
#define I2C_ICR_MA                  (1U << 12)
#define I2C_ICR_IUE                 (1U << 14)
#define I2C_ICR_ITEIE               (1U << 19)
#define I2C_ICR_BEIE                (1U << 22)
#define I2C_ICR_MSDIE               (1U << 25)
#define I2C_ICR_MSDE                (1U << 26)
#define I2C_ICR_TXDONEIE            (1U << 27)
#define I2C_ICR_TXEIE               (1U << 28)
#define I2C_ICR_RXHFIE              (1U << 29)
#define I2C_ICR_RXFIE               (1U << 30)
#define I2C_ICR_RXOVIE              (1U << 31)
#define I2C_ISR_RWM                 (1U << 13)
#define I2C_ISR_ACKNAK              (1U << 14)
#define I2C_ISR_UB                  (1U << 15)
#define I2C_ISR_ITE                 (1U << 19)
#define I2C_ISR_IRF                 (1U << 20)
#define I2C_ISR_BED                 (1U << 22)
#define I2C_ISR_MSD                 (1U << 26)
#define I2C_ISR_TXDONE              (1U << 27)
#define I2C_ISR_TXE                 (1U << 28)
#define I2C_ISR_RXHF                (1U << 29)
#define I2C_ISR_RXF                 (1U << 30)
#define I2C_ISR_RXOV                (1U << 31)

#define I2C_WFIFO                   0x20
#define I2C_WFIFO_WPTR              0x24
#define I2C_WFIFO_RPTR              0x28
#define I2C_RFIFO                   0x2c
#define I2C_RFIFO_WPTR              0x30
#define I2C_RFIFO_RPTR              0x34

/* A WFIFO entry carries the ICR[3:0] command for its byte above the byte. */
#define I2C_FIFO_ENTRY(command, byte)   (((command) << 8) | (byte))

/* The RTC hangs on i2c2, which is slot 2 of k3_i2c. */
#define I2C_RTC_CTRL                2
#define I2C_DS1338_ADDR             0x68
#define I2C_EMPTY_ADDR              0x10
#define DS1338_RAM_ADDR             0x20

#define CSR_MIP                       0x344
#define CSR_MISELECT                  0x350
#define CSR_MIREG                     0x351
#define CSR_MTOPEI                    0x35c
#define CSR_SISELECT                  0x150
#define CSR_SIREG                     0x151
#define CSR_STOPEI                    0x15c
#define MIP_SEIP                      (UINT64_C(1) << 9)
#define ISELECT_IMSIC_EIDELIVERY      0x70
#define ISELECT_IMSIC_EIP0            0x80
#define ISELECT_IMSIC_EIE0            0xc0


static bool k3_qom_path_exists(QTestState *qts, const char *path)
{
    QDict *response = qtest_qmp(qts,
        "{ 'execute': 'qom-list', 'arguments': { 'path': %s } }", path);
    bool exists = qdict_haskey(response, "return");

    qobject_unref(response);

    return exists;
}

static uint64_t k3_csr_get(QTestState *qts, unsigned int hartid, int csr)
{
    uint64_t value = 0;

    g_assert_cmpuint(qtest_csr_call(qts, "get_csr", hartid, csr, &value),
                     ==, 0);
    return value;
}

static void k3_csr_set(QTestState *qts, unsigned int hartid, int csr,
                       uint64_t value)
{
    g_assert_cmpuint(qtest_csr_call(qts, "set_csr", hartid, csr, &value),
                     ==, 0);
}

static uint64_t k3_imsic_indirect_read(QTestState *qts, unsigned int hartid,
                                      bool mmode, uint64_t selector)
{
    k3_csr_set(qts, hartid, mmode ? CSR_MISELECT : CSR_SISELECT, selector);
    return k3_csr_get(qts, hartid, mmode ? CSR_MIREG : CSR_SIREG);
}

static void k3_imsic_indirect_write(QTestState *qts, unsigned int hartid,
                                    bool mmode, uint64_t selector,
                                    uint64_t value)
{
    k3_csr_set(qts, hartid, mmode ? CSR_MISELECT : CSR_SISELECT, selector);
    k3_csr_set(qts, hartid, mmode ? CSR_MIREG : CSR_SIREG, value);
}

static void k3_imsic_enable(QTestState *qts, unsigned int hartid, bool mmode,
                            unsigned int eiid)
{
    g_assert_cmpuint(eiid, <, 64);
    k3_imsic_indirect_write(qts, hartid, mmode,
                            ISELECT_IMSIC_EIDELIVERY, 1);
    k3_imsic_indirect_write(qts, hartid, mmode, ISELECT_IMSIC_EIE0,
                            UINT64_C(1) << eiid);
}

static void k3_imsic_claim(QTestState *qts, unsigned int hartid, bool mmode,
                           unsigned int eiid)
{
    int topei_csr = mmode ? CSR_MTOPEI : CSR_STOPEI;
    uint64_t topei = k3_csr_get(qts, hartid, topei_csr);

    g_assert_cmpuint(topei >> 16, ==, eiid);
    k3_csr_set(qts, hartid, topei_csr, topei);
}

static void k3_route_s_aplic_irq(QTestState *qts, unsigned int irq,
                                 unsigned int eiid)
{
    const uint64_t sourcecfg = APLIC_SOURCECFG_BASE + (irq - 1) * 4;
    const uint64_t target = APLIC_TARGET_BASE + (irq - 1) * 4;

    k3_imsic_enable(qts, 0, false, eiid);

    qtest_writel(qts, K3_M_APLIC_BASE + APLIC_MMSICFGADDR,
                 K3_M_IMSIC_BASE >> 12);
    qtest_writel(qts, K3_M_APLIC_BASE + APLIC_MMSICFGADDRH,
                 3U << APLIC_LHXW_SHIFT);
    qtest_writel(qts, K3_M_APLIC_BASE + APLIC_SMSICFGADDR,
                 K3_S_IMSIC_BASE >> 12);
    qtest_writel(qts, K3_M_APLIC_BASE + APLIC_SMSICFGADDRH,
                 6U << APLIC_LHXS_SHIFT);

    qtest_writel(qts, K3_M_APLIC_BASE + sourcecfg, APLIC_SOURCECFG_D);
    qtest_writel(qts, K3_S_APLIC_BASE + sourcecfg,
                 APLIC_SOURCECFG_LEVEL_HIGH);
    qtest_writel(qts, K3_S_APLIC_BASE + target, eiid);
    qtest_writel(qts, K3_S_APLIC_BASE + APLIC_SETIENUM, irq);
    qtest_writel(qts, K3_S_APLIC_BASE + APLIC_DOMAINCFG,
                 APLIC_DOMAINCFG_IE);
}

/*
 * Controller numbers skip i2c7.  Bases and interrupt numbers follow the K3
 * user manual address map and interrupt assignments.
 */
static const struct {
    unsigned int num;
    uint64_t base;
    unsigned int irq;
} k3_i2c[] = {
    { 0, UINT64_C(0xd4010800), 36 },
    { 1, UINT64_C(0xd4011000), 37 },
    { 2, UINT64_C(0xd4012000), 38 },
    { 3, UINT64_C(0xf0614000), 39 },
    { 4, UINT64_C(0xd4012800), 40 },
    { 5, UINT64_C(0xd4013800), 41 },
    { 6, UINT64_C(0xd4018800), 70 },
    { 8, UINT64_C(0xd401d800), 19 },
};

static void test_i2c_reset_values(void)
{
    /* Reset values follow the K3 user manual I2C register descriptions. */
    static const struct {
        uint64_t offset;
        uint32_t reset;
    } regs[] = {
        { I2C_ICR, 0x200 },
        { I2C_ISR, 0 },
        { I2C_ISAR, 0 },
        { I2C_IDBR, 0 },
        { I2C_ILCR, 0x082cbb56 },
        { I2C_IWCR, 0x143a },
        { I2C_IRCR, 0x9 },
        { I2C_IBMR, 0x3 },
        { I2C_WFIFO_WPTR, 0 },
        { I2C_WFIFO_RPTR, 0 },
        { I2C_RFIFO_WPTR, 0 },
        { I2C_RFIFO_RPTR, 0 },
    };
    static const uint64_t writable[] = {
        I2C_ISAR, I2C_IDBR, I2C_ILCR, I2C_IWCR, I2C_IRCR,
    };
    QTestState *qts = qtest_init("-M k3-pico-itx -bios none -display none "
                                  "-nodefaults");
    g_autofree char *mtree = qtest_hmp(qts, "info mtree");

    for (unsigned int i = 0; i < ARRAY_SIZE(k3_i2c); i++) {
        uint64_t base = k3_i2c[i].base;
        g_autofree char *path = g_strdup_printf(
            "/machine/soc/i2c%u", k3_i2c[i].num);
        g_autofree char *region = g_strdup_printf(
            "%016" PRIx64 "-%016" PRIx64 " (prio 0, i/o): spacemit.k3.i2c",
            base, base + 0x37);

        g_assert_nonnull(strstr(mtree, region));
        g_assert_true(k3_qom_path_exists(qts, path));
        for (unsigned int j = 0; j < ARRAY_SIZE(regs); j++) {
            g_assert_cmphex(qtest_readl(qts, k3_i2c[i].base + regs[j].offset),
                            ==, regs[j].reset);
        }
    }
    g_assert_false(k3_qom_path_exists(qts, "/machine/soc/i2c7"));

    /* Each base must select its own instance rather than a neighbour. */
    for (unsigned int i = 0; i < ARRAY_SIZE(k3_i2c); i++) {
        /* All-ones would set UR and reset the unit instead of dirtying ICR. */
        qtest_writel(qts, k3_i2c[i].base + I2C_ICR,
                     I2C_ICR_IUE | I2C_ICR_FIFOEN);
        /* One FIFO entry moves both TX pointers; no slave answers it. */
        qtest_writel(qts, k3_i2c[i].base + I2C_WFIFO,
                     I2C_FIFO_ENTRY(I2C_ICR_START | I2C_ICR_TB,
                                    I2C_EMPTY_ADDR << 1));
        qtest_writel(qts, k3_i2c[i].base + I2C_ISR, I2C_ISR_TXE);
        for (unsigned int j = 0; j < ARRAY_SIZE(writable); j++) {
            qtest_writel(qts, k3_i2c[i].base + writable[j], UINT32_MAX);
        }
        qtest_writel(qts, k3_i2c[i].base + I2C_ISAR, 0x50 + i);
    }
    for (unsigned int i = 0; i < ARRAY_SIZE(k3_i2c); i++) {
        g_assert_cmphex(qtest_readl(qts, k3_i2c[i].base + I2C_ISAR), ==,
                        0x50 + i);
        g_assert_cmphex(qtest_readl(qts, k3_i2c[i].base + I2C_ICR), ==,
                        I2C_ICR_IUE | I2C_ICR_FIFOEN | I2C_ICR_START);
        g_assert_cmphex(qtest_readl(qts, k3_i2c[i].base + I2C_ISR), ==,
                        I2C_ISR_BED | I2C_ISR_ACKNAK | I2C_ISR_TXE);
        g_assert_cmphex(qtest_readl(qts, k3_i2c[i].base + I2C_WFIFO_WPTR),
                        ==, 1);
    }

    qtest_system_reset(qts);
    for (unsigned int i = 0; i < ARRAY_SIZE(k3_i2c); i++) {
        for (unsigned int j = 0; j < ARRAY_SIZE(regs); j++) {
            g_assert_cmphex(qtest_readl(qts, k3_i2c[i].base + regs[j].offset),
                            ==, regs[j].reset);
        }
    }

    qtest_quit(qts);
}

/* An RTC on i2c2 answers transfers; any other address NAKs. */
static QTestState *k3_i2c_rtc_qtest_init(void)
{
    return qtest_init("-M k3-pico-itx -bios none -display none -nodefaults "
                      "-device ds1338,bus=i2c2-bus,address=0x68");
}

/* i2c-echo ACKs its address and three data bytes, then NAKs the fourth. */
static QTestState *k3_i2c_nack_qtest_init(void)
{
    return qtest_init("-M k3-pico-itx -bios none -display none -nodefaults "
                      "-device i2c-echo,bus=i2c2-bus,address=0x42");
}

/* The unit stays enabled with stop detection on; a command is one write. */
static void k3_i2c_command(QTestState *qts, uint64_t base, uint32_t command)
{
    qtest_writel(qts, base + I2C_ICR, I2C_ICR_IUE | I2C_ICR_MSDE | command);
}

static void k3_i2c_start(QTestState *qts, uint64_t base, uint8_t address,
                         bool recv)
{
    qtest_writel(qts, base + I2C_IDBR, address << 1 | recv);
    k3_i2c_command(qts, base, I2C_ICR_START | I2C_ICR_TB);
}

/* An ACKed address leaves the unit busy with ITE set. */
static void k3_i2c_check_started(QTestState *qts, uint64_t base, bool recv)
{
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_UB | I2C_ISR_ITE |
                    (recv ? I2C_ISR_RWM : 0));
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_ITE);
}

/* A NAKed address leaves BED and ACKNAK set and ends the transaction. */
static void k3_i2c_check_nack(QTestState *qts, uint64_t base)
{
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR) &
                    (I2C_ISR_BED | I2C_ISR_ACKNAK | I2C_ISR_UB |
                     I2C_ISR_ITE | I2C_ISR_IRF),
                    ==, I2C_ISR_BED | I2C_ISR_ACKNAK);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ICR) & I2C_ICR_TB, ==, 0);

    qtest_writel(qts, base + I2C_ISR, I2C_ISR_BED | I2C_ISR_ACKNAK);
    /* The read-only ACKNAK status stays until the next acknowledged byte. */
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, I2C_ISR_ACKNAK);
}

/* Send one data byte without STOP and acknowledge its ITE status. */
static void k3_i2c_send_byte(QTestState *qts, uint64_t base, uint8_t value)
{
    qtest_writel(qts, base + I2C_IDBR, value);
    k3_i2c_command(qts, base, I2C_ICR_TB);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_UB | I2C_ISR_ITE);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ICR) & I2C_ICR_TB, ==, 0);
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_ITE);
}

/*
 * Store value[count] in the RTC RAM and read the block back in one
 * transaction: every byte but the last is acknowledged, the last one gets a
 * NAK and ends the transaction with STOP.
 */
static void k3_i2c_rtc_write_read_multi(QTestState *qts, uint64_t base,
                                        const uint8_t *value,
                                        uint8_t *readback, size_t count)
{
    size_t i;

    /* Write: the register pointer, then the values, the last with STOP. */
    k3_i2c_start(qts, base, I2C_DS1338_ADDR, false);
    k3_i2c_check_started(qts, base, false);
    k3_i2c_send_byte(qts, base, DS1338_RAM_ADDR);
    for (i = 0; i < count - 1; i++) {
        k3_i2c_send_byte(qts, base, value[i]);
    }

    qtest_writel(qts, base + I2C_IDBR, value[count - 1]);
    k3_i2c_command(qts, base, I2C_ICR_TB | I2C_ICR_STOP);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_ITE | I2C_ISR_MSD);
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_ITE | I2C_ISR_MSD);

    /* Read: select the same pointer, then a repeated START reads them. */
    k3_i2c_start(qts, base, I2C_DS1338_ADDR, false);
    k3_i2c_check_started(qts, base, false);
    k3_i2c_send_byte(qts, base, DS1338_RAM_ADDR);

    k3_i2c_start(qts, base, I2C_DS1338_ADDR, true);
    k3_i2c_check_started(qts, base, true);
    for (i = 0; i < count; i++) {
        bool last = i == count - 1;

        k3_i2c_command(qts, base, I2C_ICR_TB |
                       (last ? I2C_ICR_STOP | I2C_ICR_ACKNAK : 0));
        /* An acknowledged byte keeps the transaction open; a NAK ends it. */
        g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                        I2C_ISR_IRF |
                        (last ? I2C_ISR_ACKNAK | I2C_ISR_MSD
                              : I2C_ISR_UB | I2C_ISR_RWM));
        readback[i] = qtest_readl(qts, base + I2C_IDBR);
        qtest_writel(qts, base + I2C_ISR,
                     I2C_ISR_IRF | I2C_ISR_ACKNAK | I2C_ISR_MSD);
    }
}

/* Store a byte in the RTC RAM and read it back through a repeated START. */
static uint32_t k3_i2c_rtc_write_read(QTestState *qts, uint64_t base,
                                      uint8_t value)
{
    uint8_t readback;

    k3_i2c_rtc_write_read_multi(qts, base, &value, &readback, 1);
    return readback;
}

static void test_i2c_transfer(void)
{
    static const uint8_t block[] = { 0x11, 0x22, 0x33 };
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    uint8_t readback[ARRAY_SIZE(block)];
    QTestState *qts = k3_i2c_rtc_qtest_init();

    /* A disabled unit ignores START and TB. */
    qtest_writel(qts, base + I2C_IDBR, I2C_DS1338_ADDR << 1);
    qtest_writel(qts, base + I2C_ICR, I2C_ICR_START | I2C_ICR_TB);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, 0);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ICR), ==, 0);

    g_assert_cmphex(k3_i2c_rtc_write_read(qts, base, 0xa5), ==, 0xa5);
    k3_i2c_rtc_write_read_multi(qts, base, block, readback, ARRAY_SIZE(block));
    g_assert_cmpmem(readback, sizeof(readback), block, sizeof(block));

    qtest_quit(qts);
}

static void k3_i2c_fifo_enable(QTestState *qts, uint64_t base,
                               uint32_t enables);
static void k3_i2c_fifo_push_raw(QTestState *qts, uint64_t base,
                                  uint32_t command, uint8_t byte);
static void k3_i2c_fifo_push(QTestState *qts, uint64_t base, uint32_t command,
                             uint8_t byte);

static void test_i2c_data_nack(void)
{
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    QTestState *qts = k3_i2c_nack_qtest_init();

    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_MSDE);
    k3_i2c_start(qts, base, 0x42, false);
    k3_i2c_check_started(qts, base, false);
    for (unsigned int i = 0; i < 3; i++) {
        k3_i2c_send_byte(qts, base, 0x20 + i);
    }

    /* The echo slave rejects the fourth byte: automatic STOP reports MSD. */
    qtest_writel(qts, base + I2C_IDBR, 0x23);
    k3_i2c_command(qts, base, I2C_ICR_TB);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_BED | I2C_ISR_ACKNAK | I2C_ISR_MSD);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ICR) & I2C_ICR_TB, ==, 0);
    qtest_writel(qts, base + I2C_ISR,
                 I2C_ISR_BED | I2C_ISR_MSD);
    qtest_quit(qts);
}

static void test_i2c_receive_nack(void)
{
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    QTestState *qts;
#if defined(CONFIG_TRACE_LOG) && !defined(CONFIG_TRACE_SIMPLE)
    char trace_path[] = "k3-i2c-nack-XXXXXX";
    g_autofree char *trace_data = NULL;
    int trace_fd = g_mkstemp(trace_path);

    g_assert_cmpint(trace_fd, >=, 0);
    close(trace_fd);
    qts = qtest_initf("-M k3-pico-itx -bios none -display none -nodefaults "
                      "-device ds1338,bus=i2c2-bus,address=0x68 "
                      "-trace i2c_event,file=%s", trace_path);
#else
    qts = k3_i2c_rtc_qtest_init();
#endif

    k3_i2c_start(qts, base, I2C_DS1338_ADDR, true);
    k3_i2c_check_started(qts, base, true);
    k3_i2c_command(qts, base, I2C_ICR_TB | I2C_ICR_ACKNAK);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_IRF | I2C_ISR_ACKNAK | I2C_ISR_UB |
                    I2C_ISR_RWM);
#if defined(CONFIG_TRACE_LOG) && !defined(CONFIG_TRACE_SIMPLE)
    g_assert_true(g_file_get_contents(trace_path, &trace_data, NULL, NULL));
    g_assert_nonnull(strstr(trace_data, "nack(addr:0x68)"));
#endif

    k3_i2c_command(qts, base, I2C_ICR_MA);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_IRF | I2C_ISR_ACKNAK | I2C_ISR_MSD);
    qtest_quit(qts);
#if defined(CONFIG_TRACE_LOG) && !defined(CONFIG_TRACE_SIMPLE)
    g_assert_cmpint(g_unlink(trace_path), ==, 0);
#endif
}

static void test_i2c_fifo_data_nack(void)
{
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    QTestState *qts = k3_i2c_nack_qtest_init();

    k3_i2c_fifo_enable(qts, base, 0);
    /* Address ACKs, then the fourth data byte is rejected by i2c-echo. */
    k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB,
                     0x42 << 1);
    for (unsigned int i = 0; i < 3; i++) {
        k3_i2c_fifo_push(qts, base, I2C_ICR_TB, 0x30 + i);
    }
    /* The fourth byte NAKs; a following byte must remain queued. */
    k3_i2c_fifo_push_raw(qts, base, I2C_ICR_TB, 0x33);
    k3_i2c_fifo_push_raw(qts, base, I2C_ICR_TB | I2C_ICR_STOP, 0x34);
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_TXE);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_BED | I2C_ISR_ACKNAK | I2C_ISR_MSD);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ICR) & I2C_ICR_TXBEGIN, ==, 0);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR) & I2C_ISR_TXDONE, ==, 0);
    {
        uint32_t rptr = qtest_readl(qts, base + I2C_WFIFO_RPTR);

        k3_i2c_fifo_push_raw(qts, base, I2C_ICR_TB, 0x35);
        g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_RPTR), ==, rptr);
        g_assert_cmphex(qtest_readl(qts, base + I2C_ISR) &
                        I2C_ISR_TXDONE, ==, 0);
    }
    qtest_writel(qts, base + I2C_WFIFO_WPTR, 0);
    qtest_quit(qts);
}

static void test_i2c_nack(void)
{
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    QTestState *qts = k3_i2c_rtc_qtest_init();

    /* Both transfer directions NAK an address without a slave. */
    k3_i2c_start(qts, base, I2C_EMPTY_ADDR, false);
    k3_i2c_check_nack(qts, base);
    k3_i2c_start(qts, base, I2C_EMPTY_ADDR, true);
    k3_i2c_check_nack(qts, base);

    /* The aborted transactions released the bus for real traffic. */
    g_assert_cmphex(k3_i2c_rtc_write_read(qts, base, 0x5a), ==, 0x5a);

    qtest_quit(qts);
}

/* Bit i is the m_aplic pending bit of the controller k3_i2c[i]. */
static uint32_t k3_i2c_m_aplic_pending(QTestState *qts)
{
    uint32_t pending = 0;

    for (unsigned int i = 0; i < ARRAY_SIZE(k3_i2c); i++) {
        unsigned int irq = k3_i2c[i].irq;
        uint32_t word = qtest_readl(qts, K3_M_APLIC_BASE + APLIC_CLRIP_BASE +
                                    (irq / 32) * 4);

        if (word & (1U << (irq % 32))) {
            pending |= 1U << i;
        }
    }

    return pending;
}

/* Level-sensitive sources only surface pending once their sourcecfg is set. */
static void k3_i2c_enable_m_aplic(QTestState *qts, unsigned int irq)
{
    qtest_writel(qts, K3_M_APLIC_BASE + APLIC_SOURCECFG_BASE + (irq - 1) * 4,
                 APLIC_SOURCECFG_LEVEL_HIGH);
}

/* Address an empty slave with the bus error interrupt enabled. */
static void k3_i2c_raise_nack_irq(QTestState *qts, uint64_t base)
{
    /* Interrupt enables travel in the same write as the trigger. */
    qtest_writel(qts, base + I2C_IDBR, I2C_EMPTY_ADDR << 1);
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_BEIE | I2C_ICR_START | I2C_ICR_TB);
}

static void test_i2c_aplic_irq(void)
{
    const unsigned int eiid = 12;
    const unsigned int irq = k3_i2c[I2C_RTC_CTRL].irq;
    const uint64_t input_word = APLIC_CLRIP_BASE + (irq / 32) * 4;
    const uint32_t input_mask = 1U << (irq % 32);
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    QTestState *qts = k3_i2c_rtc_qtest_init();

    /* Each controller raises pending on its own m_aplic source only. */
    for (unsigned int i = 0; i < ARRAY_SIZE(k3_i2c); i++) {
        uint64_t ctrl = k3_i2c[i].base;

        k3_i2c_enable_m_aplic(qts, k3_i2c[i].irq);

        /* BED without its interrupt enable leaves the line low. */
        k3_i2c_start(qts, ctrl, I2C_EMPTY_ADDR, false);
        k3_i2c_check_nack(qts, ctrl);
        g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, 0);

        k3_i2c_raise_nack_irq(qts, ctrl);
        g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, 1U << i);

        qtest_writel(qts, ctrl + I2C_ISR, I2C_ISR_BED | I2C_ISR_ACKNAK);
        g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, 0);
    }

    /* ITE alone does not raise the line; a Stop raises it via MSDIE. */
    qtest_writel(qts, base + I2C_IDBR, I2C_DS1338_ADDR << 1);
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_MSDE | I2C_ICR_MSDIE |
                 I2C_ICR_START | I2C_ICR_TB);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, 0);

    qtest_writel(qts, base + I2C_IDBR, 0x5a);
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_MSDE | I2C_ICR_MSDIE |
                 I2C_ICR_TB | I2C_ICR_STOP);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, 1U << I2C_RTC_CTRL);

    qtest_writel(qts, base + I2C_ISR, I2C_ISR_ITE | I2C_ISR_MSD);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, 0);

    /* Delegated to the S domain, the i2c2 interrupt reaches hart 0. */
    k3_route_s_aplic_irq(qts, irq, eiid);
    qtest_writel(qts, base + I2C_IDBR, I2C_DS1338_ADDR << 1);
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_ITEIE | I2C_ICR_START |
                 I2C_ICR_TB);

    g_assert_cmphex(qtest_readl(qts, K3_S_APLIC_BASE + input_word) &
                    input_mask, ==, input_mask);
    g_assert_cmphex(k3_imsic_indirect_read(qts, 0, false,
                                           ISELECT_IMSIC_EIP0), ==,
                    UINT64_C(1) << eiid);
    g_assert_cmphex(k3_csr_get(qts, 0, CSR_MIP) & MIP_SEIP, ==, MIP_SEIP);

    qtest_writel(qts, base + I2C_ISR, I2C_ISR_ITE);
    g_assert_cmphex(qtest_readl(qts, K3_S_APLIC_BASE + input_word) &
                    input_mask, ==, 0);
    k3_imsic_claim(qts, 0, false, eiid);
    g_assert_cmphex(k3_csr_get(qts, 0, CSR_MIP) & MIP_SEIP, ==, 0);

    qtest_quit(qts);
}

static void test_i2c_reset_recovery(void)
{
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    QTestState *qts = k3_i2c_rtc_qtest_init();

    qtest_writel(qts, base + I2C_ISAR, 0x5a);
    qtest_writel(qts, base + I2C_IWCR, 0xffff);
    qtest_writel(qts, base + I2C_ICR, I2C_ICR_IUE | I2C_ICR_MSDE);

    /* Leave a transaction open, then reset the unit. */
    k3_i2c_start(qts, base, I2C_DS1338_ADDR, false);
    k3_i2c_check_started(qts, base, false);
    qtest_writel(qts, base + I2C_ICR, I2C_ICR_UR);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISAR), ==, 0x5a);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ICR), ==, 0x200);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, 0);
    g_assert_cmphex(qtest_readl(qts, base + I2C_IDBR), ==, 0);
    g_assert_cmphex(qtest_readl(qts, base + I2C_IWCR), ==, 0x143a);

    /* The reset dropped the open transaction, so a fresh scan NAKs. */
    qtest_writel(qts, base + I2C_ICR, I2C_ICR_IUE | I2C_ICR_MSDE);
    k3_i2c_start(qts, base, I2C_EMPTY_ADDR, false);
    k3_i2c_check_nack(qts, base);

    /* The same open transaction, ended by a bus reset instead. */
    k3_i2c_start(qts, base, I2C_DS1338_ADDR, true);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_UB | I2C_ISR_ITE | I2C_ISR_RWM);
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_MSDE | I2C_ICR_RSTREQ);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ICR), ==,
                    I2C_ICR_IUE | I2C_ICR_MSDE);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, I2C_ISR_ITE);
    g_assert_cmphex(qtest_readl(qts, base + I2C_IBMR), ==, 0x3);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISAR), ==, 0x5a);
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_ITE);
    k3_i2c_start(qts, base, I2C_EMPTY_ADDR, false);
    k3_i2c_check_nack(qts, base);

    /* Both recovery paths leave a working controller behind. */
    g_assert_cmphex(k3_i2c_rtc_write_read(qts, base, 0x3c), ==, 0x3c);

    qtest_quit(qts);
}

static void test_i2c_master_abort(void)
{
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    uint32_t icr;
    QTestState *qts = k3_i2c_rtc_qtest_init();

    /* A master abort ends an open transaction and reports the Stop. */
    k3_i2c_start(qts, base, I2C_DS1338_ADDR, true);
    k3_i2c_check_started(qts, base, true);
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_MSDE | I2C_ICR_MA);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, I2C_ISR_MSD);
    /* MA clears once executed. */
    g_assert_cmphex(qtest_readl(qts, base + I2C_ICR), ==,
                    I2C_ICR_IUE | I2C_ICR_MSDE);
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_MSD);

    /* Read-modify-write commands after the abort are not another abort. */
    qtest_writel(qts, base + I2C_IDBR, I2C_DS1338_ADDR << 1);
    icr = qtest_readl(qts, base + I2C_ICR);
    qtest_writel(qts, base + I2C_ICR, icr | I2C_ICR_START | I2C_ICR_TB);
    k3_i2c_check_started(qts, base, false);
    /* START is not cleared by hardware, so software clears it itself. */
    qtest_writel(qts, base + I2C_ICR, icr);
    qtest_writel(qts, base + I2C_IDBR, DS1338_RAM_ADDR);
    qtest_writel(qts, base + I2C_ICR,
                 qtest_readl(qts, base + I2C_ICR) | I2C_ICR_TB);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_UB | I2C_ISR_ITE);

    /*
     * STOP without TB does not end an open transaction on its own; software
     * can latch STOP first and trigger the final byte + STOP with TB.
     */
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_ITE);
    k3_i2c_command(qts, base, I2C_ICR_STOP);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, I2C_ISR_UB);
    qtest_writel(qts, base + I2C_IDBR, 0x55);
    qtest_writel(qts, base + I2C_ICR,
                 qtest_readl(qts, base + I2C_ICR) | I2C_ICR_TB);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_ITE | I2C_ISR_MSD);
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_ITE | I2C_ISR_MSD);

    /* An idle unit has nothing to abort, so no Stop is reported. */
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_MSDE | I2C_ICR_MA);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, 0);

    /* Without stop detection enabled, the abort stays silent. */
    k3_i2c_start(qts, base, I2C_DS1338_ADDR, false);
    k3_i2c_check_started(qts, base, false);
    qtest_writel(qts, base + I2C_ICR, I2C_ICR_IUE | I2C_ICR_MA);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, 0);

    /* Clearing IUE in mid-transfer releases the bus as well. */
    k3_i2c_start(qts, base, I2C_DS1338_ADDR, false);
    k3_i2c_check_started(qts, base, false);
    qtest_writel(qts, base + I2C_ICR, 0);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, 0);

    /* Every abort released the bus: a fresh scan NAKs and traffic works. */
    qtest_writel(qts, base + I2C_ICR, I2C_ICR_IUE | I2C_ICR_MSDE);
    k3_i2c_start(qts, base, I2C_EMPTY_ADDR, false);
    k3_i2c_check_nack(qts, base);
    g_assert_cmphex(k3_i2c_rtc_write_read(qts, base, 0x69), ==, 0x69);

    qtest_quit(qts);
}

static void test_i2c_repeated_start_switch(void)
{
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    const uint8_t second_addr = I2C_DS1338_ADDR + 1;
    QTestState *qts = qtest_init(
        "-M k3-pico-itx -bios none -display none -nodefaults "
        "-device ds1338,bus=i2c2-bus,address=0x68 "
        "-device ds1338,bus=i2c2-bus,address=0x69");

    /* Write 0xa1 to the first RTC without sending STOP. */
    k3_i2c_start(qts, base, I2C_DS1338_ADDR, false);
    k3_i2c_check_started(qts, base, false);
    k3_i2c_send_byte(qts, base, DS1338_RAM_ADDR);
    k3_i2c_send_byte(qts, base, 0xa1);

    /* Repeated START directly to the second RTC writes 0xb2 there. */
    k3_i2c_start(qts, base, second_addr, false);
    k3_i2c_check_started(qts, base, false);
    k3_i2c_send_byte(qts, base, DS1338_RAM_ADDR);
    k3_i2c_send_byte(qts, base, 0xb2);

    /*
     * Repeated START to an unpopulated address must rescan and NAK rather
     * than continuing to address the previous slave, and must abort the
     * active transaction with an automatic Stop.
     */
    k3_i2c_start(qts, base, I2C_EMPTY_ADDR, false);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_BED | I2C_ISR_ACKNAK | I2C_ISR_MSD);
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_BED | I2C_ISR_MSD);

    /* Read both RTCs back to verify each received its own byte. */
    k3_i2c_start(qts, base, I2C_DS1338_ADDR, false);
    k3_i2c_check_started(qts, base, false);
    k3_i2c_send_byte(qts, base, DS1338_RAM_ADDR);
    k3_i2c_start(qts, base, I2C_DS1338_ADDR, true);
    k3_i2c_check_started(qts, base, true);
    k3_i2c_command(qts, base, I2C_ICR_TB | I2C_ICR_STOP | I2C_ICR_ACKNAK);
    g_assert_cmphex(qtest_readl(qts, base + I2C_IDBR), ==, 0xa1);
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_IRF | I2C_ISR_MSD);

    k3_i2c_start(qts, base, second_addr, false);
    k3_i2c_check_started(qts, base, false);
    k3_i2c_send_byte(qts, base, DS1338_RAM_ADDR);
    k3_i2c_start(qts, base, second_addr, true);
    k3_i2c_check_started(qts, base, true);
    k3_i2c_command(qts, base, I2C_ICR_TB | I2C_ICR_STOP | I2C_ICR_ACKNAK);
    g_assert_cmphex(qtest_readl(qts, base + I2C_IDBR), ==, 0xb2);
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_IRF | I2C_ISR_MSD);

    qtest_quit(qts);
}

static void test_i2c_reset_irq(void)
{
    const unsigned int irq = k3_i2c[I2C_RTC_CTRL].irq;
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    const uint32_t pending = 1U << I2C_RTC_CTRL;
    QTestState *qts = k3_i2c_rtc_qtest_init();

    k3_i2c_enable_m_aplic(qts, irq);

    /* A unit reset withdraws an interrupt that is already pending. */
    k3_i2c_raise_nack_irq(qts, base);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, pending);
    qtest_writel(qts, base + I2C_ICR, I2C_ICR_UR);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, 0);

    /* So does a system reset. */
    k3_i2c_raise_nack_irq(qts, base);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, pending);
    qtest_system_reset(qts);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, 0);

    /* A transfer in progress does not survive a system reset. */
    k3_i2c_start(qts, base, I2C_DS1338_ADDR, false);
    k3_i2c_check_started(qts, base, false);
    qtest_system_reset(qts);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ICR), ==, 0x200);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, 0);

    /* The stale transaction is gone: a fresh scan NAKs. */
    k3_i2c_start(qts, base, I2C_EMPTY_ADDR, false);
    k3_i2c_check_nack(qts, base);

    /* Once driven again, the line still follows the interrupt enables. */
    k3_i2c_enable_m_aplic(qts, irq);
    k3_i2c_raise_nack_irq(qts, base);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, pending);
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_BED | I2C_ISR_ACKNAK);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, 0);

    qtest_quit(qts);
}

/* FIFO mode starts with an empty TX FIFO, which reports TXE at once. */
static void k3_i2c_fifo_enable(QTestState *qts, uint64_t base,
                               uint32_t enables)
{
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_FIFOEN | I2C_ICR_MSDE | enables);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, I2C_ISR_TXE);
}

/* Push one entry without acknowledging the FIFO-empty event. */
static void k3_i2c_fifo_push_raw(QTestState *qts, uint64_t base,
                                  uint32_t command, uint8_t byte)
{
    qtest_writel(qts, base + I2C_WFIFO, I2C_FIFO_ENTRY(command, byte));
}

/* Push one entry, acknowledging a TXE that was pending before the write. */
static void k3_i2c_fifo_push(QTestState *qts, uint64_t base, uint32_t command,
                             uint8_t byte)
{
    bool txe_pending = qtest_readl(qts, base + I2C_ISR) & I2C_ISR_TXE;

    k3_i2c_fifo_push_raw(qts, base, command, byte);
    if (txe_pending) {
        qtest_writel(qts, base + I2C_ISR, I2C_ISR_TXE);
    }
}

/* Acknowledge the finished transaction and start the next one with TXBEGIN. */
static void k3_i2c_fifo_next(QTestState *qts, uint64_t base, uint32_t enables)
{
    qtest_writel(qts, base + I2C_ISR,
                 I2C_ISR_MSD | I2C_ISR_TXDONE | I2C_ISR_TXE);
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_FIFOEN | I2C_ICR_MSDE |
                 I2C_ICR_TXBEGIN | enables);
}

/*
 * Select the RTC RAM, then turn the transaction into a read with a repeated
 * START.  The gate must already be open, so that every entry runs at once.
 */
static void k3_i2c_fifo_rtc_select(QTestState *qts, uint64_t base)
{
    k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB,
                     I2C_DS1338_ADDR << 1);
    k3_i2c_fifo_push(qts, base, I2C_ICR_TB, DS1338_RAM_ADDR);
    k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB,
                     I2C_DS1338_ADDR << 1 | 1);
}

/* Read count bytes of the RTC RAM and take them out of the RX FIFO. */
static void k3_i2c_fifo_rtc_read(QTestState *qts, uint64_t base,
                                 uint8_t *readback, size_t count)
{
    size_t i;

    k3_i2c_fifo_rtc_select(qts, base);
    for (i = 0; i < count; i++) {
        k3_i2c_fifo_push(qts, base,
                         I2C_ICR_TB |
                         (i == count - 1 ? I2C_ICR_STOP | I2C_ICR_ACKNAK : 0),
                         0);
    }
    for (i = 0; i < count; i++) {
        readback[i] = qtest_readl(qts, base + I2C_RFIFO);
    }
}

static void test_i2c_fifo_transfer(void)
{
    static const uint8_t block[] = { 0x21, 0x22, 0x23, 0x24 };
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    QTestState *qts = k3_i2c_rtc_qtest_init();

    /* Outside FIFO mode, and under DMA, software cannot fill the FIFO. */
    k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB,
                     I2C_EMPTY_ADDR << 1);
    k3_i2c_fifo_enable(qts, base, 0);
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_FIFOEN | I2C_ICR_DMA_EN);
    k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB,
                     I2C_EMPTY_ADDR << 1);
    g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_WPTR), ==, 0);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, 0);

    /* In FIFO mode the ICR command bits no longer drive the IDBR path. */
    qtest_writel(qts, base + I2C_IDBR, I2C_EMPTY_ADDR << 1);
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_FIFOEN | I2C_ICR_MSDE |
                 I2C_ICR_START | I2C_ICR_TB);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, 0);

    /*
     * The first transaction runs as its entries arrive: a write to the RTC.
     * Entries drain with each push, so the FIFO reports TXE after each one.
     */
    k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB,
                     I2C_DS1338_ADDR << 1);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_UB | I2C_ISR_TXE);
    k3_i2c_fifo_push(qts, base, I2C_ICR_TB, DS1338_RAM_ADDR);
    for (size_t i = 0; i < ARRAY_SIZE(block) - 1; i++) {
        k3_i2c_fifo_push(qts, base, I2C_ICR_TB, block[i]);
        g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                        I2C_ISR_UB | I2C_ISR_TXE);
    }
    k3_i2c_fifo_push(qts, base, I2C_ICR_TB | I2C_ICR_STOP,
                     block[ARRAY_SIZE(block) - 1]);
    /* STOP ends the transaction; its control word stays visible in the ICR. */
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_MSD | I2C_ISR_TXDONE | I2C_ISR_TXE);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ICR), ==,
                    I2C_ICR_IUE | I2C_ICR_FIFOEN | I2C_ICR_MSDE |
                    I2C_ICR_STOP);

    /* TXBEGIN lets the next transaction in; its entries then run one by one. */
    k3_i2c_fifo_next(qts, base, 0);
    k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB,
                     I2C_DS1338_ADDR << 1);
    k3_i2c_fifo_push(qts, base, I2C_ICR_TB, DS1338_RAM_ADDR);
    k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB,
                     I2C_DS1338_ADDR << 1 | 1);
    /* A repeated START keeps the transaction open, so there is no TXDONE. */
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_UB | I2C_ISR_RWM | I2C_ISR_TXE);
    for (size_t i = 0; i < ARRAY_SIZE(block); i++) {
        bool last = i == ARRAY_SIZE(block) - 1;

        k3_i2c_fifo_push(qts, base,
                         I2C_ICR_TB |
                         (last ? I2C_ICR_STOP | I2C_ICR_ACKNAK : 0), 0);
        g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                        last ? I2C_ISR_ACKNAK | I2C_ISR_MSD |
                               I2C_ISR_TXDONE | I2C_ISR_TXE
                             : I2C_ISR_UB | I2C_ISR_RWM | I2C_ISR_TXE);
        g_assert_cmphex(qtest_readl(qts, base + I2C_RFIFO_WPTR), ==, i + 1);
    }
    /* Hardware cleared TXBEGIN when the STOP went out. */
    g_assert_cmphex(qtest_readl(qts, base + I2C_ICR), ==,
                    I2C_ICR_IUE | I2C_ICR_FIFOEN | I2C_ICR_MSDE |
                    I2C_ICR_STOP | I2C_ICR_ACKNAK);
    g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_WPTR), ==,
                    qtest_readl(qts, base + I2C_WFIFO_RPTR));

    /* The bytes received over the repeated START come out in order. */
    for (size_t i = 0; i < ARRAY_SIZE(block); i++) {
        g_assert_cmphex(qtest_readl(qts, base + I2C_RFIFO), ==, block[i]);
    }
    g_assert_cmphex(qtest_readl(qts, base + I2C_RFIFO_RPTR), ==,
                    ARRAY_SIZE(block));

    /* In FIFO mode a master abort ends the transaction like a STOP does. */
    k3_i2c_fifo_next(qts, base, 0);
    k3_i2c_fifo_rtc_select(qts, base);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_UB | I2C_ISR_RWM | I2C_ISR_TXE);
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_FIFOEN | I2C_ICR_MSDE | I2C_ICR_MA);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_MSD | I2C_ISR_TXDONE | I2C_ISR_TXE);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ICR) & I2C_ICR_TXBEGIN, ==, 0);

    qtest_quit(qts);
}

static void test_i2c_fifo_txbegin(void)
{
    /* The data bytes of entries[], which repeat them one entry later. */
    static const uint8_t block[] = { 0x31, 0x32, 0x33, 0x34, 0x35, 0x36 };
    static const struct {
        uint32_t command;
        uint8_t byte;
    } entries[] = {
        { I2C_ICR_START | I2C_ICR_TB, I2C_DS1338_ADDR << 1 },
        { I2C_ICR_TB, DS1338_RAM_ADDR },
        { I2C_ICR_TB, 0x31 },
        { I2C_ICR_TB, 0x32 },
        { I2C_ICR_TB, 0x33 },
        { I2C_ICR_TB, 0x34 },
        { I2C_ICR_TB, 0x35 },
        { I2C_ICR_TB | I2C_ICR_STOP, 0x36 },
    };
    const unsigned int irq = k3_i2c[I2C_RTC_CTRL].irq;
    const uint32_t pending = 1U << I2C_RTC_CTRL;
    const uint32_t enables = I2C_ICR_TXEIE | I2C_ICR_TXDONEIE;
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    uint8_t readback[ARRAY_SIZE(block)] = { 0 };
    QTestState *qts = k3_i2c_rtc_qtest_init();

    k3_i2c_enable_m_aplic(qts, irq);
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_FIFOEN | I2C_ICR_MSDE | enables);
    /* Enabling FIFO mode reports the empty TX FIFO, here as an interrupt. */
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, I2C_ISR_TXE);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, pending);
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_TXE);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, 0);

    /* An address-only transaction ends with TXDONE and gates the FIFO. */
    k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB | I2C_ICR_STOP,
                     I2C_DS1338_ADDR << 1);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_MSD | I2C_ISR_TXDONE | I2C_ISR_TXE);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, pending);
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_MSD | I2C_ISR_TXDONE);

    /* Queue the next transaction without clearing the previous TXE. */
    for (size_t i = 0; i < ARRAY_SIZE(entries); i++) {
        k3_i2c_fifo_push_raw(qts, base, entries[i].command, entries[i].byte);
        g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_WPTR), ==,
                        (i + 2) % ARRAY_SIZE(entries));
    }
    g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_RPTR), ==, 1);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, I2C_ISR_TXE);

    k3_i2c_fifo_push_raw(qts, base, I2C_ICR_TB | I2C_ICR_STOP, 0x77);
    g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_WPTR), ==, 1);

    /* TXBEGIN starts the queued transaction without a TXE W1C. */
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_FIFOEN | I2C_ICR_MSDE |
                 I2C_ICR_TXBEGIN | enables);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_MSD | I2C_ISR_TXDONE | I2C_ISR_TXE);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, pending);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ICR), ==,
                    I2C_ICR_IUE | I2C_ICR_FIFOEN | I2C_ICR_MSDE |
                    I2C_ICR_STOP | enables);
    g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_RPTR), ==, 1);

    /* They reached the RTC once and in order; the dropped one did not. */
    k3_i2c_fifo_next(qts, base, enables);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, 0);
    k3_i2c_fifo_rtc_read(qts, base, readback, ARRAY_SIZE(block));
    g_assert_cmpmem(readback, sizeof(readback), block, sizeof(block));

    qtest_quit(qts);
}

static void test_i2c_fifo_refill(void)
{
    static const uint8_t block[] = { 0x41, 0x42, 0x43 };
    const unsigned int irq = k3_i2c[I2C_RTC_CTRL].irq;
    const uint32_t pending = 1U << I2C_RTC_CTRL;
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    uint8_t readback[ARRAY_SIZE(block)] = { 0 };
    QTestState *qts = k3_i2c_rtc_qtest_init();

    k3_i2c_enable_m_aplic(qts, irq);
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_FIFOEN | I2C_ICR_MSDE |
                 I2C_ICR_TXEIE | I2C_ICR_TXDONEIE);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, I2C_ISR_TXE);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, pending);

    /* Fill the first batch while TXE is latched; it must not drain yet. */
    k3_i2c_fifo_push_raw(qts, base, I2C_ICR_START | I2C_ICR_TB,
                         I2C_DS1338_ADDR << 1);
    k3_i2c_fifo_push_raw(qts, base, I2C_ICR_TB, DS1338_RAM_ADDR);
    k3_i2c_fifo_push_raw(qts, base, I2C_ICR_TB, block[0]);
    g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_RPTR), ==, 0);
    g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_WPTR), ==, 3);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, I2C_ISR_TXE);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, pending);

    /* Clearing the old TXE lets the controller consume that batch. */
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_TXE);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_UB | I2C_ISR_TXE);
    g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_RPTR), ==, 3);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, pending);

    /* Refill an active transaction, then acknowledge TXE to finish it. */
    k3_i2c_fifo_push_raw(qts, base, I2C_ICR_TB, block[1]);
    k3_i2c_fifo_push_raw(qts, base, I2C_ICR_TB | I2C_ICR_STOP, block[2]);
    g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_RPTR), ==, 3);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_UB | I2C_ISR_TXE);
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_TXE);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_MSD | I2C_ISR_TXDONE | I2C_ISR_TXE);
    g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_RPTR), ==, 5);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, pending);

    k3_i2c_fifo_next(qts, base, I2C_ICR_TXEIE | I2C_ICR_TXDONEIE);
    k3_i2c_fifo_rtc_read(qts, base, readback, ARRAY_SIZE(readback));
    g_assert_cmpmem(readback, sizeof(readback), block, sizeof(block));
    qtest_quit(qts);
}

static void test_i2c_fifo_rx(void)
{
    /* One byte more than the RX FIFO holds, so the last one overruns. */
    static const uint8_t block[] = {
        0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
        0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xf0, 0x0f, 0x5a,
    };
    const unsigned int irq = k3_i2c[I2C_RTC_CTRL].irq;
    const uint32_t pending = 1U << I2C_RTC_CTRL;
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    uint8_t readback[ARRAY_SIZE(block) - 1] = { 0 };
    uint32_t level;
    QTestState *qts = k3_i2c_rtc_qtest_init();

    /*
     * Store the block in the RTC RAM.  Entries drain as they arrive, so one
     * transaction may be longer than the TX FIFO.
     */
    k3_i2c_fifo_enable(qts, base, 0);
    k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB,
                     I2C_DS1338_ADDR << 1);
    k3_i2c_fifo_push(qts, base, I2C_ICR_TB, DS1338_RAM_ADDR);
    for (size_t i = 0; i < ARRAY_SIZE(block); i++) {
        k3_i2c_fifo_push(qts, base,
                         I2C_ICR_TB |
                         (i == ARRAY_SIZE(block) - 1 ? I2C_ICR_STOP : 0),
                         block[i]);
    }

    /* Read it back without draining, and watch the RX FIFO fill up. */
    k3_i2c_fifo_next(qts, base,
                     I2C_ICR_RXHFIE | I2C_ICR_RXFIE | I2C_ICR_RXOVIE);
    k3_i2c_enable_m_aplic(qts, irq);
    k3_i2c_fifo_rtc_select(qts, base);
    for (size_t i = 0; i < ARRAY_SIZE(block); i++) {
        bool last = i == ARRAY_SIZE(block) - 1;

        k3_i2c_fifo_push(qts, base,
                         I2C_ICR_TB |
                         (last ? I2C_ICR_STOP | I2C_ICR_ACKNAK : 0), 0);
        /* Half full stays reported while nothing is drained. */
        level = I2C_ISR_UB | I2C_ISR_RWM | I2C_ISR_TXE;
        if (i >= 7) {
            level |= I2C_ISR_RXHF;
        }
        if (i == ARRAY_SIZE(block) - 2) {
            level |= I2C_ISR_RXF;
        }
        if (last) {
            /* The byte does not fit, and the STOP ends the transaction. */
            level = I2C_ISR_RXOV | I2C_ISR_ACKNAK | I2C_ISR_MSD |
                    I2C_ISR_TXDONE | I2C_ISR_TXE;
        }
        g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, level);

        /* Each level reaches the m_aplic through its own interrupt enable. */
        if (i == 7 || i == 8 || i == ARRAY_SIZE(block) - 2 || last) {
            g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, pending);
        } else {
            g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, 0);
        }
        if (i == 7 || i == 8) {
            /*
             * RXHF is raised again with every byte that arrives while the
             * FIFO is still at or above half full.  Software that wants the
             * full level masks it and waits for RXF.
             */
            qtest_writel(qts, base + I2C_ISR, I2C_ISR_RXHF);
            if (i == 8) {
                qtest_writel(qts, base + I2C_ICR,
                             I2C_ICR_IUE | I2C_ICR_FIFOEN | I2C_ICR_MSDE |
                             I2C_ICR_RXFIE | I2C_ICR_RXOVIE);
            }
            g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, 0);
        } else if (i == ARRAY_SIZE(block) - 2) {
            qtest_writel(qts, base + I2C_ISR, I2C_ISR_RXHF | I2C_ISR_RXF);
            g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, 0);
        }
    }
    qtest_writel(qts, base + I2C_ISR,
                 I2C_ISR_RXOV | I2C_ISR_MSD | I2C_ISR_TXDONE | I2C_ISR_TXE);
    g_assert_cmphex(k3_i2c_m_aplic_pending(qts), ==, 0);
    g_assert_cmphex(qtest_readl(qts, base + I2C_RFIFO_WPTR), ==, 0);
    g_assert_cmphex(qtest_readl(qts, base + I2C_RFIFO_RPTR), ==, 0);

    /* The sixteen bytes that fit come out in order; the last one is lost. */
    for (size_t i = 0; i < ARRAY_SIZE(readback); i++) {
        readback[i] = qtest_readl(qts, base + I2C_RFIFO);
    }
    g_assert_cmphex(qtest_readl(qts, base + I2C_RFIFO_RPTR), ==, 0);
    g_assert_cmpmem(readback, sizeof(readback), block, sizeof(readback));
    g_assert_cmphex(qtest_readl(qts, base + I2C_RFIFO), ==, 0);

    qtest_quit(qts);
}

static void test_i2c_fifo_flush(void)
{
    static const uint64_t tx_ptr[] = { I2C_WFIFO_RPTR, I2C_WFIFO_WPTR };
    static const uint64_t rx_ptr[] = { I2C_RFIFO_RPTR, I2C_RFIFO_WPTR };
    static const uint8_t stored[] = { 0xa5, 0x5a };
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    uint8_t untouched = 0xff;
    QTestState *qts = k3_i2c_rtc_qtest_init();

    k3_i2c_fifo_enable(qts, base, 0);

    /* Writing 0 to either TX pointer drops the entries queued behind it. */
    for (size_t i = 0; i < ARRAY_SIZE(tx_ptr); i++) {
        /* Each round needs a finished transaction to gate the FIFO. */
        k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB | I2C_ICR_STOP,
                         I2C_DS1338_ADDR << 1);
        qtest_writel(qts, base + I2C_ISR,
                     I2C_ISR_MSD | I2C_ISR_TXDONE | I2C_ISR_TXE);

        k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB,
                         I2C_DS1338_ADDR << 1);
        k3_i2c_fifo_push(qts, base, I2C_ICR_TB | I2C_ICR_STOP, 0xff);
        /* The address entry left both pointers at 1. */
        g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_WPTR), ==, 3);
        g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_RPTR), ==, 1);

        qtest_writel(qts, base + tx_ptr[i], 0);
        g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_WPTR), ==, 0);
        g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_RPTR), ==, 0);

        /* TXBEGIN then finds nothing to send, so no transaction ends. */
        qtest_writel(qts, base + I2C_ICR,
                     I2C_ICR_IUE | I2C_ICR_FIFOEN | I2C_ICR_MSDE |
                     I2C_ICR_TXBEGIN);
        g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, 0);
    }

    /* Neither flushed write reached the RTC: its RAM is still zero. */
    k3_i2c_fifo_rtc_read(qts, base, &untouched, 1);
    g_assert_cmphex(untouched, ==, 0);
    /* The RX rounds below start from zeroed RX pointers. */
    qtest_writel(qts, base + I2C_RFIFO_RPTR, 0);

    /* A real write stores two bytes for the RX rounds. */
    k3_i2c_fifo_next(qts, base, 0);
    k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB,
                     I2C_DS1338_ADDR << 1);
    k3_i2c_fifo_push(qts, base, I2C_ICR_TB, DS1338_RAM_ADDR);
    k3_i2c_fifo_push(qts, base, I2C_ICR_TB, stored[0]);
    k3_i2c_fifo_push(qts, base, I2C_ICR_TB | I2C_ICR_STOP, stored[1]);

    /* Writing 0 to either RX pointer drops the bytes not read yet. */
    for (size_t i = 0; i < ARRAY_SIZE(rx_ptr); i++) {
        uint8_t byte;

        k3_i2c_fifo_next(qts, base, 0);
        k3_i2c_fifo_rtc_select(qts, base);
        k3_i2c_fifo_push(qts, base, I2C_ICR_TB, 0);
        k3_i2c_fifo_push(qts, base, I2C_ICR_TB | I2C_ICR_STOP |
                         I2C_ICR_ACKNAK, 0);
        byte = qtest_readl(qts, base + I2C_RFIFO);
        g_assert_cmphex(byte, ==, stored[0]);
        g_assert_cmphex(qtest_readl(qts, base + I2C_RFIFO_WPTR), ==, 2);
        g_assert_cmphex(qtest_readl(qts, base + I2C_RFIFO_RPTR), ==, 1);

        qtest_writel(qts, base + rx_ptr[i], 0);
        g_assert_cmphex(qtest_readl(qts, base + I2C_RFIFO_WPTR), ==, 0);
        g_assert_cmphex(qtest_readl(qts, base + I2C_RFIFO_RPTR), ==, 0);
        /* The byte still queued is gone, not left over at index 0. */
        g_assert_cmphex(qtest_readl(qts, base + I2C_RFIFO), ==, 0);
    }

    qtest_quit(qts);
}

static void test_i2c_fifo_recovery(void)
{
    static const uint64_t ptr[] = {
        I2C_WFIFO_WPTR, I2C_WFIFO_RPTR, I2C_RFIFO_WPTR, I2C_RFIFO_RPTR,
    };
    static const uint8_t stored[] = { 0x3c, 0x00 };
    const uint64_t base = k3_i2c[I2C_RTC_CTRL].base;
    uint8_t readback[ARRAY_SIZE(stored)] = { 0 };
    QTestState *qts = k3_i2c_rtc_qtest_init();

    k3_i2c_fifo_enable(qts, base, 0);

    /* A finished transaction gates the FIFO, so two entries queue together. */
    k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB | I2C_ICR_STOP,
                     I2C_DS1338_ADDR << 1);
    qtest_writel(qts, base + I2C_ISR,
                 I2C_ISR_MSD | I2C_ISR_TXDONE | I2C_ISR_TXE);
    k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB,
                     I2C_EMPTY_ADDR << 1);
    k3_i2c_fifo_push(qts, base, I2C_ICR_TB | I2C_ICR_STOP, 0x5a);

    /* The NAKed address aborts the run; the entry behind it stays queued. */
    qtest_writel(qts, base + I2C_ICR,
                 I2C_ICR_IUE | I2C_ICR_FIFOEN | I2C_ICR_MSDE |
                 I2C_ICR_TXBEGIN);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_BED | I2C_ISR_ACKNAK);
    g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_WPTR), ==, 3);
    g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_RPTR), ==, 2);
    /* The abort locked the gate again and cleared TXBEGIN with it. */
    g_assert_cmphex(qtest_readl(qts, base + I2C_ICR) & I2C_ICR_TXBEGIN, ==, 0);

    /*
     * A new entry waits behind the gate: it neither runs nor reports a
     * completed transaction.
     */
    k3_i2c_fifo_push(qts, base, I2C_ICR_TB | I2C_ICR_STOP, 0x5a);
    g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_WPTR), ==, 4);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_BED | I2C_ISR_ACKNAK);

    /*
     * Software flushes the leftover entry, clears the error, and opens the
     * gate again for the retry.
     */
    qtest_writel(qts, base + I2C_WFIFO_WPTR, 0);
    qtest_writel(qts, base + I2C_ISR, I2C_ISR_BED);
    g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_RPTR), ==, 0);
    k3_i2c_fifo_next(qts, base, 0);
    k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB,
                     I2C_DS1338_ADDR << 1);
    k3_i2c_fifo_push(qts, base, I2C_ICR_TB, DS1338_RAM_ADDR);
    k3_i2c_fifo_push(qts, base, I2C_ICR_TB | I2C_ICR_STOP, stored[0]);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==,
                    I2C_ISR_MSD | I2C_ISR_TXDONE | I2C_ISR_TXE);
    k3_i2c_fifo_next(qts, base, 0);
    k3_i2c_fifo_rtc_read(qts, base, readback, ARRAY_SIZE(readback));
    g_assert_cmpmem(readback, sizeof(readback), stored, sizeof(stored));

    /* Leave an entry queued, so the reset has FIFO state to clear. */
    k3_i2c_fifo_push(qts, base, I2C_ICR_START | I2C_ICR_TB,
                     I2C_DS1338_ADDR << 1);
    g_assert_cmphex(qtest_readl(qts, base + I2C_WFIFO_WPTR), ==, 1);

    /* A unit reset clears the FIFOs with the other registers. */
    qtest_writel(qts, base + I2C_ICR, I2C_ICR_UR);
    g_assert_cmphex(qtest_readl(qts, base + I2C_ISR), ==, 0);
    for (size_t i = 0; i < ARRAY_SIZE(ptr); i++) {
        g_assert_cmphex(qtest_readl(qts, base + ptr[i]), ==, 0);
    }

    /* FIFO mode comes back with the RTC content intact. */
    k3_i2c_fifo_enable(qts, base, 0);
    k3_i2c_fifo_rtc_read(qts, base, readback, ARRAY_SIZE(readback));
    g_assert_cmpmem(readback, sizeof(readback), stored, sizeof(stored));

    qtest_quit(qts);
}


int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    if (qtest_has_machine("k3-pico-itx")) {
        qtest_add_func("spacemit-k3-i2c/reset-values", test_i2c_reset_values);
        if (qtest_has_device("ds1338")) {
            qtest_add_func("spacemit-k3-i2c/transfer", test_i2c_transfer);
            qtest_add_func("spacemit-k3-i2c/receive-nack",
                           test_i2c_receive_nack);
            qtest_add_func("spacemit-k3-i2c/nack", test_i2c_nack);
            qtest_add_func("spacemit-k3-i2c/aplic-irq", test_i2c_aplic_irq);
            qtest_add_func("spacemit-k3-i2c/reset-recovery",
                           test_i2c_reset_recovery);
            qtest_add_func("spacemit-k3-i2c/master-abort",
                           test_i2c_master_abort);
            qtest_add_func("spacemit-k3-i2c/repeated-start-switch",
                           test_i2c_repeated_start_switch);
            qtest_add_func("spacemit-k3-i2c/reset-irq", test_i2c_reset_irq);
            qtest_add_func("spacemit-k3-i2c/fifo-transfer",
                           test_i2c_fifo_transfer);
            qtest_add_func("spacemit-k3-i2c/fifo-refill", test_i2c_fifo_refill);
            qtest_add_func("spacemit-k3-i2c/fifo-txbegin",
                           test_i2c_fifo_txbegin);
            qtest_add_func("spacemit-k3-i2c/fifo-rx", test_i2c_fifo_rx);
            qtest_add_func("spacemit-k3-i2c/fifo-flush", test_i2c_fifo_flush);
            qtest_add_func("spacemit-k3-i2c/fifo-recovery",
                           test_i2c_fifo_recovery);
        }
        if (qtest_has_device("i2c-echo")) {
            qtest_add_func("spacemit-k3-i2c/data-nack", test_i2c_data_nack);
            qtest_add_func("spacemit-k3-i2c/fifo-data-nack",
                           test_i2c_fifo_data_nack);
        }
    }

    return g_test_run();
}
