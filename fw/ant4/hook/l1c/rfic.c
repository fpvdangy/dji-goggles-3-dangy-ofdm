/* SPDX-License-Identifier: MIT */
/* The RFIC RC path comes from stock L1C 0x7301cffa and 0x73023cb4.
 * Cold AFE 247 MHz PLL & RX ADC bring-up comes from stock L1C 0x730364e8
 * and stock L1C tables 0x4825c / 0x48424 (strictly RX-only; TX DAC 0x9400..97ff omitted). */
#include "../s2/s2_cm7.h"
#include "rfic.h"

#define AFE_BASE 0x48058000u
#define AFE_PLL_EN_REGISTER 0x48058100u
#define AFE_LOCK_REGISTER 0x48058180u
#define PMU_AFE_HANDSHAKE 0x40004028u
#define RFIC_SPI_BASE 0x52008800u
#define RFIC_SPI_STRIDE 0x800u
#define RFIC_SPI_COMPANION 0x52100000u
#define RFIC_SPI_COMPANION_STRIDE 0x1000u
#define SPI_WRITE_DONE (1u << 1)
#define SPI_READ_DONE (1u << 2)
#define SPI_POLL_LIMIT 4096u
#define RC_POLL_LIMIT 100u
#define RC_DONE (1u << 5)

struct reg16_pair {
    uint16_t off;
    uint16_t val;
};

static void delay_us(uint32_t us)
{
    for (volatile uint32_t i = 0u; i < us * 100u; i++) cm7_nop();
}

/* RF GPIO controller at 0x5200c810 (stock L1C 0x11108 / 0x11b3c / 0x11b64). */
static uint32_t rf_gpio_map(uint32_t pin)
{
    if (pin >= 24u) pin += 40u;
    if (pin >= 72u && pin <= 80u) pin = 152u - pin;
    return pin;
}

static void rf_gpio_set(uint32_t pin, int high)
{
    uint32_t m = rf_gpio_map(pin);
    volatile uint32_t *reg = (volatile uint32_t *)(uintptr_t)(0x5200c810u + (m >> 3) * 4u);
    uint32_t bit = 1u << (m & 7u);
    if (high) *reg |= bit;
    else      *reg &= ~bit;
}

/* Cold-boot RFIC power rails and hardware reset pulse (stock L1C 0x7303763c / 0x7301a1ac). */
static void rfic_hw_power_reset(void)
{
    /* Route physical RF GPIO pads to the 0x5200c8xx RF GPIO controller (live-verified: +15 dB RX
     * sensitivity jump once the external 5.8 GHz FEM RX LNAs actually receive Bank 1/2 drives!). */
#ifndef S2_FEM_NO_ROUTE
    S2_REG32(0x400050d0u) = 0x00010060u;
#endif
    S2_REG32(0x520000f8u) = 0u;
    S2_REG32(0x5200cc18u) = 0u;
    S2_REG32(0x5200cc38u) = 0u;
    /* Enable RF GPIO output drivers (stock L1C 0x71011da4: reset default 0xffffffff holds pads off/hw-muxed) */
    S2_REG32(0x5200c868u) = 0u;
    S2_REG32(0x5200c86cu) = 0u;
    S2_REG32(0x5200c870u) = 0u;
    rf_gpio_set(32u, 1);
    rf_gpio_set(36u, 1);
    delay_us(5000u);
    rf_gpio_set(22u, 0);
    rf_gpio_set(23u, 0);
    for (uint32_t p = 37u; p <= 40u; p++) rf_gpio_set(p, 0);
    delay_us(5000u);
    rf_gpio_set(37u, 1);
    rf_gpio_set(38u, 1);
    delay_us(5000u);
    /* Match live stock active RF GPIO state: 0x5200c82c=0xf0, c834=0x0c, c838=0x00 */
    rf_gpio_set(32u, 0);
    rf_gpio_set(36u, 0);
    S2_REG32(0x5200c82cu) = 0x000000f0u;
    cm7_dsb();
}

int s2_amt_lite_init_afe(void)
{
    static const struct reg16_pair pre_pll[] = {
        { 0x0104u, 0x0001u }, { 0x0108u, 0x0001u }, { 0x0124u, 0x0000u },
        { 0x0120u, 0x0025u }, /* 247 MHz ADC clock */
        { 0x0128u, 0x0002u }, { 0x0130u, 0x0000u }, { 0x0134u, 0x0007u },
        { 0x010cu, 0x0000u }, { 0x0110u, 0x0001u }, { 0x0114u, 0x0000u },
        { 0x0160u, 0x0000u }, { 0x0164u, 0x0000u },
    };
    static const struct reg16_pair rx_adc_pre[] = {
        { 0x0014u, 0x0080u }, { 0x0018u, 0x0080u }, { 0x001cu, 0x0003u },
        { 0x0020u, 0x0000u }, { 0x0024u, 0x0006u }, { 0x0028u, 0x0004u },
        { 0x002cu, 0x0000u }, { 0x0030u, 0x0000u }, { 0x0034u, 0x0001u },
        { 0x0038u, 0x0000u }, { 0x003cu, 0x0000u }, { 0x0040u, 0x0001u },
        { 0x0044u, 0x0000u }, { 0x0048u, 0x0000u }, { 0x004cu, 0x0000u },
        { 0x0054u, 0x0001u }, { 0x0058u, 0x0000u }, { 0x005cu, 0x0001u },
        { 0x0060u, 0x0000u }, { 0x0080u, 0x0000u }, { 0x0084u, 0x0001u },
    };
    static const struct reg16_pair rx_adc_en[] = {
        { 0x0050u, 0x0000u }, { 0x0008u, 0x0001u }, { 0x000cu, 0x0001u },
        { 0x0004u, 0x0001u }, { 0x0010u, 0x0000u }, { 0x0000u, 0x0001u },
    };

    if ((S2_REG32(AFE_LOCK_REGISTER) & 1u) != 0u) {
        /* Force clean 247 MHz PLL & 4-ADC re-init if warm reset preserved stock O4 AFE lock. */
        S2_REG32(AFE_PLL_EN_REGISTER) = 0u;
        delay_us(20u);
    }

    for (size_t i = 0u; i < sizeof(pre_pll) / sizeof(pre_pll[0]); i++) {
        S2_REG32(AFE_BASE + pre_pll[i].off) = pre_pll[i].val;
    }
    delay_us(10u);
    S2_REG32(AFE_PLL_EN_REGISTER) = 1u;

    int locked = 0;
    for (unsigned t = 0u; t < 200u; t++) {
        if ((S2_REG32(AFE_LOCK_REGISTER) & 1u) != 0u) {
            locked = 1;
            break;
        }
        delay_us(5u);
    }
    if (!locked) return 0;

    /* Global AFE bias/clock gates + 4x RX ADC blocks (0x48059000..0x480593ff). */
    S2_REG32(AFE_BASE + 0x0204u) = 0x0008u;
    S2_REG32(AFE_BASE + 0x0200u) = 0x0001u;
    delay_us(100u);

    for (size_t i = 0u; i < sizeof(rx_adc_pre) / sizeof(rx_adc_pre[0]); i++) {
        for (uint32_t ch = 0u; ch < 4u; ch++) {
            S2_REG32(AFE_BASE + 0x1000u + ch * 0x100u + rx_adc_pre[i].off) = rx_adc_pre[i].val;
        }
    }
    for (uint32_t ch = 0u; ch < 4u; ch++) {
        S2_REG32(AFE_BASE + 0x0080u + ch * 4u) = 1u;
    }
    for (size_t i = 0u; i < sizeof(rx_adc_en) / sizeof(rx_adc_en[0]); i++) {
        for (uint32_t ch = 0u; ch < 4u; ch++) {
            S2_REG32(AFE_BASE + 0x1000u + ch * 0x100u + rx_adc_en[i].off) = rx_adc_en[i].val;
        }
    }

    /* PMU AFE domain acknowledge (stock L1C 0x73036596). */
    S2_REG32(PMU_AFE_HANDSHAKE) |= 0x01000000u;
    for (unsigned t = 0u; t < 10000u; t++) {
        if ((int32_t)S2_REG32(PMU_AFE_HANDSHAKE) < 0) break;
        delay_us(1u);
    }

    /* PMU modem / DSP / RXDFE PLL & clock mux bring-up (stock L1C 0x7301888e..0x730188a4). */
    S2_REG32(0x40004008u) = 0x00736867u; /* unlock PMU */
    S2_REG32(0x40004114u) = 0x0f000100u;
    delay_us(10u);
    S2_REG32(0x400040fcu) = 0x00300020u;
    S2_REG32(0x400040fcu) = 0x00c00080u;
    S2_REG32(0x40004020u) |= 0x01000000u; /* enable modem/DSP PLL */
    S2_REG32(0x40004008u) = 0u;
    for (unsigned t = 0u; t < 100000u; t++) {
        if ((int32_t)S2_REG32(0x40004020u) < 0) break; /* bit 31 = PLL locked */
        delay_us(1u);
    }
    S2_REG32(0x40004008u) = 0x00736867u;
    S2_REG32(0x40004114u) = 0xf0001000u;
    S2_REG32(0x40004020u) = (S2_REG32(0x40004020u) & ~0x0fffu) | 63u;
    /* Match live stock PMU RXDFE/modem clock dividers (0x4114=0x1122, 0x4118=0x0000). */
    S2_REG32(0x400040fcu) = 0x30000000u;
    S2_REG32(0x40004118u) = 0x0f000000u;
    S2_REG32(0x40004118u) = 0x00ff0000u;
    S2_REG32(0x40004008u) = 0u;

    /* Enable RXDFE clocks (stock L1C 0x30ac4 / 0x30b40). */
    S2_REG32(0x50013160u) = 0x00f00000u;
    if ((S2_REG32(0x50013014u) & 0x40u) == 0u) {
        S2_REG32(0x5001300cu) = 0x40u;
    }

    rfic_hw_power_reset();
    cm7_dsb();
    return 1;
}

struct spi_port {
    uint32_t addr;
    uint32_t control;
};

#define SPI_CFG_WRITE 0x00000780u
#define SPI_CFG_READ  0x00c00781u

static struct spi_port init_port(uint32_t port)
{
    uint32_t addr = RFIC_SPI_BASE + RFIC_SPI_STRIDE * port;
    uint32_t companion = RFIC_SPI_COMPANION + RFIC_SPI_COMPANION_STRIDE * port;
    struct spi_port spi = { addr, (companion >> 8) << 1 };

    S2_REG32(addr + 0x10u) = SPI_CFG_WRITE;
    S2_REG32(addr + 0x1cu) = spi.control;
    S2_REG32(addr + 0x20u) = 0x00040002u;
    S2_REG32(addr + 0x24u) = 0x00100008u;
    S2_REG32(addr + 0x28u) = 0x00400020u;
    S2_REG32(addr + 0x2cu) = 0x01000080u;
    S2_REG32(addr + 0x30u) = 0x00100010u;
    S2_REG32(addr + 0x34u) = 0x00020002u;
    S2_REG32(addr + 0x38u) = 0x00080008u;
    S2_REG32(addr + 0x3cu) = 0x00400020u;
    S2_REG32(companion + 0xf0u) = 1u;
    return spi;
}

__attribute__((noinline))
static int spi_wait(const struct spi_port *spi, uint32_t bit)
{
    S2_REG32(spi->addr + 0x1cu) = spi->control | 1u;
    for (unsigned i = 0u; i < SPI_POLL_LIMIT; i++) {
        if (S2_REG32(spi->addr + 0x44u) & bit) return 1;
        cm7_nop();
    }
    return 0;
}

static int spi_write(const struct spi_port *spi, uint8_t reg, uint8_t value)
{
    S2_REG32(spi->addr + 0x10u) = SPI_CFG_WRITE;
    S2_REG32(spi->addr + 0x14u) = ((uint32_t)reg << 8) | value;
    if (!spi_wait(spi, SPI_WRITE_DONE)) return 0;
    S2_REG32(spi->addr + 0x50u) = SPI_WRITE_DONE;
    return 1;
}

static int spi_read(const struct spi_port *spi, uint8_t reg, uint8_t *value)
{
    S2_REG32(spi->addr + 0x10u) = SPI_CFG_READ;
    S2_REG32(spi->addr + 0x14u) = 0x8000u | ((uint32_t)reg << 8);
    if (!spi_wait(spi, SPI_READ_DONE)) {
        S2_REG32(spi->addr + 0x10u) = SPI_CFG_WRITE;
        return 0;
    }
    *value = S2_REG8(spi->addr + 0x18u);
    S2_REG32(spi->addr + 0x50u) = SPI_READ_DONE;
    S2_REG32(spi->addr + 0x10u) = SPI_CFG_WRITE;
    return 1;
}

/* Cold-boot RFIC soft-reset, bias/LDO wake, and full RX-only analog init
 * (stock L1C 0x2b50..0x2e94, stock L1C 0x0f68c/0x46a70, stock L1C 0x22b0/0x21fa/0x52ce). */
static int rfic_cold_init(const struct spi_port *spi)
{
    if (!spi_write(spi, 0x7du, 0x01u)) return 0; /* soft reset */
    delay_us(10u);

    /* Bias / LDO wake (0x2aae) */
    static const uint16_t wake_seq[] = {
        0x7c01u, 0x4260u, 0x783cu, 0x7c04u, 0x4360u,
        0x7c00u, 0x1c08u, 0x7800u,
    };
    for (size_t i = 0u; i < sizeof(wake_seq) / sizeof(wake_seq[0]); i++) {
        if (!spi_write(spi, (uint8_t)(wake_seq[i] >> 8), (uint8_t)(wake_seq[i] & 0xffu))) return 0;
    }
    delay_us(1000u);

    uint8_t reg5c = 0u;
    if (!spi_write(spi, 0x7cu, 0x01u) || !spi_read(spi, 0x5cu, &reg5c)) return 0;
    if (!spi_write(spi, 0x7cu, 0x00u) || !spi_write(spi, 0x00u, 0x01u)) return 0;
    if (!spi_write(spi, 0x7cu, 0x01u) || !spi_write(spi, 0x5cu, (uint8_t)(reg5c | 0x10u)) ||
        !spi_write(spi, 0x43u, 0x59u)) return 0;
    delay_us(100u);

    /* RX-only analog power-up (TX bank 2/3 completely omitted) */
    static const uint16_t init_seq[] = {
        /* 0x29bc: ref / charge-pump / LDO trims + stock B1 0x41=0x30, 0x4d=0x45 */
        0x7c01u, 0x4130u, 0x4d45u, 0x4269u, 0x5d29u, 0x5eb9u, 0x4681u, 0x4a0fu, 0x4912u, 0x4800u,
        0x783cu, 0x7c04u, 0x4369u, 0x7800u, 0x7c00u,
        /* 0x297a: clear PLL enable, then 0x2918: enable bank 1 ref/LDO/clock buffers for RC cal */
        0x0100u, 0x0000u, 0x7c01u, 0x5400u, 0x7c00u,
        0x7c01u, 0x471fu, 0x541fu, 0x5627u, 0x5800u, 0x7c00u,
        /* 0x2c88..0x2d74: bank 0x0f LDOs & RX front-end banks 4..7 enable */
        0x7c0fu, 0x40ffu, 0x41ffu, 0x42ffu, 0x43ffu, 0x4480u, 0x4500u,
        0x48ffu, 0x49ffu, 0x4affu, 0x4bffu,
        0x7c07u, 0x4004u, 0x7c04u, 0x4004u, 0x7c05u, 0x4004u, 0x7c06u, 0x4004u,
        0x7c00u,
        /* stock L1C 0x0f68c + table 0x46a70: all 4 RX channels TIA/LNA/ADC-driver bias */
        0x783cu, 0x7c04u, 0x44ffu, 0x4553u, 0x4a16u,
        0x4002u, 0x4604u, 0x3805u, 0x3904u, 0x3a0cu,
        0x3b10u, 0x3c08u, 0x3d08u, 0x3e08u, 0x3f08u,
        0x7824u, 0x7c04u, 0x44fbu,
        0x7c00u, 0x7800u,
        /* stock L1C 0x0f774 + stock L1C 0x30b0: Bank 2/3/8/9 bias (B0 TX enables 0x08/10/38/40 stay 0x00!) */
        0x78c3u, 0x7c02u, 0x4035u, 0x4269u, 0x4307u, 0x4422u, 0x46f3u, 0x470fu, 0x4b16u,
        0x7c00u, 0x7800u, 0x7c09u, 0x4402u, 0x7c02u, 0x4402u, 0x7c00u,
        /* 0x2d7e..0x2e94: RX baseband / TIA / filter bias defaults (stock live 5917 MHz: B4..B7 0x44=0xfd) */
        0x7818u, 0x7c05u, 0x4230u, 0x4369u, 0x488bu, 0x44fdu,
        0x4e08u, 0x4f08u, 0x5108u, 0x5008u, 0x7800u,
        0x7824u, 0x7c07u, 0x48dfu, 0x4204u, 0x4369u, 0x44fdu,
        0x4e08u, 0x4f08u, 0x5108u, 0x5008u, 0x7800u, 0x7c00u,
        /* stock L1C 0x22b0 + 0x21fa + 0x52ce: RX channel bank 0 enable & mode registers */
        0x340bu, 0x3580u, 0x3203u, 0x3172u, 0x7c07u, 0x455fu, 0x7c00u,
        0x1c0bu, 0x1d80u, 0x1a03u, 0x1972u, 0x7c04u, 0x455fu, 0x7c00u,
        0x240bu, 0x2580u, 0x2203u, 0x2172u, 0x7c05u, 0x455fu, 0x7c00u,
        0x2c0bu, 0x2d80u, 0x2a03u, 0x2972u, 0x7c06u, 0x455fu, 0x7c00u,
        0x4270u, 0x460fu, 0x410bu,
        0x0a70u, 0x0e0fu, 0x090bu,
        0x1270u, 0x160fu, 0x110bu,
        0x3a70u, 0x3e0fu, 0x390bu,
    };
    for (size_t i = 0u; i < sizeof(init_seq) / sizeof(init_seq[0]); i++) {
        if (!spi_write(spi, (uint8_t)(init_seq[i] >> 8), (uint8_t)(init_seq[i] & 0xffu))) return 0;
        if (i == 12u) delay_us(100u);
    }
    delay_us(100u);
    return 1;
}

static int g_rfic_awake[2];
static uint32_t g_port_rc[2];
static uint32_t g_port_rc_valid;
static int8_t g_rx_gain_trim[4];
static uint8_t g_dcoc_cal[4][4];
static uint32_t g_dcoc_valid_mask;

void s2_amt_lite_rf_set_port_rc(uint32_t port, uint32_t rc_code)
{
    if (port < 2u && rc_code <= 31u) {
        g_port_rc[port] = rc_code;
        g_port_rc_valid |= (1u << port);
    }
}

void s2_amt_lite_rf_set_rx_trim(const int8_t trim[4])
{
    for (unsigned a = 0u; a < 4u; a++) {
        int32_t t = (int32_t)trim[a];
        if (t < -12) t = -12;
        if (t >  12) t =  12;
        g_rx_gain_trim[a] = (int8_t)t;
    }
}

enum s2_amt_lite_status s2_amt_lite_measure_rc(uint32_t port, uint32_t *rc_code)
{
    /* The two-port RC path needs an already clocked RFIC control block. */
    if (port >= 2u) return S2_AMT_LITE_BAD_ARGUMENT;
    if ((S2_REG32(AFE_LOCK_REGISTER) & 1u) == 0u) return S2_AMT_LITE_CLOCK_UNLOCKED;

    struct spi_port spi = init_port(port);
    int init_ok = g_rfic_awake[port] ? 1 : rfic_cold_init(&spi);
    if (init_ok) g_rfic_awake[port] = 1;
    int began = init_ok &&
                spi_write(&spi, 0x7cu, 1u) && spi_write(&spi, 0x47u, 0x1fu) &&
                spi_write(&spi, 0x54u, 0x1fu) && spi_write(&spi, 0x41u, 0x30u) &&
                spi_write(&spi, 0x4du, 0x4du) && spi_write(&spi, 0x7cu, 0u) &&
                spi_write(&spi, 0x00u, 0xc0u);
    uint8_t result = 0u;
    if (began) {
        for (unsigned tries = 0u; tries < RC_POLL_LIMIT; tries++) {
            /* Stock 0x7301cffa waits 10 us per poll before reading reg 0x02. */
            delay_us(10u);
            if (!spi_read(&spi, 0x02u, &result) || (result & RC_DONE) != 0u) break;
        }
    }

    int restored = spi_write(&spi, 0x00u, 0u) && spi_write(&spi, 0x7cu, 1u) &&
                   spi_write(&spi, 0x4du, 0x45u) && spi_write(&spi, 0x7cu, 0u);
    if (!began || !restored || (result & RC_DONE) == 0u) return S2_AMT_LITE_TIMEOUT;

    *rc_code = result & 31u;
    g_port_rc[port] = *rc_code;
    g_port_rc_valid |= (1u << port);
    return S2_AMT_LITE_OK;
}

static uint8_t gain_db_to_rfic_idx(int32_t gain_db, int32_t trim_steps)
{
    /* Live-verified Band 4 RFIC1 gain register table (0x73002e34..0x73002ee0, 44 monotonic steps
     * across -15..+45 dB: bits[7:5] select 5 LNA/RF gain stages 0x00..0x80, bits[4:0] attenuation).
     * LNA low->high transition (0x06 -> 0x28) occurs at idx 16->17 (+8 -> +9 dB), matching s2_auto_fe.h. */
    static const uint8_t k_band4_gain[44] = {
        0x16u, 0x15u, 0x14u, 0x13u, 0x12u, 0x11u, 0x10u, 0x0fu,
        0x0eu, 0x0du, 0x0cu, 0x0bu, 0x0au, 0x09u, 0x08u, 0x07u, 0x06u,
        0x28u, 0x27u, 0x26u,
        0x48u, 0x47u, 0x46u, 0x45u, 0x44u, 0x43u,
        0x6bu, 0x6au, 0x69u, 0x68u, 0x67u, 0x66u,
        0x8bu, 0x8au, 0x89u, 0x88u, 0x87u, 0x86u,
        0x85u, 0x84u, 0x83u, 0x82u, 0x81u, 0x80u,
    };
    if (gain_db < -41) gain_db = -41;
    if (gain_db >  45) gain_db =  45;
    /* Live-verified 2.0 dB/step Band 4 table + stock amt.bin per-antenna flatness trim (0x73035a36). */
    int32_t idx = (45 - gain_db) / 2 + trim_steps;
    if (idx < 0)  idx = 0;
    if (idx > 43) idx = 43;
    return k_band4_gain[(uint32_t)idx];
}

static void rx_adc_enable_lane(uint32_t lane, int enable)
{
    uint32_t base = AFE_BASE + 0x1000u + lane * 0x100u;
    if (enable) {
        /* Exact live stock Band 4 RX ADC sequence (0x5200e848..0x5200e8c4) */
        S2_REG32(base + 0x20u) = 3u;
        S2_REG32(base + 0x54u) = 1u;
        S2_REG32(base + 0x5cu) = 0u;
        S2_REG32(base + 0x50u) = 1u;
        S2_REG32(base + 0x08u) = 1u;
        S2_REG32(base + 0x0cu) = 1u;
        S2_REG32(base + 0x04u) = 1u;
        S2_REG32(base + 0x00u) = 1u;
    } else {
        /* Exact live stock RX ADC disable sequence (0x5200e9a0..0x5200e9fc) */
        S2_REG32(base + 0x00u) = 0u;
        S2_REG32(base + 0x04u) = 0u;
        S2_REG32(base + 0x50u) = 0u;
        S2_REG32(base + 0x08u) = 0u;
        S2_REG32(base + 0x0cu) = 0u;
        S2_REG32(base + 0x54u) = 0u;
    }
    cm7_dsb();
}

/* Frequency-dependent Band 4 (5.47-5.97 GHz) RFIC VCO/LO, RX FE tank, and 5.8 GHz LNA resonator
 * tuning tables (stock L1C ev 0x65 @ 0x710123d0, ev 0x67 @ 0x71012a10, ev 0x66 @ 0x71012bfc, and
 * index lookup 0x7100f73c over 0x200010e6[1][22..47]). Previously hardcoded to R8 (5917 MHz). */
struct band4_rf_cal {
    uint16_t nf;       /* Band 4 channel threshold (0x08ec = 5470.5 MHz .. 0x0ac9 = 5947.5 MHz) */
    uint8_t  b1_40;    /* Bank 1 reg 0x40: VCO / LO band select (stock 0x200013c2) */
    uint8_t  rxfe_t0;  /* Banks 7/4 reg 0x41 = 0x03 | (t0 << 3) (stock bllk+0x46ea4) */
    uint8_t  rxfe_t12; /* hi nibble = t2 (Banks 5/6 reg 0x47), lo nibble = t1 (Banks 5/6 reg 0x41) */
    uint8_t  lna_5g;   /* Banks 9/2 reg 0x45 = 0x60|v / 0x20|v (stock 0x200014e2) */
};

static const struct band4_rf_cal k_band4_rf[26] = {
    { 0x08e4u, 0x0eu, 8u, 0x73u, 0x10u }, /* idx 22: ~5462.5 MHz */
    { 0x08ecu, 0x0eu, 8u, 0x62u, 0x10u }, /* idx 23: ~5470.5 MHz */
    { 0x08ecu, 0x0du, 7u, 0x62u, 0x0fu }, /* idx 24 */
    { 0x08ecu, 0x0du, 7u, 0x61u, 0x0fu }, /* idx 25 */
    { 0x08ecu, 0x0du, 6u, 0x51u, 0x0eu }, /* idx 26 */
    { 0x08ecu, 0x0cu, 6u, 0x50u, 0x0eu }, /* idx 27: 5471..5487 MHz (L4) */
    { 0x08fdu, 0x0cu, 5u, 0x40u, 0x0du }, /* idx 28: ~5487.5 MHz (L5) */
    { 0x0915u, 0x0bu, 5u, 0x40u, 0x0du }, /* idx 29: ~5511.5 MHz */
    { 0x092du, 0x0bu, 4u, 0x40u, 0x0cu }, /* idx 30: ~5535.5 MHz (L6) */
    { 0x0946u, 0x0au, 4u, 0x30u, 0x0cu }, /* idx 31: ~5560.5 MHz */
    { 0x095eu, 0x0au, 3u, 0x30u, 0x0bu }, /* idx 32: ~5584.5 MHz (L7) */
    { 0x0976u, 0x0au, 3u, 0x30u, 0x0bu }, /* idx 33: ~5608.5 MHz (L8) */
    { 0x098eu, 0x09u, 2u, 0x20u, 0x0au }, /* idx 34: ~5632.5 MHz */
    { 0x09a6u, 0x09u, 2u, 0x20u, 0x09u }, /* idx 35: ~5656.5 MHz (R1) */
    { 0x09beu, 0x08u, 1u, 0x10u, 0x09u }, /* idx 36: ~5680.5 MHz (R2) */
    { 0x09d7u, 0x08u, 1u, 0x10u, 0x08u }, /* idx 37: ~5705.5 MHz */
    { 0x09efu, 0x08u, 0u, 0x10u, 0x08u }, /* idx 38: ~5729.5 MHz (R3) */
    { 0x0a07u, 0x07u, 0u, 0x00u, 0x07u }, /* idx 39: ~5753.5 MHz (R4) */
    { 0x0a18u, 0x07u, 0u, 0x00u, 0x07u }, /* idx 40: ~5770.5 MHz */
    { 0x0a3au, 0x06u, 0u, 0x00u, 0x06u }, /* idx 41: ~5804.5 MHz (R5) */
    { 0x0a50u, 0x06u, 0u, 0x00u, 0x06u }, /* idx 42: ~5826.5 MHz (R6) */
    { 0x0a68u, 0x06u, 0u, 0x00u, 0x05u }, /* idx 43: ~5850.5 MHz */
    { 0x0a80u, 0x05u, 0u, 0x00u, 0x05u }, /* idx 44: ~5874.5 MHz (R7) */
    { 0x0a98u, 0x05u, 0u, 0x00u, 0x04u }, /* idx 45: ~5898.5 MHz (R8; fixes stock 0x1650 typo -> 0x0a98) */
    { 0x0ab1u, 0x04u, 0u, 0x00u, 0x04u }, /* idx 46: ~5923.5 MHz */
    { 0x0ac9u, 0x04u, 0u, 0x00u, 0x03u }, /* idx 47: ~5947.5..5970 MHz */
};

static const struct band4_rf_cal *band4_rf_lookup(uint32_t nf)
{
    const size_t n = sizeof(k_band4_rf) / sizeof(k_band4_rf[0]);
    size_t i = 0u;
    while (i < n && (uint32_t)k_band4_rf[i].nf < nf) {
        i++;
    }
    if (i > 0u) i--;
    return &k_band4_rf[i];
}

/* Exact stock Band 4 VCO coarse-cap register Bank 1 reg 0x46 (0x7101241a..0x7101250a). */
static uint8_t band4_b1_46(uint32_t nf)
{
    uint8_t v = 0x00u;
    if      (nf < 0x07c0u) v = 0x13u;
    else if (nf < 0x07f2u) v = 0x12u;
    else if (nf < 0x0856u) v = 0x11u;
    else if (nf < 0x0888u) v = 0x10u;
    else if (nf < 0x08bau) v = 0x0fu;
    else if (nf < 0x08ecu) v = 0x0eu;
    else if (nf < 0x091eu) v = 0x0bu;
    else if (nf < 0x0950u) v = 0x0au;
    else if (nf < 0x0982u) v = 0x09u;
    else if (nf < 0x09b4u) v = 0x08u;
    else if (nf < 0x09e6u) v = 0x06u;
    else if (nf < 0x0a4au) v = 0x05u;
    else if (nf < 0x0a7cu) v = 0x04u;
    else if (nf < 0x0ab3u) v = 0x02u;
    return (uint8_t)(0x80u | v);
}

/* Bring up one Band 4 (5.8 GHz) RFIC port strictly in RX-only mode:
 *   port 0 (0x52008800) = ANT0 (bit 0) + ANT1 (bit 1)
 *   port 1 (0x52009000) = ANT2 (bit 0) + ANT3 (bit 1)
 * Verified against live timed SPI buffer capture (0x5200e800..0x5200e930) on Goggles 3. */
static enum s2_amt_lite_status rfic_start_port(uint32_t port, uint32_t pair_mask,
                                               const volatile struct s2_amt_lite_tune *tune,
                                               uint32_t *rf_reg_check)
{
    struct spi_port spi = init_port(port);
    if (!g_rfic_awake[port]) {
        if (!rfic_cold_init(&spi)) return S2_AMT_LITE_TIMEOUT;
        g_rfic_awake[port] = 1;
    }

    const uint32_t nf = tune->nf;
    const struct band4_rf_cal *rf = band4_rf_lookup(nf);
    const uint8_t b1_46   = band4_b1_46(nf);
    const uint8_t b1_40   = rf->b1_40;
    const uint8_t b74_41  = (uint8_t)(0x03u | ((uint32_t)rf->rxfe_t0 << 3));
    const uint8_t b56_41  = (uint8_t)(0x04u | (((uint32_t)rf->rxfe_t12 & 0x0fu) << 3));
    const uint8_t b56_47  = (uint8_t)(0x04u | (((uint32_t)rf->rxfe_t12 >> 4) << 4));
    const uint8_t b9_45   = (uint8_t)(0x60u | (rf->lna_5g & 0x1fu));
    const uint8_t b2_45   = (uint8_t)(0x20u | (rf->lna_5g & 0x1fu));

    /* 1. Band 4 PLL, VCO & LO distribution enable (stock L1C 0x7301a918 + ev 0x65 0x710123d0:
     *    bank 1 0x47=0x1f, 0x54=0x1f, frequency-indexed 0x46 (VCO cap) & 0x40 (LO band)).
     *    Without 0x47/0x54=0x1f, rfic_cold_init leaves 0x54=0x00! */
    const uint16_t pll_pre[] = {
        0x7c01u, 0x471fu, 0x541fu, (uint16_t)(0x4600u | b1_46), 0x583cu,
        (uint16_t)(0x4000u | b1_40), 0x4800u, 0x5627u, 0x5cbbu, 0x4952u,
        0x7c00u, 0x0000u,
    };
    for (size_t i = 0u; i < sizeof(pll_pre) / sizeof(pll_pre[0]); i++) {
        if (!spi_write(&spi, (uint8_t)(pll_pre[i] >> 8), (uint8_t)(pll_pre[i] & 0xffu))) {
            return S2_AMT_LITE_TIMEOUT;
        }
    }
    for (unsigned i = 0u; i < 4u; i++) {
        uint32_t w = tune->pll_words[i];
        if (!spi_write(&spi, (uint8_t)(w >> 8), (uint8_t)(w & 0xffu))) {
            return S2_AMT_LITE_TIMEOUT;
        }
    }
    if (!spi_write(&spi, 0x01u, 0xddu)) return S2_AMT_LITE_TIMEOUT;
    delay_us(300u);
    if (!spi_write(&spi, 0x00u, 0x1fu)) return S2_AMT_LITE_TIMEOUT;
    delay_us(100u);

    /* Read back PLL words + status byte from RFIC bank 0 for hardware verification */
    if (rf_reg_check) {
        uint8_t r02 = 0u, r07 = 0u, r06 = 0u, r05 = 0u;
        (void)spi_read(&spi, 0x02u, &r02);
        (void)spi_read(&spi, 0x07u, &r07);
        (void)spi_read(&spi, 0x06u, &r06);
        (void)spi_read(&spi, 0x05u, &r05);
        *rf_reg_check = ((uint32_t)r02 << 24) | ((uint32_t)r07 << 16) |
                        ((uint32_t)r06 << 8) | (uint32_t)r05;
    }

    /* 2. Enable RFIC RX LNA/mixer/TIA banks 4..7 (stock L1C ev 0x67 0x71012a10 + 0x7301a63e:
     *    frequency-indexed Band 4 RX tank caps on banks 5 & 6 regs 0x41 & 0x47) */
    const uint16_t rx_fe[] = {
        0x7c07u, (uint16_t)(0x4100u | b74_41), 0x4764u,
        0x7c04u, (uint16_t)(0x4100u | b74_41), 0x4764u,
        0x7c05u, (uint16_t)(0x4100u | b56_41), (uint16_t)(0x4700u | b56_47),
        0x7c06u, (uint16_t)(0x4100u | b56_41), (uint16_t)(0x4700u | b56_47),
        0x7c00u,
    };
    for (size_t i = 0u; i < sizeof(rx_fe) / sizeof(rx_fe[0]); i++) {
        if (!spi_write(&spi, (uint8_t)(rx_fe[i] >> 8), (uint8_t)(rx_fe[i] & 0xffu))) {
            return S2_AMT_LITE_TIMEOUT;
        }
    }

    /* 3. Apply initial RX gain (with per-antenna factory AMT trim) & RX-ON latch strobes */
    uint8_t ge = gain_db_to_rfic_idx(tune->gain_db, (int32_t)g_rx_gain_trim[port * 2u + 0u]);
    uint8_t go = gain_db_to_rfic_idx(tune->gain_db, (int32_t)g_rx_gain_trim[port * 2u + 1u]);
    if (pair_mask & 0x01u) {
        if (!spi_write(&spi, 0x25u, ge) ||
            !spi_write(&spi, 0x20u, 0x01u) ||
            !spi_write(&spi, 0x21u, 0x7du) ||
            !spi_write(&spi, 0x21u, 0x7cu)) return S2_AMT_LITE_TIMEOUT;
    }
    if (pair_mask & 0x02u) {
        if (!spi_write(&spi, 0x2du, go) ||
            !spi_write(&spi, 0x28u, 0x01u) ||
            !spi_write(&spi, 0x29u, 0x7du) ||
            !spi_write(&spi, 0x29u, 0x7cu)) return S2_AMT_LITE_TIMEOUT;
    }

    /* 4. Program per-port RC-calibrated RX LPF (lpf_words[1..5], computing cap from port's own RC) */
    uint32_t port_cap = tune->lpf_cap;
    if (g_port_rc_valid & (1u << port)) {
        int32_t c = (int32_t)((S2_L1C_RFIC_LPF_MULT_33M * (g_port_rc[port] + 34u)) >> 15) - 9;
        if (c < 48)  c = 48;
        if (c > 255) c = 255;
        port_cap = (uint32_t)c;
    }
    for (unsigned i = 1u; i < 6u; i++) {
        uint32_t w = (i == 3u) ? (0x7700u | port_cap) : tune->lpf_words[i];
        if (!spi_write(&spi, (uint8_t)(w >> 8), (uint8_t)(w & 0xffu))) {
            return S2_AMT_LITE_TIMEOUT;
        }
    }

    /* 4b. Re-apply cached per-antenna analog DCOC registers on RX banks 5 (even) & 6 (odd) if calibrated */
    for (uint32_t ch = 0u; ch < 2u; ch++) {
        uint32_t ant = port * 2u + ch;
        if ((pair_mask & (1u << ch)) && (g_dcoc_valid_mask & (1u << ant))) {
            if (!spi_write(&spi, 0x7cu, (uint8_t)(5u + ch))) return S2_AMT_LITE_TIMEOUT;
            for (uint32_t r = 0u; r < 4u; r++) {
                if (!spi_write(&spi, (uint8_t)(0x4eu + r), g_dcoc_cal[ant][r])) return S2_AMT_LITE_TIMEOUT;
            }
            if (!spi_write(&spi, 0x7cu, 0x00u)) return S2_AMT_LITE_TIMEOUT;
        }
    }

    /* 5. Enable Band 4 5.8 GHz RX LNA resonator banks 9 & 2 (stock ev 0x66 0x71012bfc;
     *    TX banks 3 & 8 kept strictly at 0x00) */
    const uint16_t rx_lna_5g[] = {
        0x7c09u, (uint16_t)(0x4500u | b9_45), 0x4101u,
        0x7c02u, (uint16_t)(0x4500u | b2_45), 0x4101u,
        0x7c03u, 0x4500u, 0x4100u,
        0x7c08u, 0x4500u, 0x4100u,
        0x7c00u,
    };
    for (size_t i = 0u; i < sizeof(rx_lna_5g) / sizeof(rx_lna_5g[0]); i++) {
        if (!spi_write(&spi, (uint8_t)(rx_lna_5g[i] >> 8), (uint8_t)(rx_lna_5g[i] & 0xffu))) {
            return S2_AMT_LITE_TIMEOUT;
        }
    }
    return S2_AMT_LITE_OK;
}

static uint32_t g_ant_sides;    /* S2_ANT_SIDES_AS_WAS from main(): this image has no .data */

uint32_t s2_amt_lite_rf_sides(void) { return g_ant_sides; }

/* The two antenna switches (RF GPIO 16 and 17); the other pins of the word stay as they are */
static void rf_sides_write(void)
{
    S2_REG32(0x40005110u) = 0x00010060u; /* their pads, routed to the radio's GPIO as DJI's L1C has them */
    S2_REG32(0x40005114u) = 0x00010060u;
    S2_REG32(0x5200c818u) = (S2_REG32(0x5200c818u) & ~3u) | s2_ant_sides_pins(g_ant_sides);
    cm7_dsb();
}

void s2_amt_lite_rf_set_sides(uint32_t sides, int running)
{
    g_ant_sides = sides;
    if (running && sides != S2_ANT_SIDES_AS_WAS) rf_sides_write();
}

/* Band 4 (5.8 GHz) RFIC0 (ANT0/ANT1) + RFIC1 (ANT2/ANT3) strictly RX-only tune & enable. */
enum s2_amt_lite_status s2_amt_lite_rf_start(const volatile struct s2_amt_lite_tune *tune,
                                             uint32_t *rf_reg_check)
{
    if ((S2_REG32(AFE_LOCK_REGISTER) & 1u) == 0u) {
        if (!s2_amt_lite_init_afe()) return S2_AMT_LITE_CLOCK_UNLOCKED;
    }

    uint32_t mask = tune->ant_mask & 0x0fu;
    if (mask == 0u) return S2_AMT_LITE_BAD_ARGUMENT;

    /* Enable Band 4 external 5.8 GHz FEM RX LNAs in full high-gain mode:
     *   - Bank 1 (0x5200c814): ANT0=0x10, ANT1=0x80, ANT2=0x08, ANT3=0x40
     *     (live-verified from stock 5.8 GHz timed buffer: 2-ant=0x2948, 4-ant=0x29d8).
     *   - Bank 2 (0x5200c818): ANT0/1 switch=0x02, ANT2/3 switch=0x01 (4-ant=0x2103);
     *     pins 18 & 20 (0x14) stay 0 so 5.8 GHz FEMs remain in full RX LNA high-gain. */
    uint32_t fem_rx_b1 = 0u;
    uint32_t fem_rx_b2 = 0u;
    if (mask & 0x01u) fem_rx_b1 |= 0x10u;
    if (mask & 0x02u) fem_rx_b1 |= 0x80u;
    if (mask & 0x04u) fem_rx_b1 |= 0x08u;
    if (mask & 0x08u) fem_rx_b1 |= 0x40u;
    if (mask & 0x03u) fem_rx_b2 |= 0x02u;
    if (mask & 0x0cu) fem_rx_b2 |= 0x01u;
#ifndef S2_FEM_NO_ROUTE /* local bench build: leave the FEM pads as found (external +15 dB LNAs not driven), like 0.4.0 */
    S2_REG32(0x400050d0u) = 0x00010060u; /* ensure RF GPIO IOMUX connects physical FEM pads */
#endif
    S2_REG32(0x5200c868u) = 0u;
    S2_REG32(0x5200c86cu) = 0u;
    S2_REG32(0x5200c870u) = 0u;
    S2_REG32(0x5200c814u) = fem_rx_b1;
    S2_REG32(0x5200c818u) = fem_rx_b2;
    if (g_ant_sides != S2_ANT_SIDES_AS_WAS) rf_sides_write();
    S2_REG32(0x5200c82cu) = 0x000000f0u;
    for (uint32_t lane = 0u; lane < 4u; lane++) {
        if (mask & (1u << lane)) rx_adc_enable_lane(lane, 1);
    }

    enum s2_amt_lite_status st = S2_AMT_LITE_OK;
    if (mask & 0x03u) {
        st = rfic_start_port(0u, mask & 0x03u, tune, (mask & 0x0cu) ? NULL : rf_reg_check);
        if (st != S2_AMT_LITE_OK) return st;
    }
    if (mask & 0x0cu) {
        st = rfic_start_port(1u, (mask >> 2) & 0x03u, tune, rf_reg_check);
        if (st != S2_AMT_LITE_OK) return st;
    }
    return S2_AMT_LITE_OK;
}

static enum s2_amt_lite_status rfic_port_set_gain(uint32_t port, uint32_t pair_mask,
                                                  int32_t gain_even_db, int32_t gain_odd_db)
{
    struct spi_port spi = init_port(port);
    if (!spi_write(&spi, 0x7cu, 0x00u)) return S2_AMT_LITE_TIMEOUT;
    if (pair_mask & 0x01u) {
        uint8_t ge = gain_db_to_rfic_idx(gain_even_db, (int32_t)g_rx_gain_trim[port * 2u + 0u]);
        if (!spi_write(&spi, 0x25u, ge) ||
            !spi_write(&spi, 0x21u, 0x7du) ||
            !spi_write(&spi, 0x21u, 0x7cu)) return S2_AMT_LITE_TIMEOUT;
    }
    if (pair_mask & 0x02u) {
        uint8_t go = gain_db_to_rfic_idx(gain_odd_db, (int32_t)g_rx_gain_trim[port * 2u + 1u]);
        if (!spi_write(&spi, 0x2du, go) ||
            !spi_write(&spi, 0x29u, 0x7du) ||
            !spi_write(&spi, 0x29u, 0x7cu)) return S2_AMT_LITE_TIMEOUT;
    }
    return S2_AMT_LITE_OK;
}

static inline int32_t rfic_iabs32(int32_t x) { return (x < 0) ? -x : x; }

static uint32_t rfic_pack_dc_mag(const int32_t mi[4], const int32_t mq[4])
{
    uint32_t out = 0u;
    for (unsigned a = 0u; a < 4u; a++) {
        int32_t m = rfic_iabs32(mi[a]) + rfic_iabs32(mq[a]);
        if (m > 255) m = 255;
        out |= ((uint32_t)m << (a << 3));
    }
    return out;
}

static int rfic_write_bank_reg(const struct spi_port *spi, uint8_t bank, uint8_t reg, uint8_t val)
{
    return spi_write(spi, 0x7cu, bank) && spi_write(spi, reg, val) && spi_write(spi, 0x7cu, 0x00u);
}

/* Closed-loop self-verifying pre-ADC analog RFIC DCOC calibration on RX banks 5 (even) & 6 (odd):
 *   - Temporarily bypasses RXDFE digital DCOC (desc[6] bit 22) to observe raw pre-digital ADC DC.
 *   - Probes each candidate trim register 0x4e..0x51 (0x00 vs 0x0f); only registers with monotonic
 *     DC sensitivity >= 32 Q4 units (2 LSB) are binary-searched to zero, while non-DC registers are
 *     restored immediately to 0x08 (midscale) so no unrelated bias register is ever left perturbed.
 *   - Cleanly re-enables RXDFE digital DCOC before returning. */
enum s2_amt_lite_status s2_amt_lite_cal_dcoc(uint32_t ant_mask, uint32_t mode,
                                             uint8_t dcoc_cal[4][4], uint32_t *valid_mask,
                                             uint32_t *before_rms, uint32_t *after_rms)
{
    if ((S2_REG32(AFE_LOCK_REGISTER) & 1u) == 0u) return S2_AMT_LITE_CLOCK_UNLOCKED;
    uint32_t mask = ant_mask & 0x0fu;
    if (mask == 0u) return S2_AMT_LITE_BAD_ARGUMENT;

    if (mode == 1u) {
        for (uint32_t p = 0u; p < 2u; p++) {
            uint32_t pm = (mask >> (p * 2u)) & 3u;
            if (!pm) continue;
            struct spi_port spi = init_port(p);
            for (uint32_t ch = 0u; ch < 2u; ch++) {
                if ((pm & (1u << ch)) == 0u) continue;
                uint32_t a = p * 2u + ch;
                for (uint32_t r = 0u; r < 4u; r++) {
                    g_dcoc_cal[a][r] = 8u;
                    dcoc_cal[a][r]   = 8u;
                    (void)rfic_write_bank_reg(&spi, (uint8_t)(5u + ch), (uint8_t)(0x4eu + r), 8u);
                }
                g_dcoc_valid_mask &= ~(1u << a);
            }
        }
        if (valid_mask) *valid_mask = g_dcoc_valid_mask;
        if (before_rms) *before_rms = 0u;
        if (after_rms)  *after_rms  = 0u;
        return S2_AMT_LITE_OK;
    }

    int32_t mi0[4], mq0[4], mi1[4], mq1[4];
    s2_amt_lite_rxdfe_set_dcoc_bypass(1);
    if (!s2_amt_lite_rxdfe_measure_dc(mask, mi0, mq0)) {
        s2_amt_lite_rxdfe_set_dcoc_bypass(0);
        return S2_AMT_LITE_TIMEOUT;
    }
    uint32_t b_rms = rfic_pack_dc_mag(mi0, mq0);
    uint32_t vmask = 0u;

    for (uint32_t p = 0u; p < 2u; p++) {
        uint32_t pm = (mask >> (p * 2u)) & 3u;
        if (!pm) continue;
        struct spi_port spi = init_port(p);
        for (uint32_t ch = 0u; ch < 2u; ch++) {
            if ((pm & (1u << ch)) == 0u) continue;
            uint32_t a = p * 2u + ch;
            uint8_t bank = (uint8_t)(5u + ch);
            for (uint32_t r = 0u; r < 4u; r++) {
                uint8_t reg = (uint8_t)(0x4eu + r);
                int32_t ilo[4], qlo[4], ihi[4], qhi[4];
                if (!rfic_write_bank_reg(&spi, bank, reg, 0u) ||
                    !s2_amt_lite_rxdfe_measure_dc(mask, ilo, qlo) ||
                    !rfic_write_bank_reg(&spi, bank, reg, 15u) ||
                    !s2_amt_lite_rxdfe_measure_dc(mask, ihi, qhi)) {
                    (void)rfic_write_bank_reg(&spi, bank, reg, 8u);
                    continue;
                }
                int32_t di = ihi[a] - ilo[a];
                int32_t dq = qhi[a] - qlo[a];
                int use_i = (rfic_iabs32(di) >= rfic_iabs32(dq)) ? 1 : 0;
                int32_t span = use_i ? rfic_iabs32(di) : rfic_iabs32(dq);
                if (span < 32) {
                    g_dcoc_cal[a][r] = 8u;
                    dcoc_cal[a][r]   = 8u;
                    (void)rfic_write_bank_reg(&spi, bank, reg, 8u);
                    continue;
                }
                int slope_pos = (use_i ? di : dq) > 0;
                uint32_t lo = 0u, hi = 15u;
                uint8_t best_v = 8u;
                int32_t best_e = 0x7fffffff;
                int32_t v_lo = use_i ? ilo[a] : qlo[a];
                int32_t v_hi = use_i ? ihi[a] : qhi[a];
                if (rfic_iabs32(v_lo) < best_e) { best_e = rfic_iabs32(v_lo); best_v = 0u; }
                if (rfic_iabs32(v_hi) < best_e) { best_e = rfic_iabs32(v_hi); best_v = 15u; }
                for (unsigned step = 0u; step < 4u && lo <= hi; step++) {
                    uint32_t mid = (lo + hi) >> 1;
                    int32_t im[4], qm[4];
                    if (!rfic_write_bank_reg(&spi, bank, reg, (uint8_t)mid) ||
                        !s2_amt_lite_rxdfe_measure_dc(mask, im, qm)) {
                        break;
                    }
                    int32_t vm = use_i ? im[a] : qm[a];
                    if (rfic_iabs32(vm) < best_e) {
                        best_e = rfic_iabs32(vm);
                        best_v = (uint8_t)mid;
                    }
                    if (vm == 0) break;
                    if ((vm > 0) == slope_pos) {
                        if (mid == 0u) break;
                        hi = mid - 1u;
                    } else {
                        lo = mid + 1u;
                    }
                }
                (void)rfic_write_bank_reg(&spi, bank, reg, best_v);
                g_dcoc_cal[a][r] = best_v;
                dcoc_cal[a][r]   = best_v;
                vmask |= (1u << a);
            }
        }
    }

    (void)s2_amt_lite_rxdfe_measure_dc(mask, mi1, mq1);
    uint32_t a_rms = rfic_pack_dc_mag(mi1, mq1);
    s2_amt_lite_rxdfe_set_dcoc_bypass(0);
    (void)s2_amt_lite_rxdfe_measure_dc(mask, mi0, mq0);

    g_dcoc_valid_mask = (g_dcoc_valid_mask & ~mask) | vmask;
    if (valid_mask) *valid_mask = g_dcoc_valid_mask;
    if (before_rms) *before_rms = b_rms;
    if (after_rms)  *after_rms  = a_rms;
    return S2_AMT_LITE_OK;
}

enum s2_amt_lite_status s2_amt_lite_rf_set_gain(uint32_t ant_mask, int32_t gain_even_db,
                                                int32_t gain_odd_db)
{
    if ((S2_REG32(AFE_LOCK_REGISTER) & 1u) == 0u) return S2_AMT_LITE_CLOCK_UNLOCKED;
    if (ant_mask & 0x03u) {
        enum s2_amt_lite_status st = rfic_port_set_gain(0u, ant_mask & 0x03u, gain_even_db, gain_odd_db);
        if (st != S2_AMT_LITE_OK) return st;
    }
    if (ant_mask & 0x0cu) {
        enum s2_amt_lite_status st = rfic_port_set_gain(1u, (ant_mask >> 2) & 0x03u, gain_even_db, gain_odd_db);
        if (st != S2_AMT_LITE_OK) return st;
    }
    return S2_AMT_LITE_OK;
}

static void rfic_port_stop(uint32_t port, uint32_t pair_mask)
{
    struct spi_port spi = init_port(port);
    (void)spi_write(&spi, 0x7cu, 0x00u);
    if (pair_mask & 0x01u) (void)spi_write(&spi, 0x20u, 0x00u);
    if (pair_mask & 0x02u) (void)spi_write(&spi, 0x28u, 0x00u);
    (void)spi_write(&spi, 0x00u, 0x00u);
}

void s2_amt_lite_rf_stop(uint32_t ant_mask)
{
    if ((S2_REG32(AFE_LOCK_REGISTER) & 1u) == 0u) return;
    if (ant_mask & 0x03u) rfic_port_stop(0u, ant_mask & 0x03u);
    if (ant_mask & 0x0cu) rfic_port_stop(1u, (ant_mask >> 2) & 0x03u);
    for (uint32_t lane = 0u; lane < 4u; lane++) {
        if (ant_mask & (1u << lane)) rx_adc_enable_lane(lane, 0);
    }
    S2_REG32(0x5200c814u) = 0u;
    S2_REG32(0x5200c818u) &= ~0x00000014u;
    cm7_dsb();
}
