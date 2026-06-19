/*
 * sensor_spi.c — Bit-bang 2-wire I2C-like protocol on PA5 (CLK) and PA7 (DATA)
 *
 * Protocol observations from decompiled firmware:
 *   - PA5 (mask 0x20) = clock output
 *   - PA7 (mask 0x80) = data, open-drain style (driven and read)
 *   - Data is clocked MSB first
 *   - All accesses via GPIOA BSRR (set high) / BRR (set low) / IDR (read)
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */

#include "sensor_spi.h"
#include "gpio.h"

/* PA5 = CLK, PA7 = DATA on GPIOA */
#define I2C_PORT    GPIOA_BASE
#define CLK_MASK    I2C_CLK_PIN_MASK    /* 0x20 */
#define DATA_MASK   I2C_DATA_PIN_MASK   /* 0x80 */

/* Short bit-bang delay using a NOP loop.
 * The firmware polls SysTick at 0x08005a70 for precise waits,
 * but the inner loop simply spins. Adjust for target clock speed. */
static void bb_delay_short(void)
{
    /* At 64 MHz one NOP ~= 15 ns; add more NOPs if needed */
    __asm volatile("nop\nnop\nnop\nnop");
}

/*
 * bitbang_i2c_delay — Wait for 'ticks' SysTick counts.                       /* 0x08005738 */
 *
 * The firmware reads the SysTick CVR register at 0xE000E018 and waits for
 * the counter to have advanced by at least 'ticks' units.
 */
void bitbang_i2c_delay(uint32_t ticks)
{
    /* SysTick CVR register */
    volatile uint32_t *systick_cvr = (volatile uint32_t *)0xE000E018UL;
    uint32_t start = *systick_cvr;
    /* CVR counts down; wait for absolute delta of 'ticks' */
    while ((*systick_cvr - start) < ticks) {
        /* spin */
    }
}

/*
 * bitbang_i2c_idle — Drive both CLK and DATA high (bus idle/setup state).    /* 0x080076d4 */
 */
void bitbang_i2c_idle(void)
{
    gpio_pin_set(I2C_PORT, CLK_MASK,  1);   /* CLK high */
    gpio_pin_set(I2C_PORT, DATA_MASK, 1);   /* DATA high */
    bb_delay_short();
}

/*
 * bitbang_i2c_start — Generate START: DATA falls while CLK is high.          /* 0x08007660 */
 */
void bitbang_i2c_start(void)
{
    gpio_pin_set(I2C_PORT, CLK_MASK,  1);   /* CLK high */
    gpio_pin_set(I2C_PORT, DATA_MASK, 1);   /* DATA high */
    bb_delay_short();
    gpio_pin_set(I2C_PORT, DATA_MASK, 0);   /* DATA falls → START */
    bb_delay_short();
    gpio_pin_set(I2C_PORT, CLK_MASK,  0);   /* CLK low (ready for first data bit) */
    bb_delay_short();
}

/*
 * bitbang_i2c_stop — Generate STOP: DATA rises while CLK is high.            /* 0x08007620 */
 */
void bitbang_i2c_stop(void)
{
    gpio_pin_set(I2C_PORT, DATA_MASK, 0);   /* DATA low */
    bb_delay_short();
    gpio_pin_set(I2C_PORT, CLK_MASK,  1);   /* CLK high */
    bb_delay_short();
    gpio_pin_set(I2C_PORT, DATA_MASK, 1);   /* DATA rises → STOP */
    bb_delay_short();
}

/*
 * bitbang_i2c_nak_stop — Send NAK then STOP.                                  /* 0x08007694 */
 */
void bitbang_i2c_nak_stop(void)
{
    bitbang_i2c_send_nak();
    bitbang_i2c_stop();
}

/*
 * bitbang_i2c_repeated_start — Generate repeated START.                       /* 0x08005ae8 */
 *
 * Releases DATA while CLK is low, then raises CLK, then issues START.
 */
void bitbang_i2c_repeated_start(void)
{
    gpio_pin_set(I2C_PORT, DATA_MASK, 1);   /* Release DATA */
    bb_delay_short();
    gpio_pin_set(I2C_PORT, CLK_MASK,  1);   /* CLK high */
    bb_delay_short();
    bitbang_i2c_start();                    /* Issue START */
}

/*
 * bitbang_i2c_write_byte — Shift out 8 bits MSB first, then read ACK.        /* 0x08007842 */
 *
 * For each bit:
 *   - Set DATA to bit value
 *   - Pulse CLK high then low
 * After 8 bits, release DATA and pulse CLK to sample ACK.
 *
 * @return 0 = ACK, 1 = NACK
 */
uint32_t bitbang_i2c_write_byte(uint8_t data)
{
    uint32_t ack;

    for (int i = 7; i >= 0; i--) {
        uint32_t bit = (data >> i) & 1;
        gpio_pin_set(I2C_PORT, DATA_MASK, bit);
        bb_delay_short();
        gpio_pin_set(I2C_PORT, CLK_MASK,  1);  /* CLK high */
        bb_delay_short();
        gpio_pin_set(I2C_PORT, CLK_MASK,  0);  /* CLK low */
        bb_delay_short();
    }

    /* Release DATA to let slave drive ACK */
    gpio_pin_set(I2C_PORT, DATA_MASK, 1);
    bb_delay_short();
    gpio_pin_set(I2C_PORT, CLK_MASK,  1);  /* CLK high: slave drives ACK */
    bb_delay_short();
    /* Read DATA; ACK = 0 (slave pulls low), NACK = 1 */
    ack = (gpio_pin_read(I2C_PORT, DATA_MASK) != 0) ? 1 : 0;
    gpio_pin_set(I2C_PORT, CLK_MASK,  0);  /* CLK low */
    bb_delay_short();

    return ack; /* 0 = ACK, 1 = NACK */
}

/*
 * bitbang_i2c_read_byte — Shift in 8 bits MSB first, then send ACK/NAK.      /* 0x0800770c */
 *
 * For each bit:
 *   - Release DATA
 *   - Pulse CLK high and sample DATA
 *   - CLK low
 * Then send ACK (send_ack=1) or NAK (send_ack=0).
 */
uint8_t bitbang_i2c_read_byte(uint32_t send_ack)
{
    uint8_t data = 0;

    gpio_pin_set(I2C_PORT, DATA_MASK, 1);   /* Release DATA (input mode) */

    for (int i = 7; i >= 0; i--) {
        bb_delay_short();
        gpio_pin_set(I2C_PORT, CLK_MASK, 1);    /* CLK high */
        bb_delay_short();
        if (gpio_pin_read(I2C_PORT, DATA_MASK)) {
            data |= (1 << i);
        }
        gpio_pin_set(I2C_PORT, CLK_MASK, 0);    /* CLK low */
        bb_delay_short();
    }

    if (send_ack) {
        bitbang_i2c_send_ack();
    } else {
        bitbang_i2c_send_nak();
    }

    return data;
}

/*
 * bitbang_i2c_send_ack — Drive DATA low and pulse CLK (ACK).                  /* 0x08007776 */
 */
void bitbang_i2c_send_ack(void)
{
    gpio_pin_set(I2C_PORT, DATA_MASK, 0);   /* DATA low = ACK */
    bb_delay_short();
    gpio_pin_set(I2C_PORT, CLK_MASK,  1);   /* CLK high */
    bb_delay_short();
    gpio_pin_set(I2C_PORT, CLK_MASK,  0);   /* CLK low */
    bb_delay_short();
    gpio_pin_set(I2C_PORT, DATA_MASK, 1);   /* Release DATA */
}

/*
 * bitbang_i2c_send_nak — Drive DATA high and pulse CLK (NAK).                 /* 0x080077b6 */
 */
void bitbang_i2c_send_nak(void)
{
    gpio_pin_set(I2C_PORT, DATA_MASK, 1);   /* DATA high = NAK */
    bb_delay_short();
    gpio_pin_set(I2C_PORT, CLK_MASK,  1);   /* CLK high */
    bb_delay_short();
    gpio_pin_set(I2C_PORT, CLK_MASK,  0);   /* CLK low */
    bb_delay_short();
}

/*
 * bitbang_i2c_send_addr — Send I2C 7-bit address + R/W bit, check ACK.       /* 0x080077f6 */
 *
 * @param addr_rw  (7-bit_addr << 1) | rw_bit
 * @return 0 = ACK received, 1 = NACK
 */
uint32_t bitbang_i2c_send_addr(uint8_t addr_rw)
{
    return bitbang_i2c_write_byte(addr_rw);
}

/*
 * bitbang_i2c_read_reg — Full I2C read transaction.                           /* 0x08005a7c */
 *
 * Sequence: START → write dev_addr(W) → write reg_addr →
 *           repeated START → write dev_addr(R) → read N bytes → STOP
 *
 * @return 0 = success, 1 = error (NACK)
 */
uint32_t bitbang_i2c_read_reg(uint8_t dev_addr, uint8_t reg_addr,
                               uint8_t *buf, uint32_t len)
{
    uint32_t err;

    bitbang_i2c_start();

    /* Write address with WRITE bit (bit 0 = 0) */
    err = bitbang_i2c_send_addr((dev_addr << 1) | 0);
    if (err) {
        bitbang_i2c_stop();
        return 1;
    }

    /* Write register address */
    err = bitbang_i2c_write_byte(reg_addr);
    if (err) {
        bitbang_i2c_stop();
        return 1;
    }

    /* Repeated START */
    bitbang_i2c_repeated_start();

    /* Write address with READ bit (bit 0 = 1) */
    err = bitbang_i2c_send_addr((dev_addr << 1) | 1);
    if (err) {
        bitbang_i2c_stop();
        return 1;
    }

    /* Read N bytes */
    for (uint32_t i = 0; i < len; i++) {
        uint32_t is_last = (i == len - 1);
        buf[i] = bitbang_i2c_read_byte(!is_last); /* ACK all except last */
    }

    bitbang_i2c_stop();
    return 0;
}
