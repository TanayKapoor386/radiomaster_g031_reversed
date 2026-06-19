/*
 * sensor_spi.h — Bit-bang 2-wire I2C-like protocol on PA5 (CLK) and PA7 (DATA)
 *
 * Used to communicate with the KTH5701 Hall sensor.
 * PA5 = clock (mask 0x20), PA7 = data (mask 0x80), both on GPIOA (0x50000000).
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */
#pragma once

#include "types.h"

/* Generate I2C-like START condition: DATA falls while CLK is high             /* 0x08007660 */
void bitbang_i2c_start(void);

/* Generate I2C-like STOP condition: DATA rises while CLK is high              /* 0x08007620 */
void bitbang_i2c_stop(void);

/* NAK + STOP: send NACK then STOP condition                                   /* 0x08007694 */
void bitbang_i2c_nak_stop(void);

/* Idle/bus setup: drive both CLK and DATA high, then delay                    /* 0x080076d4 */
void bitbang_i2c_idle(void);

/* Send ACK: drive DATA low, pulse CLK                                         /* 0x08007776 */
void bitbang_i2c_send_ack(void);

/* Send NAK: drive DATA high, pulse CLK                                        /* 0x080077b6 */
void bitbang_i2c_send_nak(void);

/*
 * bitbang_i2c_send_addr — Send I2C address + R/W bit and check ACK.          /* 0x080077f6 */
 * @param addr_rw  7-bit address shifted left by 1, OR'd with R/W bit
 * @return 0 = ACK received, 1 = NACK (error)
 */
uint32_t bitbang_i2c_send_addr(uint8_t addr_rw);

/*
 * bitbang_i2c_write_byte — Write one byte MSB-first on DATA, clocked by CLK. /* 0x08007842 */
 * @return 0 = ACK received, 1 = NACK
 */
uint32_t bitbang_i2c_write_byte(uint8_t data);

/*
 * bitbang_i2c_read_byte — Read one byte MSB-first from DATA, clocked by CLK. /* 0x0800770c */
 * @param send_ack  1 = send ACK after reading, 0 = send NACK (last byte)
 * @return byte read
 */
uint8_t bitbang_i2c_read_byte(uint32_t send_ack);

/*
 * bitbang_i2c_read_reg — Full transaction: START, write reg addr, repeated
 *                         START, read N bytes from device.                     /* 0x08005a7c */
 * @param dev_addr   7-bit I2C device address
 * @param reg_addr   Register address to read
 * @param buf        Buffer to store read bytes
 * @param len        Number of bytes to read
 * @return 0 = success, non-zero = error
 */
uint32_t bitbang_i2c_read_reg(uint8_t dev_addr, uint8_t reg_addr,
                               uint8_t *buf, uint32_t len);

/*
 * bitbang_i2c_repeated_start — Generate repeated START condition.             /* 0x08005ae8 */
 */
void bitbang_i2c_repeated_start(void);

/*
 * bitbang_i2c_delay — SysTick-based short delay for bit-bang timing.         /* 0x08005738 */
 * @param ticks  Number of SysTick ticks to wait
 */
void bitbang_i2c_delay(uint32_t ticks);
