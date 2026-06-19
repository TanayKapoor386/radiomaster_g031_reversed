/*
 * mlx90393.h — MLX90393 3-axis magnetic sensor driver
 *
 * The MLX90393 replaces the KTH5701 Hall sensor in the DFS gimbal.
 * The firmware already contains working MLX90393 SPI driver code
 * (FUN_0800a0c0 through FUN_0800a484, FUN_08009ff4, FUN_08009fc0).
 *
 * Hardware connection: SPI1 on PA5 (SCK), PA6 (MISO), PA7 (MOSI), AF5.
 * The same pins are shared with the KTH5701 bit-bang I2C bus.
 * Only one sensor type is active at a time.
 *
 * Communication protocol observed in firmware:
 *   - Command byte = (reg_addr << 2) | access_type
 *   - Access types: 0x40=read, 0x60=write, 0x50=read register, 0x80=start
 *   - Transactions use USART DMA (FUN_08006728 TX + FUN_080065ac RX)
 *     with a chip-select toggled via PA5 (CLK pin) between SPI bursts
 *   - Response bytes: [status (1B)] [data... (1 or 2 bytes per axis)]
 *
 * MLX90393 register map (from datasheet):
 *   0x00: STAT  — Status
 *   0x10: RESET — Software reset
 *   0x1C: CONF1 — Configuration 1 (gain, filter, etc.)
 *   0x1D: CONF2 — Configuration 2
 *   0x1E: CONF3 — Configuration 3
 *   0x22: X_offset
 *   0x23: Y_offset
 *   0x25: Z_offset
 *
 * Firmware init sequence (FUN_08009ff4):
 *   1. Write CONF2 (reg 0x1D): 0x8000 → selects axis, OSR, DIG_FILT
 *   2. Write CONF1 (reg 0x1C): value from calibration data
 *   3. Write CONF3 (reg 0x1E): 0x8000
 *   4. Read  CONF3 (reg 0x23): read back, OR with 0x40, write back
 *   5. Read  CONF2 (reg 0x22): read back, OR with 0x3800, write back
 *   6. Read  X_offset (reg 0x25): read back, OR with axis offset, write back
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */
#pragma once

#include "types.h"

/* MLX90393 command opcodes */
#define MLX_CMD_SB      0x10    /* Start Burst mode */
#define MLX_CMD_SW      0x20    /* Start Wake-on-change */
#define MLX_CMD_SM      0x30    /* Start Single Measurement */
#define MLX_CMD_RM      0x40    /* Read Measurement */
#define MLX_CMD_RR      0x50    /* Read Register */
#define MLX_CMD_WR      0x60    /* Write Register */
#define MLX_CMD_EX      0x80    /* Exit mode */
#define MLX_CMD_RT      0xF0    /* Reset */

/* Axis selection bits (zyxt format in command byte) */
#define MLX_AXIS_X      0x02
#define MLX_AXIS_Y      0x04
#define MLX_AXIS_Z      0x08
#define MLX_AXIS_T      0x01
#define MLX_AXIS_XY     (MLX_AXIS_X | MLX_AXIS_Y)

/* MLX90393 handle */
typedef struct {
    uint8_t  sensor_idx;    /* 0 or 1 (two sensors for two sticks) */
    uint8_t  axis_mask;     /* MLX_AXIS_* bitmask */
    float    gain_x;        /* X-axis gain factor */
    float    gain_y;        /* Y-axis gain factor */
    int16_t  offset_x;      /* X-axis offset register value */
    int16_t  offset_y;      /* Y-axis offset register value */
    uint16_t conf1;         /* CONF1 register shadow */
    uint16_t conf2;         /* CONF2 register shadow */
    uint16_t conf3;         /* CONF3 register shadow */
} MLX90393_t;

/*
 * mlx90393_init — Run the full MLX90393 init sequence.                        /* 0x08009ff4 */
 *
 * Programs CONF1, CONF2, CONF3, X/Y offset registers.
 * Must be called after SPI is initialized.
 *
 * @param dev    MLX90393 handle
 * @param sensor_idx  0 or 1 (selects SPI CS line or address offset)
 */
void mlx90393_init(MLX90393_t *dev, uint8_t sensor_idx);

/*
 * mlx90393_reset — Issue software reset command (EX then RT).                 /* 0x0800a8b4 */
 */
void mlx90393_reset(MLX90393_t *dev);

/*
 * mlx90393_write_reg — Write a 16-bit value to a register.                   /* 0x0800a414 / 0x0800a434 / 0x0800a484 */
 *
 * Command byte: (reg_addr << 2) | 0x60
 * Payload: [cmd_hi (reg<<2|0x60)] [val_hi] [val_lo]
 * Response: [status (1B)] [echo (1B)]
 *
 * @param dev     MLX90393 handle
 * @param reg     Register address (6-bit)
 * @param value   16-bit value to write
 * @return STATUS_OK or STATUS_ERROR
 */
uint32_t mlx90393_write_reg(MLX90393_t *dev, uint8_t reg, uint16_t value);

/*
 * mlx90393_read_reg — Read a 16-bit register value.                          /* 0x0800a254 / 0x0800a274 / 0x0800a2cc */
 *
 * Command byte: (reg_addr << 2) | 0x50
 * Payload: [cmd (1B)]
 * Response: [status (1B)] [val_hi (1B)] [val_lo (1B)]
 *
 * @param dev     MLX90393 handle
 * @param reg     Register address
 * @param value   Pointer to store read value
 * @return STATUS_OK or STATUS_ERROR
 */
uint32_t mlx90393_read_reg(MLX90393_t *dev, uint8_t reg, uint16_t *value);

/*
 * mlx90393_start_measurement — Send SM command to start single measurement.  /* 0x08009fc0 / 0x08009fe0 */
 *
 * Command: MLX_CMD_SM | axis_mask
 * @param dev       MLX90393 handle
 * @param axis_mask Axes to measure (MLX_AXIS_XY etc.)
 */
void mlx90393_start_measurement(MLX90393_t *dev, uint8_t axis_mask);

/*
 * mlx90393_read_measurement — Read measurement result (X and Y axes).        /* 0x0800a118 / 0x0800a140 / 0x0800a1c4 */
 *
 * Command: MLX_CMD_RM | axis_mask
 * Response: [status (1B)] [X_hi (1B)] [X_lo (1B)] [Y_hi (1B)] [Y_lo (1B)]
 *
 * @param dev   MLX90393 handle
 * @param x_out Pointer to store X measurement (raw int16)
 * @param y_out Pointer to store Y measurement (raw int16)
 * @return STATUS_OK or STATUS_ERROR
 */
uint32_t mlx90393_read_measurement(MLX90393_t *dev,
                                    int16_t *x_out, int16_t *y_out);

/*
 * mlx90393_spi_transact — Low-level SPI transaction: CS low, TX bytes,       /* 0x0800a340 / 0x0800a308 */
 *                          RX response bytes, CS high.
 *
 * @param dev       MLX90393 handle
 * @param tx_buf    Transmit buffer
 * @param tx_len    Number of TX bytes
 * @param rx_buf    Receive buffer
 * @param rx_len    Number of RX bytes to read
 * @return STATUS_OK or STATUS_ERROR
 */
uint32_t mlx90393_spi_transact(MLX90393_t *dev,
                                const uint8_t *tx_buf, uint32_t tx_len,
                                uint8_t *rx_buf, uint32_t rx_len);
