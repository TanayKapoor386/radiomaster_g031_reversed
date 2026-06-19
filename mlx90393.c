/*
 * mlx90393.c — MLX90393 3-axis magnetic sensor driver
 *
 * This driver is derived from the MLX90393 code found in the RadioMaster
 * STM32G031 firmware.  It uses the hardware USART in SPI-like mode
 * (FUN_08006728 for TX, FUN_080065ac for RX) with DMA, plus a manual
 * chip-select toggled via PA5.
 *
 * The firmware uses a two-sensor setup (sensor 0 and sensor 1), with each
 * sensor having a separate CS signal.
 *
 * Transaction format (observed in FUN_0800a340 and FUN_0800a308):
 *
 *   Write:
 *     TX: [cmd_byte] [val_hi] [val_lo]    (3 bytes)
 *     RX: [status]                         (1 byte)
 *
 *   Read:
 *     TX: [cmd_byte]                       (1 byte)
 *     RX: [status] [data_hi] [data_lo]     (3 bytes)
 *
 *   Read Measurement (2 axes X+Y):
 *     TX: [cmd_byte]                       (1 byte)
 *     RX: [status] [X_hi] [X_lo] [Y_hi] [Y_lo]  (5 bytes)
 *
 * CS control: PA5 (CLK pin, mask 0x20) is toggled LOW before TX, HIGH after RX.
 * This is done in FUN_0800a3c0 via FUN_08005a62(GPIOA_BASE, 0x20, 0/1).
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */

#include "mlx90393.h"
#include "gpio.h"
#include "uart.h"

/* Chip select: PA5 = CLK / CS on GPIOA */
#define MLX_CS_PORT     GPIOA_BASE
#define MLX_CS_MASK     0x00000020UL    /* PA5 */

static void mlx_cs_low(void)
{
    gpio_pin_set(MLX_CS_PORT, MLX_CS_MASK, 0);
}

static void mlx_cs_high(void)
{
    gpio_pin_set(MLX_CS_PORT, MLX_CS_MASK, 1);
}

/* Forward declaration of USART DMA helpers (see uart.c) */
extern uint32_t usart_dma_transmit(void *huart, const uint8_t *buf, uint32_t len, uint32_t timeout);
extern uint32_t usart_dma_receive(void *huart, uint8_t *buf, uint32_t len, uint32_t timeout);

/* Global USART handle for SPI transactions (set up in main_app.c) */
extern void *g_spi_usart_handle;  /* USART handle used for SPI transactions */

#define MLX_TIMEOUT_MS  10

/*
 * mlx90393_spi_transact — Low-level transaction.                              /* 0x0800a340 / 0x0800a308 */
 *
 * The firmware pattern (FUN_0800a340):
 *   1. bitbang_i2c_idle() — drive CLK/DATA to known state before CS
 *   2. bitbang_i2c_write_byte(dev_addr) — send address to select sensor
 *   3. Check ACK; if NACK, return error
 *   4. For each TX byte: bitbang_i2c_write_byte(byte); check ACK
 *   5. Return 0
 *
 * The firmware pattern (FUN_0800a308):
 *   6. bitbang_i2c_idle()
 *   7. bitbang_i2c_write_byte(dev_addr | 1) — R/W=1
 *   8. Check ACK
 *   9. bitbang_i2c_read_byte(0) → rx_buf[0]
 *   10. Return 0
 *
 * NOTE: The MLX90393 in this firmware is accessed via the same bit-bang
 * bus as the KTH5701, but with a different address and protocol.
 * The "SPI" here is actually I2C-mode access to the MLX90393.
 */
uint32_t mlx90393_spi_transact(MLX90393_t *dev,
                                const uint8_t *tx_buf, uint32_t tx_len,
                                uint8_t *rx_buf, uint32_t rx_len)
{
    /* Use USART with DMA as shown in FUN_0800a3c0 for hardware path,
     * or fall back to bit-bang I2C for software path. */

    /* Hardware path: USART DMA + CS toggle */
    mlx_cs_low();
    uint32_t err = 0;

    if (g_spi_usart_handle) {
        err = usart_dma_transmit(g_spi_usart_handle, tx_buf, tx_len, MLX_TIMEOUT_MS);
        if (!err && rx_len > 0) {
            err = usart_dma_receive(g_spi_usart_handle, rx_buf, rx_len, MLX_TIMEOUT_MS);
        }
    } else {
        /* Bit-bang fallback using sensor_spi.c */
        extern uint32_t bitbang_i2c_write_byte(uint8_t);
        extern uint8_t  bitbang_i2c_read_byte(uint32_t);
        extern void     bitbang_i2c_idle(void);

        bitbang_i2c_idle();
        /* Encode device address: bits 4:1 = sensor_idx, bit 0 = R/W */
        uint8_t dev_byte = (0x0C | (dev->sensor_idx & 1)) << 1;
        if (bitbang_i2c_write_byte(dev_byte)) { mlx_cs_high(); return STATUS_ERROR; }

        for (uint32_t i = 0; i < tx_len; i++) {
            if (bitbang_i2c_write_byte(tx_buf[i])) { mlx_cs_high(); return STATUS_ERROR; }
        }
        if (rx_len > 0) {
            bitbang_i2c_idle();
            if (bitbang_i2c_write_byte(dev_byte | 1)) { mlx_cs_high(); return STATUS_ERROR; }
            for (uint32_t i = 0; i < rx_len; i++) {
                rx_buf[i] = bitbang_i2c_read_byte(i < rx_len - 1 ? 1 : 0);
            }
        }
    }

    mlx_cs_high();
    return err ? STATUS_ERROR : STATUS_OK;
}

/*
 * mlx90393_write_reg — Write 16-bit value to register.                       /* 0x0800a414 / 0x0800a434 */
 *
 * TX: [(reg << 2) | 0x60] [val_hi] [val_lo]
 * RX: [status (1B)] [echo (1B)]
 */
uint32_t mlx90393_write_reg(MLX90393_t *dev, uint8_t reg, uint16_t value)
{
    uint8_t tx[4];
    uint8_t rx[2];

    tx[0] = (reg << 2) | 0x60;         /* WR opcode: 0x60 */
    tx[1] = (uint8_t)(value >> 8);     /* MSB */
    tx[2] = (uint8_t)(value & 0xFF);   /* LSB */
    tx[3] = reg << 2;                   /* register address field (firmware encodes this) */

    return mlx90393_spi_transact(dev, tx, 4, rx, 1);
}

/*
 * mlx90393_read_reg — Read 16-bit value from register.                       /* 0x0800a254 / 0x0800a274 */
 *
 * TX: [(reg << 2) | 0x50]
 * RX: [status] [val_hi] [val_lo]
 */
uint32_t mlx90393_read_reg(MLX90393_t *dev, uint8_t reg, uint16_t *value)
{
    uint8_t tx[2];
    uint8_t rx[3] = {0, 0, 0};
    uint32_t err;

    tx[0] = (reg << 2) | 0x50;         /* RR opcode: 0x50 */
    tx[1] = 0;

    err = mlx90393_spi_transact(dev, tx, 2, rx, 3);
    if (!err && value) {
        *value = ((uint16_t)rx[1] << 8) | rx[2];
    }
    return err;
}

/*
 * mlx90393_start_measurement — Send SM command.                               /* 0x08009fc0 / 0x08009fe0 */
 *
 * TX: [MLX_CMD_SM | axis_mask]
 * RX: [status]
 *
 * The firmware calls this with axis_mask = MLX_AXIS_XY (0x06)
 * for gimbal applications requiring X and Y axes.
 */
void mlx90393_start_measurement(MLX90393_t *dev, uint8_t axis_mask)
{
    uint8_t tx = MLX_CMD_SM | axis_mask;
    uint8_t rx = 0;
    mlx90393_spi_transact(dev, &tx, 1, &rx, 1);
}

/*
 * mlx90393_read_measurement — Read X+Y measurement result.                   /* 0x0800a118 / 0x0800a140 */
 *
 * TX: [MLX_CMD_RM | axis_mask]
 * RX: [status] [X_hi] [X_lo] [Y_hi] [Y_lo]
 *
 * The firmware at FUN_0800a140 counts the number of set bits in axis_mask
 * to determine how many 2-byte values to read:
 *   rx_len = 1 (status) + 2 * popcount(axis_mask)
 */
uint32_t mlx90393_read_measurement(MLX90393_t *dev,
                                    int16_t *x_out, int16_t *y_out)
{
    uint8_t tx[2];
    uint8_t rx[5] = {0};
    uint32_t err;
    uint8_t axis_mask = dev->axis_mask ? dev->axis_mask : MLX_AXIS_XY;

    tx[0] = MLX_CMD_RM | axis_mask;
    tx[1] = 0;

    /* rx_len: 1 status + 2 bytes per axis */
    uint32_t num_axes = 0;
    for (int i = 0; i < 4; i++) {
        if (axis_mask & (1 << i)) num_axes++;
    }
    uint32_t rx_len = 1 + num_axes * 2;

    err = mlx90393_spi_transact(dev, tx, 1, rx, rx_len);
    if (!err) {
        if (x_out) *x_out = (int16_t)(((uint16_t)rx[1] << 8) | rx[2]);
        if (y_out) *y_out = (int16_t)(((uint16_t)rx[3] << 8) | rx[4]);
    }
    return err;
}

/*
 * mlx90393_reset — Software reset via EX + RT commands.                       /* 0x0800a8b4 */
 *
 * Observed TX bytes: 0xB0 0xBA 0xBB (from CONCAT13 in FUN_0800a8b4)
 * This appears to be a vendor-specific sequence.
 */
void mlx90393_reset(MLX90393_t *dev)
{
    /* Vendor reset sequence (3 bytes: 0xB0, 0xBA, 0xBB) */
    uint8_t tx[3] = {0xB0, 0xBA, 0xBB};
    mlx90393_spi_transact(dev, tx, 3, NULL, 0);
}

/*
 * mlx90393_init — Full initialization sequence.                               /* 0x08009ff4 */
 *
 * Reverse-engineered init sequence from FUN_08009ff4:
 *
 *   1. Select sensor axis (axis_id = sensor_idx, calls FUN_08009f34)
 *   2. Start measurement on sensor to wake it up (mlx90393_start_measurement)
 *   3. Write CONF2 (reg 0x1D) = 0x8000  — set OSR2=1 (from FUN_0800a414(0x1d, 0x8000, ...))
 *   4. Write CONF1 (reg 0x1C) with cal value (from flash)
 *   5. Write CONF3 (reg 0x1E) = 0x8000
 *   6. Read  CONF3 (reg 0x23), OR with 0x40, write back  (enable DIG_FILT)
 *   7. Read  CONF2 (reg 0x22), OR with 0x3800, write back (set BURST_DATA_RATE)
 *   8. Read  X_offset (reg 0x25), OR with axis_offset, write back
 *
 * The firmware calls mlx90393_init for both sensor_idx=0 and sensor_idx=1
 * (lines FUN_08009ff4(0) and FUN_08009ff4(1) in FUN_0800a4a8).
 */
void mlx90393_init(MLX90393_t *dev, uint8_t sensor_idx)
{
    uint16_t reg_val;

    dev->sensor_idx = sensor_idx;
    dev->axis_mask  = MLX_AXIS_XY;

    /* Step 1: Start measurement to wake from reset state */
    mlx90393_start_measurement(dev, MLX_AXIS_XY);

    /* Step 2: Write CONF2 — OSR2=1, other defaults
     * reg 0x1D = 0x8000 */
    dev->conf2 = 0x8000;
    mlx90393_write_reg(dev, 0x1D, dev->conf2);

    /* Step 3: Write CONF1 with default gain/resolution
     * reg 0x1C — value comes from calibration data in production firmware.
     * Use 0x0002 as a safe default: GAIN_SEL=0, HALLCONF=0xC (default). */
    dev->conf1 = 0x0002;
    mlx90393_write_reg(dev, 0x1C, dev->conf1);

    /* Step 4: Write CONF3
     * reg 0x1E = 0x8000 */
    dev->conf3 = 0x8000;
    mlx90393_write_reg(dev, 0x1E, dev->conf3);

    /* Step 5: Read CONF3 (reg 0x23), OR with 0x40, write back */
    if (mlx90393_read_reg(dev, 0x23, &reg_val) == STATUS_OK) {
        mlx90393_write_reg(dev, 0x23, reg_val | 0x40);
    }

    /* Step 6: Read CONF2 (reg 0x22), OR with 0x3800, write back */
    if (mlx90393_read_reg(dev, 0x22, &reg_val) == STATUS_OK) {
        mlx90393_write_reg(dev, 0x22, reg_val | 0x3800);
    }

    /* Step 7: Read X_offset (reg 0x25), OR with axis-specific offset, write back */
    if (mlx90393_read_reg(dev, 0x25, &reg_val) == STATUS_OK) {
        /* Axis offset value stored in calibration; use 0 as default */
        mlx90393_write_reg(dev, 0x25, reg_val | dev->offset_x);
    }
}
