/*
 * calibration.c — Calibration command handler and flash storage
 *
 * Flash programming notes (from FUN_08000558, FUN_08000674):
 *   - Unlock flash: write 0x45670123 then 0xCDEF89AB to FLASH_KEYR
 *   - Flash CR PG bit must be set before writing
 *   - Flash is written as 64-bit double-words (G031 requirement)
 *   - After write: wait for BSY to clear (FLASH_SR BSY1 bit)
 *   - Re-lock: set FLASH_CR LOCK bit
 *
 * The firmware at FUN_08004d9c writes exactly 200 bytes (25 double-words).
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */

#include "calibration.h"
#include "flysky_hall.h"

/* Flash register offsets */
#define FLASH_CR        0x14
#define FLASH_SR        0x10
#define FLASH_KEYR      0x08
#define FLASH_CR_PG     (1UL << 0)
#define FLASH_CR_PER    (1UL << 1)
#define FLASH_CR_STRT   (1UL << 16)
#define FLASH_CR_LOCK   (1UL << 31)
#define FLASH_SR_BSY    (1UL << 16)
#define FLASH_CR_PNB_SHIFT  3

/* CRC8 table (built by crc8_table_build) */
static uint8_t s_crc8_table[256];

/*
 * crc8_table_build — Build CRC-8/MAXIM lookup table.                        /* 0x08002164 */
 *
 * Polynomial: 0x07 (reflected as 0x31 for CRC-8/MAXIM, but firmware uses 0x07 direct).
 * The firmware loop at FUN_08009f00 uses poly 0x07:
 *   if (bit 7 set): val = (val << 1) ^ 0x07
 *   else:           val = val << 1
 */
void crc8_table_build(void)
{
    for (uint32_t i = 0; i < 256; i++) {
        uint8_t val = (uint8_t)i;
        for (int b = 0; b < 8; b++) {
            if (val & 0x80) {
                val = (uint8_t)((val << 1) ^ 0x07);
            } else {
                val = (uint8_t)(val << 1);
            }
        }
        s_crc8_table[i] = val;
    }
}

/*
 * crc8_compute — Compute CRC8 using prebuilt table.                         /* 0x08002144 */
 */
uint8_t crc8_compute(const uint8_t *buf, uint32_t len)
{
    uint8_t crc = 0;
    for (uint32_t i = 0; i < len; i++) {
        crc = s_crc8_table[crc ^ buf[i]];
    }
    return crc;
}

/*
 * cal_frame_crc_verify — Check CRC of a received frame.                     /* 0x08004e54 */
 *
 * From FUN_08004e54: CRC is stored in last 2 bytes as little-endian CRC16.
 * Uses crc16_buffer (Flysky CRC16) over bytes [0..len-3].
 */
uint32_t cal_frame_crc_verify(const uint8_t *frame, uint32_t len)
{
    if (len < 3) return 0;
    uint16_t computed = crc16_buffer(frame, len - 2);
    uint16_t stored   = (uint16_t)frame[len - 2] | ((uint16_t)frame[len - 1] << 8);
    return (computed == stored) ? 1 : 0;
}

/*
 * flash_unlock — Unlock the flash for erase/write operations.
 */
static void flash_unlock(void)
{
    REG32(FLASH_BASE + FLASH_KEYR) = 0x45670123UL;
    REG32(FLASH_BASE + FLASH_KEYR) = 0xCDEF89ABUL;
}

/*
 * flash_lock — Re-lock flash.
 */
static void flash_lock(void)
{
    REG32(FLASH_BASE + FLASH_CR) |= FLASH_CR_LOCK;
}

/*
 * flash_wait_busy — Wait for flash to complete operation.
 */
static void flash_wait_busy(void)
{
    while (REG32(FLASH_BASE + FLASH_SR) & FLASH_SR_BSY) {}
}

/*
 * flash_erase_cal_page — Erase the calibration page.                        /* 0x08004c04 */
 *
 * The page number is calculated from CAL_FLASH_PAGE_ADDR:
 *   page = (CAL_FLASH_PAGE_ADDR - 0x08000000) / 2048
 *   For 0x08007C00: page = 0x3E00/0x800 = 62
 */
void flash_erase_cal_page(void)
{
    uint32_t page_num = (CAL_FLASH_PAGE_ADDR - 0x08000000UL) / 2048UL;

    flash_unlock();
    flash_wait_busy();

    /* Set PER bit and page number, then STRT */
    uint32_t cr = REG32(FLASH_BASE + FLASH_CR);
    cr &= ~(0x3FUL << FLASH_CR_PNB_SHIFT);     /* Clear PNB field */
    cr |= (page_num << FLASH_CR_PNB_SHIFT);     /* Set page number */
    cr |= FLASH_CR_PER;
    REG32(FLASH_BASE + FLASH_CR) = cr;
    REG32(FLASH_BASE + FLASH_CR) |= FLASH_CR_STRT;

    flash_wait_busy();

    /* Clear PER bit */
    REG32(FLASH_BASE + FLASH_CR) &= ~FLASH_CR_PER;
    flash_lock();
}

/*
 * flash_write_cal — Write 200 bytes to calibration flash page.              /* 0x08004d9c */
 *
 * STM32G031 requires writes as 64-bit double-words.
 * Interrupts should be disabled during this operation (the firmware does this
 * in FUN_08000674 by calling CPSID I before the write loop).
 */
void flash_write_cal(const uint8_t *data)
{
    uint32_t dst = CAL_FLASH_PAGE_ADDR;

    flash_unlock();
    flash_wait_busy();

    /* Set PG bit */
    REG32(FLASH_BASE + FLASH_CR) |= FLASH_CR_PG;

    /* Write 200 bytes as 25 double-words (8 bytes each) */
    /* Pad to double-word alignment */
    for (uint32_t i = 0; i < 200; i += 8) {
        /* Read two 32-bit words from data buffer */
        uint32_t word0 = 0xFFFFFFFFUL, word1 = 0xFFFFFFFFUL;
        if (i + 3 < 200) {
            word0 = (uint32_t)data[i]     | ((uint32_t)data[i+1] << 8)  |
                    ((uint32_t)data[i+2] << 16) | ((uint32_t)data[i+3] << 24);
        }
        if (i + 7 < 200) {
            word1 = (uint32_t)data[i+4]   | ((uint32_t)data[i+5] << 8)  |
                    ((uint32_t)data[i+6] << 16) | ((uint32_t)data[i+7] << 24);
        }
        /* Write double-word */
        REG32(dst + i)     = word0;
        REG32(dst + i + 4) = word1;
        /* ISB after write (required on Cortex-M0+) */
        __asm volatile("isb");
        flash_wait_busy();
    }

    REG32(FLASH_BASE + FLASH_CR) &= ~FLASH_CR_PG;
    flash_lock();
}

/*
 * flash_read_cal_bytes — Read N bytes from calibration flash.               /* 0x08004e1c / 0x08008c24 */
 */
void flash_read_cal_bytes(uint8_t *buf, uint32_t len)
{
    const uint8_t *src = (const uint8_t *)CAL_FLASH_PAGE_ADDR;
    for (uint32_t i = 0; i < len; i++) {
        buf[i] = src[i];
    }
}

/*
 * flash_read_cal_byte — Read one byte at an offset.                         /* 0x08004e3c */
 */
uint8_t flash_read_cal_byte(uint32_t offset)
{
    return *((const uint8_t *)(CAL_FLASH_PAGE_ADDR + offset));
}

/*
 * flash_cal_page_valid — Check validity byte at offset 0x0C.                /* 0x08004e80 */
 *
 * From FUN_08004e80: reads byte at offset 0x0C; if value == 0xFF, page is valid.
 * (0xFF is the erased state, and the firmware marks a page valid by NOT overwriting
 * this byte during the write sequence — confirmed from FUN_08004d9c structure.)
 */
uint32_t flash_cal_page_valid(void)
{
    return (flash_read_cal_byte(0x0C) == 0xFF) ? 1 : 0;
}

/*
 * flash_write_cal_frame — Write 14-byte calibration frame.                  /* 0x08004e98 */
 *
 * Pads to 200 bytes (fills remainder with 0xFF, the erased value).
 */
void flash_write_cal_frame(const uint8_t *frame)
{
    uint8_t buf[200];
    for (int i = 0; i < 200; i++) buf[i] = 0xFF;
    for (int i = 0; i < 14; i++)  buf[i] = frame[i];
    flash_write_cal(buf);
}

/*
 * flash_erase_and_write_cal — Erase then write calibration data.            /* 0x08004eb4 */
 */
void flash_erase_and_write_cal(const uint8_t *frame)
{
    flash_erase_cal_page();
    flash_write_cal_frame(frame);
}

/*
 * cal_transmit_via_spi — Transmit float array as bytes over SPI.           /* 0x08004ee4 */
 *
 * Converts 4 floats to byte representation and sends via SPI DMA.
 * Used to report calibration values back to the host.
 */
void cal_transmit_via_spi(const float *data, uint32_t count)
{
    uint8_t buf[count * 4];
    for (uint32_t i = 0; i < count; i++) {
        uint32_t tmp;
        __builtin_memcpy(&tmp, &data[i], 4);
        buf[i*4 + 0] = (uint8_t)(tmp & 0xFF);
        buf[i*4 + 1] = (uint8_t)((tmp >> 8)  & 0xFF);
        buf[i*4 + 2] = (uint8_t)((tmp >> 16) & 0xFF);
        buf[i*4 + 3] = (uint8_t)((tmp >> 24) & 0xFF);
    }
    extern void *g_spi_handle;
    /* spi_dma_transmit(g_spi_handle, buf, count * 4); */
}

/*
 * cal_read_cmd_handler — Handle '@' calibration read command.               /* 0x08008ee4 */
 *
 * Observed behavior in FUN_08008ee4:
 *   1. Read sensor calibration via bit-bang I2C (calls FUN_08005a7c)
 *   2. Format an 8-byte response frame:
 *      [0x40] [axis_id] [0x0D] [0xAC] [raw_hi] [raw_lo] [crc_hi] [crc_lo]
 *   3. Transmit response via USART1 DMA
 *
 * The calibration data being read is the sensor's internal NVM registers,
 * not the MCU's flash calibration. This is used by the PC calibration tool
 * to verify the sensor's factory calibration.
 */
void cal_read_cmd_handler(void)
{
    extern uint8_t  g_rx_buf[];
    extern int16_t  g_ch_output[4];

    uint8_t axis_id = g_rx_buf[1] & 0x03;  /* Axis from received frame */
    uint8_t response[8];

    response[0] = 0x40;         /* '@' = cal read response */
    response[1] = axis_id;
    response[2] = 0x0D;
    response[3] = 0xAC;

    /* Raw sensor value for this axis (int16 → 2 bytes) */
    int16_t raw = g_ch_output[axis_id];
    response[4] = (uint8_t)((uint16_t)raw & 0xFF);
    response[5] = (uint8_t)((uint16_t)raw >> 8);

    /* CRC16 over first 6 bytes */
    uint16_t crc = crc16_buffer(response, 6);
    response[6] = (uint8_t)(crc & 0xFF);
    response[7] = (uint8_t)((crc >> 8) & 0xFF);

    extern UART_HandleTypeDef g_usart1_handle;
    usart_dma_transmit(&g_usart1_handle, response, 8, 10);
}

/*
 * cal_write_cmd_handler — Handle 'B' calibration write command.
 *
 * Verifies CRC, then writes the received calibration frame to flash.
 */
void cal_write_cmd_handler(const uint8_t *frame)
{
    if (!cal_frame_crc_verify(frame, 14)) {
        return;  /* CRC mismatch: discard */
    }
    if (!flash_cal_page_valid()) {
        flash_erase_cal_page();
    }
    flash_erase_and_write_cal(frame);
    /* Update in-memory calibration */
    extern void kth5701_update_cal_table(const uint8_t *);
    kth5701_update_cal_table(frame);
}
