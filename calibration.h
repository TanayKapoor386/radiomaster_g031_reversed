/*
 * calibration.h — Calibration command handler and flash storage
 *
 * The calibration protocol is a simple UART command/response protocol:
 *
 *   Command '@' (0x40) — Read calibration:
 *     Host sends 8-byte frame: [0x40] [axis_id] [0x0D] [0xAC] [data(4)] [crc_hi] [crc_lo]
 *     Device responds with current calibration data for the requested axis
 *     (FUN_0800526c)
 *
 *   Command 'B' (0x42) — Write calibration:
 *     Host sends 8-byte frame: [0x42] [axis1_raw(2)] [axis2_raw(2)] [data(4)] [crc_hi] [crc_lo]
 *     Device writes received calibration data to flash
 *     (FUN_080052b4)
 *
 * Flash layout (calibration page at ~0x08007C00, page = 2 KB):
 *   - Page is erased and re-written atomically
 *   - 200 bytes of structured CalibrationData_t per sensor
 *   - Validity byte at offset 0x0C (0xFF = valid, per FUN_08004e80)
 *
 * CRC used for cal frames is CRC8 (FUN_08002144) computed over a buffer.
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */
#pragma once

#include "types.h"

/* Flash page address for calibration data */
#define CAL_FLASH_PAGE_ADDR     0x08007C00UL
#define CAL_DATA_SIZE_BYTES     200

/*
 * flash_erase_cal_page — Erase the calibration flash page.                   /* 0x08004c04 */
 */
void flash_erase_cal_page(void);

/*
 * flash_write_cal — Write 200 bytes of calibration data to flash.            /* 0x08004d9c */
 * @param data  Pointer to 200-byte calibration buffer
 */
void flash_write_cal(const uint8_t *data);

/*
 * flash_read_cal_bytes — Read N bytes from the calibration flash area.       /* 0x08004e1c / 0x08008c24 */
 * @param buf  Destination buffer
 * @param len  Number of bytes (max 400)
 */
void flash_read_cal_bytes(uint8_t *buf, uint32_t len);

/*
 * flash_read_cal_byte — Read single byte from calibration area at offset.   /* 0x08004e3c */
 */
uint8_t flash_read_cal_byte(uint32_t offset);

/*
 * flash_cal_page_valid — Check if the calibration flash page has valid data. /* 0x08004e80 */
 * @return 1 if valid (byte at offset 0x0C == 0xFF), 0 if invalid/blank
 */
uint32_t flash_cal_page_valid(void);

/*
 * flash_write_cal_frame — Write a 14-byte calibration frame to flash.       /* 0x08004e98 */
 * @param frame  14-byte frame
 */
void flash_write_cal_frame(const uint8_t *frame);

/*
 * flash_erase_and_write_cal — Erase cal page then write new data.            /* 0x08004eb4 */
 * @param frame  14-byte calibration frame
 */
void flash_erase_and_write_cal(const uint8_t *frame);

/*
 * cal_frame_crc_verify — Verify the CRC of a received calibration frame.    /* 0x08004e54 */
 * @return 1 if CRC valid, 0 if invalid
 */
uint32_t cal_frame_crc_verify(const uint8_t *frame, uint32_t len);

/*
 * cal_transmit_via_spi — Transmit calibration data over SPI.                /* 0x08004ee4 */
 */
void cal_transmit_via_spi(const float *data, uint32_t count);

/*
 * cal_read_cmd_handler — Handle '@' (0x40) calibration read command.        /* 0x08008ee4 */
 *
 * Reads sensor data via bit-bang I2C, formats and sends the response frame.
 */
void cal_read_cmd_handler(void);

/*
 * cal_write_cmd_handler — Handle 'B' (0x42) calibration write command.      /* (from main command dispatch in FUN_08009938) */
 *
 * Parses the received frame, verifies CRC, writes to flash,
 * and updates in-memory calibration.
 */
void cal_write_cmd_handler(const uint8_t *frame);

/*
 * crc8_compute — Compute CRC8 over a buffer.                                /* 0x08002144 */
 * @param buf  Input data
 * @param len  Length
 * @return CRC8 value
 */
uint8_t crc8_compute(const uint8_t *buf, uint32_t len);

/*
 * crc8_table_build — Build the 256-entry CRC8 lookup table.                 /* 0x08002164 */
 * Must be called once before crc8_compute.
 */
void crc8_table_build(void);
