/*
 * flysky_hall.h — Flysky Hall UART protocol frame builder and CRC
 *
 * The gimbal firmware emits Flysky Hall frames over USART1 at 921600 baud.
 *
 * Frame format (14 bytes total, from FUN_080098b8):
 *
 *   Byte  0:    0x55      — Sync byte 1
 *   Byte  1:    0xC4      — Sync byte 2
 *   Byte  2:    0x09      — Length/type
 *   Bytes 3-4:  ch0 (int16 LE, negated: -(sensor_output.ch[0]))
 *   Bytes 5-6:  ch1 (int16 LE, negated)
 *   Bytes 7-8:  ch2 (int16 LE, negated)
 *   Bytes 9-10: ch3 (int16 LE, negated)
 *   Byte  11:   0x11      — Frame type/flags
 *   Bytes 12-13: CRC16 (little-endian) over bytes 0-11
 *
 * A secondary frame format is observed in FUN_08005364 (header 0x41):
 *   Byte  0:    0x41
 *   Byte  1:    channel byte (axis_id / flags)
 *   Bytes 2-9:  8 bytes of channel data (4 × uint16 pairs)
 *   Bytes 10-11: additive checksum
 *
 * The CRC16 at FUN_08001eec uses an XOR-based bit-shift algorithm
 * (not standard CCITT; polynomial is applied bitwise from MSB).
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */
#pragma once

#include "types.h"

#define FLYSKY_HALL_FRAME_LEN   14

/*
 * crc16_update — Update CRC16 with one byte.                                 /* 0x08001eec */
 *
 * Polynomial: bit-by-bit XOR method, MSB first.
 * Matches the CCITT-like CRC used in the Flysky Hall protocol.
 *
 * @param crc   Running CRC value
 * @param byte  Byte to add
 * @return Updated CRC
 */
uint16_t crc16_update(uint16_t crc, uint8_t byte);

/*
 * crc16_buffer — Compute CRC16 over a buffer.
 * @param buf  Input data
 * @param len  Length in bytes
 * @return CRC16 value
 */
uint16_t crc16_buffer(const uint8_t *buf, uint32_t len);

/*
 * checksum6_sum — Additive checksum: sum of 6 bytes.                         /* 0x08004a56 */
 * Used in the 'A' calibration read response frame.
 */
uint8_t checksum6_sum(const uint8_t *buf);

/*
 * checksum_verify — Verify packet checksum.                                  /* 0x08004a6e */
 * @return 1 if valid, 0 if invalid
 */
uint32_t checksum_verify(const uint8_t *buf, uint32_t len);

/*
 * flysky_hall_build_frame — Build a 14-byte Flysky Hall frame from           /* 0x080098b8 */
 *                            4 channel values and write to buf.
 *
 * Channel values are negated (sign-flipped) before packing per firmware.
 * CRC16 covers all 12 bytes before the CRC field.
 *
 * @param buf    Output buffer (at least 14 bytes)
 * @param ch     Array of 4 int16 channel values
 */
void flysky_hall_build_frame(uint8_t *buf, const int16_t *ch);

/*
 * flysky_hall_send — Build frame and transmit via USART1 DMA.               /* 0x08007598 / 0x08009938 */
 */
void flysky_hall_send(const int16_t *ch);

/*
 * flysky_hall_alt_frame — Build the 12-byte alternative frame (header 0x41). /* 0x08005364 */
 *
 * This format is used when command '`' (0x60) or 'A' is received.
 *
 * @param buf      Output buffer (at least 12 bytes)
 * @param axis_id  Channel byte (axis identifier)
 * @param ch       4 int16 channel values
 */
void flysky_hall_alt_frame(uint8_t *buf, uint8_t axis_id, const int16_t *ch);
