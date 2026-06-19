/*
 * flysky_hall.c — Flysky Hall UART protocol frame builder
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */

#include "flysky_hall.h"
#include "uart.h"

/* Globals used by the main loop */
extern uint8_t  g_flysky_frame[FLYSKY_HALL_FRAME_LEN];
extern int16_t  g_ch_output[4];

/*
 * crc16_update — Update CRC16 one byte at a time.                            /* 0x08001eec */
 *
 * Decompiled logic from FUN_08001eec:
 *   for each bit (MSB to LSB):
 *     if (crc ^ (byte << 8)) has bit 15 set:
 *       crc = (crc << 1) ^ 0x1021
 *     else:
 *       crc = (crc << 1)
 *     byte <<= 1
 *
 * This is the CCITT-16 polynomial (0x1021) applied bit-by-bit.
 */
uint16_t crc16_update(uint16_t crc, uint8_t byte)
{
    for (int i = 0; i < 8; i++) {
        uint16_t combined = crc ^ ((uint16_t)byte << 8);
        if (combined & 0x8000) {
            crc = (uint16_t)((crc << 1) ^ 0x1021);
        } else {
            crc = (uint16_t)(crc << 1);
        }
        byte <<= 1;
    }
    return crc;
}

/*
 * crc16_buffer — Compute CRC16 over a buffer.
 */
uint16_t crc16_buffer(const uint8_t *buf, uint32_t len)
{
    uint16_t crc = 0;
    for (uint32_t i = 0; i < len; i++) {
        crc = crc16_update(crc, buf[i]);
    }
    return crc;
}

/*
 * checksum6_sum — Sum of 6 bytes.                                            /* 0x08004a56 */
 */
uint8_t checksum6_sum(const uint8_t *buf)
{
    uint8_t sum = 0;
    for (int i = 0; i < 6; i++) {
        sum += buf[i];
    }
    return sum;
}

/*
 * checksum_verify — Verify packet checksum (last byte = sum of preceding).  /* 0x08004a6e */
 */
uint32_t checksum_verify(const uint8_t *buf, uint32_t len)
{
    if (len < 2) return 0;
    uint8_t expected = checksum6_sum(buf);  /* Or CRC16 depending on frame type */
    return (buf[len - 1] == expected) ? 1 : 0;
}

/*
 * flysky_hall_build_frame — Build the 14-byte Flysky Hall output frame.     /* 0x080098b8 */
 *
 * Observed in FUN_080098b8:
 *   buf[0] = 0x55, buf[1] = 0xC4, buf[2] = 0x09
 *   buf[3:4]  = -(int16_t)ch[0]  (LE)
 *   buf[5:6]  = -(int16_t)ch[1]  (LE)
 *   buf[7:8]  = -(int16_t)ch[2]  (LE)  (from sensor 1 axis Y)
 *   buf[9:10] = -(int16_t)ch[3]  (LE)  (from sensor 1 axis X)
 *   buf[11]   = 0x11
 *   buf[12:13] = CRC16(buf[0..11]) as LE uint16
 *
 * The channel values are negated because the hall sensors are mounted
 * inverted relative to the stick mechanical direction.
 */
void flysky_hall_build_frame(uint8_t *buf, const int16_t *ch)
{
    buf[0] = 0x55;
    buf[1] = 0xC4;
    buf[2] = 0x09;

    /* Pack 4 channels as int16 LE, each negated */
    for (int i = 0; i < 4; i++) {
        int16_t val = -ch[i];
        buf[3 + i * 2] = (uint8_t)(val & 0xFF);
        buf[4 + i * 2] = (uint8_t)((val >> 8) & 0xFF);
    }

    buf[11] = 0x11;

    /* CRC16 over first 12 bytes */
    uint16_t crc = crc16_buffer(buf, 12);
    buf[12] = (uint8_t)(crc & 0xFF);
    buf[13] = (uint8_t)((crc >> 8) & 0xFF);
}

/*
 * flysky_hall_send — Build frame from global channel values and transmit.   /* 0x08007598 */
 *
 * In the firmware, this is called from the main loop via FUN_08007598
 * which dispatches based on state: build frame then call usart_dma_transmit.
 *
 * The firmware checks a "frame ready" flag before sending.
 */
void flysky_hall_send(const int16_t *ch)
{
    static uint8_t frame_buf[FLYSKY_HALL_FRAME_LEN];
    flysky_hall_build_frame(frame_buf, ch);

    extern UART_HandleTypeDef g_usart1_handle;
    /* Transmit via DMA */
    usart_dma_transmit(&g_usart1_handle, frame_buf, FLYSKY_HALL_FRAME_LEN, 10);
}

/*
 * flysky_hall_alt_frame — Build 12-byte alternative frame (header 0x41).    /* 0x08005364 */
 *
 * Observed in FUN_08005364:
 *   buf[0]   = 0x41
 *   buf[1]   = axis_id (channel byte, identifies the axis pair)
 *   buf[2:3] = ch[0] raw uint16 LE
 *   buf[4:5] = ch[1] raw uint16 LE
 *   buf[6:7] = ch[2] raw uint16 LE
 *   buf[8:9] = ch[3] raw uint16 LE
 *   buf[10]  = checksum_lo (additive sum of buf[0..9])
 *   buf[11]  = checksum_hi
 *
 * This frame is sent in response to command '@' (calibration read) or
 * as part of the Flysky Hall state machine when triggered by 'A'.
 */
void flysky_hall_alt_frame(uint8_t *buf, uint8_t axis_id, const int16_t *ch)
{
    buf[0] = 0x41;
    buf[1] = axis_id;

    for (int i = 0; i < 4; i++) {
        buf[2 + i * 2] = (uint8_t)((uint16_t)ch[i] & 0xFF);
        buf[3 + i * 2] = (uint8_t)((uint16_t)ch[i] >> 8);
    }

    /* Additive checksum over first 10 bytes */
    uint16_t sum = 0;
    for (int i = 0; i < 10; i++) {
        sum += buf[i];
    }
    buf[10] = (uint8_t)(sum & 0xFF);
    buf[11] = (uint8_t)((sum >> 8) & 0xFF);
}
