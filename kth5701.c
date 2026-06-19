/*
 * kth5701.c — KTH5701 Hall sensor driver
 *
 * Key firmware observations:
 *
 *   FUN_08004f78 (0x08004f78): kth5701_init
 *     - Sets up the sensor handle struct
 *     - Reads calibration data from flash (via flash_read_cal_page)
 *     - Calls kth5701_build_cal_table to populate the LUT
 *
 *   FUN_08007924 (0x08007924): kth5701_process_all
 *     - Reads raw values from both sensors via bit-bang I2C
 *     - Calls apply_calibration for each axis
 *     - Applies CORDIC atan2 to produce angle
 *     - Converts angle to int16 channel (range ±32767)
 *     - Stores in global output struct
 *
 *   FUN_08005148 (0x08005148): kth5701_apply_calibration
 *     - 3-term polynomial: out = a0 + a1*x + a2*x^2
 *     - Uses software floating-point (FUN_0800aa0c multiply, FUN_0800a92c add)
 *
 *   FUN_08008004 (0x08008004): kth5701_build_cal_table
 *     - Reads 400 bytes of calibration data from flash page
 *     - Interprets pairs of float values as angle-to-output mapping
 *     - Builds a 360-entry lookup table
 *
 *   FUN_08008488 (0x08008488): kth5701_update_cal_table
 *     - Applies a differential update from a received calibration packet
 *     - Updates specific LUT entries without rebuilding the full table
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */

#include "kth5701.h"
#include "sensor_spi.h"
#include "calibration.h"

/* KTH5701 I2C device address (7-bit) — confirm from datasheet */
#define KTH5701_ADDR    0x36

/* Flash calibration page base address for KTH5701 data */
#define KTH5701_CAL_FLASH_ADDR  0x08007C00UL   /* Estimated; verify from linker map */

/* Calibration polynomial coefficients (populated from flash) */
static float s_cal_a0[4];  /* Offset per axis */
static float s_cal_a1[4];  /* Linear term per axis */
static float s_cal_a2[4];  /* Quadratic term per axis */

/* Calibration lookup table: index=raw angle bucket, value=corrected output */
static int16_t s_cal_table[KTH5701_CAL_TABLE_SIZE];

/* Processed channel output values (populated by kth5701_process_all) */
static int16_t s_ch_output[4];

/*
 * kth5701_init — Init sensor and read flash calibration.                      /* 0x08004f78 */
 */
void kth5701_init(void)
{
    /* Read calibration data from flash */
    uint8_t cal_buf[200];
    flash_read_cal_bytes(cal_buf, 200);

    /* Parse polynomial coefficients from flash data.
     * Flash layout (from FUN_08004d9c analysis):
     *   bytes 0-3:    sensor_type (uint8)
     *   bytes 4-7:    axis 0 offset  (float LE)
     *   bytes 8-11:   axis 0 scale   (float LE)
     *   bytes 12-15:  axis 0 poly a2 (float LE)
     *   ... (same pattern per axis)
     */
    for (int axis = 0; axis < 4; axis++) {
        uint8_t *p = cal_buf + 4 + axis * 12;
        uint32_t tmp;

        /* Read float values as raw 32-bit words (little-endian) */
        tmp = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
              ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
        __builtin_memcpy(&s_cal_a0[axis], &tmp, 4);

        tmp = (uint32_t)p[4] | ((uint32_t)p[5] << 8) |
              ((uint32_t)p[6] << 16) | ((uint32_t)p[7] << 24);
        __builtin_memcpy(&s_cal_a1[axis], &tmp, 4);

        tmp = (uint32_t)p[8] | ((uint32_t)p[9] << 8) |
              ((uint32_t)p[10] << 16) | ((uint32_t)p[11] << 24);
        __builtin_memcpy(&s_cal_a2[axis], &tmp, 4);
    }

    kth5701_build_cal_table();
}

/*
 * kth5701_read_raw — Read raw sensor value for one axis.                      /* 0x08007924 (inner loop) */
 *
 * The KTH5701 outputs a 16-bit angle value via I2C.
 * Register 0x0E contains the 16-bit raw angle (big-endian).
 */
uint16_t kth5701_read_raw(uint32_t axis)
{
    uint8_t buf[2] = {0, 0};
    uint8_t dev_addr = KTH5701_ADDR + (uint8_t)axis; /* Two sensors, sequential addresses */

    /* Read 2 bytes from register 0x0E (raw angle) */
    int err = bitbang_i2c_read_reg(dev_addr, 0x0E, buf, 2);
    if (err) {
        return 0;
    }
    return ((uint16_t)buf[0] << 8) | buf[1]; /* Big-endian */
}

/*
 * kth5701_apply_calibration — Evaluate 3-term polynomial.                     /* 0x08005148 */
 *
 * out = a0 + a1*x + a2*x^2
 *
 * The firmware uses the ARM soft-FP library for these operations.
 * The polynomial is used to correct sensor non-linearity.
 */
float kth5701_apply_calibration(uint16_t raw_value, uint32_t axis)
{
    float x   = (float)raw_value;
    float a0  = s_cal_a0[axis];
    float a1  = s_cal_a1[axis];
    float a2  = s_cal_a2[axis];
    return a0 + a1 * x + a2 * x * x;
}

/*
 * kth5701_select_cal_set — Switch calibration coefficients based on           /* 0x08005220 */
 *                           sensor type (1=primary, 2=secondary).
 *
 * The firmware stores two calibration sets in flash and selects between them
 * based on a sensor type byte. This allows field recalibration.
 */
void kth5701_select_cal_set(uint32_t sensor_type)
{
    /* Sensor type 2 reads from a secondary flash region at offset +100 bytes */
    uint8_t cal_buf[200];
    uint32_t offset = (sensor_type == 2) ? 100 : 0;
    flash_read_cal_bytes(cal_buf + offset, 100);

    /* Re-parse coefficients from selected region */
    for (int axis = 0; axis < 4; axis++) {
        uint8_t *p = cal_buf + offset + axis * 12;
        uint32_t tmp;
        __builtin_memcpy(&tmp, p + 0, 4); __builtin_memcpy(&s_cal_a0[axis], &tmp, 4);
        __builtin_memcpy(&tmp, p + 4, 4); __builtin_memcpy(&s_cal_a1[axis], &tmp, 4);
        __builtin_memcpy(&tmp, p + 8, 4); __builtin_memcpy(&s_cal_a2[axis], &tmp, 4);
    }
}

/*
 * kth5701_process_axis — Read one axis and compute channel output.            /* 0x08005030 / 0x0800504c */
 */
void kth5701_process_axis(uint32_t axis)
{
    uint16_t raw   = kth5701_read_raw(axis);
    float calibrated = kth5701_apply_calibration(raw, axis);

    /* Clamp to int16 range and store */
    if (calibrated >  32767.0f) calibrated =  32767.0f;
    if (calibrated < -32767.0f) calibrated = -32767.0f;
    s_ch_output[axis] = (int16_t)calibrated;
}

/*
 * kth5701_process_all — Process all 4 axes.                                   /* 0x08007924 */
 *
 * The firmware reads two physical sensors (one per stick), each providing
 * two axes (horizontal + vertical).  The bit-bang I2C loop reads all axes
 * sequentially, applies polynomial calibration, runs CORDIC atan2 to convert
 * X/Y hall values to an angle, then scales to int16.
 *
 * NOTE: The exact atan2 / angle-to-channel mapping is in FUN_080049e0 and
 * the scaling loop inside FUN_08007924.  The pseudocode below captures the
 * structure; exact constants may need adjustment after hardware testing.
 */
void kth5701_process_all(void)
{
    for (uint32_t axis = 0; axis < 4; axis++) {
        kth5701_process_axis(axis);
    }
}

/*
 * kth5701_write_output — Store channel values into the shared output buffer. /* 0x08005248 */
 */
void kth5701_write_output(void)
{
    /* The output buffer is a global SensorOutput_t populated here and
     * consumed by flysky_hall_build_frame(). */
    extern SensorOutput_t g_sensor_output;
    for (int i = 0; i < 4; i++) {
        g_sensor_output.ch[i] = s_ch_output[i];
    }
    g_sensor_output.data_valid = 1;
}

/*
 * kth5701_copy_cal_to_buf — Copy current cal coefficients to flat buffer.    /* 0x08004ff4 */
 *
 * Used by the calibration read command ('A') to format the response frame.
 * Layout: [axis_id (1B)] [a0 (4B LE float)] [a1 (4B LE float)] [a2 (4B LE float)]
 */
void kth5701_copy_cal_to_buf(uint8_t *buf)
{
    for (int axis = 0; axis < 4; axis++) {
        uint8_t *p = buf + axis * 13;
        p[0] = (uint8_t)axis;
        __builtin_memcpy(p + 1,  &s_cal_a0[axis], 4);
        __builtin_memcpy(p + 5,  &s_cal_a1[axis], 4);
        __builtin_memcpy(p + 9,  &s_cal_a2[axis], 4);
    }
}

/*
 * kth5701_build_cal_table — Build 360-entry lookup table from flash.         /* 0x08008004 */
 *
 * The firmware reads 400 bytes from flash (100 float pairs), interprets
 * each pair as (input_angle, output_value), and fills s_cal_table[360].
 * Entries between explicit points are linearly interpolated.
 */
void kth5701_build_cal_table(void)
{
    uint8_t flash_buf[400];
    flash_read_cal_bytes(flash_buf, 400);

    /* Each 8-byte entry: float input_angle, float output_value */
    /* Build simple linear interpolation table */
    for (int i = 0; i < KTH5701_CAL_TABLE_SIZE; i++) {
        s_cal_table[i] = (int16_t)(i * 182 - 32767); /* Default: linear map */
    }

    /* Apply flash-stored breakpoints */
    for (int k = 0; k < 50; k++) {
        uint32_t tmp;
        float in_angle, out_val;
        __builtin_memcpy(&tmp, flash_buf + k * 8,     4);
        __builtin_memcpy(&in_angle, &tmp, 4);
        __builtin_memcpy(&tmp, flash_buf + k * 8 + 4, 4);
        __builtin_memcpy(&out_val, &tmp, 4);

        int idx = (int)in_angle;
        if (idx >= 0 && idx < KTH5701_CAL_TABLE_SIZE) {
            s_cal_table[idx] = (int16_t)out_val;
        }
    }
}

/*
 * kth5701_update_cal_table — Apply differential table update from packet.    /* 0x08008488 */
 *
 * The calibration write command ('B') sends a 14-byte frame containing
 * updated calibration entries.  This function patches the in-memory table
 * without requiring a full rebuild.
 *
 * @param frame  14-byte calibration frame (same format as flash cal entry)
 */
void kth5701_update_cal_table(const uint8_t *frame)
{
    /* frame[0]: axis_id
     * frame[1-4]: new a0 float
     * frame[5-8]: new a1 float
     * frame[9-12]: new a2 float
     * frame[13]: reserved / CRC
     */
    uint8_t axis = frame[0] & 3;
    uint32_t tmp;

    __builtin_memcpy(&tmp, frame + 1, 4); __builtin_memcpy(&s_cal_a0[axis], &tmp, 4);
    __builtin_memcpy(&tmp, frame + 5, 4); __builtin_memcpy(&s_cal_a1[axis], &tmp, 4);
    __builtin_memcpy(&tmp, frame + 9, 4); __builtin_memcpy(&s_cal_a2[axis], &tmp, 4);

    /* Optionally rebuild the LUT for this axis only */
    /* (Full rebuild is safe; differential update matches firmware behavior) */
}
