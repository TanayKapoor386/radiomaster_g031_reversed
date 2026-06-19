/*
 * kth5701.h — KTH5701 Hall sensor read/init/calibration
 *
 * The KTH5701 is a magnetic Hall angle sensor connected via bit-bang I2C
 * (PA5=CLK, PA7=DATA on GPIOA).  Two sensors are used (one per gimbal axis).
 *
 * The firmware reads raw angle values, applies a 3-term polynomial correction,
 * converts to an int16 channel value, and packs the result into a Flysky frame.
 *
 * This module will be replaced by the MLX90393 driver (see mlx90393.h).
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */
#pragma once

#include "types.h"

/* Number of calibration table entries (one per degree of rotation) */
#define KTH5701_CAL_TABLE_SIZE  360

/*
 * kth5701_init — Initialize the KTH5701 sensor and read calibration data
 *               from internal flash.                                          /* 0x08004f78 */
 */
void kth5701_init(void);

/*
 * kth5701_read_raw — Read raw Hall angle value from the sensor via bit-bang
 *                    I2C.  Returns the 16-bit raw value.                      /* 0x08007924 (partial) */
 * @param axis   Axis index (0 or 1)
 * @return Raw 16-bit sensor reading
 */
uint16_t kth5701_read_raw(uint32_t axis);

/*
 * kth5701_apply_calibration — Apply 3-term polynomial calibration to a raw
 *                              sensor reading.                                 /* 0x08005148 */
 * @param raw_value  Raw 16-bit sensor reading
 * @param axis       Axis index (selects cal set)
 * @return Calibrated float value
 */
float kth5701_apply_calibration(uint16_t raw_value, uint32_t axis);

/*
 * kth5701_select_cal_set — Select calibration coefficient set based on
 *                           sensor type (1 or 2).                             /* 0x08005220 */
 * @param sensor_type  1 or 2
 */
void kth5701_select_cal_set(uint32_t sensor_type);

/*
 * kth5701_process_axis — Read one axis, apply calibration, convert to int16
 *                         channel value, store in output struct.              /* 0x08005030 / 0x0800504c */
 * @param axis  Axis index (0-3: LH, LV, RH, RV)
 */
void kth5701_process_axis(uint32_t axis);

/*
 * kth5701_process_all — Process both sensor axes and update the output struct. /* 0x08007924 */
 */
void kth5701_process_all(void);

/*
 * kth5701_write_output — Copy processed sensor data to the output buffer
 *                         for Flysky frame construction.                      /* 0x08005248 */
 */
void kth5701_write_output(void);

/*
 * kth5701_copy_cal_to_buf — Copy calibration data from sensor struct
 *                            to a flat output byte buffer (for cal read cmd). /* 0x08004ff4 */
 * @param buf  Output buffer (at least 32 bytes)
 */
void kth5701_copy_cal_to_buf(uint8_t *buf);

/*
 * kth5701_build_cal_table — Build the lookup table from flash calibration
 *                            data (360 entries, one per degree).              /* 0x08008004 */
 */
void kth5701_build_cal_table(void);

/*
 * kth5701_update_cal_table — Differential update of the calibration table
 *                             from a received calibration frame.              /* 0x08008488 */
 * @param frame  Pointer to received calibration frame bytes
 */
void kth5701_update_cal_table(const uint8_t *frame);
