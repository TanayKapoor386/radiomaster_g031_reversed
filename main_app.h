/*
 * main_app.h — Main application entry, init sequence, command dispatch
 *
 * The firmware is split into a bootloader (at 0x08000000) and an application
 * (at 0x08004000).  The bootloader checks for a firmware update command on
 * USART2; if none, it jumps to the application at 0x08004144.
 *
 * Application main entry: FUN_08004144 / FUN_0800a4a8
 *
 * Main loop behavior (FUN_0800a4a8):
 *   do {
 *     bitbang_i2c_repeated_start()  // poll bit-bang bus
 *     if (sensor data ready):
 *       kth5701_process_all()
 *     if (USART RX frame ready):
 *       command_dispatch()          // '@', 'A', 'B', '`'
 *     if (Flysky frame trigger):
 *       flysky_hall_send()
 *   } while (true)
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */
#pragma once

#include "types.h"

/*
 * system_clock_init — Configure STM32G031 for 64 MHz from HSI16 PLL.        /* 0x080019f0 */
 *
 * PLL: HSI16 (16 MHz) → PLLx4 → SYSCLK = 64 MHz
 * Flash wait states: 2
 * HCLK = PCLK1 = PCLK2 = 64 MHz
 */
void system_clock_init(void);

/*
 * app_init — Full application hardware initialization.                       /* 0x0800a4a8 (init section) */
 *
 * Sequence (from FUN_0800a4a8):
 *   1. system_clock_init()
 *   2. usart2_init()         — calibration UART
 *   3. spi1_gpio_init()      — SPI1 GPIO pins
 *   4. usart1_init()         — main output UART (921600 baud, DMA)
 *   5. dma_channel_init()    — DMA channel 1 and 2
 *   6. i2c1_peripheral_init() — hardware I2C1 (if used)
 *   7. crc8_table_build()    — CRC table for calibration
 *   8. mlx90393_init(0/1)    — MLX90393 sensor init
 *   9. kth5701_init()        — KTH5701 sensor init + flash cal read
 */
void app_init(void);

/*
 * app_main_loop — Main application loop (never returns).                    /* 0x0800a4a8 (main loop) */
 */
void app_main_loop(void);

/*
 * command_dispatch — Parse received frame and dispatch to handler.          /* 0x08009938 */
 *
 * Commands:
 *   '@' (0x40) — calibration read  → cal_read_cmd_handler()
 *   'A' (0x41) — Flysky Hall frame → flysky_hall_send()
 *   'B' (0x42) — calibration write → cal_write_cmd_handler()
 *   '`' (0x60) — Flysky Hall alt   → flysky_hall_alt_frame()
 */
void command_dispatch(const uint8_t *frame);

/*
 * i2c1_peripheral_init — Initialize hardware I2C1 peripheral.               /* 0x08008828 */
 *
 * The hardware I2C1 is configured but appears to coexist with or be used
 * instead of the bit-bang bus depending on sensor type.
 * Timing register: 0x200 (from FUN_08008828).
 */
void i2c1_peripheral_init(void);

/*
 * delay_ms — Busy-wait delay using SysTick.                                  /* 0x08000710 */
 * @param ms  Milliseconds to wait
 */
void delay_ms(uint32_t ms);
