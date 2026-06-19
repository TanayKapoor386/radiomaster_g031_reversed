/*
 * main_app.c — Main application entry, hardware init, main loop
 *
 * Application vector table is at 0x08004000.
 * Application entry point is at 0x08004144 (FUN_08004144), which calls
 * FUN_0800a4a8 — the real main function containing init and the main loop.
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */

#include "main_app.h"
#include "gpio.h"
#include "uart.h"
#include "sensor_spi.h"
#include "sensor_hal.h"
#include "kth5701.h"
#include "mlx90393.h"
#include "flysky_hall.h"
#include "calibration.h"

/* ========== Global state ========== */

/* Sensor output shared between sensor driver and Flysky frame builder */
SensorOutput_t g_sensor_output;

/* UART handle exposed to other modules */
UART_HandleTypeDef g_usart1_handle;

/* MLX90393 sensor handles (two sensors: left stick and right stick) */
static MLX90393_t s_mlx_dev0;
static MLX90393_t s_mlx_dev1;

/* Receive buffer for incoming UART frames */
uint8_t  g_rx_buf[100];

/* Channel output buffer */
int16_t  g_ch_output[4];

/* ========== RCC / Clock ========== */

/* RCC register offsets used for clock init */
#define RCC_CR          0x00
#define RCC_PLLCFGR     0x0C
#define RCC_CFGR        0x08
#define RCC_AHBENR      0x38

/* FLASH ACR */
#define FLASH_ACR_LATENCY_2WS   0x00000002UL

/*
 * system_clock_init — Configure 64 MHz from HSI16 PLL.                      /* 0x080019f0 */
 *
 * From FUN_080019f0:
 *   1. Set flash wait states to 2 (64 MHz requires 2 WS on G031)
 *   2. Enable HSI16 oscillator (RCC_CR bit 8)
 *   3. Wait for HSI16 ready (RCC_CR bit 10)
 *   4. Configure PLL: source=HSI16, N=8, R=2 → 64 MHz
 *      PLLCFGR: PLLSRC=0b10 (HSI16), PLLN=8, PLLR=0 (÷2)
 *   5. Enable PLL and PLLREN (R output enable)
 *   6. Wait for PLL locked
 *   7. Switch SYSCLK to PLL (CFGR SW=0b10)
 *   8. Wait for SWS=PLL
 */
void system_clock_init(void)
{
    /* Flash: 2 wait states for 64 MHz */
    REG32(FLASH_BASE + FLASH_ACR) = FLASH_ACR_LATENCY_2WS;

    /* Enable HSI16 */
    REG32(RCC_BASE + RCC_CR) |= (1UL << 8);
    while (!(REG32(RCC_BASE + RCC_CR) & (1UL << 10))) {}  /* Wait HSIRDY */

    /* Configure PLL: HSI16 source, N=8, R=2 (÷2) → 64 MHz
     * PLLCFGR bits: [1:0]=PLLSRC(10=HSI16), [14:8]=PLLN(8), [29:25]=PLLR(0=÷2)
     */
    REG32(RCC_BASE + RCC_PLLCFGR) = (0x2UL)          /* PLLSRC = HSI16 */
                                   | (8UL << 8)        /* PLLN = 8 */
                                   | (0UL << 25)       /* PLLR = 0 (÷2) */
                                   | (1UL << 28);      /* PLLREN = enable R output */

    /* Enable PLL */
    REG32(RCC_BASE + RCC_CR) |= (1UL << 24);
    while (!(REG32(RCC_BASE + RCC_CR) & (1UL << 25))) {}  /* Wait PLLRDY */

    /* Switch SYSCLK to PLL */
    REG32(RCC_BASE + RCC_CFGR) = (REG32(RCC_BASE + RCC_CFGR) & ~0x3UL) | 0x2UL;
    while ((REG32(RCC_BASE + RCC_CFGR) & 0xCUL) != 0x8UL) {}  /* Wait SWS=PLL */
}

/*
 * i2c1_peripheral_init — Initialize hardware I2C1.                          /* 0x08008828 */
 *
 * From FUN_08008828:
 *   - Writes timing register TIMINGR = 0x200
 *   - Enables I2C1 clock in RCC
 *   - Configures GPIO pins for I2C1 (SDA/SCL)
 *
 * The exact GPIO pins for hardware I2C1 on G031 are PA9/PA10 (same as USART1)
 * or PB6/PB7 depending on configuration. The firmware uses the hardware I2C1
 * as an alternative communication path, likely for the MLX90393.
 */
void i2c1_peripheral_init(void)
{
    /* Enable I2C1 clock (APB1) */
    REG32(RCC_BASE + 0x3C) |= (1UL << 21);  /* RCC_APBENR1 I2C1EN */

    /* I2C1 base at 0x40005400 */
    #define I2C1_BASE   0x40005400UL
    /* Reset I2C1 */
    REG32(I2C1_BASE + 0x00) = 0;
    /* Set timing register: 0x200 (400 kHz at 64 MHz with standard settings) */
    REG32(I2C1_BASE + 0x10) = 0x200;
    /* Enable I2C1: PE bit */
    REG32(I2C1_BASE + 0x00) |= (1UL << 0);
}

/*
 * delay_ms — Busy-wait millisecond delay via SysTick.                       /* 0x08000710 */
 *
 * SysTick runs at HCLK=64 MHz.
 * Reload value (RVR) is set to 63999 for 1 ms per tick if CLKSOURCE=1.
 * The firmware reads CVR at 0x08005a70 and compares elapsed ticks.
 */
void delay_ms(uint32_t ms)
{
    /* Ensure SysTick is running */
    volatile uint32_t *systick_csr = (volatile uint32_t *)0xE000E010UL;
    volatile uint32_t *systick_rvr = (volatile uint32_t *)0xE000E014UL;
    volatile uint32_t *systick_cvr = (volatile uint32_t *)0xE000E018UL;

    /* Configure SysTick for 1 ms at 64 MHz if not running */
    if (!(*systick_csr & 1)) {
        *systick_rvr = 63999UL;  /* 64 MHz / 64000 = 1 kHz */
        *systick_cvr = 0;
        *systick_csr = 5;        /* CLKSOURCE=1 (HCLK), ENABLE=1 */
    }

    for (uint32_t i = 0; i < ms; i++) {
        uint32_t start = *systick_cvr;
        /* Wait for CVR to count down by 64000 ticks (1 ms) */
        while ((uint32_t)(start - *systick_cvr) < 64000UL) {}
    }
}

/*
 * app_init — Full hardware initialization.                                   /* 0x0800a4a8 init section */
 */
void app_init(void)
{
    system_clock_init();

    /* USART2 for calibration protocol */
    usart2_init();

    /* SPI1 GPIO (PA5/PA6/PA7 AF5) */
    spi1_gpio_init();

    /* USART1 for Flysky Hall output */
    usart1_init();
    usart_handle_init(&g_usart1_handle, USART1_BASE, 921600);

    /* Hardware I2C1 */
    i2c1_peripheral_init();

    /* CRC table for calibration */
    crc8_table_build();

    /* Build Flysky CRC table (FUN_08009f00 — CRC-7 lookup) */
    /* (table is internal to flysky_hall.c / calibration.c) */

    /* Initialize calibration data */
    /* FUN_080099a4: reads flash cal and validates; if invalid, writes defaults */
    if (!flash_cal_page_valid()) {
        /* Flash not programmed: write safe default calibration */
        uint8_t default_cal[200];
        for (int i = 0; i < 200; i++) default_cal[i] = 0;
        flash_write_cal(default_cal);
    }

    /* Initialize MLX90393 sensors (two sensors, sensor 0 and 1) */
    mlx90393_init(&s_mlx_dev0, 0);
    delay_ms(2);
    mlx90393_init(&s_mlx_dev1, 1);
    delay_ms(2);

    /* Initialize KTH5701 (reads flash cal, builds LUT) */
    kth5701_init();
    delay_ms(2);
}

/*
 * command_dispatch — Parse received UART frame and call handler.            /* 0x08009938 */
 *
 * From FUN_08009938:
 *   1. Verify frame CRC (FUN_08004a6e)
 *   2. Copy axis_id from frame[1] to a global
 *   3. Call axis_select() (FUN_08009f34) to configure active sensor
 *   4. Switch on frame[0]:
 *      '@' → cal_read_cmd_handler (FUN_0800526c)
 *      'A' → flysky_hall_send (FUN_08005364)
 *      'B' → cal_write_cmd_handler (FUN_080052b4)
 *      '`' → flysky_hall_alt frame (FUN_08007596)
 *   5. Clear frame[0] to 0 (mark consumed)
 */
void command_dispatch(const uint8_t *frame)
{
    if (!cal_frame_crc_verify(frame, 8)) {
        return;
    }

    uint8_t cmd    = frame[0];
    uint8_t axis   = frame[1] & 0x03;

    switch (cmd) {
        case '@':   /* 0x40 — calibration read */
            cal_read_cmd_handler();
            break;

        case 'A':   /* 0x41 — Flysky Hall frame */
            flysky_hall_send(g_sensor_output.ch);
            break;

        case 'B':   /* 0x42 — calibration write */
            cal_write_cmd_handler(frame);
            break;

        case '`':   /* 0x60 — Flysky alt frame */
            {
                uint8_t alt_buf[12];
                flysky_hall_alt_frame(alt_buf, axis, g_sensor_output.ch);
                usart_dma_transmit(&g_usart1_handle, alt_buf, 12, 10);
            }
            break;

        default:
            break;
    }
}

/*
 * app_main_loop — Never-ending main loop.                                    /* 0x0800a4a8 main loop */
 *
 * Observed loop structure from FUN_0800a4a8:
 *
 *   do {
 *     do {
 *       bitbang_i2c_repeated_start()    // keep bit-bang bus active
 *
 *       if (flag[0] == 1):              // sensor data ready flag
 *         flag[0] = 0
 *
 *       if (flag[1] == 1):              // calibration request pending
 *         if (!cal_busy):
 *           cal_read_cmd_handler()      // FUN_08008ee4
 *         flag[1] = 0
 *
 *     } while (flysky_trigger != 1)
 *
 *     // Flysky frame trigger check: 4-byte match 0x60 0xF1 0x55 0x55
 *     if (rx_buf matches 0x60 0xF1 0x55 0x55):
 *       disable_dma()
 *       flysky_hall_send()             // FUN_08007598
 *
 *     command_dispatch()               // FUN_08009938
 *
 *     if (rx_buf matches 'U' 0xD1 0x01 0x00):
 *       usart_transmit(response_30_bytes)
 *
 *     if (rx_buf matches 'U' 0xD1 0x01 0x01):
 *       usart_transmit(response_4_bytes)
 *
 *     flysky_trigger = 0
 *   } while (true)
 */
void app_main_loop(void)
{
    /* Start first DMA receive */
    usart_dma_receive(&g_usart1_handle, g_rx_buf, 8, 0);

    while (1) {
        /* Poll bit-bang I2C bus */
        bitbang_i2c_repeated_start();

        /* Check for pending calibration data read */
        /* (flag set by DMA RX complete callback in firmware) */

        /* Process sensor data when available */
        kth5701_process_all();
        kth5701_write_output();

        /* Dispatch any received command */
        if (g_rx_buf[0] != 0) {
            command_dispatch(g_rx_buf);
            g_rx_buf[0] = 0;
            /* Re-arm DMA RX */
            usart_dma_receive(&g_usart1_handle, g_rx_buf, 8, 0);
        }
    }
}

/*
 * Application entry point — called from bootloader after jump to 0x08004000. /* 0x08004144 */
 */
void app_entry(void)
{
    app_init();
    app_main_loop();
    /* Never reached */
    while (1) {}
}
