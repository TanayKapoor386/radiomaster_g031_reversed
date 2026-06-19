/*
 * uart.c — USART and DMA initialization, transmit, receive
 *
 * Key facts from firmware analysis:
 *
 *   USART1 (0x40013800):
 *     - 921600 baud, 8N1, no hardware flow control
 *     - TX: PA9 (AF1), RX: PA10 (AF1)
 *     - DMA channel 1 = TX, DMA channel 2 = RX
 *     - Main data path: sends Flysky Hall frames at ~360 Hz
 *
 *   USART2 (0x40004400):
 *     - Lower baud (exact rate in FUN_08008730; likely 115200)
 *     - Used for calibration command protocol (host PC tool)
 *
 *   DMA (0x40020000):
 *     - DMA1_Channel1: USART1 TX (MEM→PERIPH, 8-bit, auto-increment MEM)
 *     - DMA1_Channel2: USART1 RX (PERIPH→MEM, 8-bit, auto-increment MEM)
 *     - Complete callback triggers frame parsing / next TX
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */

#include "uart.h"
#include "gpio.h"

/* RCC enable bits */
#define RCC_APBENR2_USART1EN    (1UL << 14)
#define RCC_APBENR1_USART2EN    (1UL << 17)
#define RCC_AHBENR_DMA1EN       (1UL << 0)
#define RCC_IOPENR_GPIOAEN      (1UL << 0)
#define RCC_APBENR2             0x40
#define RCC_APBENR1             0x3C
#define RCC_AHBENR              0x38
#define RCC_IOPENR              0x34

/* USART CR1 bits */
#define USART_CR1_UE            (1UL << 0)
#define USART_CR1_TE            (1UL << 3)
#define USART_CR1_RE            (1UL << 2)
#define USART_CR1_RXNEIE        (1UL << 5)
#define USART_CR1_TXEIE         (1UL << 7)
#define USART_CR1_TCIE          (1UL << 6)

/* USART CR3 bits */
#define USART_CR3_DMAT          (1UL << 7)
#define USART_CR3_DMAR          (1UL << 6)

/* USART ISR bits */
#define USART_ISR_TXE           (1UL << 7)
#define USART_ISR_TC            (1UL << 6)
#define USART_ISR_RXNE          (1UL << 5)
#define USART_ISR_ORE           (1UL << 3)

/* DMA channel register offsets */
#define DMA_CCR_OFFSET          0x00
#define DMA_CNDTR_OFFSET        0x04
#define DMA_CPAR_OFFSET         0x08
#define DMA_CMAR_OFFSET         0x0C
#define DMA_CHANNEL_SIZE        0x14    /* Bytes between channel register sets */

/* DMA CCR bits */
#define DMA_CCR_EN              (1UL << 0)
#define DMA_CCR_TCIE            (1UL << 1)
#define DMA_CCR_DIR_MEM2PER     (1UL << 4)
#define DMA_CCR_MINC            (1UL << 7)
#define DMA_CCR_PL_HIGH         (2UL << 12)

/* Global handles (referenced by higher-level drivers) */
static UART_HandleTypeDef s_usart1_handle;
static UART_HandleTypeDef s_usart2_handle;
static DMA_HandleTypeDef  s_dma_tx_handle;
static DMA_HandleTypeDef  s_dma_rx_handle;

/* DMA channel base addresses (DMA1 channels 1 and 2) */
#define DMA1_CHANNEL1_BASE  (DMA1_BASE + 0x08)
#define DMA1_CHANNEL2_BASE  (DMA1_BASE + 0x1C)

/* DMA1 IFCR (interrupt flag clear register) */
#define DMA1_IFCR           (DMA1_BASE + 0x04)

/* usart_gpio_init — Configure PA9 (TX) and PA10 (RX) as USART1 AF1.         /* 0x0800654c */
 */
void usart_gpio_init(uint32_t instance)
{
    /* Enable GPIOA */
    REG32(RCC_BASE + RCC_IOPENR) |= RCC_IOPENR_GPIOAEN;

    if (instance == USART1_BASE) {
        /* PA9 = USART1_TX, PA10 = USART1_RX, AF1 */
        gpio_pin_config(GPIOA_BASE,  9, 2, 0, 2, 0, 1);
        gpio_pin_config(GPIOA_BASE, 10, 2, 0, 2, 0, 1);
    } else if (instance == USART2_BASE) {
        /* PA2 = USART2_TX, PA3 = USART2_RX, AF1 */
        gpio_pin_config(GPIOA_BASE, 2, 2, 0, 2, 0, 1);
        gpio_pin_config(GPIOA_BASE, 3, 2, 0, 2, 0, 1);
    }
}

/*
 * usart_handle_init — Fill handle struct with defaults.                       /* 0x0800645c / 0x08008854 */
 */
void usart_handle_init(UART_HandleTypeDef *huart, uint32_t instance, uint32_t baud)
{
    huart->Instance     = (volatile uint32_t *)instance;
    huart->BaudRate     = baud;
    huart->WordLength   = 0;    /* 8 bits */
    huart->StopBits     = 0;    /* 1 stop bit */
    huart->Parity       = 0;    /* No parity */
    huart->Mode         = USART_CR1_TE | USART_CR1_RE;
    huart->HwFlowCtl    = 0;
    huart->OverSampling = 0;    /* 16× oversampling */
    huart->State        = 1;
    huart->ErrorCode    = 0;
}

/*
 * usart_set_baudrate — Compute and write BRR.                                 /* 0x08000a94 / 0x08005bcc */
 *
 * At 64 MHz with 16× oversampling: BRR = 64000000 / baud.
 * For 921600 baud: BRR = 69 (≈ 0x45).
 */
void usart_set_baudrate(UART_HandleTypeDef *huart, uint32_t baud)
{
    uint32_t pclk = 64000000UL;  /* PCLK1/PCLK2 = 64 MHz */
    uint32_t brr  = (pclk + baud / 2) / baud;  /* Round to nearest */
    REG32((uint32_t)huart->Instance + USART_BRR) = brr & 0xFFFF;
}

/*
 * usart_enable — Enable USART, TX, RX.                                        /* 0x08007224 */
 */
void usart_enable(UART_HandleTypeDef *huart)
{
    uint32_t base = (uint32_t)huart->Instance;
    REG32(base + USART_CR1) |= USART_CR1_UE | huart->Mode;
}

/*
 * dma_channel_init — Set up a DMA_HandleTypeDef.                             /* 0x08006b02 */
 */
void dma_channel_init(DMA_HandleTypeDef *hdma, uint32_t channel_base,
                       uint32_t direction, uint32_t priority)
{
    hdma->Instance            = (volatile uint32_t *)channel_base;
    hdma->Init_Direction      = direction;
    hdma->Init_PeriphInc      = 0;          /* Peripheral address fixed */
    hdma->Init_MemInc         = 1;          /* Memory address increments */
    hdma->Init_PeriphDataAlignment = 0;     /* Byte */
    hdma->Init_MemDataAlignment    = 0;     /* Byte */
    hdma->Init_Mode           = 0;          /* Normal (not circular) */
    hdma->Init_Priority       = priority;
    hdma->State               = 1;
    hdma->XferCpltCallback    = NULL;
    hdma->XferHalfCpltCallback = NULL;
    hdma->XferErrorCallback   = NULL;
}

/*
 * dma_channel_enable — Configure and start a DMA channel.                    /* 0x08006bb0 */
 */
void dma_channel_enable(DMA_HandleTypeDef *hdma,
                          uint32_t src_addr, uint32_t dst_addr,
                          uint32_t length)
{
    uint32_t base = (uint32_t)hdma->Instance;

    /* Disable first */
    REG32(base + DMA_CCR_OFFSET) &= ~DMA_CCR_EN;

    /* Set addresses and count */
    REG32(base + DMA_CPAR_OFFSET)  = (hdma->Init_Direction == 1) ? dst_addr : src_addr;
    REG32(base + DMA_CMAR_OFFSET)  = (hdma->Init_Direction == 1) ? src_addr : dst_addr;
    REG32(base + DMA_CNDTR_OFFSET) = length;

    /* Build CCR */
    uint32_t ccr = DMA_CCR_TCIE | DMA_CCR_MINC;
    if (hdma->Init_Direction) {
        ccr |= DMA_CCR_DIR_MEM2PER;  /* Memory to peripheral = TX */
    }
    ccr |= (hdma->Init_Priority & 3UL) << 12;
    ccr |= DMA_CCR_EN;

    REG32(base + DMA_CCR_OFFSET) = ccr;
}

/*
 * dma_channel_disable — Disable and reset DMA channel.                       /* 0x08006c10 */
 */
void dma_channel_disable(DMA_HandleTypeDef *hdma)
{
    REG32((uint32_t)hdma->Instance + DMA_CCR_OFFSET) &= ~DMA_CCR_EN;
    hdma->State = 1;
}

/*
 * dma_irq_handler — Check DMA interrupt flags and call registered callbacks. /* 0x08006c48 */
 */
void dma_irq_handler(DMA_HandleTypeDef *hdma)
{
    /* The firmware reads DMA1_ISR and dispatches based on channel flags.
     * Flag positions: bits 0-3=ch1, 4-7=ch2, 8-11=ch3, 12-15=ch4.
     * TCIF = bit 1 per group.
     */
    volatile uint32_t *dma1_isr  = (volatile uint32_t *)(DMA1_BASE + 0x00);
    volatile uint32_t *dma1_ifcr = (volatile uint32_t *)(DMA1_BASE + 0x04);
    uint32_t isr = *dma1_isr;

    /* Channel 1 TC (TX complete) */
    if (isr & (1UL << 1)) {
        *dma1_ifcr = (1UL << 1);   /* Clear TCIF1 */
        if (s_dma_tx_handle.XferCpltCallback) {
            s_dma_tx_handle.XferCpltCallback(&s_dma_tx_handle);
        }
    }
    /* Channel 2 TC (RX complete) */
    if (isr & (1UL << 5)) {
        *dma1_ifcr = (1UL << 5);   /* Clear TCIF2 */
        if (s_dma_rx_handle.XferCpltCallback) {
            s_dma_rx_handle.XferCpltCallback(&s_dma_rx_handle);
        }
    }
}

/*
 * usart1_init — Full USART1 initialization.                                  /* 0x0800891c / 0x08007298 */
 *
 * Steps observed in firmware (FUN_0800891c):
 *   1. Enable DMA1 clock (RCC AHBENR)
 *   2. Enable USART1 clock (RCC APBENR2)
 *   3. Configure GPIO pins (PA9/PA10, AF1)
 *   4. Fill UART handle struct (921600, 8N1)
 *   5. Set BRR for 921600
 *   6. Enable UE, TE, RE
 *   7. Enable CR3 DMAT + DMAR bits
 *   8. Configure DMA channel 1 for TX (USART1_TDR as peripheral)
 *   9. Configure DMA channel 2 for RX (USART1_RDR as peripheral)
 */
void usart1_init(void)
{
    /* Enable clocks */
    REG32(RCC_BASE + RCC_AHBENR)  |= RCC_AHBENR_DMA1EN;
    REG32(RCC_BASE + RCC_APBENR2) |= RCC_APBENR2_USART1EN;

    usart_handle_init(&s_usart1_handle, USART1_BASE, 921600);
    usart_gpio_init(USART1_BASE);
    usart_set_baudrate(&s_usart1_handle, 921600);
    usart_enable(&s_usart1_handle);

    /* Enable DMA requests in USART CR3 */
    REG32(USART1_BASE + 0x08) |= USART_CR3_DMAT | USART_CR3_DMAR;

    /* Init DMA TX handle (channel 1, MEM→PERIPH, high priority) */
    dma_channel_init(&s_dma_tx_handle, DMA1_CHANNEL1_BASE, 1, 2);
    s_usart1_handle.pDmaTx = &s_dma_tx_handle;

    /* Init DMA RX handle (channel 2, PERIPH→MEM, high priority) */
    dma_channel_init(&s_dma_rx_handle, DMA1_CHANNEL2_BASE, 0, 2);
    s_usart1_handle.pDmaRx = &s_dma_rx_handle;
}

/*
 * usart2_init — Initialize USART2 for calibration protocol.                  /* 0x08008730 */
 *
 * From FUN_08008730: sets up USART2 with FUN_08005bcc(0x200).
 * 0x200 in BRR at 64 MHz = 64M/512 ≈ 125000 baud; likely 115200 with rounding.
 */
void usart2_init(void)
{
    REG32(RCC_BASE + RCC_APBENR1) |= RCC_APBENR1_USART2EN;
    usart_handle_init(&s_usart2_handle, USART2_BASE, 115200);
    usart_gpio_init(USART2_BASE);
    usart_set_baudrate(&s_usart2_handle, 115200);
    usart_enable(&s_usart2_handle);
}

/*
 * usart_transmit_blocking — Poll ISR TXE/TC, write each byte to TDR.        /* 0x080073f8 */
 */
uint32_t usart_transmit_blocking(UART_HandleTypeDef *huart,
                                  const uint8_t *buf, uint32_t len,
                                  uint32_t timeout)
{
    uint32_t base = (uint32_t)huart->Instance;
    volatile uint32_t *systick_cvr = (volatile uint32_t *)0xE000E018UL;
    uint32_t start = *systick_cvr;

    for (uint32_t i = 0; i < len; i++) {
        while (!(REG32(base + USART_ISR) & USART_ISR_TXE)) {
            if (*systick_cvr - start > timeout * 64000) {
                return STATUS_TIMEOUT;
            }
        }
        REG8(base + USART_TDR) = buf[i];
    }
    /* Wait for TC */
    while (!(REG32(base + USART_ISR) & USART_ISR_TC)) {}
    return STATUS_OK;
}

/*
 * usart_dma_transmit — Kick off DMA TX transfer.                             /* 0x0800738c / 0x08006728 */
 *
 * Clears TC flag, programs DMA with USART1_TDR as destination, enables DMA.
 */
uint32_t usart_dma_transmit(UART_HandleTypeDef *huart,
                              const uint8_t *buf, uint32_t len,
                              uint32_t timeout)
{
    uint32_t base = (uint32_t)huart->Instance;

    /* Clear TC flag */
    REG32(base + 0x1C) |= (1UL << 6);  /* USART_ICR TCCF */

    DMA_HandleTypeDef *hdma_tx = (DMA_HandleTypeDef *)huart->pDmaTx;
    if (!hdma_tx) return STATUS_ERROR;

    /* Start DMA: src = buf, dst = USART_TDR */
    dma_channel_enable(hdma_tx, (uint32_t)buf, base + USART_TDR, len);

    return STATUS_OK;
}

/*
 * usart_dma_receive — Start DMA RX transfer.                                 /* 0x080074dc / 0x080065ac */
 */
uint32_t usart_dma_receive(UART_HandleTypeDef *huart,
                             uint8_t *buf, uint32_t len,
                             uint32_t timeout)
{
    uint32_t base = (uint32_t)huart->Instance;

    DMA_HandleTypeDef *hdma_rx = (DMA_HandleTypeDef *)huart->pDmaRx;
    if (!hdma_rx) return STATUS_ERROR;

    /* Start DMA: src = USART_RDR, dst = buf */
    dma_channel_enable(hdma_rx, base + USART_RDR, (uint32_t)buf, len);

    return STATUS_OK;
}

/*
 * usart_fullduplex_dma — Start TX and RX simultaneously.                     /* 0x080068b6 */
 */
uint32_t usart_fullduplex_dma(UART_HandleTypeDef *huart,
                                const uint8_t *tx_buf, uint8_t *rx_buf,
                                uint32_t len, uint32_t timeout)
{
    uint32_t err = usart_dma_receive(huart, rx_buf, len, timeout);
    if (err) return err;
    return usart_dma_transmit(huart, tx_buf, len, timeout);
}

/*
 * usart_send_byte — Blocking single byte TX.                                  /* 0x08001900 */
 */
void usart_send_byte(UART_HandleTypeDef *huart, uint8_t byte)
{
    uint32_t base = (uint32_t)huart->Instance;
    while (!(REG32(base + USART_ISR) & USART_ISR_TXE)) {}
    REG8(base + USART_TDR) = byte;
}

/*
 * usart_send_string — Transmit null-terminated string.                        /* 0x08001914 */
 */
void usart_send_string(UART_HandleTypeDef *huart, const char *str)
{
    while (*str) {
        usart_send_byte(huart, (uint8_t)*str++);
    }
}

/*
 * usart1_irq_handler — Dispatch RXNE, TXE, TC, error flags.                 /* 0x08006f3c / 0x08006e98 */
 */
void usart1_irq_handler(void)
{
    uint32_t base = USART1_BASE;
    uint32_t isr  = REG32(base + USART_ISR);
    uint32_t cr1  = REG32(base + USART_CR1);

    /* RXNE: receive buffer not empty */
    if ((isr & USART_ISR_RXNE) && (cr1 & USART_CR1_RXNEIE)) {
        uint8_t data = REG8(base + USART_RDR);
        (void)data;
        /* Data is typically consumed by DMA; this fires only in IRQ RX mode */
    }

    /* TC: transmit complete */
    if ((isr & USART_ISR_TC) && (cr1 & USART_CR1_TCIE)) {
        /* Clear TC flag, disable TCIE */
        REG32(base + 0x20) |= (1UL << 6);  /* ICR TCCF */
        REG32(base + USART_CR1) &= ~USART_CR1_TCIE;
        if (s_usart1_handle.pDmaTx) {
            ((DMA_HandleTypeDef *)s_usart1_handle.pDmaTx)->State = 1;
        }
    }

    /* Overrun error: clear ORE */
    if (isr & USART_ISR_ORE) {
        REG32(base + 0x20) |= (1UL << 3);  /* ICR ORECF */
    }
}
