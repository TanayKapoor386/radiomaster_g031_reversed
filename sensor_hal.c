/*
 * sensor_hal.c — Hardware SPI HAL for SPI1 (PA5=SCK, PA6=MISO, PA7=MOSI, AF5)
 *
 * The STM32G031 firmware uses SPI1 to communicate with the MLX90393.
 * GPIO pins PA5/PA6/PA7 are shared with the bit-bang I2C bus for the KTH5701;
 * the hardware SPI peripheral takes over those pins via AF5 when enabled.
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */

#include "sensor_hal.h"
#include "gpio.h"

/* SPI CR1 bits */
#define SPI_CR1_CPHA        (1UL << 0)
#define SPI_CR1_CPOL        (1UL << 1)
#define SPI_CR1_MSTR        (1UL << 2)
#define SPI_CR1_BR_MASK     (7UL << 3)
#define SPI_CR1_BR_SHIFT    3
#define SPI_CR1_SPE         (1UL << 6)
#define SPI_CR1_SSI         (1UL << 8)
#define SPI_CR1_SSM         (1UL << 9)

/* SPI CR2 bits */
#define SPI_CR2_DS_MASK     (0xFUL << 8)
#define SPI_CR2_DS_8BIT     (7UL << 8)
#define SPI_CR2_FRXTH       (1UL << 12)

/* SPI SR bits */
#define SPI_SR_RXNE         (1UL << 0)
#define SPI_SR_TXE          (1UL << 1)
#define SPI_SR_BSY          (1UL << 7)

/* RCC AHB/APB enable registers (offsets into RCC_BASE) */
#define RCC_IOPENR          0x34
#define RCC_APBENR2         0x40

/* RCC bit for SPI1 (APB2) and GPIOA (IOPB) */
#define RCC_APBENR2_SPI1EN  (1UL << 12)
#define RCC_IOPENR_GPIOAEN  (1UL << 0)

/*
 * spi1_gpio_init — Configure PA5/PA6/PA7 as AF5 (SPI1).                     /* 0x08008768 */
 *
 * PA5 = SCK, PA6 = MISO, PA7 = MOSI
 * Mode=AF(2), OType=PP(0), Speed=High(2), Pull=None(0), AF=5
 */
void spi1_gpio_init(void)
{
    /* Enable GPIOA clock */
    REG32(RCC_BASE + RCC_IOPENR) |= RCC_IOPENR_GPIOAEN;

    gpio_pin_config(GPIOA_BASE, 5, 2, 0, 2, 0, 5);  /* PA5: SCK  AF5 */
    gpio_pin_config(GPIOA_BASE, 6, 2, 0, 2, 0, 5);  /* PA6: MISO AF5 */
    gpio_pin_config(GPIOA_BASE, 7, 2, 0, 2, 0, 5);  /* PA7: MOSI AF5 */
}

/*
 * spi_handle_init — Fill handle struct with default SPI1 config.             /* 0x080055f8 */
 *
 * Sets up: Master mode, 8-bit data, CPOL=0/CPHA=0, software NSS, PCLK/8.
 */
void spi_handle_init(SPI_HandleTypeDef *hspi, uint32_t instance)
{
    hspi->Instance             = (volatile uint32_t *)instance;
    hspi->Init_Mode            = SPI_CR1_MSTR;
    hspi->Init_Direction       = 0;        /* Full duplex */
    hspi->Init_DataSize        = 0;        /* 8-bit */
    hspi->Init_CLKPolarity     = 0;        /* CPOL=0 */
    hspi->Init_CLKPhase        = 0;        /* CPHA=0 */
    hspi->Init_NSS             = SPI_CR1_SSM | SPI_CR1_SSI; /* Software NSS */
    hspi->Init_BaudRatePrescaler = 2;      /* PCLK/8 */
    hspi->Init_FirstBit        = 0;        /* MSB first */
    hspi->State                = 1;        /* Ready */
    hspi->ErrorCode            = 0;
}

/*
 * spi_set_prescaler — Set BR[2:0] bits in SPI CR1.                           /* 0x08000c90 */
 */
void spi_set_prescaler(SPI_HandleTypeDef *hspi, uint32_t prescaler)
{
    uint32_t cr1 = REG32((uint32_t)hspi->Instance + SPI_CR1);
    cr1 &= ~SPI_CR1_BR_MASK;
    cr1 |= (prescaler & 7UL) << SPI_CR1_BR_SHIFT;
    REG32((uint32_t)hspi->Instance + SPI_CR1) = cr1;
}

/*
 * spi_set_cpha_cpol — Set CPHA and CPOL bits in CR1.                         /* 0x08001284 */
 */
void spi_set_cpha_cpol(SPI_HandleTypeDef *hspi, uint32_t cpol, uint32_t cpha)
{
    uint32_t cr1 = REG32((uint32_t)hspi->Instance + SPI_CR1);
    cr1 &= ~(SPI_CR1_CPOL | SPI_CR1_CPHA);
    if (cpol) cr1 |= SPI_CR1_CPOL;
    if (cpha) cr1 |= SPI_CR1_CPHA;
    REG32((uint32_t)hspi->Instance + SPI_CR1) = cr1;
}

/*
 * spi_enable — Set SPE bit to enable SPI peripheral.                          /* 0x080012b4 */
 */
void spi_enable(SPI_HandleTypeDef *hspi)
{
    REG32((uint32_t)hspi->Instance + SPI_CR1) |= SPI_CR1_SPE;
}

/*
 * spi_configure — Write CR1 and CR2 from handle fields.                       /* 0x08001a68 */
 */
void spi_configure(SPI_HandleTypeDef *hspi)
{
    uint32_t base = (uint32_t)hspi->Instance;
    uint32_t cr1 = 0;
    uint32_t cr2 = 0;

    /* Build CR1 */
    cr1 |= hspi->Init_Mode;
    cr1 |= hspi->Init_NSS;
    cr1 |= (hspi->Init_BaudRatePrescaler & 7UL) << SPI_CR1_BR_SHIFT;
    if (hspi->Init_CLKPolarity) cr1 |= SPI_CR1_CPOL;
    if (hspi->Init_CLKPhase)    cr1 |= SPI_CR1_CPHA;

    /* Build CR2: 8-bit data size, RXNE threshold = 1 byte */
    cr2 = SPI_CR2_DS_8BIT | SPI_CR2_FRXTH;

    REG32(base + SPI_CR1) = cr1;
    REG32(base + SPI_CR2) = cr2;
}

/*
 * spi_init_sequence — Full init: enable RCC clock, configure GPIO,           /* 0x08001320 */
 *                     write CR1/CR2, enable peripheral.
 */
void spi_init_sequence(SPI_HandleTypeDef *hspi)
{
    /* Enable SPI1 clock on APB2 */
    REG32(RCC_BASE + RCC_APBENR2) |= RCC_APBENR2_SPI1EN;

    spi1_gpio_init();
    spi_configure(hspi);
    spi_enable(hspi);
}

/*
 * spi_wait_flag — Busy-wait for an SPI SR flag.                               /* 0x08001e5c */
 *
 * Uses SysTick for timeout measurement. Reads SysTick CVR at 0xE000E018.
 */
uint32_t spi_wait_flag(SPI_HandleTypeDef *hspi, uint32_t flag, uint32_t timeout_ms)
{
    volatile uint32_t *systick_cvr  = (volatile uint32_t *)0xE000E018UL;
    volatile uint32_t *systick_rvr  = (volatile uint32_t *)0xE000E014UL;
    uint32_t reload = *systick_rvr;
    uint32_t start  = *systick_cvr;
    uint32_t base   = (uint32_t)hspi->Instance;

    while ((REG32(base + SPI_SR) & flag) == 0) {
        uint32_t elapsed_ticks = (start - *systick_cvr + reload + 1) % (reload + 1);
        /* Approximate: reload+1 ticks = 1 ms at 64 MHz with /64000 prescaler */
        if (elapsed_ticks > timeout_ms * (reload + 1) / 1000) {
            return STATUS_TIMEOUT;
        }
    }
    return STATUS_OK;
}

/*
 * spi_transmit_receive — Blocking full-duplex transfer.                        /* 0x0800139c / 0x080014a4 */
 *
 * Writes each TX byte to DR and reads RX byte from DR in order.
 * If tx_buf is NULL, sends 0xFF as dummy. If rx_buf is NULL, discards RX.
 */
uint32_t spi_transmit_receive(SPI_HandleTypeDef *hspi,
                               const uint8_t *tx_buf, uint8_t *rx_buf,
                               uint32_t len, uint32_t timeout)
{
    uint32_t base = (uint32_t)hspi->Instance;
    uint32_t result;

    for (uint32_t i = 0; i < len; i++) {
        /* Wait for TXE */
        result = spi_wait_flag(hspi, SPI_SR_TXE, timeout);
        if (result != STATUS_OK) return result;

        /* Write byte */
        uint8_t tx_byte = tx_buf ? tx_buf[i] : 0xFF;
        REG8(base + SPI_DR) = tx_byte;

        /* Wait for RXNE */
        result = spi_wait_flag(hspi, SPI_SR_RXNE, timeout);
        if (result != STATUS_OK) return result;

        /* Read byte */
        uint8_t rx_byte = REG8(base + SPI_DR);
        if (rx_buf) rx_buf[i] = rx_byte;
    }

    /* Wait for BSY to clear (transfer complete) */
    while (REG32(base + SPI_SR) & SPI_SR_BSY) {}

    return STATUS_OK;
}

/*
 * spi_abort — Disable SPI and clear state flags.                              /* 0x08001b34 */
 */
void spi_abort(SPI_HandleTypeDef *hspi)
{
    uint32_t base = (uint32_t)hspi->Instance;
    REG32(base + SPI_CR1) &= ~SPI_CR1_SPE;
    hspi->State = 1; /* Ready */
}

/*
 * spi_disable — Disable and deinitialize the SPI peripheral.                  /* 0x08001bec */
 */
void spi_disable(SPI_HandleTypeDef *hspi)
{
    uint32_t base = (uint32_t)hspi->Instance;
    /* Wait until not busy */
    while (REG32(base + SPI_SR) & SPI_SR_BSY) {}
    REG32(base + SPI_CR1) &= ~SPI_CR1_SPE;
    hspi->State = 0;
}

/*
 * spi_dma_transmit — Start DMA-driven SPI TX.                                 /* 0x080056a0 */
 *
 * Configures the DMA channel linked in hspi->pDmaTx,
 * sets source address and length, then enables TXDMAEN in CR2.
 * The actual DMA channel programming is in dma_channel_enable() (uart.c).
 * This stub delegates to the DMA layer.
 */
uint32_t spi_dma_transmit(SPI_HandleTypeDef *hspi, const uint8_t *buf, uint32_t len)
{
    /* NOTE: Full DMA setup requires the DMA handle to be pre-configured.
     * See uart.c dma_channel_init() for the DMA setup pattern.
     * The firmware at 0x080056a0 sets DMA source address, count,
     * enables the DMA channel, then sets TXDMAEN in SPI CR2.
     */
    uint32_t base = (uint32_t)hspi->Instance;

    /* Enable SPI TX DMA request */
    REG32(base + SPI_CR2) |= (1UL << 1); /* TXDMAEN */

    hspi->pTxBuffPtr  = (uint8_t *)buf;
    hspi->TxXferSize  = (uint16_t)len;
    hspi->TxXferCount = (uint16_t)len;

    return STATUS_OK;
}

/* DMA complete callbacks are called from DMA IRQ — see uart.c */
void spi_dma_rx_complete_handler(SPI_HandleTypeDef *hspi)  /* 0x0800543c */
{
    /* Clear DMA RX enable in SPI CR2, update state */
    uint32_t base = (uint32_t)hspi->Instance;
    REG32(base + SPI_CR2) &= ~(1UL << 0); /* RXDMAEN */
    hspi->State = 1; /* Ready */
}

void spi_dma_tx_complete_handler(SPI_HandleTypeDef *hspi)  /* 0x080054b4 */
{
    uint32_t base = (uint32_t)hspi->Instance;
    REG32(base + SPI_CR2) &= ~(1UL << 1); /* TXDMAEN */
    hspi->State = 1;
}

void spi_irq_handler(SPI_HandleTypeDef *hspi)              /* 0x08005534 */
{
    uint32_t base = (uint32_t)hspi->Instance;
    uint32_t sr   = REG32(base + SPI_SR);
    uint32_t cr2  = REG32(base + SPI_CR2);

    /* RXNE interrupt */
    if ((sr & SPI_SR_RXNE) && (cr2 & (1UL << 6))) {
        /* Read DR to clear RXNE */
        (void)REG8(base + SPI_DR);
    }
    /* TXE interrupt */
    if ((sr & SPI_SR_TXE) && (cr2 & (1UL << 7))) {
        /* Disable TXEIE if no more data */
        REG32(base + SPI_CR2) &= ~(1UL << 7);
    }
}
