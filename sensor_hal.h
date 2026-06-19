/*
 * sensor_hal.h — Hardware SPI HAL functions (SPI1 at 0x40013000)
 *
 * These functions configure and operate the STM32G031 hardware SPI peripheral.
 * The MLX90393 is communicated with over SPI (PA5=SCK, PA6=MISO, PA7=MOSI, AF5).
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */
#pragma once

#include "types.h"

/*
 * spi_handle_init — Fill an SPI handle struct and configure the peripheral.   /* 0x080055f8 */
 * @param hspi     Pointer to SPI handle
 * @param instance SPI peripheral base address (e.g. SPI1_BASE)
 */
void spi_handle_init(SPI_HandleTypeDef *hspi, uint32_t instance);

/*
 * spi_configure — Write CR1/CR2 fields from the handle struct.                /* 0x08001a68 */
 */
void spi_configure(SPI_HandleTypeDef *hspi);

/*
 * spi_set_prescaler — Set SPI baud rate prescaler bits in CR1.                /* 0x08000c90 */
 * @param hspi        SPI handle
 * @param prescaler   0–7 (divides PCLK by 2^(prescaler+1))
 */
void spi_set_prescaler(SPI_HandleTypeDef *hspi, uint32_t prescaler);

/*
 * spi_set_cpha_cpol — Set clock phase and polarity in CR1.                    /* 0x08001284 */
 * @param hspi   SPI handle
 * @param cpol   0=idle low, 1=idle high
 * @param cpha   0=first edge, 1=second edge
 */
void spi_set_cpha_cpol(SPI_HandleTypeDef *hspi, uint32_t cpol, uint32_t cpha);

/*
 * spi_enable — Set the SPE bit in CR1 to enable the SPI peripheral.          /* 0x080012b4 */
 */
void spi_enable(SPI_HandleTypeDef *hspi);

/*
 * spi_init_sequence — Full SPI init: configure CR1/CR2, set baud rate,       /* 0x08001320 */
 *                     configure GPIO pins (AF5), and enable peripheral.
 */
void spi_init_sequence(SPI_HandleTypeDef *hspi);

/*
 * spi_transmit_receive — Blocking transfer of N bytes (TX+RX with timeout).  /* 0x0800139c / 0x080014a4 */
 * @param hspi    SPI handle
 * @param tx_buf  Transmit buffer (or NULL for RX-only)
 * @param rx_buf  Receive buffer (or NULL for TX-only)
 * @param len     Number of bytes
 * @param timeout Timeout in ms
 * @return STATUS_OK or STATUS_TIMEOUT
 */
uint32_t spi_transmit_receive(SPI_HandleTypeDef *hspi,
                               const uint8_t *tx_buf, uint8_t *rx_buf,
                               uint32_t len, uint32_t timeout);

/*
 * spi_wait_flag — Poll an SPI status flag until set or timeout.               /* 0x08001e5c */
 * @param hspi    SPI handle
 * @param flag    Bit mask in SR to wait for
 * @param timeout Timeout in ms
 * @return STATUS_OK or STATUS_TIMEOUT
 */
uint32_t spi_wait_flag(SPI_HandleTypeDef *hspi, uint32_t flag, uint32_t timeout);

/*
 * spi_abort — Abort an ongoing SPI transfer and reset state.                  /* 0x08001b34 */
 */
void spi_abort(SPI_HandleTypeDef *hspi);

/*
 * spi_disable — Disable the SPI peripheral and clean up.                      /* 0x08001bec */
 */
void spi_disable(SPI_HandleTypeDef *hspi);

/*
 * spi_dma_transmit — Start a DMA-driven SPI transmit.                         /* 0x080056a0 */
 * @param hspi    SPI handle (must have pDmaTx configured)
 * @param buf     Buffer to transmit
 * @param len     Number of bytes
 * @return STATUS_OK or STATUS_ERROR
 */
uint32_t spi_dma_transmit(SPI_HandleTypeDef *hspi, const uint8_t *buf, uint32_t len);

/*
 * spi_dma_rx_complete_handler — DMA RX complete ISR callback.                 /* 0x0800543c */
 */
void spi_dma_rx_complete_handler(SPI_HandleTypeDef *hspi);

/*
 * spi_dma_tx_complete_handler — DMA TX complete ISR callback.                 /* 0x080054b4 */
 */
void spi_dma_tx_complete_handler(SPI_HandleTypeDef *hspi);

/*
 * spi_irq_handler — SPI interrupt handler dispatch.                           /* 0x08005534 */
 */
void spi_irq_handler(SPI_HandleTypeDef *hspi);

/*
 * spi1_gpio_init — Configure PA5/PA6/PA7 as SPI1 AF5 pins.                   /* 0x08008768 */
 */
void spi1_gpio_init(void);
