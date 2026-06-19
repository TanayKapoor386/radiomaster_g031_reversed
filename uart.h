/*
 * uart.h — USART init, transmit, receive, DMA
 *
 * USART1 at 0x40013800: 921600 baud, 8N1, DMA TX+RX — main output to EdgeTX
 * USART2 at 0x40004400: calibration protocol UART
 *
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */
#pragma once

#include "types.h"

/*
 * usart1_init — Initialize USART1 at 921600 baud, 8N1, DMA TX+RX.           /* 0x08007298 / 0x0800891c */
 *
 * Configures PA9 (TX) and PA10 (RX) as AF1.
 * Sets up DMA channel 1 (TX) and channel 2 (RX).
 */
void usart1_init(void);

/*
 * usart2_init — Initialize USART2 for calibration protocol.                  /* 0x08008730 */
 *
 * Baud rate determined from FUN_08008730; used for host PC calibration tool.
 */
void usart2_init(void);

/*
 * usart_handle_init — Fill a UART handle struct with USART1 defaults.        /* 0x0800645c / 0x08008854 */
 */
void usart_handle_init(UART_HandleTypeDef *huart, uint32_t instance,
                       uint32_t baud);

/*
 * usart_gpio_init — Configure USART TX/RX GPIO pins in AF mode.              /* 0x0800654c */
 */
void usart_gpio_init(uint32_t instance);

/*
 * usart_enable — Set the UE (USART Enable) bit in CR1.                       /* 0x08007224 */
 */
void usart_enable(UART_HandleTypeDef *huart);

/*
 * usart_set_baudrate — Write BRR for the given baud rate.                    /* 0x08000a94 / 0x08005bcc */
 * @param huart   UART handle
 * @param baud    Target baud rate (e.g. 921600)
 */
void usart_set_baudrate(UART_HandleTypeDef *huart, uint32_t baud);

/*
 * usart_transmit_blocking — Blocking USART transmit with timeout.            /* 0x080073f8 */
 * @param huart    UART handle
 * @param buf      Data to transmit
 * @param len      Number of bytes
 * @param timeout  Timeout in ms
 * @return STATUS_OK or STATUS_TIMEOUT
 */
uint32_t usart_transmit_blocking(UART_HandleTypeDef *huart,
                                  const uint8_t *buf, uint32_t len,
                                  uint32_t timeout);

/*
 * usart_dma_transmit — Start DMA TX transfer.                                /* 0x0800738c / 0x08006728 */
 * @return STATUS_OK or STATUS_ERROR
 */
uint32_t usart_dma_transmit(UART_HandleTypeDef *huart,
                              const uint8_t *buf, uint32_t len,
                              uint32_t timeout);

/*
 * usart_dma_receive — Start DMA RX transfer.                                 /* 0x080074dc / 0x080065ac */
 * @return STATUS_OK or STATUS_ERROR
 */
uint32_t usart_dma_receive(UART_HandleTypeDef *huart,
                             uint8_t *buf, uint32_t len,
                             uint32_t timeout);

/*
 * usart_fullduplex_dma — Start simultaneous DMA TX and RX.                   /* 0x080068b6 */
 */
uint32_t usart_fullduplex_dma(UART_HandleTypeDef *huart,
                                const uint8_t *tx_buf, uint8_t *rx_buf,
                                uint32_t len, uint32_t timeout);

/*
 * usart_send_byte — Transmit a single byte (polling, no DMA).                /* 0x08001900 */
 */
void usart_send_byte(UART_HandleTypeDef *huart, uint8_t byte);

/*
 * usart_send_string — Transmit a null-terminated string.                     /* 0x08001914 */
 */
void usart_send_string(UART_HandleTypeDef *huart, const char *str);

/*
 * dma_channel_init — Initialize a DMA channel handle struct.                 /* 0x08006b02 */
 */
void dma_channel_init(DMA_HandleTypeDef *hdma, uint32_t channel_base,
                       uint32_t direction, uint32_t priority);

/*
 * dma_channel_enable — Configure and start a DMA channel transfer.           /* 0x08006bb0 */
 */
void dma_channel_enable(DMA_HandleTypeDef *hdma,
                          uint32_t src_addr, uint32_t dst_addr,
                          uint32_t length);

/*
 * dma_channel_disable — Stop and reset a DMA channel.                        /* 0x08006c10 */
 */
void dma_channel_disable(DMA_HandleTypeDef *hdma);

/*
 * dma_irq_handler — DMA interrupt handler: check flags, call callbacks.      /* 0x08006c48 */
 */
void dma_irq_handler(DMA_HandleTypeDef *hdma);

/*
 * usart1_irq_handler — USART1 interrupt handler.                             /* 0x08006f3c / 0x08006e98 */
 */
void usart1_irq_handler(void);
