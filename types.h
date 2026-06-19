/*
 * types.h — Shared typedefs, peripheral base addresses, and common structs
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

/* ---- Peripheral base addresses ---- */
#define SPI1_BASE       0x40013000UL
#define USART1_BASE     0x40013800UL
#define USART2_BASE     0x40004400UL
#define GPIOA_BASE      0x50000000UL
#define GPIOB_BASE      0x50000400UL
#define RCC_BASE        0x40021000UL
#define FLASH_BASE      0x40022000UL
#define DMA1_BASE       0x40020000UL
#define NVIC_BASE       0xE000E100UL
#define SYSTICK_BASE    0xE000E010UL

/* ---- GPIO register offsets ---- */
#define GPIO_MODER      0x00    /* Mode register */
#define GPIO_OTYPER     0x04    /* Output type */
#define GPIO_OSPEEDR    0x08    /* Output speed */
#define GPIO_PUPDR      0x0C    /* Pull-up/pull-down */
#define GPIO_IDR        0x10    /* Input data */
#define GPIO_ODR        0x14    /* Output data */
#define GPIO_BSRR       0x18    /* Bit set/reset (set = low16, reset = high16) */
#define GPIO_BRR        0x28    /* Bit reset register */
#define GPIO_AFR        0x20    /* Alternate function (AFR[0]=low, AFR[1]=high) */

/* ---- USART register offsets ---- */
#define USART_CR1       0x00
#define USART_CR2       0x04
#define USART_CR3       0x08
#define USART_BRR       0x0C
#define USART_ISR       0x1C
#define USART_RDR       0x24
#define USART_TDR       0x28

/* ---- SPI register offsets ---- */
#define SPI_CR1         0x00
#define SPI_CR2         0x04
#define SPI_SR          0x08
#define SPI_DR          0x0C

/* ---- Flash register offsets ---- */
#define FLASH_ACR       0x00
#define FLASH_KEYR      0x08
#define FLASH_OPTKEYR   0x0C
#define FLASH_SR        0x10
#define FLASH_CR        0x14

/* ---- Bit-bang I2C GPIO pin masks (GPIOA) ---- */
#define I2C_CLK_PIN_MASK    0x00000020UL    /* PA5 */
#define I2C_DATA_PIN_MASK   0x00000080UL    /* PA7 */

/* ---- Common register access macros ---- */
#define REG32(addr)     (*(volatile uint32_t *)(addr))
#define REG16(addr)     (*(volatile uint16_t *)(addr))
#define REG8(addr)      (*(volatile uint8_t  *)(addr))

/* ---- SPI handle struct (HAL-like, mirrors STM32 HAL structure) ---- */
typedef struct {
    volatile uint32_t *Instance;    /* Pointer to SPI peripheral base */
    uint32_t Init_Mode;
    uint32_t Init_Direction;
    uint32_t Init_DataSize;
    uint32_t Init_CLKPolarity;
    uint32_t Init_CLKPhase;
    uint32_t Init_NSS;
    uint32_t Init_BaudRatePrescaler;
    uint32_t Init_FirstBit;
    uint32_t Init_TIMode;
    uint32_t Init_CRCCalculation;
    uint32_t Init_CRCPolynomial;
    void    *pDmaTx;                /* DMA handle for TX */
    void    *pDmaRx;                /* DMA handle for RX */
    uint16_t TxXferSize;
    uint16_t TxXferCount;
    uint16_t RxXferSize;
    uint16_t RxXferCount;
    uint32_t State;
    uint32_t ErrorCode;
} SPI_HandleTypeDef;

/* ---- UART handle struct ---- */
typedef struct {
    volatile uint32_t *Instance;    /* Pointer to USART peripheral base */
    uint32_t BaudRate;              /* e.g. 921600 */
    uint32_t WordLength;
    uint32_t StopBits;
    uint32_t Parity;
    uint32_t Mode;
    uint32_t HwFlowCtl;
    uint32_t OverSampling;
    void    *pDmaTx;
    void    *pDmaRx;
    uint8_t *pTxBuffPtr;
    uint16_t TxXferSize;
    uint16_t TxXferCount;
    uint8_t *pRxBuffPtr;
    uint16_t RxXferSize;
    uint16_t RxXferCount;
    uint32_t State;
    uint32_t ErrorCode;
} UART_HandleTypeDef;

/* ---- DMA handle struct ---- */
typedef struct {
    volatile uint32_t *Instance;
    uint32_t Init_Direction;
    uint32_t Init_PeriphInc;
    uint32_t Init_MemInc;
    uint32_t Init_PeriphDataAlignment;
    uint32_t Init_MemDataAlignment;
    uint32_t Init_Mode;
    uint32_t Init_Priority;
    uint32_t State;
    void    *Parent;
    void  (*XferCpltCallback)(void *hdma);
    void  (*XferHalfCpltCallback)(void *hdma);
    void  (*XferErrorCallback)(void *hdma);
    uint32_t ErrorCode;
    uint32_t StreamIndex;
} DMA_HandleTypeDef;

/* ---- Calibration data stored in flash (200 bytes) ---- */
typedef struct {
    uint8_t  sensor_type;       /* 1 or 2: selects cal set */
    uint8_t  axis_id;           /* Axis index (0=LH, 1=LV, 2=RH, 3=RV) */
    float    offset;            /* Raw sensor offset */
    float    scale;             /* Sensor scale factor */
    float    poly_coeff[3];     /* 3-term polynomial: a0 + a1*x + a2*x^2 */
    uint8_t  reserved[16];
} CalibrationData_t;

/* ---- Sensor output struct ---- */
typedef struct {
    int16_t  ch[4];             /* 4 channel int16 output values */
    float    angle[4];          /* Floating-point angle (radians or degrees) */
    uint8_t  data_valid;
} SensorOutput_t;

/* ---- MLX90393 sensor handle ---- */
typedef struct {
    uint8_t  dev_addr;          /* I2C/SPI device address */
    uint8_t  sensor_type;       /* 0 = bit-bang I2C, 1 = hardware SPI */
    uint8_t  axis_mask;         /* Active axis bitmask */
    float    gain;
    float    resolution;
} MLX90393_Handle_t;

/* ---- Error codes ---- */
#define STATUS_OK       0
#define STATUS_ERROR    1
#define STATUS_BUSY     2
#define STATUS_TIMEOUT  3
