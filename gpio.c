/*
 * gpio.c — GPIO set/clear/read and pin configuration
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */

#include "gpio.h"

/*
 * gpio_pin_config — Configure a GPIO pin.                    /* 0x0800086c / 0x08005910 */
 *
 * Writes MODER, OTYPER, OSPEEDR, PUPDR, and AFR registers.
 * AFR[0] covers pins 0-7; AFR[1] covers pins 8-15.
 */
void gpio_pin_config(uint32_t gpio_base, uint32_t pin,
                     uint32_t mode, uint32_t otype,
                     uint32_t speed, uint32_t pull,
                     uint32_t af)
{
    uint32_t tmp;

    /* MODER: 2 bits per pin */
    tmp = REG32(gpio_base + GPIO_MODER);
    tmp &= ~(3UL << (pin * 2));
    tmp |= (mode & 3UL) << (pin * 2);
    REG32(gpio_base + GPIO_MODER) = tmp;

    /* OTYPER: 1 bit per pin */
    tmp = REG32(gpio_base + GPIO_OTYPER);
    tmp &= ~(1UL << pin);
    tmp |= (otype & 1UL) << pin;
    REG32(gpio_base + GPIO_OTYPER) = tmp;

    /* OSPEEDR: 2 bits per pin */
    tmp = REG32(gpio_base + GPIO_OSPEEDR);
    tmp &= ~(3UL << (pin * 2));
    tmp |= (speed & 3UL) << (pin * 2);
    REG32(gpio_base + GPIO_OSPEEDR) = tmp;

    /* PUPDR: 2 bits per pin */
    tmp = REG32(gpio_base + GPIO_PUPDR);
    tmp &= ~(3UL << (pin * 2));
    tmp |= (pull & 3UL) << (pin * 2);
    REG32(gpio_base + GPIO_PUPDR) = tmp;

    /* AFR: 4 bits per pin, split across AFR[0] (pins 0-7) and AFR[1] (pins 8-15) */
    if (pin < 8) {
        tmp = REG32(gpio_base + GPIO_AFR);
        tmp &= ~(0xFUL << (pin * 4));
        tmp |= (af & 0xFUL) << (pin * 4);
        REG32(gpio_base + GPIO_AFR) = tmp;
    } else {
        tmp = REG32(gpio_base + GPIO_AFR + 4);
        tmp &= ~(0xFUL << ((pin - 8) * 4));
        tmp |= (af & 0xFUL) << ((pin - 8) * 4);
        REG32(gpio_base + GPIO_AFR + 4) = tmp;
    }
}

/*
 * gpio_pin_set — Set or clear a GPIO output pin.             /* 0x080009c8 / 0x08005a62 */
 *
 * Uses BSRR (set high) or BRR (set low).
 * The firmware uses separate BSRR/BRR rather than atomic BSRR high/low word.
 */
void gpio_pin_set(uint32_t gpio_base, uint32_t mask, uint32_t set)
{
    if (set) {
        /* Write mask to BSRR low half: sets pins */
        REG32(gpio_base + GPIO_BSRR) = mask;
    } else {
        /* Write mask to BRR: clears pins */
        REG32(gpio_base + GPIO_BRR) = mask;
    }
}

/*
 * gpio_pin_read — Read a pin's input state from IDR.         /* 0x08005a54 */
 */
uint32_t gpio_pin_read(uint32_t gpio_base, uint32_t mask)
{
    return REG32(gpio_base + GPIO_IDR) & mask;
}
