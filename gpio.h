/*
 * gpio.h — GPIO set/clear/read and pin configuration
 * Reversed from RadioMaster STM32G031G8U6 gimbal firmware
 */
#pragma once

#include "types.h"

/*
 * gpio_pin_config — Configure a GPIO pin's mode, output type, speed, pull,
 *                   and alternate function.
 *                   Reversed from FUN_0800086c / FUN_08005910
 *
 * @param gpio_base  GPIOA_BASE or GPIOB_BASE
 * @param pin        Pin number (0–15)
 * @param mode       0=Input, 1=Output, 2=AF, 3=Analog
 * @param otype      0=Push-pull, 1=Open-drain
 * @param speed      0=Low, 1=Medium, 2=High, 3=VeryHigh
 * @param pull       0=None, 1=Pull-up, 2=Pull-down
 * @param af         Alternate function number (0–15)
 */
void gpio_pin_config(uint32_t gpio_base, uint32_t pin,
                     uint32_t mode, uint32_t otype,
                     uint32_t speed, uint32_t pull,
                     uint32_t af);

/*
 * gpio_pin_set — Set or clear a GPIO output pin via BSRR/BRR.
 *                Reversed from FUN_080009c8 / FUN_08005a62
 *
 * @param gpio_base  GPIOA_BASE or GPIOB_BASE
 * @param mask       Bit mask of pin(s) to affect
 * @param set        1 = set high (BSRR), 0 = set low (BRR)
 */
void gpio_pin_set(uint32_t gpio_base, uint32_t mask, uint32_t set);

/*
 * gpio_pin_read — Read a pin's state from IDR.
 *                 Reversed from FUN_08005a54
 *
 * @param gpio_base  GPIOA_BASE or GPIOB_BASE
 * @param mask       Bit mask of pin to test
 * @return           Non-zero if pin is high
 */
uint32_t gpio_pin_read(uint32_t gpio_base, uint32_t mask);
