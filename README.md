# RadioMaster STM32G031 Gimbal Firmware — Reversed Codebase

Reversed from a Ghidra decompilation of the RadioMaster STM32G031G8U6 gimbal
controller binary (12,201 lines of decompiled C, addresses 0x08000000–0x0800AC00).

---

## File Structure

| File | Contents |
|------|----------|
| `types.h` | Peripheral base addresses, register offsets, shared structs, typedefs |
| `gpio.h / gpio.c` | GPIO set/clear/read, pin configuration |
| `sensor_spi.h / sensor_spi.c` | Bit-bang I2C-like protocol (PA5=CLK, PA7=DATA) |
| `sensor_hal.h / sensor_hal.c` | Hardware SPI HAL (SPI1, PA5/PA6/PA7 AF5) |
| `kth5701.h / kth5701.c` | KTH5701 Hall sensor: init, read, polynomial calibration, LUT |
| `mlx90393.h / mlx90393.c` | MLX90393 3-axis sensor: init, register read/write, measurement |
| `uart.h / uart.c` | USART1 (921600 baud DMA), USART2, DMA channels |
| `flysky_hall.h / flysky_hall.c` | Flysky Hall frame builder (14-byte), CRC16, alt frame (12-byte) |
| `calibration.h / calibration.c` | Flash read/write, calibration command handlers, CRC8 |
| `main_app.h / main_app.c` | System clock init, hardware init sequence, main loop, command dispatch |

---

## Hardware Summary

- **MCU**: STM32G031G8U6, Cortex-M0+, 64 MHz from HSI16 PLL
- **Sensor A (existing)**: KTH5701 Hall angle sensor, bit-bang I2C on PA5/PA7
- **Sensor B (replacement)**: MLX90393 3-axis Hall, SPI1 on PA5/PA6/PA7 AF5
- **Output**: USART1 at 921600 baud, DMA TX+RX — Flysky Hall protocol to EdgeTX
- **Calibration UART**: USART2 at ~115200 baud — host PC calibration tool
- **Flash storage**: Calibration data at 0x08007C00 (2 KB page, 200 bytes used)

---

## Flysky Hall Protocol (14-byte frame)

```
Offset  Len  Value       Description
------  ---  -----       -----------
0       1    0x55        Sync byte 1
1       1    0xC4        Sync byte 2
2       1    0x09        Length/type
3-4     2    int16 LE    Channel 0 (negated raw sensor value)
5-6     2    int16 LE    Channel 1 (negated)
7-8     2    int16 LE    Channel 2 (negated)
9-10    2    int16 LE    Channel 3 (negated)
11      1    0x11        Frame type/flags
12-13   2    uint16 LE   CRC16 (CCITT, over bytes 0-11)
```

Channel values from the sensor are **negated** before packing.
The CRC16 uses the CCITT polynomial (0x1021), applied bit-by-bit MSB-first,
with an initial value of 0.

---

## Calibration Command Protocol (over USART2)

8-byte frames with CRC16 in the last 2 bytes:

| Command | Byte 0 | Meaning |
|---------|--------|---------|
| `@` (0x40) | 0x40 | Read calibration for `frame[1]`=axis |
| `A` (0x41) | 0x41 | Trigger Flysky Hall frame output |
| `B` (0x42) | 0x42 | Write calibration frame to flash |
| `` ` `` (0x60) | 0x60 | Trigger alternative Flysky frame |

---

## MLX90393 Driver Details

The firmware already contains a working MLX90393 driver (functions at
0x0800a0c0–0x0800a484). Key observations:

### Register access command encoding
```
Write: tx = [(reg << 2) | 0x60] [val_hi] [val_lo] [reg<<2]
Read:  tx = [(reg << 2) | 0x50] [0x00]
       rx = [status] [val_hi] [val_lo]
```

### Initialization sequence (FUN_08009ff4)
1. `SM XY` — start measurement to wake sensor
2. Write `CONF2` (reg 0x1D) = 0x8000
3. Write `CONF1` (reg 0x1C) = value from calibration flash
4. Write `CONF3` (reg 0x1E) = 0x8000
5. Read `reg 0x23`, OR with 0x40, write back
6. Read `reg 0x22`, OR with 0x3800, write back
7. Read `reg 0x25`, OR with axis offset, write back

### Reading measurements
```
SM XY command → wait ~600 µs → RM XY command
RX: [status] [X_hi] [X_lo] [Y_hi] [Y_lo]
```

### Chip select
CS = PA5 (the same pin used as CLK in the bit-bang I2C bus).
Before a transaction: drive PA5 low.
After transaction: drive PA5 high.
The USART peripheral (configured in SPI-like mode) handles the data.

---

## Sensor Data Flow

```
MLX90393 (or KTH5701)
    │
    ▼ raw int16 X, Y values
kth5701_apply_calibration() / mlx90393_read_measurement()
    │
    ▼ polynomial-corrected float
CORDIC atan2 (FUN_080049e0)
    │
    ▼ float angle
scale to int16 ±32767
    │
    ▼ g_sensor_output.ch[0..3]
flysky_hall_build_frame()
    │
    ▼ 14-byte frame
USART1 DMA TX → EdgeTX radio
```

---

## Replacing KTH5701 with MLX90393

To write a replacement MLX90393 driver for the DFS controller:

1. **Hardware is already wired**: PA5/PA6/PA7 work as SPI1 (AF5) for MLX90393.
   The same pins do bit-bang I2C for KTH5701 — only one can be active at a time.

2. **Init sequence is documented** above and in `mlx90393.c`.

3. **Replace `kth5701_process_all()`**: substitute with:
   ```c
   mlx90393_start_measurement(&dev, MLX_AXIS_XY);
   delay_ms(1);  // wait for conversion
   mlx90393_read_measurement(&dev, &x_raw, &y_raw);
   // apply calibration polynomial
   // convert to int16 channel value
   ```

4. **Calibration polynomial**: the same 3-term polynomial (`a0 + a1*x + a2*x^2`)
   used for KTH5701 can be reused for MLX90393 after re-calibration.

5. **Channel output sign**: MLX90393 outputs are **not** negated in the driver —
   the negation happens in `flysky_hall_build_frame()`, so sensor output should
   be in the natural mechanical direction.

---

## Flash Map

```
0x08000000  Bootloader (FUN_08000000–FUN_08003FFF, ~16 KB)
0x08004000  Application vector table
0x08004144  Application entry point (FUN_08004144)
0x08007C00  Calibration data page (2 KB, 200 bytes used)
0x08008000  End of application code
```

---

## Key Function Address Reference

| Address    | Name (reversed)              | Description |
|------------|------------------------------|-------------|
| 0x08000710 | delay_ms                     | SysTick busy-wait |
| 0x0800086c | gpio_pin_config              | Configure GPIO mode/AF |
| 0x080009c8 | gpio_pin_set                 | Set/clear via BSRR/BRR |
| 0x08001eec | crc16_update                 | CRC16 CCITT bit-by-bit |
| 0x08002144 | crc8_compute                 | CRC8 table lookup |
| 0x08004f78 | kth5701_init                 | Sensor init + read flash cal |
| 0x08005148 | kth5701_apply_calibration    | Polynomial correction |
| 0x08007620 | bitbang_i2c_stop             | I2C STOP |
| 0x08007660 | bitbang_i2c_start            | I2C START |
| 0x08007842 | bitbang_i2c_write_byte       | I2C write 8 bits |
| 0x0800770c | bitbang_i2c_read_byte        | I2C read 8 bits |
| 0x08007924 | kth5701_process_all          | Main sensor processing |
| 0x08008004 | kth5701_build_cal_table      | Build cal LUT from flash |
| 0x08008488 | kth5701_update_cal_table     | Differential LUT update |
| 0x080098b8 | flysky_hall_build_frame      | Build 14-byte Flysky frame |
| 0x08009938 | command_dispatch             | UART command handler |
| 0x08009ff4 | mlx90393_init                | MLX90393 full init |
| 0x0800a4a8 | app_main_loop                | Main init + loop |
