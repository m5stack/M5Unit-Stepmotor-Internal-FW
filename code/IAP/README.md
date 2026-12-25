# Unit Stepmotor IAP bootloader

The `unit_stepmotor_bootloader` project implements I²C in-application programming (IAP). It starts at `0x08000000` and uses the 7-bit address `0x54`. The [application](../APP/README.md) uses a separate address, `0x60` by default.

## Startup Checks

Before jumping to `0x08002800`, the bootloader checks the CRC32 of the padded application at `0x08002800`–`0x0800F7FB` against the little-endian word at `0x0800F7FC`. It also checks the initial stack pointer. The configuration page is outside the CRC range.

- [main.c](Core/Src/main.c): flash operations, validation and transfer of control.
- [i2c.c](Core/Src/i2c.c) and [crc.c](Core/Src/crc.c): I²C and CRC peripheral setup.
- [unit_stepmotor_bootloader.ioc](unit_stepmotor_bootloader.ioc): STM32CubeMX peripheral configuration.
- [STM32G031G8UX_FLASH.ld](STM32G031G8UX_FLASH.ld): bootloader link origin.

## Build and Image Layout

Follow the [STM32CubeIDE build instructions](../../README.md#build). The Release output is `Release/unit_stepmotor_bootloader.bin`. In the [combined image](../../README.md#flash-layout), the last byte of the 10 KiB bootloader partition (`0x080027FF`) holds the bootloader version. The raw build output alone is not a complete device image.

The [0x01 release](../../firmware/2026-12-25-0x01/) provides the complete bootloader partition as `bootloader.h` and the full device image in BIN and Intel HEX formats.
