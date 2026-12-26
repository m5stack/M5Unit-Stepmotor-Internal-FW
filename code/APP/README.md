# Unit Stepmotor application

The `Unit_Stepmotor` application runs at `0x08002800`. It handles motor control, encoder feedback, the host I²C interface, two indicators, low-power operation and persistent settings.

## Source Guide

| File | Purpose |
| --- | --- |
| [Core/Inc/main.h](Core/Inc/main.h) | `FIRMWARE_VERSION`, default I²C address and register definitions |
| [Core/Src/main.c](Core/Src/main.c) | Startup, register readback and scheduler entry |
| [Core modules](Core/) | Motion control, cooperative tasks and power management |
| [Core/Src/flash.c](Core/Src/flash.c) | Configuration and saved angle on flash page 31 |
| [Unit_Stepmotor.ioc](Unit_Stepmotor.ioc) | STM32CubeMX peripheral configuration |
| [STM32G031G8UX_FLASH.ld](STM32G031G8UX_FLASH.ld) | Application link origin |

## Build and Integration

Follow the [STM32CubeIDE build instructions](../../README.md#build). The Release output is `Release/Unit_Stepmotor.bin`. This raw binary does not include the bootloader or the CRC32 required for startup. For a ready-to-program image, use the [0x01 release](../../firmware/2026-12-25-0x01/).

If you regenerate the project in STM32CubeMX, keep the linker origin and the vector table offset in [system_stm32g0xx.c](Core/Src/system_stm32g0xx.c) consistent with the [bootloader](../IAP/README.md).

## Host Interface

The application defaults to 7-bit I²C address `0x60`. Register `0xFE` reports the application version, `0xFC` reports the bootloader version and `0xFF` reports the current application address.

I²C control protocol (PDF): [English](../../protocol/UNIT_STEPMOTOR_I2C_CONTROL_PROTOCOL_EN.pdf) · [中文](../../protocol/UNIT_STEPMOTOR_I2C_CONTROL_PROTOCOL.pdf).
