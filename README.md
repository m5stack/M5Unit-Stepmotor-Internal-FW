# M5Unit-Stepmotor Internal Firmware

## Overview

### SKU: U241

**M5Stack Unit Stepmotor** is a compact I²C stepper motor unit with a 64:1 gearbox and an optical encoder. A host can run the shaft at a set speed, move it to an absolute position across multiple turns, or use Encoder mode to track shaft movement without driving the motor. The unit reports speed, turn count, angle and faults over the same bus.

The onboard STM32G031G8U6 handles stepping, position PID control, homing and optional stall protection. Three excitation modes let you choose between lower power consumption, higher torque and finer steps. Two red indicators can show motor status or be controlled by the host. Typical uses include small rotary stages, robot mechanisms and automated dials.

## Related Links

- [Unit Stepmotor & Datasheet](https://docs.m5stack.com/en/products/sku/U241)
- [I²C Control Protocol (Chinese, PDF)](protocol/UNIT_STEPMOTOR_I2C_CONTROL_PROTOCOL.pdf)
- [I²C Control Protocol (English, PDF)](protocol/UNIT_STEPMOTOR_I2C_CONTROL_PROTOCOL_EN.pdf)

## Repository Structure

```text
.
├── code
│   ├── APP                   # STM32CubeIDE application project
│   └── IAP                   # STM32CubeIDE bootloader project
├── firmware
│   └── 2026-12-25-0x01       # Combined images and C headers
├── protocol                  # Chinese and English I²C control protocol (PDF)
├── .clang-format
├── .github
└── LICENSE
```

## Firmware Projects

| STM32CubeIDE project | Source | Function |
| --- | --- | --- |
| `Unit_Stepmotor` | [APP](code/APP/README.md) | Motor control, encoder feedback and host I²C interface |
| `unit_stepmotor_bootloader` | [IAP](code/IAP/README.md) | I²C firmware updates and application validation |

## Hardware & Firmware Notes

- MCU: STM32G031G8U6 (Cortex-M0+, 64 KiB flash, 8 KiB RAM).
- Host interface: 100 or 400 kHz I²C. The application defaults to 7-bit address `0x60` and accepts addresses from `0x08` to `0x77`. The bootloader uses `0x54`.
- To identify the installed firmware without moving the motor, read one byte from `0xFE` at the application address. Read `0xFC` separately for the bootloader version. Both return `0x01` in this release.
- Position registers use 0.01° units, but each encoder count represents about 1.8°. Use host-side timeouts for positioning and homing. See the [control protocol](protocol/UNIT_STEPMOTOR_I2C_CONTROL_PROTOCOL_EN.pdf) for target selection and stop commands.

## Build

1. In STM32CubeIDE, select **File → Import → General → Existing Projects into Workspace**.
2. Select `code/` as the root directory and import both projects.
3. For each project, select **Build Configurations → Set Active → Release**, then **Build Project**. Use **Debug** instead for development.

The Release builds produce `code/APP/Release/Unit_Stepmotor.bin` and `code/IAP/Release/unit_stepmotor_bootloader.bin`. These are separate binaries, not complete device images. The bootloader requires a padded application and a valid CRC32, as shown in the [flash layout](#flash-layout).

## Flash Layout

The following ranges are inclusive and describe the combined 64 KiB image.

| Address range | Contents |
| --- | --- |
| `0x08000000`–`0x080027FE` | Bootloader, padded with `0xFF` |
| `0x080027FF` | Bootloader version byte |
| `0x08002800`–`0x0800F7FB` | Application, padded with `0xFF` |
| `0x0800F7FC`–`0x0800F7FF` | Little-endian CRC32 of the padded application |
| `0x0800F800`–`0x0800FFFF` | Configuration and saved single-turn angle (page 31) |

## Firmware Images

The [0x01 release](firmware/2026-12-25-0x01/) includes a combined BIN, an Intel HEX file and three C headers. Program the full BIN at `0x08000000` or use the addresses embedded in the HEX file.

**Both full images overwrite saved settings and the saved angle.** To retain them, use `app_without_flash.h` with an updater that leaves page 31 intact.

## Formatting

See the repository [.clang-format](.clang-format) and the [clang-format workflow](.github/workflows/clang-format-check.yml) for the formatting rules.

## License

- [M5Unit-Stepmotor – MIT](LICENSE). Bundled STM32 and ProtoThreads components retain their own license notices.
