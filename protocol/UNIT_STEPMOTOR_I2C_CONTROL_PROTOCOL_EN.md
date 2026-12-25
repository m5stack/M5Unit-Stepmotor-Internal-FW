# M5Stack Unit Stepmotor I²C Control Protocol

---

## 1. General Information

| Item | Description |
| :--- | :--- |
| Protocol version | V0.3 |
| Bus | I²C |
| Default I²C address (7-bit) | 0x60 |
| I²C address range | 0x08 ~ 0x77 |
| Bus speed | 100 kHz, 400 kHz |
| Register address width | 8 bits |
| Register data width | 8 bits; consecutive bytes form 16-, 32- or 96-bit fields |
| Firmware version | `0x01` |
| Gear reduction ratio | 64:1 |

### 1.1 Access Types

| Access | Meaning |
| :--- | :--- |
| `R` | Read-only |
| `W` | Write-only |
| `R/W` | Read/write |
| `R, special W` | Read normally; only the specified special write value is accepted |
| `Reserved` | Reserved; do not access |

### 1.2 Transactions and Data Format

| Item | Convention |
| :--- | :--- |
| Write | Send the starting register address, then the data for consecutive addresses. |
| Read | Write one register address byte, issue a repeated START, then read the requested bytes. |
| Byte order | All multibyte fields are little-endian. The least significant byte is at the lowest address. |
| Signed integers | `int16` and `int32` use two's complement. |
| Multibyte writes | Send all bytes of a field in one I²C write transaction. |
| Reserved addresses | Do not access addresses not listed in Section 2. |

The firmware queues writes. An I²C ACK does not mean the setting has taken effect or the flash write has finished. Read the field back later to confirm. Keep each sequential read within one register group. For example, read `0x50 ~ 0x5B` in one transaction, but read `0x80 ~ 0x83`, `0x84 ~ 0x87` and `0x88 ~ 0x89` separately.

```text
uint16 = byte0 + (byte1 << 8)
uint32 = byte0 + (byte1 << 8) + (byte2 << 16) + (byte3 << 24)
```

---

## 2. Register and Command Summary

This table lists all public addresses. Defaults apply when flash contains no valid configuration. For fields saved via `0xF0`, a stored value takes precedence at startup.

| Address or range | Name | Bytes | Access | Default | Persistent | Description | Section |
| :--- | :--- | :--: | :--: | :--- | :--: | :--- | :--- |
| `0x00` | `Motor Mode` | `1` | `R/W` | `1` | Yes, via `0xF0` | Operating mode | `4.1` |
| `0x01` | `Motor Driver Mode` | `1` | `R/W` | `1` | Yes, via `0xF0` | Excitation mode | `4.2` |
| `0x02` | `Motor Calibration Mode` | `1` | `R/W` | `0` | Yes, via `0xF0` | Startup calibration | `4.3` |
| `0x03` | `I2C Idle Sleep Timeout` | `1` | `R/W` | `0` | No | I²C idle sleep timeout | `4.3.1` |
| `0x04` | `Encoder LED Power` | `1` | `R/W` | `1` | No | Optical encoder LED power | `4.3.2` |
| `0x0A` | `Save Current Angle` | `1` | `W` | N/A | Yes, immediately | Save the current single-turn angle | `4.4` |
| `0x0B` | `Stall Protection Release` | `1` | `W` | N/A | No | Clear stall protection | `4.5` |
| `0x0C` | `Motor Status` | `1` | `R` | `0` | No | Motor state | `4.6` |
| `0x0D` | `Motor Error Code` | `1` | `R` | `0` | No | Motor fault code | `4.7` |
| `0x0F` | `Stall Protection Enable` | `1` | `R/W` | `0` | Yes, via `0xF0` | Enable stall protection | `4.8` |
| `0x10` | `Motor ID` | `1` | `R/W` | `1` | Yes, via `0xF0` | Motor identifier | `4.9` |
| `0x11` | `Motor Homing` | `1` | `W` | N/A | No | Start homing | `4.10` |
| `0x12` | `Cancel Motor Homing` | `1` | `W` | N/A | No | Cancel active homing | `4.10` |
| `0x20 ~ 0x21` | `Speed Target RPM` | `2` | `R/W` | `0` | No | Speed mode target | `4.11` |
| `0x30 ~ 0x31` | `Speed Measured RPM` | `2` | `R` | Runtime | No | Measured RPM in Speed mode | `4.12` |
| `0x40 ~ 0x43` | `Position Target x100` | `4` | `R/W` | `0` | No | Target total position x100 | `4.13` |
| `0x44 ~ 0x47` | `Position Target Turn` | `4` | `R/W` | `0` | No | Target turn count | `4.14` |
| `0x48 ~ 0x49` | `Position Target Angle` | `2` | `R/W` | `0` | No | Target single-turn angle x100 | `4.14` |
| `0x4A ~ 0x4B` | `Position Speed` | `2` | `R/W` | `0` | No | Position mode speed limit | `4.14` |
| `0x50 ~ 0x53` | `Current Position x100` | `4` | `R` | Runtime | No | Total position x100 | `4.15` |
| `0x54 ~ 0x57` | `Current Position Turn` | `4` | `R` | Runtime | No | Current turn count | `4.15` |
| `0x58 ~ 0x59` | `Current Position Angle` | `2` | `R` | Runtime | No | Current single-turn angle x100 | `4.15` |
| `0x5A ~ 0x5B` | `Position Measured RPM` | `2` | `R` | Runtime | No | Measured RPM in Position mode | `4.15` |
| `0x60 ~ 0x63` | `Position PID P` | `4` | `R/W` | `40000` | Yes, via `0xF0` | Position PID proportional gain | `4.16` |
| `0x64 ~ 0x67` | `Position PID I` | `4` | `R/W` | `0` | Yes, via `0xF0` | Position PID integral gain | `4.16` |
| `0x68 ~ 0x6B` | `Position PID D` | `4` | `R/W` | `2000` | Yes, via `0xF0` | Position PID derivative gain | `4.16` |
| `0x80 ~ 0x83` | `Encoder Count` | `4` | `R, special W` | `0` | No | Encoder count; write zero to reset | `4.17` |
| `0x84` | `LED1 Value` | `1` | `R/W` | `0` | No | LED1 on/off | `4.18` |
| `0x85` | `LED2 Value` | `1` | `R/W` | `0` | No | LED2 on/off | `4.18` |
| `0x86` | `LED Mode` | `1` | `R/W` | `0` | Yes, via `0xF0` | LED control mode | `4.18` |
| `0x87` | `LED State Hold` | `1` | `R/W` | `0` | No | Keep USER indicator states during sleep | `4.18` |
| `0x88 ~ 0x89` | `Saved Angle` | `2` | `R` | `0` | Yes, via `0x0A` | Saved single-turn angle | `4.19` |
| `0xE0 ~ 0xEB` | `MCU UID` | `12` | `R` | Device-specific | No | 96-bit STM32 UID | `4.20` |
| `0xF0` | `Flash Writeback` | `1` | `W` | N/A | No | Save runtime configuration | `4.21` |
| `0xFC` | `Bootloader Version` | `1` | `R` | `1` | No | Bootloader version | `4.24` |
| `0xFE` | `Firmware Version` | `1` | `R` | `0x01` | No | Firmware version | `4.22` |
| `0xFF` | `I2C Address` | `1` | `R/W` | `0x60` | Yes, via `0xF0` | I²C slave address | `4.23` |

---

## 3. Address Map

The following tables identify fixed and reserved addresses. Reserved addresses are not public interfaces.

### 3.1 Fixed Addresses

| Address | Name | Description |
| :--- | :--- | :--- |
| `0xF0` | `Flash Writeback` | Save configuration to flash |
| `0xFC` | `Bootloader Version` | Bootloader version register |
| `0xFE` | `Firmware Version` | Firmware version register |
| `0xFF` | `I2C Address` | Read or change the I²C slave address |

### 3.2 Reserved Addresses

| Address or range | Type | Access | Availability | Description |
| :--- | :--- | :--- | :--- | :--- |
| `0x05 ~ 0x09` | `Reserved` | Do not access | Only a future public protocol may assign this address | Reserved range |
| `0x0E` | `Reserved` | Do not access | Only a future public protocol may assign this address | Single address |
| `0x13 ~ 0x1F` | `Reserved` | Do not access | Only a future public protocol may assign this address | Reserved range |
| `0x22 ~ 0x2F` | `Reserved` | Do not access | Only a future public protocol may assign this address | Reserved range |
| `0x32 ~ 0x3F` | `Reserved` | Do not access | Only a future public protocol may assign this address | Reserved range |
| `0x4C ~ 0x4F` | `Reserved` | Do not access | Only a future public protocol may assign this address | Reserved range |
| `0x5C ~ 0x5F` | `Reserved` | Do not access | Only a future public protocol may assign this address | Reserved range |
| `0x6C ~ 0x7F` | `Reserved` | Do not access | Only a future public protocol may assign this address | Reserved range |
| `0x8A ~ 0xDF` | `Reserved` | Do not access | Only a future public protocol may assign this address | Reserved range |
| `0xEC ~ 0xEF` | `Reserved` | Do not access | Only a future public protocol may assign this address | Reserved range |
| `0xF1 ~ 0xFB` | `Reserved` | Do not access | Only a future public protocol may assign this address | Reserved range |

---

## 4. Register Details

### 4.1 Motor Mode

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x00` | `1 byte` | `R/W` | Set or read the motor operating mode |

#### Parameters

| Value | Default | Description |
| :--- | :--- | :--- |
| `1` | `1` | Speed mode |
| `2` | - | Position mode |
| `3` | - | Encoder mode |

#### Notes

1. Switching between Speed and Position clears the Speed target, Position target and Position speed limit.
2. Wait at least 10 ms after writing `0x00` before sending a new motion target.
3. Entering Encoder mode stops the motor but retains existing targets. Before switching, write a two-byte zero to both `0x20` and `0x4A` to prevent motion from resuming when you leave Encoder mode.
4. Use `0xF0` to save the current mode.

### 4.2 Motor Driver Mode

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x01` | `1 byte` | `R/W` | Set or read the motor excitation mode |

#### Parameters

| Value | Default | Description |
| :--- | :--- | :--- |
| `0` | - | Single-phase excitation: lower torque and lower power consumption |
| `1` | `1` | Dual-phase excitation (recommended) |
| `2` | - | Half-step excitation: smoother motion and smaller steps |

Use `0xF0` to save the driver mode.

### 4.3 Motor Calibration Mode

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x02` | `1 byte` | `R/W` | Set or read the startup calibration mode |

#### Parameters

| Value | Default | Description |
| :--- | :--- | :--- |
| `0` | `0` | Relative: use the power-on position as zero |
| `1` | - | Absolute: return to mechanical zero at startup |
| `2` | - | Memory: home first, then return to the single-turn angle stored in flash |

Use `0xF0` to save the calibration mode. Encoder mode skips startup homing.

### 4.3.1 I2C Idle Sleep Timeout

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x03` | `1 byte` | `R/W` | Set or read the I²C idle sleep timeout |

#### Parameters

| Data format | Range | Default | Description |
| :--- | :--- | :--- | :--- |
| Unsigned 8-bit seconds | `0 ~ 255` | `0` | `0` disables sleep. A nonzero value specifies how long the bus must be idle before sleep. |

You can write `0x03` in any state, including `Running`, `Homing` and `Error`. The motor need not be `Ready`. The value can be read back once the write is processed. Idle time does not accumulate during motion. This RAM-only setting is not saved by `0xF0` and returns to `0` on power-up or reset.

#### Sleep Conditions

The firmware checks the conditions about every `20 ms`, so sleep may start up to roughly `20 ms` after the timeout. The MCU enters STOP1 only when all of the following are true:

1. `0x03` is nonzero and the idle timeout has elapsed.
2. The I²C transaction has ended, SCL and SDA are released high, and no register writes are pending.
3. No flash writeback, address change or configuration update is in progress.
4. The motor is Ready with error code `0`. Motion, homing and startup calibration are inactive.
5. The Speed target is `0`. In Position mode, the speed limit is `0` or the position error is within the stop deadband.

If any condition fails, the timer stops. Once all conditions hold again, the full interval in `0x03` starts over. You can configure sleep while the motor runs, but the countdown starts only after it stops and all other conditions hold. Continuous I²C traffic prevents sleep.

#### Sleep and Wakeup

1. Before sleep, the firmware stops stepping and de-energizes all motor phases. It retains the states in `0x84`/`0x85` only in USER mode with `0x87=1`; otherwise both indicators turn off. PC6 goes low to turn off the encoder LED without changing the RAM value of `0x04`.
2. I²C1 remains enabled. PB6/SCL and PB7/SDA retain their alternate-function open-drain configuration. The firmware enables I²C1 address-match wakeup (`WUPEN`) and enters STOP1.
3. A matching slave address wakes the MCU. Other addresses leave it in STOP1. On wakeup, the firmware restores the system clock, the indicators from `0x84`/`0x85` and encoder LED power from `0x04`.
4. After wakeup, a new full interval starts from `0x03`. The HAL millisecond counter excludes time spent asleep.

#### Shaft Movement During Sleep

The encoder timer and MCU counting logic stop during sleep. External shaft movement can invalidate the encoder count and position. After wakeup, home or recalibrate the motor, or re-establish coordinates against a mechanical reference. For example, stop motion, place the shaft at a known zero, write four zeros to `0x80 ~ 0x83` in one transaction, wait for a position update and read `0x50 ~ 0x5B`. The latter group is read-only. Do not use the readings for absolute positioning until the reference is restored.

#### Write and Read Examples

```text
Write: 03 05             # Sleep after 5 idle seconds
Read:  03                # Returns 05
Write: 03 00             # Disable idle sleep
```

After power-up or reset, `0x03` returns `00`. The host must configure the timeout again.

### 4.3.2 Encoder LED Power

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x04` | `1 byte` | `R/W` | Set or read power to the optical encoder LED |

#### Parameters

| Data format | Value | Default | Description |
| :--- | :--- | :--- | :--- |
| Unsigned 8-bit | `0` / `1` | `1` | `0`: PC6 low, power off. `1`: PC6 high, power on. |

This setting resides in RAM only. `0xF0` does not save it. Power-up or reset restores `1`.

Writes take effect only when the motor is `Ready` and neither homing nor startup calibration is active. Writing `0` also requires both the Speed target and Position speed limit to be `0`. Otherwise the register remains unchanged. An accepted `0` stops stepping and de-energizes all phases. The device acknowledges even ignored writes, so read `0x04` back to confirm.

During I²C idle sleep the firmware always drives PC6 low without changing `0x04`. On wakeup:

- `0x04=1`: PC6 returns high automatically.
- `0x04=0`: PC6 remains low.

Turning off the optical LED disables encoder feedback. With `0x04=0`, the following motion interlocks apply:

- Nonzero Speed targets (`0x20 ~ 0x21`) and Position speed limits (`0x4A ~ 0x4B`) are ignored. Writes of `0` still work.
- Start homing (`0x11=1`) is ignored. Cancel homing (`0x12=1`) still works.

You may enter, remain in or leave Encoder mode (`0x00=3`) with `0x04=0`, but counts and position readings are invalid without optical feedback. Ignored writes do not cause an I²C error; read the corresponding register back to confirm. Disabling the LED does not introduce another motor state at `0x0C`: the states remain `Ready`, `Running`, `Homing` and `Error`. Before resetting the encoder position, restore `0x04=1`, then perform the required homing/calibration and count reset. If the shaft moved while the LED was off, you must home or recalibrate and reset the count after restoring power.

#### Write and Read Examples

```text
Write: 04 00             # Turn off encoder LED power
Read:  04                # Returns 00
Write: 04 01             # Turn on encoder LED power
Read:  04                # Returns 01
```

### 4.4 Save Current Angle

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x0A` | `1 byte` | `W` | Save the current single-turn angle to flash immediately |

#### Parameters

| Write value | Default | Description |
| :--- | :--- | :--- |
| `1` | N/A | Save the current angle; other values are ignored |

Wait until the motor has stopped and position readings are stable. After the command, `0x88 ~ 0x89` reports the most recently requested angle, not confirmation that the flash write finished. The command does not save the turn count. Avoid frequent writes because flash endurance is limited.

### 4.5 Stall Protection Release

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x0B` | `1 byte` | `W` | Clear a stall protection fault |

#### Parameters

| Write value | Default | Description |
| :--- | :--- | :--- |
| `1` | N/A | Request a stall protection reset; other values are ignored |

Use only when `0x0D=1` and the mechanical obstruction has been removed. First set both the Speed target and Position speed limit to `0` to prevent motion from resuming. Do not issue this command while running or homing.

### 4.6 Motor Status

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x0C` | `1 byte` | `R` | Read the motor state |

#### Parameters

| Value | Default | Description |
| :--- | :--- | :--- |
| `0` | `0` | Ready |
| `1` | - | Running |
| `2` | - | Homing |
| `3` | - | Error |

Only states `0 ~ 3` are used. I²C idle sleep retains the state; there is no separate power-off state.

### 4.7 Motor Error Code

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x0D` | `1 byte` | `R` | Read the motor error code |

#### Parameters

| Value | Default | Description |
| :--- | :--- | :--- |
| `0` | `0` | No fault |
| `1` | - | Jammed or stalled |
| `2` | - | Position out of range |

### 4.8 Stall Protection Enable

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x0F` | `1 byte` | `R/W` | Set or read stall protection |

#### Parameters

| Value | Default | Description |
| :--- | :--- | :--- |
| `0` | `0` | Disabled |
| `1` | - | Enabled |

Any nonzero write is treated as `1`. Use `0xF0` to save this setting.

### 4.9 Motor ID

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x10` | `1 byte` | `R/W` | Set or read the motor ID |

#### Parameters

| Range | Default | Description |
| :--- | :--- | :--- |
| `0 ~ 255` | `1` | Unsigned 8-bit ID |

Use `0xF0` to save the ID.

### 4.10 Motor Homing and Cancel

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x11` | `1 byte` | `W` | Start homing |
| `0x12` | `1 byte` | `W` | Cancel homing in progress |

#### Parameters

| Address | Write value | Default | Description |
| :--- | :--- | :--- | :--- |
| `0x11` | `1` | N/A | Start homing; other values are ignored |
| `0x12` | `1` | N/A | Cancel the active homing operation; other values are ignored |

`0x11` is ignored in Encoder mode or when homing is already active. Homing is nonblocking; other bus transactions can continue. Wait for a stable Ready state and error code `0` rather than relying on the first read after the command.

After a write of `1` to `0x12`, the next homing task stops the motor, restores Ready and clears the homing enable, homing complete and startup calibration pending flags. This also stops a startup move to the angle stored in flash after homing. Cancellation does not trigger a timeout or error state. Do not send cancel unnecessarily. Both commands are write-only.

Start homing only with no active fault and set a host-side timeout. Firmware `0x01` does not stop automatically if the zero reference is not detected. Send cancel and verify that the motor has stopped.

### 4.11 Speed Target RPM

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x20 ~ 0x21` | `2 bytes` | `R/W` | Set or read the Speed mode target |

#### Parameters

| Data format | Range | Default | Description |
| :--- | :--- | :--- | :--- |
| Little-endian `int16`, RPM x100 | `-1800 ~ 1800` | `0` | RPM = raw value / 100.0. Positive is clockwise; negative is counterclockwise. |

| Excitation mode | Valid nonzero speed |
| :--- | :--- |
| Single-phase | `-15.00 ~ -4.00 RPM` or `4.00 ~ 15.00 RPM` |
| Dual-phase / half-step | `-18.00 ~ -4.00 RPM` or `4.00 ~ 18.00 RPM` |

Write `0` to stop. Nonzero values outside the valid range are clamped to the nearest limit.

### 4.12 Speed Measured RPM

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x30 ~ 0x31` | `2 bytes` | `R` | Read the measured speed in Speed mode |

#### Parameters

| Data format | Value | Default | Description |
| :--- | :--- | :--- | :--- |
| Little-endian `int16`, RPM x100 | Signed measurement | Runtime | RPM = raw value / 100.0 |

Measurements update approximately every 300 ms and may be `0` or intermediate values within the command range.

### 4.13 Position Target x100

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x40 ~ 0x43` | `4 bytes` | `R/W` | Set or read the Position target as a total angle in hundredths of a degree |

#### Parameters

| Data format | Range | Default | Description |
| :--- | :--- | :--- | :--- |
| Little-endian `int32`, degree x100 | `-2100000000 ~ 2100000000` | `0` | Degrees = raw value / 100.0 |

This field covers `-21000000.00 ~ 21000000.00` degrees, about `-58333.33 ~ 58333.33` turns. Writing it updates the target turn count and angle at `0x44 ~ 0x49`.

Out-of-range `int32` values are clamped to the nearest limit. Use `0x44 ~ 0x49` for larger targets.

### 4.14 Position Target Turn, Angle and Speed

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x44 ~ 0x47` | `4 bytes` | `R/W` | Target turn count |
| `0x48 ~ 0x49` | `2 bytes` | `R/W` | Target single-turn angle x100 |
| `0x4A ~ 0x4B` | `2 bytes` | `R/W` | Position mode speed limit |

#### Parameters

| Address or range | Data format | Range | Default | Description |
| :--- | :--- | :--- | :--- | :--- |
| `0x44 ~ 0x47` | Little-endian `int32` | `-2147483648 ~ 2147483647` | `0` | `turn`, target turn count |
| `0x48 ~ 0x49` | Little-endian `uint16`, degree x100 | `0 ~ 35999` | `0` | `angle_x100`, angle within one turn |
| `0x4A ~ 0x4B` | Little-endian `uint16`, RPM x100 | `0` or `400 ~ 1800` | `0` | Speed magnitude without direction |

Calculate the multi-turn position as follows:

```text
total_position_x100 = turn * 36000 + angle_x100
```

Negative positions still use a nonnegative single-turn angle:

```text
-1.00 degree    = turn -1, angle_x100 35900
-450.00 degrees = turn -2, angle_x100 27000
```

#### Notes

1. Use `0 ~ 35999` for `angle_x100`. A value of `36000` or higher becomes `0.00` degrees of the next turn. At the maximum turn count it saturates at `359.99` degrees of that turn.
2. Writing only turns retains the previous angle. Writing only the angle retains the previous turn count.
3. Do not write `0x40 ~ 0x43` and `0x44 ~ 0x49` in the same transaction. If you do, turns and angle override `position_x100`.
4. The motor rotates clockwise for a higher target and counterclockwise for a lower target.
5. Writing a Position speed of `0` stops Position control but retains the target.
6. Nonzero speeds are limited to `4.00 ~ 15.00 RPM` for single-phase and `4.00 ~ 18.00 RPM` for dual-phase or half-step drive.
7. Write the target before a nonzero speed to avoid starting toward an old target.
8. Write 8 bytes starting at `0x44` to set the turn count, angle and speed atomically.

### 4.15 Position Readback

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x50 ~ 0x53` | `4 bytes` | `R` | Current total position x100 |
| `0x54 ~ 0x57` | `4 bytes` | `R` | Current turn count |
| `0x58 ~ 0x59` | `2 bytes` | `R` | Current single-turn angle x100 |
| `0x5A ~ 0x5B` | `2 bytes` | `R` | Measured RPM in Position mode |

#### Parameters

| Address or range | Data format | Range | Description |
| :--- | :--- | :--- | :--- |
| `0x50 ~ 0x53` | Little-endian `int32`, degree x100 | `-2100000000 ~ 2100000000` | Total position x100; readback saturates outside the range |
| `0x54 ~ 0x57` | Little-endian `int32` | `-2147483648 ~ 2147483647` | Current turn count |
| `0x58 ~ 0x59` | Little-endian `uint16`, degree x100 | `0 ~ 35999` | Current single-turn angle |
| `0x5A ~ 0x5B` | Little-endian `int16`, RPM x100 | Signed measurement | Measured RPM in Position mode |

Saturation of `0x50 ~ 0x53` alone does not cause a position limit error. Read turns and angle for the full position.

#### Position Control Rules

1. Position mode accepts absolute multi-turn targets relative to the current encoder zero, not relative displacements.
2. For a relative move, read the current position and calculate the new absolute target on the host before writing it.
3. The loop updates about every 5 ms. The motor stops and reports Ready when the absolute position error is at most `80` units of 0.01 degrees (`0.8` degrees).
4. The register resolution of `0.01` degrees is not a mechanical accuracy specification of `0.01` degrees. The encoder measures about `1.8` degrees per count.
5. **Avoid targets at or near odd multiples of `0.9°`** (for example, `0.9°`, `2.7°`, `4.5°` and `22.5°`, including their negatives). If both adjacent encoder positions are more than `0.8°` from the target, the motor may oscillate without reaching Ready. For a target between `0.81°` and `0.99°`, neither `0°` nor `1.8°` satisfies the stop condition.
6. Prefer integer multiples of `1.8°` and set a positioning timeout. On timeout, write `0` to `0x4A ~ 0x4B` and verify that the motor has stopped.

#### Recommended Sequence

1. Write `2` to `0x00`.
2. Wait at least 10 ms.
3. Select the driver mode via `0x01`.
4. Write the target using `0x40 ~ 0x43` or `0x44 ~ 0x49`.
5. Write a nonzero Position speed to `0x4A ~ 0x4B`.
6. Poll `0x0C` and `0x0D`.
7. Ready with error code `0` indicates a stop or arrival at the target. Check position readback if needed.
8. To explicitly stop Position control, write `0` to `0x4A ~ 0x4B`.

#### Write Examples

Set a target of `+90.00` degrees at `10.00 RPM`:

```text
Write: 00 02             # Position mode
Wait:  at least 10 ms
Write: 40 28 23 00 00    # position_x100 = 9000
Write: 4A E8 03          # rpm_x100 = 1000
```

Set a target of `60000` turns plus `90.00` degrees at `10.00 RPM`:

```text
Write: 44 60 EA 00 00 28 23 E8 03
           |turn=60000| |9000| |1000|
```

Set `-450.00` degrees using turns and angle:

```text
turn = -2              -> FE FF FF FF
angle_x100 = 27000     -> 78 69
Write: 44 FE FF FF FF 78 69
```

#### Position Limit Fault

The position limit is the full range of `int32 turn`, not the four-byte `position_x100` range. When the position exceeds that limit:

- The motor enters Error.
- The error code becomes `2`.
- The motor stops and motion control is inhibited.

Once the measured position returns to the supported range, the fault clears and the state returns to Ready. Writing four zeros to `0x80 ~ 0x83` resets the encoder coordinates and clears the error on the next position update. Stop Position control first so that an existing nonzero target and speed cannot restart motion relative to the new zero.

### 4.16 Position PID

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x60 ~ 0x63` | `4 bytes` | `R/W` | Position PID P |
| `0x64 ~ 0x67` | `4 bytes` | `R/W` | Position PID I |
| `0x68 ~ 0x6B` | `4 bytes` | `R/W` | Position PID D |

#### Parameters

| Parameter | Data format | Scale divisor | Default raw value | Default gain |
| :--- | :--- | :---: | :---: | :---: |
| P | Little-endian `uint32` | `100000` | `40000` | `0.4` |
| I | Little-endian `uint32` | `10000000` | `0` | `0.0` |
| D | Little-endian `uint32` | `100000` | `2000` | `0.02` |

For example, write `100000` to set P to `1.0`. Writing a complete PID field applies the new gain and resets the runtime PID accumulator and filter state. Use `0xF0` to save the gains.

### 4.17 Encoder Count

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x80 ~ 0x83` | `4 bytes` | `R, special W` | Read the encoder count or use the special write to reset coordinates |

#### Parameters

| Operation | Data format / write value | Default | Description |
| :--- | :--- | :--- | :--- |
| Read | Little-endian `int32` | `0` | If the internal 64-bit count exceeds the range, readback saturates at `INT32_MIN` or `INT32_MAX`. |
| Write | `00 00 00 00` | N/A | Write four zero bytes in one transaction to reset the internal encoder position. |

Other writes are ignored. Set the Position speed to `0` first. Resetting the count during Position control may restart motion relative to the new zero.

### 4.18 LED Control

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x84` | `1 byte` | `R/W` | LED1 state |
| `0x85` | `1 byte` | `R/W` | LED2 state |
| `0x86` | `1 byte` | `R/W` | LED control mode |
| `0x87` | `1 byte` | `R/W` | Hold LED states during I²C idle sleep |

LED1 and LED2 are both red indicators.

#### Parameters

| Address | Value | Default | Description |
| :--- | :--- | :--- | :--- |
| `0x84` | `0` / `1` | `0` | LED1: `0` off, `1` on |
| `0x85` | `0` / `1` | `0` | LED2: `0` off, `1` on |
| `0x86` | `0` / `1` | `0` | `0` system control, `1` user control |
| `0x87` | `0` / `1` | `0` | `0`: both LEDs off in sleep. `1`: retain `0x84`/`0x85` in USER mode. |

Writes to `0x84` and `0x85` affect the outputs only in user control mode. `0xF0` saves the LED mode but not the LED1 or LED2 state.

#### LED State Hold (`0x87`)

`0x87` controls indicator retention only in USER mode during I²C idle sleep:

- `0x87=1`: retain the states selected by `0x84`/`0x85`.
- `0x87=0`: switch both LEDs off before sleep.

In system control mode (`0x86=0`), both LEDs turn off before sleep regardless of `0x87`.

The LEDs are active low. With `0x87=0`, the firmware drives PB0 and PB1 high before STOP1. With `0x87=1` in USER mode, it retains the states in `0x84`/`0x85`. Keeping LEDs on increases sleep current.

This setting is held only in RAM. `0xF0` does not save it. Power-up or reset restores `0`. On wakeup, USER mode reapplies the states from `0x84`/`0x85`.

```text
Write: 87 00             # Turn off both LEDs in sleep
Write: 87 01             # Retain USER mode LED states in sleep
Read:  87                # Read the current setting
```

### 4.19 Saved Angle

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0x88 ~ 0x89` | `2 bytes` | `R` | Read the single-turn angle saved via `0x0A` |

#### Parameters

| Data format | Range | Default | Description |
| :--- | :--- | :--- | :--- |
| Little-endian `uint16`, degree x100 | `0 ~ 35999` | `0` | Degrees = raw value / 100.0 |

### 4.20 MCU UID

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0xE0 ~ 0xEB` | `12 bytes` | `R` | Read the 96-bit STM32 unique device identifier |

#### Parameters

| Address or range | Contents | Byte order |
| :--- | :--- | :--- |
| `0xE0 ~ 0xE3` | UID word 0 | Little-endian |
| `0xE4 ~ 0xE7` | UID word 1 | Little-endian |
| `0xE8 ~ 0xEB` | UID word 2 | Little-endian |

This range is read-only.

### 4.21 Flash Writeback

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0xF0` | `1 byte` | `W` | Save runtime configuration to flash |

#### Parameters

| Write value | Default | Description |
| :--- | :--- | :--- |
| `1` | N/A | Save the configuration; other values are ignored |

The following settings are saved:

- I²C address.
- Motor mode.
- Motor ID.
- Stall protection enable.
- LED mode.
- Motor driver mode.
- Motor calibration mode.
- Position PID gains P, I and D.

`0xF0` does not save encoder LED power (`0x04`) or the I²C idle sleep timeout (`0x03`). They revert to `1` and `0`, respectively, after a power cycle.

`0x0A` saves the angle separately. Stop the motor before saving and keep power stable throughout the write. Avoid frequent writebacks because flash endurance is limited.

### 4.22 Firmware Version

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0xFE` | `1 byte` | `R` | Read the firmware version |

#### Parameters

| Value | Description |
| :--- | :--- |
| `0x01` | Application firmware 0x01 |

### 4.23 I2C Address

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0xFF` | `1 byte` | `R/W` | Set or read the 7-bit I²C slave address |

#### Parameters

| Range | Default | Description |
| :--- | :--- | :--- |
| `0x08 ~ 0x77` | `0x60` | Valid 7-bit slave address |

After writing a valid address, read `0xFF` at the new address to confirm the change. To retain it across power cycles, write `1` to `0xF0` at the new address.

### 4.24 Bootloader Version

| Address or range | Length | Access | Function |
| :--- | :--: | :--: | :--- |
| `0xFC` | `1 byte` | `R` | Read the bootloader version |

#### Parameters

| Value | Default | Description |
| :--- | :--- | :--- |
| `1` | `1` | Current bootloader version |

Read this register at the current I²C slave address (default `0x60`).

---

## 5. Revision History

| Document | Firmware | Date | Changes |
| :--- | :--- | :--- | :--- |
| `V0.1` | `VF2` | `2026-10-27` | Initial public version. |
| `V0.2` | `VF4` | `2026-11-20` | Added bootloader version `0xFC` and I²C idle sleep `0x03`, configurable in any state, RAM-only and not saved by `0xF0`. Documented recalibration after shaft motion during sleep and wakeup by I²C address match. Added encoder LED power `0x04` on PC6 with motion interlocks when off; Encoder mode remains selectable. Added LED state hold `0x87` and moved Saved Angle to `0x88 ~ 0x89`. Removed the interim `0x0C=4 OFF` state; valid states are `0 ~ 3`. |
| `V0.2` | `VF5` | `2026-12-23` | Updated version readback and guidance on grouped reads, mode changes, homing and positioning. Corrected the coordinate recovery procedure after sleep. |
| `V0.3` | `VF6` | `2026-12-24` | Updated version readback and documented Position targets that can cause oscillation and how to handle timeouts. |
| `V0.3` | `0x01` | `2026-12-25` | Changed the application version reported by `0xFE` from `0xF6` to `0x01`. The register map and bootloader version are unchanged. |
