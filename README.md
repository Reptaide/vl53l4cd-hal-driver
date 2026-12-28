# :package: VL53L4CD HAL Driver Library
HAL Driver Library for the VL53L4CD Time-of-Flight ranging sensor.

This driver has been developed to be hardware-independent.
This way, the functions present in the `core` can be used as-is on any other microcontroller.
The only functions that need to be adapted are those contained in the `platform` folder, as these are the ones that interface with and depend on the hardware.
Currently, only the `ESP32` implementation is available.

The library is not thread-safe: use each device from one task only. Several devices can share the same I2C bus, each with its own [address](#using-several-sensors).

## :clipboard: Requirements

### Core
- C99 or later. The headers can also be included from C++11 or later.
- Only the C standard library: `stddef.h` and `stdint.h`.
- An I2C peripheral that can write 34 bytes in one transaction: 2 for the register and up to 32 of data.

### ESP32 platform
- ESP-IDF 6.0.1, which compiles C code as C23 by default.
- The `esp_driver_i2c` and `esp_driver_gpio` components of ESP-IDF.

### Examples
- The same requirements as the ESP32 platform.

## :bulb: Examples
To get started with the driver, check out the `examples` folder for practical usage references.

| Example | What it shows | Wiring |
|---|---|---|
| `vl53l4cd_basic.c` | Configuration, one measurement and power off | [Polling](#basic-and-polling) |
| `vl53l4cd_polling.c` | Only the measurements between 100 and 500 mm, checked every 20 ms | [Polling](#basic-and-polling) |
| `vl53l4cd_interrupt.c` | One measurement every 500 ms, read when INT signals new data | [Interrupt](#interrupt) |
| `vl53l4cd_multiple_devices.c` | Two sensors with different addresses, each with its own interrupt | [Multiple devices](#multiple-devices) |

## :electric_plug: Wiring
The diagrams show how the examples are wired, with an ESP32-H2 board and one or two VL53L4CD breakout boards.

> [!WARNING]
> Always check that the GPIOs shown in the diagrams are free on your board before connecting them.

### Basic and polling
![VL53L4CD wiring, basic and polling examples](docs/images/wiring-polling.svg)

### Interrupt
![VL53L4CD wiring, interrupt example](docs/images/wiring-interrupt.svg)

### Multiple devices
![VL53L4CD wiring, multiple devices example](docs/images/wiring-multiple-devices.svg)

### Pull-up resistors
SCL, SDA, INT and XSHUT need pull-up resistors. Most breakout boards already have them: if yours does not, add a 4.7 kΩ resistor on SCL and SDA, and a 10 kΩ resistor on INT and XSHUT.

### Using several sensors
Every sensor has the address `0x29` when it is powered on. To share the same bus, turn all the sensors off with XSHUT, then turn them on one at a time and give each one a different address with `vl53l4cd_set_i2c_address`. The multiple devices example uses `0x30` and `0x31`.

> [!NOTE]
> The examples with one sensor do not control the XSHUT pin of the second one, which can stay on at the same address. Disconnect it before running them.

## :dart: Accuracy
Typical accuracy indoors from the datasheet, without a cover glass:

| Distance | White target (88%) | Gray target (17%) |
|---|---|---|
| 1-100 mm | ±7 mm | ±6 mm |
| 101-200 mm | ±8 mm | ±8 mm |
| Over 200 mm | ±3% | ±4% |

The distance is measured from the surface of the sensor, not from the board.

### Calibration
Each sensor has a factory offset. If it is not enough, for example because of a cover glass, calibrate the finished product once. Place a gray target at 100 mm, in the dark, and save the offset in a non-volatile memory:

```c
int16_t offset_mm = 0;

// Target at 100 mm, 20 samples
vl53l4cd_calibrate_offset(&device, 100, 20, &offset_mm);
```

The sensor loses the offset when it is powered off. Set the saved value again after every `vl53l4cd_init_core`:

```c
vl53l4cd_set_offset(&device, offset_mm);
```

A cover glass can also reflect part of the light back to the sensor (crosstalk), which makes distant targets look closer. In that case, after the offset, use `vl53l4cd_calibrate_xtalk` and `vl53l4cd_set_xtalk` in the same way. Place the target at the longest distance that is still measured correctly.

## :warning: Limitations

- **Turning the sensor off erases its settings.** After `vl53l4cd_power_off` or `vl53l4cd_power_reset` the address is `0x29` again, and the sensor must be initialized and configured from the beginning.
- **The active-high interrupt does not work with continuous measurements.** The sensor stops after the first sample: set an inter-measurement period other than 0. The ESP32 platform supports only the active-low interrupt, which is the default.
- **A large change in temperature reduces the accuracy.** When it changes by more than 8 °C, stop the measurements and call `vl53l4cd_start_temperature_update`.

## :books: References

- [VL53L4CD Datasheet](https://www.st.com/resource/en/datasheet/vl53l4cd.pdf)
- [VL53L4CD Ultra Lite Driver (ULD)](https://github.com/stm32duino/VL53L4CD)
- [A guide to using the VL53L4CD Ultra Lite Driver (UM2931)](https://www.st.com/resource/en/user_manual/um2931-a-guide-to-using-the-vl53l4cd-ultra-lite-driver-uld-stmicroelectronics.pdf)

## :heavy_exclamation_mark: Disclaimer
This software is provided **"AS IS"**, without warranty of any kind.
The author(s) accept no responsibility for any damage to hardware, data loss, device malfunction, or any other direct or indirect consequences arising from the use or misuse of this code.

**Use at your own risk.** It is your sole responsibility to ensure that this software is appropriate and safe for your specific hardware and use case.

## :scroll: License
This project is released under the [BSD 3-Clause License](LICENSE).

The core driver in `driver/core/` is derived from the official VL53L4CD Ultra Light Driver (ULD) by [STMicroelectronics](https://github.com/stm32duino/VL53L4CD), Copyright © 2021 STMicroelectronics, redistributed under the same license.
The rest of the repository (platform layer, examples and application code) is Copyright © 2026 Reptaide.
