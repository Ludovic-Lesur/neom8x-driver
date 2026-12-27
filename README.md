# Description

This repository contains the **NEO-M8x** GPS module driver (based on the UART interface).

# Dependencies

The driver relies on:

* An external `types.h` header file defining the **standard C types** of the targeted MCU.
* The **embedded utility functions** defined in the [embedded-utils](https://github.com/Ludovic-Lesur/embedded-utils) repository.

Here is the versions compatibility table:

| **neom8x-driver** | **embedded-utils** |
|:---:|:---:|
| [sw3.5](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw3.5) | >= [sw9.2](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw9.2) |
| [sw3.4](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw3.4) | >= [sw9.2](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw9.2) |
| [sw3.3](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw3.3) | >= [sw7.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw7.0) |
| [sw3.2](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw3.2) | >= [sw7.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw7.0) |
| [sw3.1](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw3.1) | >= [sw7.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw7.0) |
| [sw3.0](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw3.0) | >= [sw7.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw7.0) |
| [sw2.8](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw2.8) | >= [sw7.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw7.0) |
| [sw2.7](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw2.7) | >= [sw7.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw7.0) |
| [sw2.6](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw2.6) | >= [sw7.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw7.0) |
| [sw2.5](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw2.5) | >= [sw7.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw7.0) |
| [sw2.4](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw2.4) | [sw5.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw5.0) to [sw6.2](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw6.2) |
| [sw2.3](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw2.3) | [sw5.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw5.0) to [sw6.2](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw6.2) |
| [sw2.2](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw2.2) | [sw5.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw5.0) to [sw6.2](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw6.2) |
| [sw2.1](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw2.1) | [sw2.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw2.0) to [sw4.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw4.0) |
| [sw2.0](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw2.0) | [sw2.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw2.0) to [sw4.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw4.0) |
| [sw1.2](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw1.2) | [sw2.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw2.0) to [sw4.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw4.0) |
| [sw1.1](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw1.1) | [sw1.3](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw1.3) to [sw1.4](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw1.4) |
| [sw1.0](https://github.com/Ludovic-Lesur/neom8x-driver/releases/tag/sw1.0) | [sw1.0](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw1.0) to [sw1.2](https://github.com/Ludovic-Lesur/embedded-utils/releases/tag/sw1.2) |

# Compilation flags

| **Flag name** | **Value** | **Description** |
|:---:|:---:|:---:|
| `NEOM8X_DRIVER_DISABLE_FLAGS_FILE` | `defined` / `undefined` | Disable the `neom8x_driver_flags.h` header file inclusion when compilation flags are given in the project settings or by command line. |
| `NEOM8X_DRIVER_DISABLE` | `defined` / `undefined` | Disable the NEO-M8x driver. |
| `NEOM8X_DRIVER_GPIO_ERROR_BASE_LAST` | `<value>` | Last error base of the low level GPIO driver. |
| `NEOM8X_DRIVER_UART_ERROR_BASE_LAST` | `<value>` | Last error base of the low level UART driver. |
| `NEOM8X_DRIVER_DELAY_ERROR_BASE_LAST` | `<value>` | Last error base of the low level delay driver. |
| `NEOM8X_DRIVER_GPS_DATA_TIME` | `defined` / `undefined` | Enable or disable the time acquisition feature. |
| `NEOM8X_DRIVER_GPS_DATA_POSITION` | `defined` / `undefined` | Enable or disable the position acquisition feature. |
| `NEOM8X_DRIVER_FIRST_NMEA_FRAMES_FILTER` | `<value>` | If defined and non-zero, define the number of first decoded NMEA frames to ignore. |
| `NEOM8X_DRIVER_ALTITUDE_STABILITY_FILTER_MODE` | `0` / `1` / `2` | Altitude stability filter mode: `0` = disabled `1` = fixed `2` = dynamic.|
| `NEOM8X_DRIVER_ALTITUDE_STABILITY_THRESHOLD` | `<value>` | Altitude stability filter threshold (used when mode is `1`).
| `NEOM8X_DRIVER_VBCKP_CONTROL` | `defined` / `undefined` | Enable or disable the backup voltage pin control. |
| `NEOM8X_DRIVER_TIMEPULSE` | `defined` / `undefined` | Enable or disable the timepulse signal control. |

# Build

A static library can be compiled by command line with `cmake`.

```bash
mkdir build
cd build
cmake -DCMAKE_TOOLCHAIN_FILE="<toolchain_file_path>" \
      -DTOOLCHAIN_PATH="<arm-none-eabi-gcc_path>" \
      -DTYPES_PATH="<types_file_path>" \
      -DEMBEDDED_UTILS_PATH="<embedded-utils_path>" \
      -DNEOM8X_DRIVER_GPIO_ERROR_BASE_LAST=0 \
      -DNEOM8X_DRIVER_UART_ERROR_BASE_LAST=0 \
      -DNEOM8X_DRIVER_DELAY_ERROR_BASE_LAST=0 \
      -DNEOM8X_DRIVER_GPS_DATA_TIME=ON \
      -DNEOM8X_DRIVER_GPS_DATA_POSITION=ON \
      -DNEOM8X_DRIVER_FIRST_NMEA_FRAMES_FILTER=10 \
      -DNEOM8X_DRIVER_ALTITUDE_STABILITY_FILTER_MODE=2 \
      -DNEOM8X_DRIVER_ALTITUDE_STABILITY_THRESHOLD=5 \
      -DNEOM8X_DRIVER_VBCKP_CONTROL=ON \
      -DNEOM8X_DRIVER_TIMEPULSE=ON \
      -G "Unix Makefiles" ..
make all
```
