# Hardware <!-- omit from toc -->

Read by: anyone who writes or reviews software that touches a piece of
hardware, or who wires, flashes or debugs the drone.
Changed: when a piece of hardware is added, replaced or rewired, after the
owner's approval.

## Table of contents <!-- omit from toc -->

- [Overview](#overview)
- [Flight controller board](#flight-controller-board)
- [Wi-Fi module](#wi-fi-module)
- [GY-86 board](#gy-86-board)
- [Barometer](#barometer)
- [GPS](#gps)
- [ESC](#esc)
- [RC receiver and FPV radio](#rc-receiver-and-fpv-radio)
- [Laptop](#laptop)
- [Wiring](#wiring)

## Overview

The drone is a 5-inch quad on a 6S battery, which has already flown. Its
four motors are behind the ESC.

| Hardware                | What it is                                       | Runs software | Revisions supported                        |
| ----------------------- | ------------------------------------------------ | ------------- | ------------------------------------------ |
| Flight controller board | In-house board around an STM32F405RGT6           | Yes           | The one of its sources                     |
| Wi-Fi module            | ESP32-C3 Super Mini, external antenna            | Yes           | ESP32-C3; an ESP32-C5 or C6 can replace it |
| GY-86 board             | MPU-6050 IMU, HMC5883L compass, MS5611 barometer | No            | One                                        |
| Barometer               | Bosch BMP581 on an Adafruit breakout             | No            | One                                        |
| GPS                     | Matek M9N-5883, around a u-blox NEO-M9N          | No            | One                                        |
| ESC                     | T-Motor Velox V45A V2, 4-in-1, BLHeli_32         | No            | One                                        |
| RC receiver             | FlySky FS-A8S                                    | No            | One                                        |
| FPV radio               | FlySky FS-i6S                                    | No            | One                                        |
| Laptop                  | A PC                                             | Yes           | Any                                        |

## Flight controller board

Sources: [`libs/drone-fc2-hw`](../../libs/drone-fc2-hw/README.md), the
repository of the board, with its Altium project, its schematic as a PDF
and a
[description of the schematic](../../libs/drone-fc2-hw/flight-controller/Docs/Flight_Controller_Schematic.md),
in French: pin assignment, power, connectors.

That repository holds three boards. Only `flight-controller/` is used; the
power board and the sensors board are not on the drone.

Programming and debug: SWD only, on the `Prog` header. BOOT0 is tied to
ground, so the bootloader of the STM32 cannot be reached, and no USB is
wired.

## Wi-Fi module

A third-party ESP32-C3 board with an IPEX connector for an external
antenna, wired to one of the UARTs of the flight controller board.

Sources: the [board](https://www.amazon.fr/dp/B0FKT28H3M), a diymore
ESP32-C3 Super Mini, and the
[ESP32-C3 documentation](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/)
of Espressif.

Programming and debug: over its USB port, through the USB serial and JTAG
controller built in the ESP32-C3.

## GY-86 board

| Part      | Sources                                                                                                 | I2C address | State                                  |
| --------- | ------------------------------------------------------------------------------------------------------- | ----------- | -------------------------------------- |
| MPU-6050  | [datasheet](https://alliance.seas.upenn.edu/~medesign/wiki/uploads/Guides/MPU6050_datasheet.pdf)        | `0x68`      | Used.                                  |
| HMC5883L  | [datasheet](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/635/HMC5883L.pdf)              | `0x1E`      | Used.                                  |
| MS5611    | None: the part is not used.                                                                             | Not used    | Dead: it returns a negative pressure.  |

The HMC5883L is behind the MPU-6050: it is visible on the bus only once the
I2C bypass of the MPU-6050 is enabled.

## Barometer

Replaces the MS5611 of the GY-86 board, on the same I2C bus.

Sources: the
[BMP581](https://bosch-sensortec.com/products/environmental-sensors/pressure-sensors/bmp581)
page of Bosch, and the [breakout](https://www.adafruit.com/product/6407) of
Adafruit.

I2C address: TBD, `0x46` or `0x47` by the strap of the breakout, which is
as delivered; blocked by a scan of the bus.

## GPS

Sources: the [M9N-5883](https://www.mateksys.com/?portfolio=m9n-5883) page
of Matek.

The module also carries a compass. It is probably dead, and is not used.

## ESC

Driven with DShot. It reports its telemetry, the battery voltage included,
on one line.

Sources: the
[product page](https://www.getfpv.com/t-motor-velox-v45a-3-6s-blheli-32-4-in-1-esc-v2.html).

TBD: whether the ESC stops the motors by itself when its signal stops;
blocked by a measurement on the bench.

## RC receiver and FPV radio

The receiver outputs iBUS on a UART. Sources: its
[datasheet](https://evelta.com/content/datasheets/450-FS-A8S.pdf).

The radio, over USB, is a standard HID joystick with 6 axes and 10 buttons.
Sources: its
[manual](https://www.rccorner.ae/media/descriptions/20151222032156FS-i6S-User-Manual.pdf).

## Laptop

Runs the software of the ground and the simulation. Nothing specific to
program or debug it.

## Wiring

What goes on which connector of the flight controller board. The pins of
each connector are in the description of its schematic.

| Hardware                | Connector                                 |
| ----------------------- | ----------------------------------------- |
| ESC, motor signals      | `esc`, the four timer outputs             |
| ESC, telemetry          | `esc`, the UART input                     |
| GY-86 board             | `sensor_board`, its I2C pins              |
| Barometer               | `sensor_board`, its I2C pins              |
| GPS                     | `GPS?`                                    |
| Wi-Fi module            | TBD: `uart1`, `uart3` or `uart4`          |
| RC receiver             | TBD: `uart1`, `uart3` or `uart4`          |

The two TBD are blocked by the owner's choice of a UART for each.

The 5 V of the board comes from a buck converter fed by the battery. It is
on no PCB: it is wired loose between the ESC and the board.
