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
- [Gamepad](#gamepad)
- [Laptop](#laptop)
- [Wiring](#wiring)

## Overview

The drone is a 5-inch quad on a 6S battery, which has already flown. Its
four motors are behind the ESC.

| Hardware                | What it is                                       | Runs software | Revisions supported    |
| ----------------------- | ------------------------------------------------ | ------------- | ---------------------- |
| Flight controller board | In-house board around an STM32F405RGT6           | Yes           | The one of its sources |
| Wi-Fi module            | ESP32-C3 Super Mini, external antenna            | Yes           | One                    |
| GY-86 board             | MPU-6050 IMU, HMC5883L compass, MS5611 barometer | No            | One                    |
| Barometer               | Bosch BMP581 on an Adafruit breakout             | No            | One                    |
| GPS                     | Matek M9N-5883, around a u-blox NEO-M9N          | No            | One                    |
| ESC                     | T-Motor Velox V45A V2, 4-in-1, BLHeli_32         | No            | One                    |
| RC receiver             | FlySky FS-A8S                                    | No            | One                    |
| FPV radio               | FlySky FS-i6S                                    | No            | One                    |
| Gamepad                 | Microsoft Xbox Series S or X, in simulation only | No            | One                    |
| Laptop                  | A PC                                             | Yes           | Any                    |

## Flight controller board

Sources: [`libs/drone-fc2-hw`](../../libs/drone-fc2-hw/README.md), the
repository of the board, with its Altium project, its schematic as a PDF
and a
[description of the schematic](../../libs/drone-fc2-hw/flight-controller/Docs/Flight_Controller_Schematic.md),
in French: pin assignment, power, connectors.

That repository holds three boards. Only `flight-controller/` is used; the
power board and the sensors board are not on the drone.

Clocks: an 8 MHz crystal on PH0 and PH1 feeds the main PLL, which gives
the core 168 MHz and the RNG 48 MHz. The buses run at:

| Clock               | Frequency | Timers of the bus |
| ------------------- | --------- | ----------------- |
| SYSCLK, AHB         | 168 MHz   | -                 |
| APB1                | 42 MHz    | 84 MHz            |
| APB2, with USART1   | 84 MHz    | 168 MHz           |
| PLLQ, with the RNG  | 48 MHz    | -                 |

The reset handler of the node sets them, before `main()`
([startup.cpp](../../cpp/node/stm32f405/startup.cpp)).

Three LEDs, each with a 150 ohms resistor to the ground. LED1 on PC13 and
LED2 on PC14 are those of the software, lit by a high level: only one of the
two works. TBD: which one; blocked by `led-board-check`, not run yet
([manual tests](../process/tests.md#manual-tests)). The third, `LED_PWR`, only
shows the 3.3 V. ST limits PC13 and PC14 to 3 mA and 2 MHz, and says not to
light a LED from them
([RM0090](https://www.st.com/resource/en/reference_manual/dm00031020-stm32f405-415-stm32f407-417-stm32f427-437-and-stm32f429-439-advanced-arm-based-32-bit-mcus-stmicroelectronics.pdf),
the battery backup domain): the board goes over that limit.

Programming and debug: SWD only, on the `Prog` header. BOOT0 is tied to
ground, so the bootloader of the STM32 cannot be reached, and no USB is
wired.

On the bench, the J-Link probe, an ST-LINK V2 flashed as a J-Link, reaches
the `Prog` header through loose Dupont wires, whose contact fails. "Failed
to initialize DAP" or "Could not connect to target", even after a power
cycle, is first checked on those wires, before the firmware or the
scripts. The VTref of the probe always reads 3.3 V, so it does not show a
bad contact.

## Wi-Fi module

A third-party ESP32-C3 board with an IPEX connector for an external
antenna, wired to one of the UARTs of the flight controller board.

Sources: the [board](https://www.amazon.fr/dp/B0FKT28H3M), a diymore
ESP32-C3 Super Mini, and the
[ESP32-C3 documentation](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/)
of Espressif.

Programming and debug: over its USB port, through the USB serial and JTAG
controller built in the ESP32-C3.

On the Wi-Fi network, the module is a station, addressed by DHCP: it joins
the network of the bench, set by the build
([Configuration](../process/build.md#configuration)), and never makes a
network of its own. Its power save is off: by default a station sleeps
between the beacons of its access point, which delays a frame to it by up
to a beacon interval, about 100 ms. The radio stays on instead, and draws
its current all the time. Its driver is `EspWifiDriver`, of
[wifi](../architecture/components/wifi.md#variants).

## GY-86 board

| Part     | Sources                                                                                          | I2C address | State                                 |
| -------- | ------------------------------------------------------------------------------------------------ | ----------- | ------------------------------------- |
| MPU-6050 | [datasheet](https://alliance.seas.upenn.edu/~medesign/wiki/uploads/Guides/MPU6050_datasheet.pdf) | `0x68`      | Used.                                 |
| HMC5883L | [datasheet](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/635/HMC5883L.pdf)       | `0x1E`      | Used.                                 |
| MS5611   | None: the part is not used.                                                                      | Not used    | Dead: it returns a negative pressure. |

The HMC5883L is behind the MPU-6050: it is visible on the bus only once the
I2C bypass of the MPU-6050 is enabled.

INTA, the INT pin of the MPU-6050, is used: it says when a sample is ready,
and paces [imu](../architecture/components/imu.md#the-beat). It is wired as
the [wiring](#wiring) says. Unplugged, the board loses its power: plugged
back, the MPU-6050 is asleep, its registers at their defaults and its bypass
off.

Its axes are X and Y along the arrows printed on it, and Z out of the face of
the chips. The gyroscope, the accelerometer and the compass all have them,
checked by turning the board by hand: the field and the gravity turn as the
gyroscope says.

On the drone, it is mounted with its chips up and its X arrow to the left:

| Direction of the drone | Axis of the GY-86 board |
| ---------------------- | ----------------------- |
| Forward                | −Y                      |
| Left                   | +X                      |
| Up                     | +Z                      |

## Barometer

Replaces the MS5611 of the GY-86 board, on the same I2C bus.

Sources: the
[BMP581](https://bosch-sensortec.com/products/environmental-sensors/pressure-sensors/bmp581)
page of Bosch, and the [breakout](https://www.adafruit.com/product/6407) of
Adafruit.

I2C address: `0x47`, the strap of the breakout as delivered, seen on the
bench by `baro-board-check`; `0x46` with the strap closed.

## GPS

Sources: the [M9N-5883](https://www.mateksys.com/?portfolio=m9n-5883) page
of Matek.

The module also carries a compass. It is probably dead, and is not used.

## ESC

Driven with DShot. It reports its telemetry, the battery voltage included,
on one line.

Sources: the
[product page](https://www.getfpv.com/t-motor-velox-v45a-3-6s-blheli-32-4-in-1-esc-v2.html),
and the manual of its firmware, in its
[contract](../specs/context.md#outside-elements).

Its four outputs are the channels of TIM3. The motor that each one turns, and which way, seen
from above, come from the [bench](../process/tests.md#manual-tests):

| Output | Channel  | Pin of the chip | Pin of `esc` | Motor       | It turns         |
| ------ | -------- | --------------- | ------------ | ----------- | ---------------- |
| 1      | TIM3 CH1 | PA6 (AF2)       | 6            | Rear right  | Counterclockwise |
| 2      | TIM3 CH2 | PA7 (AF2)       | 5            | Front right | Clockwise        |
| 3      | TIM3 CH3 | PB0 (AF2)       | 4            | Rear left   | Clockwise        |
| 4      | TIM3 CH4 | PB1 (AF2)       | 3            | Front left  | Counterclockwise |

DMA 1 stream 7, by its channel 5, takes the request of TIM3 CH3: table 1 of
[AN4031](https://www.st.com/resource/en/application_note/dm00046011-using-the-stm32f2-stm32f4-and-stm32f7-series-dma-controller-stmicroelectronics.pdf)
of ST, which gives it for the STM32F427 and the STM32F429.

The control is told this way by a
[setting](../architecture/components/motor.md#the-place-of-each-motor).

On a 4S battery, with no propeller, each motor starts at a command of about 0.02. When no
frame comes any more, the ESC stops the motor by itself, at once to the eye, after 2 s of
running.

TBD, blocked by a measurement on the bench:

- the lowest command at which each motor starts, and holds, on the 6S battery;
- how long the ESC takes to stop a motor that has run for more than 5 s. Its manual gives
  320 ms, but 30 ms in the first 5 s of running since the revision 32.10 of the firmware:
  that of the ESC is not known.

## RC receiver and FPV radio

The receiver outputs iBUS on a UART, once set to it, as its manual says.
It is wired to `uart4` ([wiring](#wiring)), and read by
[rc](../architecture/components/rc.md), which only listens to it. Sources:
its [datasheet](https://evelta.com/content/datasheets/450-FS-A8S.pdf).

The radio, over USB, is a standard HID joystick with 6 axes and 10 buttons,
named `Flysky BG-i6S emulator`. Each axis is declared from 0 to 254, and goes
from 21 to 232 only, or close to it. Measured with `rc-usb-check`
([tests](../process/tests.md#manual-tests)), on 2026-12-24 and 2026-12-28, each
end being the farthest value seen:

| Moved       | Input    | Raw values                                                                |
| ----------- | -------- | ------------------------------------------------------------------------- |
| Roll stick  | `ABS_X`  | About 127 at rest, 22 to the left, 232 to the right.                      |
| Pitch stick | `ABS_Y`  | About 127 at rest, 21 back, 230 forward.                                  |
| Throttle    | `ABS_Z`  | 21 stick down, 232 stick up.                                              |
| Yaw stick   | `ABS_RX` | About 127 at rest, 27 to the left, 230 to the right.                      |
| Switch A    | `ABS_RY` | 21 off, 232 on; button `0x120` pressed off.                               |
| Switch B    | `ABS_RZ` | 21, 127 in the middle, 232; button `0x122` pressed at 21, `0x121` at 232. |

It makes 10 USB transfers a second, its sticks still or not, 98 to 106 ms apart, so
its sticks are read no more often. Switched off with its cable plugged in, it makes
none, or one, while Linux keeps its device for about 4 s more. Switched on again, it
sends nothing for about 5 s after its device came back. Measured on 2026-12-26, with
the count that Linux keeps in the file `urbnum` of the device, in `/sys`.

Sources: its
[manual](https://www.rccorner.ae/media/descriptions/20151222032156FS-i6S-User-Manual.pdf).

The settings of the radio and of the receiver that `rc` expects:

- the receiver bound to the radio, its output set to iBUS;
- the channels in the order `rc` reads them, the order of FlySky by
  default, and the arm switch, switch A, on the channel `rc` reads it
  ([rc](../architecture/components/rc.md#the-scaling));
- each stick going the way `rc` expects
  ([rc](../architecture/components/rc.md#what-it-gives)): a stick that goes
  the wrong way is reversed on the radio, not in the software. On the
  FS-i6S, the roll and the yaw, channels 1 and 4, are reversed;
- the failsafe off on every channel, so that the receiver falls silent when
  the radio is off, which `rc` sees as a loss of the link.

## Gamepad

An Xbox Series gamepad, plugged into the laptop by USB, flies a simulated drone in the place of
the radio. Linux reads it with its driver `xpad`, and names it
`Microsoft Xbox Series S|X Controller`, `045e:0b12`. Each stick is declared from -32768 to 32767,
each trigger from 0 to 1023. What [rc](../architecture/components/rc.md#the-usb-radio) reads of it:

| Moved                    | Input    | Raw values                                             |
| ------------------------ | -------- | ------------------------------------------------------ |
| Right stick, to the side | `ABS_RX` | -1701 to 1955 at rest, more to the right.              |
| Right stick, up and down | `ABS_RY` | -1462 to 1484 at rest, less when it is pushed forward. |
| Right trigger            | `ABS_RZ` | 0 released, 1023 pressed.                              |
| Left stick, to the side  | `ABS_X`  | -882 to 645 at rest, more to the right.                |
| Left stick, up and down  | `ABS_Y`  | -1372 to 1859 at rest. Not read by `rc`.               |
| LB, on the left          | `BTN_TL` | Button `0x136`, pressed or not.                        |
| Y                        | `BTN_Y`  | Button `0x134`, pressed or not.                        |

Measured on 2026-12-28 with `rc-usb-check` ([tests](../process/tests.md#manual-tests)): the sticks
that `rc` reads and the right trigger reach the two ends of their range. A stick let go does not
come back to the same place each time, nor to 0: the values at rest are the farthest ones seen over
the test, each stick released several times. Still, the gamepad made 1 USB transfer in 25 s, seen the
same day, with the count that Linux keeps in the file `urbnum` of the device.

An Xbox 360 gamepad has triggers from 0 to 255: `rc` refuses it.

## Laptop

Runs the software of the ground and the simulation. Nothing specific to
program or debug it.

## Wiring

What goes on which connector of the flight controller board. The pins of
each connector are in the description of its schematic.

| Hardware           | Connector                                                |
| ------------------ | -------------------------------------------------------- |
| ESC, motor signals | `esc`, the four [outputs](#esc) of TIM3                  |
| ESC, telemetry     | `esc`, USART2, the telemetry line of the ESC on PA3      |
| GY-86 board        | `sensor_board`, its I2C pins                             |
| GY-86 board, INTA  | `sensor_board`, pin 2, `MPU_CS`, PA15                    |
| Barometer          | `sensor_board`, its I2C pins                             |
| GPS                | `GPS?`                                                   |
| Wi-Fi module       | `uart1`, USART1, crossed with `UART_NUM_1` of the module |
| RC receiver        | `uart4`, UART4, its iBUS output on PA1                   |

The UARTs of the Wi-Fi module and of the board are crossed, the TX of each
on the RX of the other: PB6 goes to GPIO3, GPIO4 to PB7. The grounds are
joined.

|            | Flight controller board | Wi-Fi module |
| ---------- | ----------------------- | ------------ |
| Peripheral | USART1                  | `UART_NUM_1` |
| TX         | PB6 (AF7)               | GPIO4        |
| RX         | PB7 (AF7)               | GPIO3        |

The 5 V of the board comes from a buck converter fed by the battery. It is
on no PCB: it is wired loose between the ESC and the pin 1 of `power_board`, `5Vin`. The
battery that feeds the board powers the ESC too.

On the bench, with no battery, a USB port feeds the board alone: its 5 V comes in
by the `+5` pin of a UART connector. The board then runs while the ESC is not powered.

The USB may go on feeding the board once the battery powers the ESC, and the buck converter
with it. The `+5` pins come after the diode D1 of `5Vin`, so the USB does not feed the
converter; and the converter gives no more than 5 V, so it does not feed the USB.
