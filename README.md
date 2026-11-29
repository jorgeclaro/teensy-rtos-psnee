# Teensy RTOS PsNee

Open source stealth modchip for the Sony Playstation 1 based on [freeRTOS](https://www.freertos.org) running on Teensy 3.6; 4.0 and 4.1 boards. Tested with Teensy 4.0.

Includes PSOne PAL BIOS Patch

![teensy-psone](./images/teensy-psone.jpg)

## Dependencies

- [FreeRTOS Port for Teensy 3.5, 3.6, 4.0, 4.1](https://github.com/tsandmann/freertos-teensy)
- [Teensy: development platform for PlatformIO](https://github.com/tsandmann/platform-teensy.git)

## Hardware

- [Teensy 3.6](https://www.pjrc.com/store/teensy36.html)
- [Teensy 4.0](https://www.pjrc.com/store/teensy40.html)
- [Teensy 4.1](https://www.pjrc.com/store/teensy41.html)

## Installation

- [PsNee Installation Guide](./images/PsNee-modchip-installation-guide.pdf)

## Region

The firmware injects the PAL (SCEE) code by default. To use another region, add one flag to `build_flags` of your environment in `platformio.ini`:

| Flag | Region |
| --- | --- |
| *(none)* | PAL (SCEE) |
| `-DSCEX_NTSC_U` | NTSC-U (SCEA) |
| `-DSCEX_NTSC_J` | NTSC-J (SCEI) |
| `-DSCEX_UNIVERSAL` | all three, one after the other |

For example: `build_flags = -Wformat=1 -DUSB_SERIAL -DTEENSY_OPT_FASTER_LTO -DSCEX_UNIVERSAL`

Universal mode takes longer than a single region, because it injects each region in turn.

The region only sets which code is injected. It does not convert the video signal between PAL and NTSC.

## References

- [PsNee](https://github.com/kalymos/PsNee)
- [PsNee ESP32](https://github.com/chriz2600/PsNee-ESP32)

