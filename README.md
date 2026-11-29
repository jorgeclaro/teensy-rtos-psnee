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

By default the firmware injects all three regions (SCEE, SCEA and SCEI), one after the other. To inject one region only, add one flag to `build_flags` of your environment in `platformio.ini`:

| Flag | Region |
| --- | --- |
| *(none)* | universal: all three, one after the other |
| `-DSCEX_PAL` | PAL (SCEE) |
| `-DSCEX_NTSC_U` | NTSC-U (SCEA) |
| `-DSCEX_NTSC_J` | NTSC-J (SCEI) |

For example: `build_flags = -Wformat=1 -DUSB_SERIAL -DTEENSY_OPT_FASTER_LTO -DSCEX_PAL`

Universal mode takes longer than a single region, because it injects each region in turn.

The region only sets which code is injected. It does not convert the video signal between PAL and NTSC.

## References

- [PsNee](https://github.com/kalymos/PsNee)
- [PsNee ESP32](https://github.com/chriz2600/PsNee-ESP32)

