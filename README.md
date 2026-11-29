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

## Wiring diagrams

Images from [PsNee](https://github.com/kalymos/PsNee/tree/master/images) (Unlicense). The PsNee wiki has diagrams for other boards: [PsNee wiki](https://github.com/kalymos/PsNee/wiki).

- [PSone, PM-41 board](./images/PM-41-wiring.png)
- [PSone, PM-41 (2) board](./images/PM-41-2-wiring.png)
- [BIOS pinout, 32-pin](./images/BIOS-32pin-pinout.png)
- [BIOS pinout, 40-pin](./images/BIOS-40pin-pinout.png)

Older boards, PU-7 to PU-20 (the "Oldcrow" mode of this firmware, where WFCK is a steady gate and not a clock):

- [PU-7](./images/PU-7-wiring.png): all SCPH-1000, and some early SCPH-1001, 1002, 3000, 3500
- [PU-8, early](./images/PU-8-early-wiring.png) and [PU-8, late](./images/PU-8-late-wiring.png): most SCPH-1001, 1002, 3000, 3500, and all SCPH-5000 (the PsNee wiki shows how to tell early from late)
- [PU-16](./images/PU-16-wiring.png): SCPH-5903
- [PU-18](./images/PU-18-wiring.png): SCPH-5001, 5500 to 5503, 5552, and some early SCPH-7000 to 7003 and 7501
- [PU-20](./images/PU-20-wiring.png): most SCPH-7000 to 7003

The points SQCK, SUBQ, WFCK, DATA, VCC and GND in the board images are the same for both BIOS patch methods. On the Teensy, SQCK is pin 6, SUBQ is pin 7, DATA is pin 8 and WFCK is pin 9.

The BIOS points are different for the two BIOS patch methods:

| Method | BIOS points | Teensy pins | 32-pin BIOS |
| --- | --- | --- | --- |
| Timed (default) | A18 and D2 | 4 and 5 | pin 31 and pin 15 |
| AX pulse counting (the newer PsNee method, not in this firmware by default) | AX and DX | 4 and 5 | pin 5 and pin 13 for the BIOS V4.0 to V4.5 |

The board images show the AX and DX points. For the timed method use A18 and D2 instead, which are not marked in them.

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

