# Teensy RTOS PsNee

Open source stealth modchip for the Sony Playstation 1 based on [freeRTOS](https://www.freertos.org) running on Teensy 4.0 and 4.1 boards. Tested with Teensy 4.0.

Includes PSOne PAL BIOS Patch

![teensy-psone](./images/teensy-psone.jpg)

## Dependencies

- [FreeRTOS Port for Teensy](https://github.com/tsandmann/freertos-teensy)
- [Teensy: development platform for PlatformIO](https://github.com/tsandmann/platform-teensy.git)

## Hardware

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

## Injection trigger

By default the firmware injects at the first good SUBQ packet and repeats until 5 s after the last good one.

With `-DSCEX_HIT_COUNTER` it works as [PsNee](https://github.com/kalymos/PsNee) does: good packets add 1 to a counter and other packets subtract 1. At 10 the firmware injects once. Then the counter restarts at 5, so the next injection needs 5 more good packets. The numbers are `SCEX_HIT_TRIGGER` and `SCEX_HIT_GAP` in `src/main.cpp`. This mode is opt-in and not verified on hardware yet.

## BIOS patch

The PAL BIOS patch has two methods:

- **Timed** (default): waits for a pulse on BIOS A18, then uses fixed delays.
- **AX pulse counting**: the method of [PsNee](https://github.com/kalymos/PsNee). It waits for silent windows on AX, counts AX pulses, and forces DX for a very short time on the last pulse. It uses other BIOS pins than the timed method. Add `-DBIOS_PATCH_AX_COUNT` and one model flag to `build_flags` in `platformio.ini`.

| Model flag | Console |
| --- | --- |
| `-DSCPH_102` (default) | PSone, PAL |
| `-DSCPH_100` | PSone, NTSC-J |
| `-DSCPH_7000_7500_9000` | SCPH-7000, 7500, 9000 |
| `-DSCPH_3500_5000_5500` | SCPH-3500, 5000, 5500 |
| `-DSCPH_3000` | SCPH-3000 |
| `-DSCPH_1000` | SCPH-1000 |

Pins: on the Teensy, pin 4 is AX, pin 5 is DX, and pin 10 is AY (SCPH-3000 and SCPH-1000 only). These go to other BIOS pins than A18 and D2 of the timed method. For the 32-pin BIOS V4.0 to V4.5 (SCPH-7000 to SCPH-102) the PsNee diagram shows AX on BIOS pin 5 and DX on BIOS pin 13. Check the diagram for your BIOS chip in the [PsNee wiki](https://github.com/kalymos/PsNee/wiki) before wiring.

The numbers for each model come from PsNee, where the delays are cycles of a 16 MHz AVR. They are converted to the Teensy clock. PsNee's delay starts when its interrupt routine is entered, so this code adds an estimate of that entry time (`BIOS_ISR_OVERHEAD_CYCLES`, 20 AVR cycles). That estimate may need tuning on a real console.

This method is not verified on hardware. `-DBIOS_PATCH_TRACE` is a read-only helper: it records the AX edges from boot for 2.5 s and prints the quiet gaps and pulse bursts, to check the wiring and tune the timing. The disc may not boot while it records.

## References

- [PsNee](https://github.com/kalymos/PsNee)
- [PsNee ESP32](https://github.com/chriz2600/PsNee-ESP32)

