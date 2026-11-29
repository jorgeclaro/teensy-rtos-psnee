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

