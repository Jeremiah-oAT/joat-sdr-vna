# JoAT SDR for the HTOOL VNA6 (beta)

> [!CAUTION]
> **FLASH AT YOUR OWN RISK. READ ALL OF THIS FIRST.**
>
> - A factory VNA6 is read-protected. Removing the protection **erases HTOOL's firmware for good**. There is no known
>   backup of it and no known way back.
> - Any factory calibration kept in the main chip is erased with it. You need open, short and load pieces and a cable.
> - This is beta firmware, tested on **one** VNA6: green board marked `VNA6 11/29`, STM32H743VIT6. Other board versions
>   may be wired differently.
> - Independent project, not made or supported by HTOOL. No warranty of any kind.

Replacement firmware written from scratch. Contains no HTOOL code.

## What it does

- Same menus as JoAT SDR for the NanoVNA-F V3: band pads, custom range, US / EU band edges
- Sweep 25 to 5950 MHz as SWR, Smith chart, both, waterfall, or levels (reflection and TX to RX), with a marker
- 25 bands from CB and 10 m to Wi-Fi and FPV 5.8, plus a custom range
- Open / short / load / cable calibration, saved for each band. A band without its own uses the FULL one
- SIGINT: receive-only scan with a list of the strongest signals, and a fox hunt meter
- Firmware updates by dropping a file on a USB drive
- Works with the four buttons, top to bottom: BACK, LEFT, OK, RIGHT. **Touch does not work yet.**

**Opening a band starts the sweep, and it transmits** from the TX connector at the synthesizer's lowest power setting. Use a
cable, a load or an antenna you may transmit on. BACK stops it. SIGINT and fox hunt keep the sender off.

## Updating a VNA6 that already runs JoAT SDR (v0.3.47 or newer)

1. MENU > USB UPDATE > YES (v0.3: TOOLS > USB UPDATE), or hold the **top** button while switching on.
2. A drive named `VNA6` appears. Copy the `.bin` onto it. The unit checks the file, installs it and restarts.

Holding the **bottom** button while switching on starts the chip's own USB loader (DFU) instead, for the
[web flasher](https://j0at.com/firmware/vna6-flasher/) or STM32CubeProgrammer. The start address is `0x08000000`.

## First install

See [j0at.com/firmware/vna6](https://j0at.com/firmware/vna6/#first). Never choose RDP Level 2: that locks the chip
permanently.

Holding the second button while switching on a factory VNA6 opens HTOOL's own loader (`loader vna6-v1.0.6 ready` on the
tested unit). It is not used to install JoAT SDR, and it is erased together with the factory firmware.

## Building

Needs LLVM `clang`, `ld.lld` and Python 3:

    sh build.sh

This makes `JoAT_VNA6_v0.4.1.bin`. Built with clang 18.1.3, the release has SHA-256
`24ff45c444945ea47349d15f3858245a6f13e50de7c29b8654e0290196bcac5b`.

| Path | What it is |
|---|---|
| `vna.c` | Measuring one frequency, buttons |
| `ui.c`, `sigint.inc`, `draw.c` | Menus, charts, calibration, SIGINT and fox hunt |
| `synth.c`, `rfsw.c`, `adc.c` | Synthesizers, signal path switches, receiver |
| `lcd.c`, `fmc.c`, `screen.c` | Display |
| `usb.c`, `protocol.c` | USB serial port |
| `store.c` | Saved calibrations and settings (0x08100000 to 0x081BFFFF) |
| `updater/` | The first 128 KB: the USB drive and the file check |
| `pack.py` | Joins updater and firmware into one file with a check value |

## License

GPL-3.0-or-later, see [LICENSE](../LICENSE).
