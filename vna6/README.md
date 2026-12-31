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

- Live sweep 25 to 5950 MHz: levels (reflection and TX to RX), SWR and Smith chart, with a marker
- Bands: full, 100-3000, VHF low, 2 m, 70 cm, LoRa 915, ADS-B, 23 cm, GPS, Wi-Fi 2.4, Wi-Fi 5, FPV 5.8
- Open / short / load / cable calibration, saved in the unit
- SIGINT: receive-only scan with a list of the strongest signals, and a fox hunt meter
- Firmware updates by dropping a file on a USB drive
- Works with the four buttons. **Touch does not work yet.**

The sweep transmits from the TX connector, at the synthesizer's lowest power setting. Use a cable, a load or an antenna
you may transmit on, and press STOP when you are done. SIGINT and fox hunt keep the sender off.

## Updating a VNA6 that already runs JoAT SDR (v0.3.47 or newer)

1. TOOLS > USB UPDATE > YES, or hold the **top** button while switching on.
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

This makes `JoAT_VNA6_v0.3.54.bin`. Built with clang 18.1.3, the release has SHA-256
`9e312ad04f472683b2a01de12aba0690876d00204a7138e8448647644ee1ed8f`.

| Path | What it is |
|---|---|
| `vna.c`, `sigint.inc` | Sweep, calibration, screens, SIGINT and fox hunt |
| `synth.c`, `rfsw.c`, `adc.c` | Synthesizers, signal path switches, receiver |
| `lcd.c`, `fmc.c`, `screen.c` | Display |
| `usb.c`, `protocol.c` | USB serial port |
| `store.c` | Saved calibration (0x081E0000) |
| `updater/` | The first 128 KB: the USB drive and the file check |
| `pack.py` | Joins updater and firmware into one file with a check value |

## License

GPL-3.0-or-later, see [LICENSE](../LICENSE).
