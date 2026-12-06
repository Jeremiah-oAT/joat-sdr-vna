# JoAT SDR Antenna Analyzer firmware for the NanoVNA-F V3

Version 1.3. A replacement firmware that turns the NanoVNA-F V3 into a simple antenna analyzer:
pick a band, calibrate once, read SWR and impedance. Version 1.3 adds waterfall views, a receive-only drone scan
and faster sweeps.

**Tested on:** NanoVNA-F V3, hardware Rev.D (LMX2572 synthesizers), stock firmware 0.6.0.
**Checked on that unit:** HF (160 m, 20 m, 15 m), 2 m, 315 MHz, 70 cm, 915 MHz, 2.4 GHz, 5.8 GHz and the three
RFID / NFC bands calibrate correctly (VHF, UHF and both Meshtastic plans since 1.1) (a 50 ohm load reads SWR 1.0 afterwards). On a 70 cm antenna, readings were
within about 0.15 SWR of the stock firmware. In 1.3, FAST and NORMAL sweeps gave the same readings on 2 m,
2.4 GHz and 5.8 GHz, and drone scan picked up a Remote ID beacon (Wi-Fi channel 6 and the Bluetooth advertising
channels) on 2.4 GHz.
**Not tested:** units with MAX2870 synthesizers (the code is there but has never run on one). ADS-B, 23 cm and
GPS L1 have not been opened on hardware; they sit between bands that work.
**Limits:** above about 3 GHz, and on the LF RFID band (100-150 kHz, below the analyzer's rated 1 MHz), use the
readings for tuning rather than as precise measurements.
This is not made or supported by the NanoVNA-F manufacturer. Use at your own risk.

## What it does

- Two pages of band pads: the popular bands on page 1 (2 m, 70 cm, VHF, UHF, 20 m, Meshtastic, GMRS/FRS, 315 and 433 MHz,
  RFID / NFC, Wi-Fi, GPS, ADS-B, airband, marine, CB) and the other HF bands plus 23 cm on page 2, plus a custom frequency range
- US and EU band edges (Menu > Region). The Meshtastic pad offers MESH US (902-928 MHz) and MESH EU (863-870 MHz)
  side by side whatever the region, each with its own calibration
- SWR chart or Smith chart per band, with selectable scale
- Open / short / load calibration per band, saved in the unit (survives power-off and firmware updates)
- Sweep margin beyond the band edges (normal or wide) so an off-tune antenna is still visible, with a
  below-band / in-band / above-band hint
- Movable marker showing frequency, SWR and impedance: tap the chart to place it, then step it with the left/right buttons
- Waterfall (1.3): VIEW steps through SWR, Smith, SPLIT (SWR chart over a waterfall) and full-screen WATERFALL.
  Each sweep adds a row, 64 sweeps are kept, colour follows SCALE. Tap the waterfall to put the marker on that
  frequency and sweep: the readout shows the SWR then and how many sweeps ago
- Drone scan (1.3, home page 2): receive only, nothing is transmitted. An antenna on port 2 feeds the receiver,
  which steps across 5.8 GHz FPV, 2.4 GHz, 1.2 GHz FPV or 900 MHz and shows the level above the noise floor, with
  analog FPV channel names, peak hold, an alert threshold and its own waterfall (VIEW: split / waterfall / bars).
  It shows RF energy only; it cannot identify a drone or decode Remote ID
- Sweep speed (1.3): Menu > SWEEP is FAST (about 0.5 s per sweep), NORMAL (about 0.9 s), AVERAGE 2X or 4X. The
  band screen shows the sweep time
- Brightness, battery level, touch calibration

Not included, on purpose: S21 / transmission measurements, TDR, extra trace formats, the PC serial console.

## Installing

1. Switch the unit off. Hold the **middle button** and switch it on. It shows the bootloader screen.
2. Connect USB. A 16 MB drive called `NO NAME` appears.
3. Copy the firmware file to that drive **named exactly `update.bin`**
   (on macOS check it was not renamed `update 2.bin`).
4. Eject the drive and power-cycle the unit.

## Going back to stock

Same steps with the manufacturer's `update.bin` (stock 0.6.0 was used during development).
The bootloader is never modified. Stock's own calibration files on the drive are not touched.

## Using it

1. Tap a band. Until it is calibrated the screen says NOT CALIBRATED and shows the raw trace only.
2. Tap **CALIBRATE** and fit the open, short and load when asked - at the end of whatever cable or adapter you
   will measure through.
3. Tap **SAVE** to keep the calibration. Tapping SAVE twice on an already-saved band clears it.
4. Connect the antenna. Read BEST SWR, the centre-of-band SWR and impedance, and the hint.

A calibration belongs to its sweep range: changing Region or Margin hides the calibrations made for the other
setting and brings them back when you switch back.

The battery percentage is worked out from the cell voltage with the same table stock uses. It reads high while
the unit is charging (stock does too).

## Building

No vendor SDK or C library is needed. With clang, lld and llvm-objcopy:

    CF="--target=thumbv7em-none-eabihf -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -O2 -ffreestanding
        -fno-math-errno -nostdlib -ffunction-sections -fdata-sections"
    for f in board gfx ui logo lcd_init_tab lmx_init_tab startup main touch rf rx store; do clang $CF -c $f.c; done
    ld.lld -T link.ld --gc-sections *.o -o fw.elf
    llvm-objcopy -O binary fw.elf update.bin

`host.c` builds a desktop simulator of the user interface (`clang -DHOST gfx.c ui.c logo.c lcd_init_tab.c host.c -lm`)
that writes each screen as an image.

## How it sits in the unit

The image loads at 0x08010000; the bootloader below it is untouched. Settings and calibrations are kept in the
MCU's own flash at 0x08070000-0x0807FFFF, which the stock firmware does not use.
