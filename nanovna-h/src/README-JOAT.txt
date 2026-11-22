JoAT SDR Antenna Analyzer - NanoVNA-H - version 1.0 (2026-11-22)
=================================================================

Replacement firmware that turns the NanoVNA-H (hardware v3.6 / v3.7, 2.8" screen) into a simple
antenna analyzer: band pads, SWR and Smith charts, open/short/load calibration saved per band.

Free software under the GNU GPL v3. The measurement core is NanoVNA-D 1.2.52 by DiSlord
(github.com/DiSlord/NanoVNA-D), based on NanoVNA by edy555. Source: joat-sdr-nanovna-h-v1.0-source.zip.
Independent project, not made or supported by the NanoVNA makers. Use at your own risk.

FILE
  joat-sdr-nanovna-h-v1.0.bin  (flash at 0x08000000 with dfu-util)

INSTALL (macOS / Linux, dfu-util)
  1. Put the unit in DFU mode:
       - from stock / NanoVNA-D firmware: CONFIG > DFU
       - from JoAT firmware: MENU > FIRMWARE UPDATE MODE
       - always works: bridge the BOOT0 pads (P1) while switching on, then remove the bridge.
         The screen stays white or black; that is normal.
     Check with:  dfu-util -l   (look for [0483:df11])
  2. Optional backup of the current firmware:
       dfu-util -d 0483:df11 -a 0 -s 0x08000000:131072 -U nanovna-h-backup.bin
  3. Flash:
       dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D joat-sdr-nanovna-h-v1.0.bin
  4. If it stops at "Transitioning to dfuMANIFEST state", press Ctrl+C and switch the unit off and on.
  Windows: use STM32CubeProgrammer (USB / DFU) or dfu-util with the same addresses.
  Going back: flash nanovna-h-backup.bin or any NanoVNA-D / stock H .bin the same way.

FIRST START
  The first boot selects the MS5351 clock-chip profile, which v3.6 / v3.7 boards use.
  Older v3.3-and-earlier boards with an SI5351: MENU > CLOCK CHIP > SI5351.
  If a band above 300 MHz looks noisy or jumps, try the other CLOCK CHIP settings and recalibrate.

BANDS
  Page 1: 2M, 70CM, VHF, UHF, MESHTASTIC (US / EU), GMRS/FRS (EU: PMR446), 315 MHz, ISM 433, 20M
  Page 2: RFID / NFC (LF, NFC/HF, UHF), AIRBAND, MARINE, CB 11M, 10M, 6M, ADS-B, 23CM, 40M
  Page 3: 160M, 80M, 60M, 30M, 17M, 15M, 12M
  Plus CUSTOM (any range from 0.001 to 2700 MHz).
  Not included (beyond what the H can measure well): GPS and Wi-Fi.
  Above 900 MHz (Mesh US, UHF RFID, ADS-B, 23CM) the H works on harmonics: readings are less accurate.

USING IT
  Jog left/right moves the yellow focus, push selects; touch works everywhere.
  Band screen: VIEW (SWR / Smith), SCALE, MARKER (off / move with jog / hold), CALIBRATE (open, short,
  load), SAVE (press again on a saved band to clear it), BACK. Tap the chart to place the marker.
  Each band, and each Meshtastic and RFID choice, keeps its own saved calibration.
  The hint under the readout says IN BAND, or which way to change the antenna length.

NOTES
  - Saved calibrations use the flash area of the stock NanoVNA-D save slots; stock save slots are
    overwritten when you save here. Touch calibration and settings are kept.
  - Changing REGION, MARGIN or CLOCK CHIP: recalibrate the bands you use.
  - The NanoVNA-D USB console still works (e.g. NanoVNA-Saver).
