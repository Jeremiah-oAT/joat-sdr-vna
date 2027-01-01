# JoAT SDR firmware for vector network analyzers

Open-source replacement firmware that turns small VNAs into simple antenna analyzers: pick a band, calibrate once,
read SWR and impedance. Downloads and documentation: **[j0at.com/firmware](https://j0at.com/firmware/)**.

| Folder | Unit | Latest | Notes |
|---|---|---|---|
| [`nanovna-f-v3/`](nanovna-f-v3/) | NanoVNA-F V3 (Sysjoint) | 1.8 | Written from scratch. Band presets, cable tester, waterfall and drone scan, nearby-signal scan with fox hunt meter, signal generator, live screen view over USB, every stock screen variant |
| [`nanovna-h/`](nanovna-h/) | NanoVNA-H v3.6 / v3.7 | 1.0 | Built on DiSlord's NanoVNA-D; JoAT user interface on top |
| [`vna6/`](vna6/) | HTOOL VNA6 (board `11/29`) | 0.4.1 beta | Written from scratch, same menus as the F V3. 25-5950 MHz sweep, SIGINT and fox hunt, updates over a USB drive. **Flash at your own risk: installing it erases HTOOL's firmware for good. Read the folder's README first.** |

Releases are tagged per unit: `nanovna-f-v3-v1.8`, `nanovna-h-v1.0`, `vna6-v0.4.1` and so on. Each folder's README says how to build it.

## Credits

- NanoVNA-H: [NanoVNA-D](https://github.com/DiSlord/NanoVNA-D) by DiSlord, based on NanoVNA by edy555.
- NanoVNA-F V3 OTM8009A screen support: [pumatrax](https://github.com/pumatrax/joat-nanovna-f-v3), with the register table from
  HamRadioDude's [NanoVNA-DipStick](https://github.com/HamRadioDude/NanoVNA-DipStick/tree/fv3-0.2).

## License

GPL-3.0-or-later (see [LICENSE](LICENSE)). Independent project, not made or supported by the analyzer makers.
Use at your own risk.
