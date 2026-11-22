# JoAT SDR Antenna Analyzer for the NanoVNA-H

Replacement firmware that turns the NanoVNA-H (hardware v3.6 / v3.7, 2.8" screen) into a simple antenna analyzer:
band pads, SWR and Smith charts, and open/short/load calibration saved per band.

The measurement core is [NanoVNA-D](https://github.com/DiSlord/NanoVNA-D) 1.2.52 by DiSlord, based on NanoVNA by edy555.
This folder holds only the JoAT changes on top of it:

| Path | What it is |
|---|---|
| `patches/joat-sdr.patch` | Changes to NanoVNA-D's `Makefile`, `main.c` and the ChibiOS Cortex-M0 start-up file |
| `src/` | The JoAT user interface (`joat_ui.c`, `joat_glue.c`, `joat_h.h`, `joat_logo.c`) and the release notes |
| `setup.sh` | Clones NanoVNA-D at commit `794c04b` and applies the above into `./jsdr` |
| `sim/host_h.c` | Desktop simulator of the user interface |
| `toolchain/` | Optional clang/lld front end and a minimal C library, used for the official builds |

## Building

    ./setup.sh
    cd jsdr
    make

`make` uses the `arm-none-eabi-gcc` toolchain described in NanoVNA-D's README. The official 1.0 binary was built with
clang and lld through `toolchain/arm-none-eabi-gcc` (set `TC` to a folder with `libc_m0.a`, built from
`toolchain/libc_m0.c`, the compiler-rt builtins for thumbv6m as `libclang_rt_m0.a`, and the matching `include/`).

Install, first start and band list: see `src/README-JOAT.txt`. Releases and downloads: [j0at.com/firmware](https://j0at.com/firmware/).

## License

GPL-3.0-or-later, the same as NanoVNA-D. Independent project, not made or supported by the NanoVNA makers.
