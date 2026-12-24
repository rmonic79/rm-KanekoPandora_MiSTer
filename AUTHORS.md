# Authors and Credits

## rmKanekoPandora_MiSTer core

**Author**: Umberto Parisi ([rmonic79](https://github.com/rmonic79))

The original RTL source files for the Kaneko-specific logic (under `rtl/kaneko/`: top level, PANDORA sprite
generator, tilemaps, CALC1 protection, SDRAM ports, audio mixer), the pause overlay (`rtl/common/pause_*.sv`) and
the savestate glue (`rtl/ss/ss_chip_slave.sv`, `ss_ddr_gate.sv`, `raiden_ss_manager.sv`) are copyright Umberto
Parisi and distributed under GNU GPL v3 or later. The project wrapper `Template.sv` is by Umberto Parisi, derived
from the MiSTer core template by Sorgelig (MiSTer-devel).

## Own components

The processors, the microcontroller, the sound chips, the SDRAM controller and the RAM are separate projects by
the same author. Each one has its own repository, with its documentation and test benches.

| Component | Folder | Repository |
|-----------|--------|------------|
| **rmZ80** — Z80 core (the three CPUs) | `rtl/rmZ80/` | [rmonic79/rmZ80](https://github.com/rmonic79/rmZ80) |
| **rm8051** — 80C51 microcontroller (Kaneko BEAST and MERMAID) | `rtl/rm8051/` | [rmonic79/rm8051](https://github.com/rmonic79/rm8051) |
| **rmYM2203** — YM2203 FM synthesizer | `rtl/rmYM2203/` | [rmonic79/rmYamahaFM](https://github.com/rmonic79/rmYamahaFM) |
| **rmYM2149** — SSG (PSG) of the YM2203, with the DC-removal filter `rmYM2149_dcrm` | `rtl/rmYM2203/` | [rmonic79/rmYamahaSSG_PSG](https://github.com/rmonic79/rmYamahaSSG_PSG) |
| **rmMSM6295** — OKI MSM6295 ADPCM | `rtl/rmOKIADPCM/` | [rmonic79/rmOKI_MSM_ADPCM](https://github.com/rmonic79/rmOKI_MSM_ADPCM) |
| **rmSdram** — SDRAM controller | `rtl/rmSdram/` | [rmonic79/rmSdram_MiSTer](https://github.com/rmonic79/rmSdram_MiSTer) |
| **rmRam** — dual-port block RAM | `rtl/rmRam/` | [rmonic79/rmRam](https://github.com/rmonic79/rmRam) |

## Third-party components

This core builds on top of excellent open-source projects. All third-party sources retain their original
copyright and license. The core as a whole is distributed under **GNU GPL v3 or later**.

| Component | Author | Project | License |
|-----------|--------|---------|---------|
| **Savestate infrastructure** — ssbus, memory_stream, save state adaptors (`rtl/ss/savestate.sv`, `savestate_ram.sv`, `savestate_ui.sv`, `memory_stream.sv`, `raiden_ddr_if.sv`; adapted by Umberto Parisi) | Martin Donlon ([wickerwaka](https://github.com/wickerwaka)) | [wickerwaka/Arcade-TaitoF2_MiSTer](https://github.com/wickerwaka/Arcade-TaitoF2_MiSTer) | GPL-3 |
| **DDR3 adapter** — `rtl/common/ddram_4port.sv` (multi-port version by Umberto Parisi) | Sorgelig | [MiSTer-devel](https://github.com/MiSTer-devel) | GPL-3 |
| **sys/ framework** — MiSTer HPS/IO, OSD, video scaler, audio | Sorgelig (Alexey Melnikov) / MiSTer-devel, with files by Till Harbaum, Ludvig Strigeus, TEMLIB (`ascal.vhd`), Ultra-Embedded (`spdif.v`), bellwood420, Kitrinx, Grabulosaure, Mike Simone; Intel/Altera generated PLL files | [MiSTer-devel/Main_MiSTer](https://github.com/MiSTer-devel/Main_MiSTer) | per file: GPL-2.0-or-later, GPL-3.0-or-later, LGPL-3.0-or-later (`sd_card.sv`), TEMLIB free-use notice (`ascal.vhd`), Intel license (`pll_cfg/`) |

## Contributors

- **Andrea Bogazzi** ([@asturur](https://github.com/asturur)) — help with the CRT Adjust implementation.

## Reference

- **Kaneko arcade hardware** — *DJ Boy* (Kaneko, 1989), *Heavy Unit* (Kaneko / Taito, 1988), *Air Buster:
  Trouble Specialty Raid Unit* (Kaneko, 1990, Namco license). This FPGA core is a reimplementation from hardware
  documentation, MAME source code and observation of real hardware behavior. ROMs are **not** included and must be
  provided by the user.
- **MAME project** — invaluable reference for memory maps, timing, the PANDORA sprite chip and driver behavior.
  [mamedev/mame](https://github.com/mamedev/mame)
