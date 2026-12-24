# rmKanekoPandora_MiSTer

FPGA core for the Kaneko three-Z80 boards with the **PANDORA** sprite generator,
targeting the [MiSTer FPGA](https://github.com/MiSTer-devel) platform (Terasic DE10-Nano).

One core, three games — the game is selected by the MRA:

| Game | Year | Sets (MRA) |
|------|------|------------|
| **DJ Boy** | 1989 | World; alternatives: US set 1, US set 2, Japan set 1, Japan set 2 |
| **Heavy Unit** | 1988 | World; alternatives: US, Japan newer, Japan older, Japan alternate ROM format |
| **Air Buster: Trouble Specialty Raid Unit** | 1990 | World; alternatives: Japan, bootleg |

The hardware is reimplemented in SystemVerilog from the MAME references
(`kaneko/djboy.cpp`, `kaneko/hvyunit.cpp`, `kaneko/airbustr.cpp`, `kaneko/kan_pand.cpp`)
and from observation of real PCB behavior.

## Status

**Version 1.0**. All three games are playable. Feedback is welcome.

- Three Z80 CPUs on **rmZ80**, the author's own Z80 core
- Protection microcontroller on **rm8051**, the author's own 80C51 core, cycle accurate (BEAST on DJ Boy, MERMAID on Heavy Unit)
- Own audio chips: **rmYM2203** with the **rmYM2149** SSG (YM2203) and **rmMSM6295** (OKI M6295)
- Own SDRAM controller: **rmSdram**, one chip with 9 column bits, so it runs on every MiSTer SDRAM board
- Own dual-port RAM: **rmRam**, for every block RAM of the core
- Audio levels and equalization matched to the output of MAME, sound by sound
- Savestates on all three games
- Pause overlay, CRT Adjust, OSD audio mixer

## Screenshots

| | |
|---|---|
| ![DJ Boy harbour](docs/djboy_gameplay_1.png) | ![DJ Boy cable car](docs/djboy_gameplay_2.png) |
| DJ Boy — the harbour | DJ Boy — the cable car street |
| ![Heavy Unit fortress](docs/hvyunit_gameplay_1.png) | ![Heavy Unit robot](docs/hvyunit_gameplay_2.png) |
| Heavy Unit — under the fortress | Heavy Unit — robot form against a boss |
| ![Air Buster bay](docs/airbuster_gameplay_1.png) | ![Air Buster city](docs/airbuster_gameplay_2.png) |
| Air Buster — over the bay | Air Buster — the city |

## Hardware emulated

| Component | DJ Boy | Heavy Unit | Air Buster |
|-----------|--------|------------|------------|
| CPUs | 3× Z80 @ 6 MHz (rmZ80) | 3× Z80 @ 6 MHz (rmZ80) | 3× Z80 @ 6 MHz (rmZ80) |
| Microcontroller | Kaneko BEAST (OKI MSM80C51F @ 6 MHz, rm8051) | Kaneko MERMAID (8751 @ 6 MHz, rm8051) | — (CALC1 protection on the main CPU) |
| FM / SSG | YM2203 @ 3 MHz (rmYM2203) | YM2203 @ 3 MHz (rmYM2203) | YM2203 @ 3 MHz (rmYM2203) |
| ADPCM | 2× OKI M6295 @ 1.5 MHz, stereo (rmMSM6295) | — | 1× OKI M6295 @ 3 MHz, mono (rmMSM6295) |
| Sprites | Kaneko PANDORA, 16×16 4bpp | Kaneko PANDORA, 16×16 4bpp | Kaneko PANDORA, 16×16 4bpp |
| Background | 1 tilemap 64×32 | 1 tilemap 32×32 | 2 tilemaps 32×32 |

Memory: CPU ROMs and OKI samples in DDR3, sprite and tile graphics in SDRAM (rmSdram, one bank each).

## OSD options

- **Savestate**: 32 slots; Alt-F1 save, F1 restore (also from the OSD)
- **Video**: aspect ratio, scaling, **CRT Adjust** (H-Size, H-Position, V-Shift, V-Size,
  PVM / Cabinet mode)
- **Clean Pause** and pause overlay
- **Layer toggles**: background, sprites
- **Audio Mixer**: YM2203, OKI L, OKI R — *Default*, *Mute*, *MAME* or 25%–1000%.
  Heavy Unit has no OKI; Air Buster has only OKI L (mono). *Default* is the author's mix;
  *MAME* uses the MAME levels (they differ only on the Air Buster FM, +2.8 dB in *Default*).
- **DIP switches**, Service, Reset
- Two players

## Hardware requirements

- Terasic DE10-Nano
- SDRAM module (any size: the core uses one chip, so the 32 MB board is enough)
- MiSTer I/O board recommended; works on HDMI and on CRTs through the analog video output

## Running on MiSTer

### With Update All (recommended)

All the `rm` cores are published in a custom database for the MiSTer
Downloader, [rmcores](https://github.com/rmonic79/rmcores). Add these two lines
at the end of `downloader.ini`, in the root of the SD card, then run Update All:

```ini
[rmonic79/rmcores]
db_url = https://raw.githubusercontent.com/rmonic79/rmcores/db/db.json.zip
```

Update All then installs this core and keeps it up to date together with the
other `rm` cores: the MRA files go to `_Arcade/_rmCores/`, the cores to
`_Arcade/cores/`. The ROMs are still yours to provide (step 3 below).

### Manually

The [releases/](releases/) folder contains the three parent MRAs and a prebuilt
RBF; the other sets are in [releases/_alternatives/](releases/_alternatives/):

- `rm DJ Boy (World).mra`, `rm Heavy Unit (World).mra`,
  `rm Air Buster - Trouble Specialty Raid Unit (World).mra` — parent MRAs
- `rmKanekoPandora_YYYYMMDD.rbf` — prebuilt bitstream
- `_alternatives/_rm DJ Boy/` — Japan (set 1, set 2), US (set 1, set 2)
- `_alternatives/_rm Heavy Unit/` — Japan (newer, older, alternate ROM format), US
- `_alternatives/_rm Air Buster - Trouble Specialty Raid Unit/` — Japan, bootleg

Steps:

1. Copy the `.rbf` to `_Arcade/cores/` on the MiSTer SD card, renamed to
   `rmKanekoPandora.rbf` — that is the name the MRAs look for.
2. Copy the `.mra` files to a folder under `_Arcade/` on the MiSTer SD card, and
   the `_alternatives/` folder alongside them if you want the other sets.
3. Provide your legally-owned `djboy.zip`, `hvyunit.zip` and `airbustr.zip`
   where the MRAs expect them (usually in `games/mame/`). The other sets also
   need the zip of their own set (`djboyj.zip`, `djboyja.zip`, `djboyu.zip`,
   `djboyua.zip`, `hvyunitj.zip`, `hvyunitjo.zip`, `hvyunitja.zip`,
   `hvyunitu.zip`, `airbustrj.zip`, `airbustrb.zip`).

The MRAs use the standard MAME sets as they are.

**ROMs are NOT included in this repository.** You must provide them yourself.

## Building from source

Requires Quartus Prime 17.0 (free Lite Edition).

```
Open rmKanekoPandora.qpf in Quartus -> Processing -> Start Compilation
```

The bitstream is generated in `output_files/rmKanekoPandora.rbf`.

## Repository layout

```
rmKanekoPandora_MiSTer/
├── rtl/
│   ├── kaneko/      core RTL: top, PANDORA sprites, tilemaps, SDRAM ports, mixer
│   ├── rmZ80/       rmZ80 — Z80 CPU (own)
│   ├── rmYM2203/    rmYamahaFM + rmYamahaSSG_PSG libraries — YM2203 FM + SSG (own)
│   ├── rmOKIADPCM/  rmOKI_MSM_ADPCM library — OKI M6295 ADPCM (own)
│   ├── rmSdram/     rmSdram — SDRAM controller (own)
│   ├── rm8051/      rm8051 — 80C51 microcontroller, BEAST / MERMAID (own)
│   ├── rmRam/       rmRam — dual-port block RAM (own)
│   ├── ss/          savestate infrastructure
│   └── common/      memories, DDR3 ports, CRT adjust, pause overlay
├── sys/             MiSTer framework (Sorgelig / MiSTer-devel)
├── logo/            pause overlay assets (font, logo, supporter list)
├── releases/        bitstream and MRAs
├── docs/            in-game screenshots
├── rmKanekoPandora.qpf / .qsf   Quartus project
├── Template.sv      top-level core wrapper
├── Template.sdc     timing constraints
└── files.qip        HDL file list
```

## Acknowledgements

- **Martin Donlon** ([wickerwaka](https://github.com/wickerwaka)) for the savestate infrastructure
  (Arcade-TaitoF2_MiSTer), adapted for this core.
- **Andrea Bogazzi** ([@asturur](https://github.com/asturur)) for the work on the CRT adjust module.
- The **MAMEDev team** for the invaluable reference on the Kaneko hardware, the PANDORA sprite
  chip and the memory maps.
- **Sorgelig** and the **MiSTer-devel team** for the framework and Template.

## Support this project

If you enjoy this core and want to support its development:

- [Ko-fi](https://ko-fi.com/ibecerivideoludici) — one-time support
- [Patreon](https://www.patreon.com/IBeceriVideoludici) — monthly support
- [PayPal](https://www.paypal.me/IBeceriVideoludici) — one-time donation

## Follow

- [GitHub](https://github.com/rmonic79)
- [Twitch](https://twitch.tv/ibecerivideoludici) — live streams
- [YouTube](https://www.youtube.com/c/IBeceriVideoludici) — playlists and videos
- [X / Twitter](https://x.com/rmonic79)

## License

The core as a whole is distributed under **GNU GPL v3 or later** (see
[LICENSE](LICENSE)). Third-party files keep their original copyright and
license, listed in [AUTHORS.md](AUTHORS.md). Original ROM data is not included;
users must provide their own legally obtained copies.

*DJ Boy* © Kaneko, 1989. *Heavy Unit* © Kaneko / Taito, 1988. *Air Buster* © Kaneko, 1990
(Namco license).
