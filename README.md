# PolyStunt 64

![PolyStunt 64 in 16:9 widescreen](docs/img/hero.png)

PolyStunt 64 is a native N64 engine for a classic 1994 16-bit polygon racing game. All of the 3D is rendered on the N64's own RSP/RDP hardware instead of being emulated, which makes room for widescreen, 480i, real 3D models and a much higher frame rate than the original hardware could manage.

**This repository contains no game data.** You provide your own dump of the original cartridge, and the converter here builds the playable N64 ROM from it on your machine.

## Features

- **16:9 widescreen** or the original 4:3 framing
- **Video modes:** 240p with hardware anti-aliasing, 240p sharp, and 480i at 512, 448, 384 or 320 pixels wide
- **Hardware 3D:** course geometry is baked into RSP display lists when a course loads. Car wheels, car eyes and trees can be drawn as true 3D models or as the classic 2D sprites, and you can choose each one separately.
- **Render modes:** Quality (distance fog) or Fast (1-cycle, for higher frame rates)
- **Audio:** 16 kHz, 16 kHz with echo, 32 kHz hi-fi, 8 kHz, effects only, or off
- **All-tracks demo tour** and **drop-in track select** from the boot launcher (track names are read from your cartridge at boot)
- **Overscan safe-area** adjustment for CRTs
- **EEPROM saves** for records and settings
- **Performance HUD** with frame-time, CPU and RDP stats (off by default; toggle in the boot launcher or in-game with **L + R + C-Down**)

## Requirements

| | |
|---|---|
| Console | N64 with the **8 MB RAM expansion** (required; the ROM refuses to boot without it) |
| Cartridge | Any flash cartridge that runs homebrew `.z64` ROMs |
| Emulators | ares (recommended) or RetroArch with the parallel-n64 core |
| Input file | Your own unmodified dump of the original 1994 cartridge (see below) |

### Input file

| | |
|---|---|
| Size | 1,048,576 bytes (1,049,088 with a 512-byte copier header; both are accepted) |
| SHA-1 (headerless) | `781e376ff453a83c7bcf72339abe6b842efd9c86` |

Any other file is rejected, and the converter prints the SHA-1 it found.

## Usage

Download the converter for your platform from [`bin/`](bin/):

| Platform | File |
|---|---|
| Windows x86-64 | [`bin/windows-x86_64/ps64conv.exe`](bin/windows-x86_64/ps64conv.exe) |
| Linux x86-64 (static, any distro) | [`bin/linux-x86_64/ps64conv`](bin/linux-x86_64/ps64conv) |
| Linux ARM64 / aarch64 (static, any distro) | [`bin/linux-aarch64/ps64conv`](bin/linux-aarch64/ps64conv) |

**Windows:** drag your cartridge file onto `ps64conv.exe`, or run it from a terminal:

```bat
ps64conv.exe my_cartridge.sfc
```

**Linux:**

```sh
chmod +x ps64conv
./ps64conv my_cartridge.sfc
```

Without a second argument, the converter writes `polystunt64.z64` next to the input file. To choose the output path yourself:

```sh
ps64conv my_cartridge.sfc path/to/polystunt64.z64
```

Every successful conversion produces exactly the same ROM. The converter checks this before writing:

| Output | Value |
|---|---|
| `polystunt64.z64` size | 2,883,584 bytes |
| `polystunt64.z64` SHA-256 | `1db44f3e538d35579a1a19086c5c68202fb1e805ed98028b75d392774aa746fb` |

Exit codes: `0` success, `1` usage or file error, `2` wrong input file, `3` internal verification failure.

## Playing

The boot launcher appears for 12 seconds. Press **Start** to play right away, or move the stick to stop the countdown and change settings. **L / R** switches between the main page and the 3D-model page.

| Button | Action |
|---|---|
| Stick / D-Pad | Steer |
| A | Gas / confirm |
| B | Brake |
| Z or C-Down | Boost |
| L / R | Turn |
| C-Up | Camera |
| Start | Pause |
| L + R + C-Down | Cycle performance HUD |

## How the converter works

1. The converter carries the PolyStunt 64 engine as a code-only N64 ROM with an empty 1 MiB data slot ([`converter/polystunt64_base.z64`](converter/polystunt64_base.z64)).
2. It reads your cartridge file, removes a copier header if there is one, and checks the SHA-1.
3. It copies only the byte ranges the engine reads ([`converter/cart_map.h`](converter/cart_map.h)) into the slot. Everything else stays zero.
4. It checks the SHA-256 of the finished ROM against the expected value, then writes it.

Nothing from your cartridge file is uploaded, cached or stored anywhere else.

## Building the converter from source

The converter is a single portable C11 file with no dependencies: [`converter/ps64conv.c`](converter/ps64conv.c). The base ROM is linked in with `.incbin`.

To cross-build both release binaries, use [Zig](https://ziglang.org) (or `pip install ziglang`):

```sh
cd converter
./build.sh
```

For a native build with your system compiler (Linux or macOS):

```sh
cd converter
cc -O2 -o ps64conv ps64conv.c
```

## Building the N64 engine from source

The N64 engine source is in [`engine/`](engine/). It builds with the [libdragon](https://github.com/DragonMinded/libdragon) (unstable/preview) MIPS64 toolchain and [tiny3d](https://github.com/HailToDodongo/tiny3d) (`N64_INST` pointing to your toolchain/SDK install):

```sh
cd engine
make base -j$(nproc)
```

This builds `engine/polystunt64.z64` with a 1 MiB zeroed `PS64-CART-SLOT-V1` placeholder in `filesystem/cart.dat`. (To build a directly playable ROM locally, place your own extracted data into `engine/filesystem/cart.dat` and run `make`.)

## Repository layout

```
bin/
  linux-x86_64/ps64conv          static Linux x86-64 binary
  linux-aarch64/ps64conv         static Linux ARM64 binary
  windows-x86_64/ps64conv.exe    Windows binary
converter/
  ps64conv.c                     converter source
  cart_map.h                     byte ranges copied from the cartridge
  rom_meta.h                     slot offset and expected hashes
  polystunt64_base.z64           code-only engine ROM (no game data)
  build.sh                       cross-build script (Zig)
engine/
  Makefile                       N64 engine build (libdragon + tiny3d)
  src/                           core engine, 3D renderer, audio, race logic
  n64_port/                      N64 launcher, RSP/RDP/tiny3d backend, audio
docs/img/                        screenshots
```

## More captures

All captures are 16:9, taken in 240p with hardware AA and the HUD overlays turned off.

| | |
|---|---|
| ![](docs/img/shot1.png) | ![](docs/img/shot2.png) |
| ![](docs/img/shot3.png) | ![](docs/img/shot4.png) |
| ![](docs/img/shot5.png) | ![](docs/img/shot6.png) |

## License & attribution

This project is licensed under the **GNU Affero General Public License v3.0 (AGPL-3.0)** — see [`LICENSE`](LICENSE) and [`NOTICE`](NOTICE) for details.

- **Upstream engine & decompiled C game source:** [nativeshvc](https://github.com/jeff-strutb/nativeshvc) by **Jeffrey Wilbur** (Strut B, LLC), Copyright © 2026 (AGPL-3.0)
- **N64 SDK & 3D rendering:** [libdragon](https://github.com/DragonMinded/libdragon) (Unlicense) and [tiny3d](https://github.com/HailToDodongo/tiny3d) (MIT)

---

## Legal disclaimer

PolyStunt 64 is an independent, non-commercial fan project. It is not affiliated with, authorized, sponsored or endorsed by the owners of the original game or of any console platform, and no endorsement should be implied.

This repository and its releases contain **no copyrighted game data**: no ROM images, graphics, audio, levels or other assets from the original game. The converter only works with a cartridge image that you supply, and it never downloads or distributes game content. You are responsible for making sure you legally own the original cartridge and that making and using a personal backup is lawful where you live. Do not use this project with images you do not have the right to use, and do not distribute ROMs produced by the converter.

All trademarks, product names and company names mentioned or shown belong to their respective owners and are used for identification only. Screenshots show gameplay rendered by this engine from data supplied by the user and are included solely to illustrate the project.

This software is provided "as is", without warranty of any kind, express or implied, including but not limited to the warranties of merchantability, fitness for a particular purpose and non-infringement. In no event shall the authors be liable for any claim, damages or other liability arising from the use of this software, including any damage to hardware or loss of save data.
