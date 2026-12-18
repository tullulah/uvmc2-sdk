# The Universal Vectrex Package (.uvp)

One file per game, for every board the SDK builds for. The boards do not share a binary: the
UVMC2 is an RP2350 (Cortex-M33), a PiTrex is a Raspberry Pi, and the two Pi Zeros differ
again. So a package carries one executable per board, and each board's installer takes its
own: a fat binary, like the old Universal Binaries.

```
manifest.toml               what the package is (written by tools/uvp.py)
uvmc2/<name>.um2            the UVMC2 cartridge's executable
pitrex/zero2/<name>.img     the PiTrex's, Raspberry Pi Zero 2 W
pitrex/zero1/<name>.img     the PiTrex's, the first Raspberry Pi Zero
gamedata/...                files the game opens by relative path: its music, its data
roms/...                    ONLY in a package made with --with-roms (see below)
```

The file is a zip, **stored** (no compression). An installer can then copy each file out in
pieces as it reads it, with no inflater and no room for a whole file. A board whose
executable did not build is simply absent, and the manifest says which ones are there.

## Making one

From a game's folder:

```sh
make uvp
```

This builds the three executables (`make uvm2`, `make pitrex`,
`make pitrex PITREX_BOARD=zero1`) and packs them into `build_uvp/<name>.uvp`. A game that
does not build for the PiTrex sets `UVM2_NO_PITREX`. Check the result with:

```sh
python3 tools/uvp.py show build_uvp/<name>.uvp
```

It should list `uvmc2`, `pitrex_zero2` and `pitrex_zero1`. If a board is missing, its build
failed: `make uvp` goes on without it, and a package without it installs nothing on that
board.

### uvp.toml

Beside the Makefile. Everything in it is optional except the menu group:

```toml
[package]
id          = "kuroishi"            # default: the build's name; unique on a card
title       = "Kuroishi"            # default: the name, tidied
version     = "1.1"
author      = "Daniel Ferrer"
description = "One line for the menu."
menu        = "Originals"           # the menu group it goes in

[needs]
romsets = ["asteroid.zip"]          # looked for in roms/; the installer warns if missing

[files]                             # more files: path in the package = path in the project
"gamedata/kuroishi/KUROISHI.PAK" = "dist/KUROISHI.PAK"

[[entry]]                           # more than one menu line for the same executable
title = "Web Wars"                  # (the Vectrex emulator: one per cartridge)
param = "original/WEBWARS.BIN"
```

When `[needs]` does not name the romset, the one the game declares in its sources
(`game_romset_name[] = "x.zip"`) is used. A VPy game whose build lays its card files out in
`build/card/` gets them as `gamedata/` without saying so.

### ROMs never go in a package for anyone else

A package names the romset it needs; it does not carry it. The player brings it, like the
romset of any port. `--with-roms` packs `roms/` files too, for **private testing only**: a
package made that way says so in its manifest (`[private] carries_roms = 1`) and must not
leave the machine that made it.

## Installing

Put the `.uvp` files at the top of the board's card. Each board's installer finds them,
installs them one at a time, and deletes each package once it is installed. A package that
fails stays where it was, and whatever it had already copied is taken back. The code is the
same on every board (`uvm2-sdk/uvm2_uvp.c`); what differs is where the files go:

| in the package | PiTrex (both Pi Zeros at once) | UVMC2 |
|---|---|---|
| `uvmc2/<name>.um2` | — | `<name>.um2` at the top |
| `pitrex/zero2/<name>.img` | `games/<name>.img` | — |
| `pitrex/zero1/<name>.img` | `piZero1/<name>.img` | — |
| `gamedata/<path>` | `gamedata/<path>` | `<path>` at the top |
| `roms/<path>` | `roms/<path>` | `roms/<path>` |

* **PiTrex:** the menu (VMMenu on the SDK) installs whatever is waiting when it starts, and
  shows the progress.
* **UVMC2:** the cartridge's firmware cannot install anything by itself. A program built on
  the SDK does it, the installer (`installer.um2`), started from the cartridge's menu like a
  game. Its source is `tools/installer/`; `make uvm2` there builds it, and the `.um2` goes at
  the card's top. It installs what is waiting, then lists the installed games to uninstall.

Installing a package whose game is already on the card (a new version) first uninstalls the
old one.

## What the card keeps: .uvp/

Each installed package leaves a record, `.uvp/<id>.toml`. It holds the package's manifest
(without its file list), then an `[installed]` table with every file the install put on the
card and how many bytes:

```toml
[installed]
files = ["/piZero1/vectorblade.img", "/games/vectorblade.img"]
bytes = 1569976
```

**The menu is built from these records** (`uvm2_uvp_list`): one line per installed game that
has an executable for this board, plus one per `[[entry]]`. A card copied without its
`.uvp/` folder (it is hidden on most systems) has its games on it but no way to start them.

## Uninstalling

`uvm2_uvp_uninstall(id)` removes exactly the files the record lists, the folders that leaves
empty, and then the record. Both menus offer it from a list of the installed games.

* **What the game wrote beside its files stays:** scores, saves, a high-score table. They
  were never in the record.
* **Nothing under `roms/` is ever removed**, by an uninstall or by a reinstall, even when
  the record lists it. The romset is the card's, not the game's: other games may read it,
  and it may have been there before the package came. (A test package once took its romset
  away when the next version was installed over it, and the game no longer started.)

## Limits

`UVM2_UVP_MAX` packages on a card, installed or waiting: 999. On the UVMC2 a package's
manifest and its zip directory must each fit in 16 KB, about 200 files. `tools/uvp.py`
refuses to pack, for a UVMC2 target, a package that would not fit. The PiTrex allows 128 KB.

## Files

* `tools/uvp.py`: `pack` and `show`; the format, in its header.
* `uvm2-sdk/uvm2_uvp.h` / `.c`: install, list and uninstall, for every board.
* `uvm2-sdk/uvm2.mk`: `make uvp`.
* `tools/installer/`: the UVMC2's installer.
