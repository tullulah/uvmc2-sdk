# Fitting a game under an overlay: STAGE on the calibration screen

An overlay is a plastic sheet fixed in front of the tube. The picture has to be stretched and
moved until it sits under it, and every console draws a little differently, so this is a
setting the player makes, once per game, on their own console.

The SDK does it with four numbers per game, set on the calibration screen and saved in the
game's own file:

| Field     | What it is                                   | Range        | Step | Default |
|-----------|----------------------------------------------|--------------|------|---------|
| `STAGE W` | width, per mille (1000 = as the game draws)  | 500 .. 1500  | 2    | 1000    |
| `STAGE H` | height, per mille                            | 500 .. 1500  | 2    | 1000    |
| `STAGE X` | offset right, in device units                | -64 .. 64    | 1    | 0       |
| `STAGE Y` | offset up, in device units                   | -64 .. 64    | 1    | 0       |

A device unit is 127 of `v_directDraw32`'s deflection units. The transform is applied by
`uvm2_draw.c` to everything the game draws, **after** the rotation and the fit to the tube
(`uvm2_view_field` / `uvm2_view_map`). So the overlay is lined up against the picture as it is
played, in either orientation.

## On the console

`OPTIONS` → `CALIBRATE`, then:

- **stick up / down** chooses a field;
- **stick left / right** changes it (held, it keeps going);
- **button 1** cycles what is drawn: automatic (the default, see below), rings, text, wheel;
- **button 4** saves and leaves.

In automatic, while a `STAGE` field is selected, the screen draws the game's **reference figure**, its own
playfield, through the same transform as the game. The figure moves and stretches as the
numbers change, which makes it easy to line it up with the sheet. A game without a reference
figure shows the window frame instead.

The values are written to `.conf/<GAME>.CFG` (on a PiTrex, `config/<GAME>.CFG`) as `stage1_w`, `stage1_h`, `stage1_x`,
`stage1_y` … `stage4_y`. A row left at its default is not written, so a game nobody fitted
keeps a file the same size as before.

## In a game

### Turning it on

Any game that declares the options screen has it. `UVM2_SETTING_OPTIONS` implies
`UVM2_SETTING_STAGE`:

```c
void uvm2_game_settings(void)
{
    uvm2_config_game("ARMORA", UVM2_SETTING_OPTIONS | UVM2_SETTING_ROTATE);
    uvm2_config_load();
}
```

A game without the options screen can declare `UVM2_SETTING_STAGE` on its own.

### One overlay per screen: slots

Some games have more than one overlay. Donkey Kong has four, one per screen from 25 m to
100 m. There are four slots (`UVM2_STAGE_SLOTS`). The game says which one is in force before
drawing a screen:

```c
uvm2_stage_slot(screen);          /* 0..3 */
```

A game that never calls it uses slot 0. The calibration screen edits the slot in force when it
opens, so a game with several slots needs its own way to reach the other three. Donkey Kong
has an OVERLAY entry in its own menu that steps through the four screens. The values are in
`uvm2_stage[slot][0..3]` (`{ w, h, x, y }`); after writing them, call `uvm2_stage_refresh()`,
and `uvm2_config_save()` to keep them.

To build against an SDK without any of this:

```c
#ifdef UVM2_HAS_STAGE       /* the transform and the slots */
#ifdef UVM2_HAS_STAGE_REF   /* uvm2_config_stage_ref */
```

## Adding a screenshot of the game as the reference figure

The reference figure is **compiled into the game**, not read from the card. It is a list of
polylines in `v_directDraw32`'s own units, taken from the game's own drawing in the UVMC2
emulator, so it is exactly what the game draws.

### 1. Build the game for the UVMC2

```sh
make uvm2 UVM2_BUILD=/tmp/mygame
#   /tmp/mygame/mygame.um2  and  /tmp/mygame/pico/mygame.elf
```

The emulator needs the ELF to find `v_directDraw32`. Without it nothing is captured.

### 2. Capture two frames of play, some seconds apart

The emulator lives in `vectrex-pseudo-python/ide/frontend`. `CAPTURA=<frame>` records every
`v_directDraw32` call of that frame, and `CAPTURA_OUT` is where they are written. `PULSA`
presses buttons by frame (`frame:buttons:frames held`), enough to insert a coin and start a
game. `SDDIR` is the card: the romset is read from there, and files over 2 MB are skipped.

```sh
cd vectrex-pseudo-python/ide/frontend
SDDIR=~/VectrexStudio/sd PULSA="300:3:12,400:4:12" CAPTURA=650 CAPTURA_OUT=/tmp/mygame_a.json \
    node tools/correr_uvm2.mjs /tmp/mygame/mygame.um2 700 /tmp/mygame/pico/mygame.elf
SDDIR=~/VectrexStudio/sd PULSA="300:3:12,400:4:12" CAPTURA=900 CAPTURA_OUT=/tmp/mygame_b.json \
    node tools/correr_uvm2.mjs /tmp/mygame/mygame.um2 950 /tmp/mygame/pico/mygame.elf
```

The frames are the emulator's, at 50 a second. Choose them in the middle of play, not on the
title screen. The second argument (700, 950) only has to be past the captured frame.
`CAPTURA: N trazos` at the end says how many strokes were recorded. 0 means the frame was not
reached, or the ELF was not given.

Which buttons start a game is the game's own business. Armor Attack is coin on 3 and start
on 4, as above. Check the game's button map.

### 3. Turn the captures into a header

```sh
python3 uvmc2-sdk/uvm2-sdk/tools/stage_ref.py src/mygame_stage_ref.h MYGAME_STAGE_REF \
    /tmp/mygame_a.json /tmp/mygame_b.json [--min-size N]
```

**With two or more captures, only the strokes that are in all of them are kept.** The
playfield is drawn the same every frame. The player, the enemies, the shots and a changing
score are not, so they drop out on their own.

- On Armor Attack, two frames 250 apart leave exactly the battlefield: 124 of 227 strokes.
- On Empire Strikes Back they leave the HUD and the ship's nose.

`--min-size N` also drops polylines smaller than `N` on both axes, such as digits, lives or a
small sprite that happened to be in the same place twice.

The header is generated; do not edit it. Re-run the tool instead. Its first line says which
captures it came from, how many strokes it kept and how many bytes it takes (Armor Attack
594, ESB 1744).

### 4. Register it

```c
#include "mygame_stage_ref.h"

void uvm2_game_settings(void)
{
    uvm2_config_game("MYGAME", UVM2_SETTING_OPTIONS);
    uvm2_config_load();
#ifdef UVM2_HAS_STAGE_REF
    uvm2_config_stage_ref(MYGAME_STAGE_REF);
#endif
}
```

Rebuild. `OPTIONS` → `CALIBRATE` → any `STAGE` field now draws the figure.

### What makes a good capture

- **The part the overlay is printed for.** That is usually the playfield's walls, the HUD or
  the frame of the screen. A frame where they are all drawn is the one to capture.
- **Two frames far enough apart** that whatever moves has moved. If a sprite stays, capture a
  third frame or use `--min-size`.
- **A game that draws its playfield only some of the time** (blinking, or alternating between
  frames) needs captures from the frames where it is drawn. The figure keeps what is in all of
  them.

## Files

- `uvm2-sdk/uvm2_draw.c` / `.h`: the transform, `uvm2_stage`, `uvm2_stage_slot`,
  `uvm2_stage_refresh`.
- `uvm2-sdk/uvm2_config.c` / `.h`: the `stage[4][4]` rows, `UVM2_SETTING_STAGE`,
  `uvm2_config_stage_ref`.
- `uvm2-sdk/uvm2_wizard.c`: the four fields and the reference figure on the calibration screen.
- `uvm2-sdk/tools/stage_ref.py`: captures to header.
- `rp2350-sdk/sdk_rp2350.c`: the same calls on the debug cartridge (BIOS API version 12).
