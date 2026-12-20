# Working with this SDK

For an AI assistant (Claude Code or another) that is writing a Vectrex game with this SDK, or
changing the SDK itself. A person will find the same facts in the [README](README.md) and `docs/`.

## What you are drawing on

A Vectrex has no pixels. One beam draws lines on a tube, and what is not drawn again fades. So:

* **The budget is the beam's time**: 20 ms a frame at 50 Hz, 30000 bus cycles, whatever the
  processor can do. Length costs, and so does every jump between strokes.
* **There is no colour and no fill.** Brightness is 0..127, and 0 draws nothing. A filled shape is
  many lines.
* **Coordinates** are -127..127 from the centre, x right, **y up**. libvpy takes integers; the curve
  calls take floats in the same units; `v_directDraw32` and the `_dev` calls take deflection units,
  127 to one.
* A frame that does not fit takes longer, and the **whole** picture flickers.

## Start a game

Copy `examples/hello_uvmc2` of the [starter kit](https://github.com/tullulah/uvmc2-starter-kit),
which carries this SDK as `sdk/`, with a setup script and longer documentation. The smallest game:

```c
#include <vpy.h>

static int s_x;

static void setup(void) { s_x = 0; }

static void loop(void)                               /* once a frame */
{
    s_x += vpy_j1_x() / 32;
    if (s_x > 100) s_x = 100;
    if (s_x < -100) s_x = -100;
    vpy_draw_circle(s_x, 0, 12, 90);
    vpy_set_text_size(10);
    vpy_print_text(-40, 100, "HELLO");
}

int main(void) { vpy_run(setup, loop); return 0; }
```

```sh
make uvm2        # build_uvm2/<name>.um2, for the UVMC2
make pitrex      # build_pitrex/<name>.img, for a PiTrex (docs/pitrex.md)
```

Needs: the Arm GNU Toolchain, CMake, Python 3, Rust (cargo 1.78 or newer) and pico-sdk 2.2.0.

## Where things are

| to | read |
|---|---|
| draw, move sprites, text, input, sound | `vpy-c/include/vpy.h`: every call, with its units |
| 3D, physics, ropes, cloths, skeletons, cameras, AI, effects | the other headers in `vpy-c/include/` |
| draw curves | [docs/curves.md](docs/curves.md) |
| make an animation; make its music | [docs/animation.md](docs/animation.md), [docs/music.md](docs/music.md) |
| play recorded sound | `uvm2-sdk/uvm2_jack.h` |
| read or write the card | `uvm2-sdk/uvm2_sd.h` |
| settings, the OPTIONS screen, overlays | `uvm2-sdk/uvm2_config.h`, [docs/calibration.md](docs/calibration.md) |
| build for a PiTrex, use its WiFi and Bluetooth | [docs/pitrex.md](docs/pitrex.md) |
| put a game in one file for every board | [docs/uvp.md](docs/uvp.md) |
| build options | the comments at the top of `uvm2-sdk/uvm2.mk` and `pitrex/pitrex.mk` |
| see what the console really draws | [docs/camera.md](docs/camera.md), [docs/scope.md](docs/scope.md) |

**Check a name in its header before using it.** The comments there are the primary record, and they
say what was measured and on which board.

## Rules that save an afternoon

1. **Draw everything in every frame.** Two things drawn in alternate frames are both there,
   flickering.
2. **End the frame through libvpy** (`vpy_run`, or `vpy_wait_recal`). Its strokes wait in a buffer;
   `v_WaitRecal` alone never sends them, and nothing appears.
3. **Chain strokes.** One that starts where the last one ended costs no jump. A closed shape in order
   is much cheaper than its sides in any order.
4. **Use curves for round things**, and flush first (`vpy_flush()`) if the order against libvpy's
   strokes matters: a curve is drawn at once.
5. **Float, never double.** The processor has single precision: write `1.0f` and `sqrtf`. Take
   `-Wdouble-promotion` warnings as errors.
6. **Memory is 496 KB** on a UVMC2 for code, data and the drawing list together. Large data goes on
   the card and into the PSRAM.
7. **`uvm2_stats.dropped` must be 0.** If not, the list was full, part of the frame is missing, and
   nothing on the screen is evidence of anything. Raise `UVM2_CMD_CAPACITY`.
8. **Do not adjust the beam's constants** to fix one picture on one console. First calibrate the
   console (buttons 2 and 3 held at launch, then 4).
9. **No ROMs and no keys in a repository or a package.** A game that needs a ROM names it and reads
   it from the card.

## Seeing your own work

You cannot see the tube, and a game that compiles is not a game that looks right. In order of cost:

1. **On the computer.** `tools/shot/shot.py GAME_DIR 60,118 --input "100:1"` compiles the game here,
   plays it and writes those frames as SVG; convert them to PNG if you cannot open SVG. For an
   animation's frame, `tools/anim/silhouette.py` has `svg()`.
2. **On a UVMC2 by USB.** Build with `UVM2_USB_MONITOR=1`, then:

   ```sh
   tools/uvmc2.py deploy build_uvm2/game.um2              # onto the card, and running
   tools/uvmc2.py log                                     # what the game prints with vpy_log
   tools/uvmc2_var.py build_uvm2/pico/game.elf NAME       # a variable; NAME=VALUE writes it
   ```
3. **On a PiTrex by WiFi**, with nothing to plug in: [docs/pitrex.md](docs/pitrex.md).
4. **With a camera** on the screen: [docs/camera.md](docs/camera.md). Read geometry from a photo,
   never brightness.

Ask the person at the console only for what you cannot find out: whether it flickers, whether it
feels right. One question at a time, and say what they should look at.

When you measure: check that the new build is the one running; change one thing; and do not read
memory while somebody is judging how smooth it is.

## Changing the SDK

* Everything in these files is in **English (US)**, comments included.
* A constant comes with its reason: the fact it derives from, or how, when and on which board it was
  measured. Do not delete those notes, and do not change such a number without measuring again.
* A thing that can fail quietly gets a counter that shows it ran.
* What one board needs goes in that board's code or is chosen by board. Rebuild for both after any
  change in shared code, because the boards differ in how a write reaches the bus.
* Dual core with PIO and DMA is the baseline on the UVMC2: `uvm2_bus.h` refuses to build without it.
* Say in [CHANGELOG.md](CHANGELOG.md) what changes for a game, and what has not been seen on a
  console.

```sh
(cd vectrex-draw && cargo test)      # one test is ignored on purpose
uvm2-sdk/tools/uvm2_sd_test.sh       # the card's driver, on disk images (macOS)
```
