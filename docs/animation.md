# Making an animation

How to make a vector film: a few minutes of silhouettes that move with a song, drawn by the beam as
curves. The method comes from two of ours, one traced from a video and one drawn by code from a
storyboard, both played at 50 pictures a second on a PiTrex.

There are two ways in, and one format out.

| | drawn by code | traced from a video |
|---|---|---|
| good for | a new animation, loops, title screens | a film that exists and is yours to use |
| needs | Python, numpy | `video2vrec`, in Vectrex Studio's `tools/` (numpy, OpenCV) |
| edges | exact: what does not move is the same curve in every frame | they tremble with the video's noise unless held |
| control | complete, down to the cost of each frame | thresholds |

Both make a **recording**, which `vpy_draw_recording` (VPy: `DRAW_RECORDING`) plays.

## 1. Think in silhouettes

The beam draws edges. It cannot fill, and it has 20 ms for everything.

* **Large, readable shapes.** Two tones, light and dark, and draw the border between them. If a
  shape is not recognizable filled in black, its outline will not be either.
* **Few of them.** Five or ten paths a frame. Details under 8 units are dirt on the tube.
* **Something always moves**, even in a still scene: breathing, hair, a light that blinks.
* **Cut on a match.** End a scene on a shape that the next one begins with: a ring that becomes a
  wheel that becomes a clock.

## 2. Write the storyboard, with the song

Write it before any code, as a text file with one row per scene: its start and end in seconds, what
is seen, what moves, and how it joins the next one. Decide the song's tempo first and make **every
scene a whole number of bars**. Eight bars of 4/4 at 140 BPM are 13.714 s, so sixteen scenes are
3 minutes 39. The music is asked for with the same numbers ([music.md](music.md)), and every cut
falls on a bar without adjusting anything.

Then write the code in **beats, not frames**: `b = n / FPS * BPM / 60`. A jump on beat 12 stays on
the music if the frame rate changes.

A storyboard is also what makes the work reviewable. Do one or two scenes, look at them on a
console, and only then the rest.

## 3. Draw each frame

`tools/anim/silhouette.py` holds the picture. A frame is a list of items from back to front: closed
shapes with a colour, which hide what is behind them, and open lines. Colours are only numbers: two
shapes of one colour that touch become one silhouette, with no line between them. 0 is the empty
background: a shape of colour 0 hides, and shows no edge against the sky.

```python
from silhouette import Picture, ellipse, line, place, recording, rounded, spline

def frame(n):
    p = Picture()
    p.fill(ellipse(35, 5, 40), 1)                                # a moon
    hills = spline([(-140, -60), (-70, -20), (0, -50), (80, -10), (140, -60),
                    (140, -140), (-140, -140)], corners=(0, 4, 5, 6))
    p.fill(hills, 2)                                             # in front: they cut the moon
    p.line(line((-100, 90), (-90, 90)), intensity=60)            # a star, dimmer
    return p.paths()
```

![What it draws: the hills cut the moon where they cover it, and the star is dimmer](img/animation-frame.svg)

| | |
|---|---|
| `ellipse(cx, cy, rx, ry)`, `rounded(x0, y0, x1, y1, r)`, `line(p, q, ...)` | shapes, as bezier paths |
| `spline(points, closed, corners)` | a smooth path through points, sharp at the listed ones |
| `place(path, x, y, scale, deg, sx, sy)` | moved, turned, stretched, mirrored (`sx=-1`) |
| `p.fill(path, colour, within=, hidden=)` | `within`: only inside another shape. `hidden`: covers, its edge is not drawn |
| `p.line(path, intensity, within=)` | an open line |
| `p.paths()` | what is left to draw, as bezier runs |
| `milliseconds(paths)` | what the frame costs of the beam's 20 ms |
| `packed`, `recording`, `c_table`, `svg` | the formats, and one frame to look at |

**Nothing passes through pixels.** What is hidden is found by cutting the bezier itself, so a shape
that does not move is the same curve in every frame and does not tremble. This is the reason to
draw by code rather than trace a rendered video.

Characters are jointed: a torso, limbs that are shapes placed at a joint, poses that are lists of
angles. Interpolate between poses with an ease or a spring, never linearly, and let the parts arrive
at different times.

## 4. Look at it before the console does

* `svg(paths)` for one frame. Make a contact sheet of one frame per beat; mistakes in composition
  show there, not in a film.
* Render the frames to images and join them with `ffmpeg`, with the song, for a preview.
* Print `milliseconds` for every frame, mean and worst. On a Zero 2 the worst must stay
  under 20 ms, better 17; on the first Pi Zero, 14.5 ([curves.md](curves.md)). A frame over that
  makes the **whole picture** flicker, so simplify it.

## 5. Play it

In C, with the recording linked into the game:

```c
#include <vpy.h>
#include "film.h"                       /* c_table('FILM', recording(frames)) */

static int s_tick;
static void loop(void)
{
    vpy_draw_recording(FILM, 0, 0, 128, s_tick++ / 2);      /* 25 pictures a second at 50 Hz */
}
```

The table must fit in the image. 3 minutes 40 at 30 pictures a second took 4.3 MB, so a long film
goes on the card and is read into the PSRAM. VPy does that, and follows the sound:

```python
META TITLE = "FILM"

tick: i16 = 0

def main():
    JUKEBOX_DIR("FILM")

def loop():
    got = LOAD_RECORDING("film")                    # FILM/FILM.VRT on the card
    if got < 0:
        PRINT_TEXT(-60, 0, "NO FILM/FILM.VRT")
        return
    if got < 256:
        DRAW_LINE(-64, 0, -64 + got / 2, 0, 100)    # how much of it is in
        return
    MUSIC_TRACK("FILM")                             # FILM/FILM.PCM
    if JUKEBOX_LIVE():
        frame = JUKEBOX_POS(30)                     # the picture that goes with what is heard
    else:
        tick = tick + 1                             # no sound here: a clock of our own
        frame = tick * 3 / 5
    DRAW_LINE(-127, -127, -126, -127, 1)            # a frame with nothing in it is not presented
    DRAW_RECORDING("film", 0, 0, 128, frame)
```

The project needs three things besides:

* the C backend: `backend = "c"` under `[uvm2]` in the `.vpyproj`;
* an asset with the recording's name, so that the compiler knows it. An empty one will do:
  `assets/recordings/film.vrec` with
  `{"version": "1.0", "name": "film", "fps": 30, "frames": [{"segments": []}]}`;
* your files over the ones the compiler leaves in `build/card/FILM/`: your `FILM.VRT` **after** each
  build, which writes the empty one there, and `FILM.PCM`.

**The clock is the sound**, not
the frame counter: `JUKEBOX_POS` counts what has left the speaker, so a film that loses a frame, or
a Bluetooth speaker that is late, stays in step.

Give it room: `defs = "UVM2_CMD_CAPACITY=12288u"` in `[uvm2]`, and `PITREX_CMD_CAPACITY = 16384` in
the PiTrex Makefile. The picture and the song share the PSRAM: 4.3 MB and 3.5 MB fit together.

## 6. Check it on a console

Freeze it on one frame (draw a constant instead of the clock) and photograph that frame: geometry
can be measured, motion cannot. [camera.md](camera.md) is the method. Look for outlines that do not
close, and for parts that tremble when they should be still.

## Tracing a video

`video2vrec` (in the [Vectrex Studio](https://github.com/tullulah/vectrex-pseudo-python) repository)
finds the contours of each frame and keeps or drops them by size. It works best with flat shadows or
cartoons, thresholded cleanly. Its strokes are straight; the ideas that made a traced film draw well
as curves are worth knowing if you write your own fit:

* Trace at several times the video's size and blur slightly before the threshold, or the curve
  follows the pixels' stairs.
* Fit each contour with as few bezier pieces as stay within a third of a unit, and break it at real
  corners only.
* **Hold still what is still.** Compression moves an edge a fraction of a pixel every frame, and
  the beam shows it as trembling. Keep the last frame's points wherever the new ones are within a
  few tenths of a pixel, and start each closed outline at the same place.
* What fails to fit in the frame goes smallest first.

Only trace what you have the rights to.

## The format (`.VRT`)

All little endian:

```
u32 frames
u32 offset of each frame, from the start of the file
each frame:   u16 paths
each path:    i8 x, i8 y          where it starts, VPy units
              u8 intensity        0..127; bit 7 set: a bezier path
              u8 pieces           up to 255
   straight:  (i8 dx, i8 dy) a piece, VPy units, each from the last point
   bezier:    u8 fx, u8 fy        quarters of a unit to add to x, y
              then 3 x (i8 dx, i8 dy) a piece: control, control, end,
              in quarters of a unit, each from the point before it
```

A leg of a bezier piece reaches 31 units; `packed` splits what is longer. A bezier path of one
short, straight piece is drawn as an ordinary stroke, which is cheaper.
