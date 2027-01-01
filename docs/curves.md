# Curves

Until v1.5.0 everything this SDK drew was a straight stroke, and a circle was a polygon. Now a path
can be drawn as **one lit stroke that bends**: the velocity changes
while the beam moves. A circle is round, and a long outline costs one jump and one re-zero instead of
dozens.

It is not free of marks. The beam still stops at a few places of every curve, and leaves a brighter
dot at each: [the bright dots](#the-bright-dots) says where and why.

## Before the first one

Nothing has to be called. Which way a curve is drawn depends on the board:

| | without a call | with `uvm2_draw_curves_fast()` once, at start-up |
|---|---|---|
| **PiTrex**, both Pi Zeros | [the fast way](#the-fast-way), by Alberto Nanini | the same |
| **UVMC2** | the way described on this page | the fast way |

The fast way takes about a third less of the beam's time and is dimmer. A game that wants to look the same on
every board makes the call.

Up to v1.5.1 a PiTrex needed `uvm2_draw_curves_long()` for outlines of more than a few hundred units. Since
v1.6.0 it does not: the call is still there and changes nothing.

## Which call

All of them take **floats in device units from the centre of the screen**, x right and y up,
-127..127: the same numbers as libvpy's coordinates. Set the brightness first
(`uvm2_draw_intensity(0..127)`). The return value is the number of pieces drawn, 0 if nothing was.

| you have | call |
|---|---|
| a cubic bezier path | `uvm2_draw_bezier(x, y, n)` |
| a shape with a formula (circle, ellipse, rounded box) | the builder: `uvm2_bz_begin`, `uvm2_bz_fn`, `uvm2_bz_line`, `uvm2_bz_draw` |
| points sampled from a curve that moves | `uvm2_draw_spline(x, y, n)` |
| a polyline whose points are already close together | `uvm2_draw_curve(x, y, n)` |
| an outline from an animation | a recording with bezier paths: [animation.md](animation.md) |

Prefer beziers. They are exact, they are few numbers, and the SDK samples them at the spacing the
beam wants.

### Bezier paths

Control points `A C C A C C A ...`: an anchor, two controls, an anchor, and so on, so
`n = 3k + 1` for k pieces. To close a path, end on its first anchor.

```c
#include "uvm2_draw.h"

static const float ax[4] = { -60, -30, 30, 60 };
static const float ay[4] = {   0,  50, 50,  0 };
uvm2_draw_intensity(90);
uvm2_draw_bezier(ax, ay, 4);
```

![What it draws: an arch. In orange, the two anchors and the two controls that pull it](img/curve-bezier.svg)

### A shape's function

`uvm2_bz_fn` takes a function of t and makes `nseg` bezier pieces of it, from `t0` to `t1`. The
controls come from its derivative, so four pieces are enough for a circle.

```c
struct ring { float x, y, r; };

static void ring_at(void *ctx, float t, float *x, float *y)
{
    const struct ring *k = ctx;
    *x = k->x + k->r * uvm2_fcos(t);
    *y = k->y + k->r * uvm2_fsin(t);
}

static void ring(float x, float y, float r, int b)
{
    struct ring k = { x, y, r };
    uvm2_draw_intensity(b);
    uvm2_bz_begin();
    uvm2_bz_fn(ring_at, &k, 0.0f, 6.2831853f, 4);
    uvm2_bz_draw();
}
```

![ring(0, 0, 50, 90): a circle. In orange, where its four pieces meet](img/curve-ring.svg)

Several `uvm2_bz_fn` and `uvm2_bz_line(x, y)` one after another make one path. A stadium is an arc, a
line, an arc and a line:

```c
static void stadium(int b)
{
    struct ring right = { 35, 0, 30 }, left = { -35, 0, 30 };
    uvm2_draw_intensity(b);
    uvm2_bz_begin();
    uvm2_bz_fn(ring_at, &right, -1.5707963f, 1.5707963f, 2);      /* up the right side */
    uvm2_bz_line(-35, 30);                                        /* back along the top */
    uvm2_bz_fn(ring_at, &left, 1.5707963f, 4.7123890f, 2);        /* down the left side */
    uvm2_bz_line(35, -30);                                        /* and home along the bottom */
    uvm2_bz_draw();
}
```

![The stadium, drawn as a single stroke](img/curve-stadium.svg)

Use `uvm2_fsin`, `uvm2_fcos` and `uvm2_fatan2`: the C library's cost
about 10 us each on the UVMC2.

### Points

`uvm2_draw_spline` puts a smooth curve through points. Last point equal to the first: closed and
smooth there too. The same point twice in a row: a corner. It is the call for a string, a tentacle,
a jellyfish's rim: things computed as points every frame.

```c
static const float sx[7] = { -90, -60, -30, 0, 30, 60, 90 };
static const float sy[7] = {   0,  35, -20, 45, -35, 25,  0 };
uvm2_draw_intensity(90);
uvm2_draw_spline(sx, sy, 7);
```

![The spline through its seven points, in orange. Dashed, the same points joined by straight strokes](img/curve-spline.svg)

`uvm2_draw_curve` draws the polyline you give it as one stroke. All the calls above end in it. Points
about 4.5 units apart (`UVM2_CURVE_STEP`) give an even brightness; `uvm2_curve_resample` re-spaces
any polyline.

### From libvpy and VPy

| C | VPy | |
|---|---|---|
| `vpy_draw_curve_dev(xy, n, br)` | `DRAW_CURVE(xs, ys, n[, intensity])` | up to 128 points in VPy |
| `vpyrope_set_curves(1)` | `ROPE_CURVES(1)` | a rope is one stroke, not one per link |
| `vpysoft_set_curves(1)` | `SOFT_CURVES(1)` | a cloth's rows and columns, a blob's rim |
| `vpy_draw_recording` | `DRAW_RECORDING` | a recording's bezier paths |
| `vpy_draw_vector` | a path with `"type": "smooth"` in a `.vec` | |

libvpy's C calls take deflection units (127 to a device unit) and fall back to straight segments
where the target has no curves. VPy's `DRAW_BEZIER` and `DRAW_BEZIER_QUAD` are older and are **not**
curves in this sense: they draw `steps` separate straight lines.

All of this has been seen on a console, with the UVMC2 and with both PiTrex boards.

## The bright dots

Look at a circle on a console and you will see some points brighter than the rest: one at its left
side, a few together at the top and at the bottom. They are the places where the beam **stops**, and
a beam that stands still while it is lit burns a dot.

![A circle twice: as 46 straight strokes, with a stop at every joint; as a curve, with 12. In orange, the stop where X changes sign](img/curve-stops.svg)

These are the stops of `ring(0, 0, 50, 90)`, taken from the SDK's own code. It is drawn from the right
side, going up. The first circle is what it would take to make it as round with straight strokes.

**Why it stops at the left, in orange.** There X turns: it was going left, a negative number, and has
to go right, a positive one. The DAC's sign bit goes through a transistor (Q303) that lets go late.
For some 2 microseconds after the change, the DAC still gives a negative voltage: asked for +30, it
gives -98. Were the beam moving, it would be thrown sideways by as much as that lasts, and it lasts
differently on each console. So the SDK stops, writes the new number, waits the transistor out, and
goes on. The change the other way, from positive to negative, is fast and needs no stop: that is why
there is nothing at the right side but the circle's own start and end.

**Why it stops at the top and the bottom.** For Y. There is one DAC for both axes, and Y can only be
written while the beam is still. Along the sides a single Y velocity is enough, because the SDK
follows the shape by changing X alone. At the top and the bottom the circle is nearly flat, Y goes
from climbing to falling within a few units, and it takes several short stretches to follow it, each
with its own Y.

**How bright they are.** The beam stays lit up to 16 cycles (about 11 microseconds) after each stop is ordered,
because the tube's deflection is still arriving: blanked earlier, the curve opens there. Where the
beam was going slowly less is needed, and the SDK leaves it lit for less (`uvm2_bent_lit_speed`).
With the console's brightness high, they bloom and are easy to see; low, they nearly disappear.

**What you can do about them:**

* **Turn the brightness down**, in the game and on the console. It is what helps most.
* **Start the path where a dot does not matter.** The start and the end of a closed path are a stop
  too, at the same place. Put them on one that is there anyway: a circle begun at its left side has
  one dot less than one begun at its right.
* **Prefer one big curve to many small ones.** The stops grow slowly with the size: 8 for a radius of
  10, 12 for 50, 16 for 110. In a small circle they are closer together, and show more.
* **Do not add points or pieces to smooth them out.** The stops come from the shape, not from how many
  beziers describe it.

They cannot be removed: a closed curve must turn back in X somewhere, and that is a change of sign.

## Dim curves

A fast curve is as bright as a straight stroke of the same intensity, and a picture with a lot in it drawn dim
can ask for the console's brightness so high that the beam shows where it travels dark. `uvm2_bright_low`
(0, off, unless the game sets it) raises the dim intensities and leaves 127 as it is: at 60, 20 becomes 70 and
55 becomes 89. Under 16 it goes down to nothing, so that a fade still ends in the dark. It applies to every
stroke, not only to curves.

```c
uvm2_bright_low = 60;           /* once, at start-up */
```

## Limits

* **Where they exist.** The UVMC2 and the PiTrex. The plain 6809 target, the debug cartridge under
  an older BIOS and a desktop harness draw straight segments instead, through libvpy; the
  `uvm2_draw_*` calls themselves are not there.
* **Sizes.** 1024 sampled points a path (`BENT_MAX`): a longer bezier is sampled more coarsely, a
  longer list of points is cut. 769 control points in a path, which is 256 bezier pieces
  (`UVM2_BZ_MAX`). 257 points in a spline. 255 pieces per path of a recording.
* **Every curve costs a jump and a re-zero**, as any stroke that does not continue the last one.
  Join what can be joined. A straight dash of a few units is cheaper as an ordinary stroke.
* **Corners.** A path keeps its corners: smoothing points (`uvm2_bent_smooth`) is off, because it
  rounded the ones that were meant. The beam stops at them, and leaves a dot there too.
* **libvpy's stroke buffer does not see them.** A curve is drawn at once, so `vpy_set_priority`,
  the shedding of strokes and `vpy_pending_strokes` count only straight lines. Flush first
  (`vpy_flush()`) if the order matters.
* **Transforms.** They follow the screen's rotation and the overlay's STAGE fit
  ([calibration.md](calibration.md)). They do not follow `uvm2_draw_set_scale`.
* **No hidden lines.** The occluder and the depth buffer cut straight strokes. Ropes and cloths
  drawn with occlusion keep their segments.

## What fits in a frame

At 50 Hz there are 20 ms of beam, whatever the processor does. Measured on a PiTrex from the lists
it draws:

| | beam time |
|---|---|
| a curve: its jump, re-zero and start | 0.32 ms |
| each unit of its length | 0.0031 ms, or 0.0015 by [the fast way](#the-fast-way) |
| a straight dash of up to 8 units | 0.17 ms |

This is a model fitted to one animation's lists, good enough to plan with. Ten outlines of 300 units
are `10 * (0.32 + 0.93)` = 12.5 ms, or 7.6 by the fast way. A frame that does not fit takes longer than its 20 ms, and the
whole picture flickers.

A PiTrex on the **first Pi Zero** has one core for both the arithmetic and the bus: keep its frames
under about 14.5 ms of beam. The Zero 2 and the UVMC2 draw with a core of their own. Measure your
own frames with `uvm2_list_cycles()`: 1.5 cycles to the microsecond.

## The fast way

By Alberto Nanini.

```c
uvm2_draw_curves_fast();        /* once, at start-up */
```

Every call of this page then draws the same path in about a third less of the beam's time, with
about as many stops. On a **PiTrex** it is so without the call.

**It has been measured on the PiTrex** (2026-12-31, by camera): a title of 33 outlines went from 29.5 to
36.7 frames a second on the first Pi Zero and from 37.6 to 48.6 on the Zero 2, and its figures close. It took a number of its own,
`uvm2_bent_fast_xneg`: with the one the other way uses, every closed curve ended to the left of where it
began. On the UVMC2 it has been seen in one game (2027-01-01): steady. Its frame rate there has not been measured.

What follows is counted on the lists the SDK builds, and
played on a model of the console, by `uvm2-sdk/tools/uvm2_curve_cost.c`. One path by itself, from
the center and back, on the UVMC2 (a PiTrex takes up to 10% more, in every column):

| | straight strokes, as round (how many) | a curve | a fast curve |
|---|---|---|---|
| a circle of radius 8 | 0.55 ms (21) | 0.46 ms | **0.33 ms** |
| ... of 20 | 0.79 ms (32) | 0.64 ms | **0.46 ms** |
| ... of 40 | 1.04 ms (43) | 1.03 ms | **0.63 ms** |
| ... of 100 | 1.88 ms (67) | 2.10 ms | **1.18 ms** |
| the stadium above | 1.08 ms (40) | 1.12 ms | **0.71 ms** |
| a box of 120 by 80 with round corners | 0.85 ms (21) | 1.15 ms | **0.71 ms** |
| the serpentine of the starter kit's `curve_demo`, 7 lines | 2.76 ms (79) | 4.78 ms | **1.86 ms** |

In the terms of [What fits in a frame](#what-fits-in-a-frame), on a PiTrex: 0.32 ms for the start, as
before, and 0.0015 ms for each unit of length instead of 0.0031. The ten outlines of 300 units are
7.6 ms.

**Why a curve is no faster than strokes without it.** The beam can move at 127 codes of the DAC, and
on a curve it seldom does. Along a side of a circle Y keeps one speed, the one X needs where the side
is almost flat already, so the whole side is drawn slowly: at a radius of 40 the beam is moving for
803 cycles, and along the strokes for 468. The strokes lose that time again standing still, at 42
joints. The fast way works out where to stop: a side is cut where one more stop costs less than going
on slowly. And a stop is shorter, 20 cycles from one ramp to the next instead of 37, because Y does
not wait for the light.

What to expect of it:

* **It is dimmer**, because the beam is faster: as bright as a straight stroke of the same intensity.
  Without it a small circle gets a quarter more light, and a large one twice as much.
* **The dots are elsewhere.** There are about as many, but no longer only at the top, at the bottom
  and where X turns. On a shape that changes from frame to frame they can move along it.
* **Corners are sharper.** A turn of more than 45 degrees is always a stop.
* **The arithmetic** takes about as long: less on long outlines, lines and ellipses, up to a third
  more on a small circle, half as much again on a spiral of a thousand points (instructions, counted
  on an emulated Cortex-M33).

`uvm2_bent_fast_stop` says how much to avoid the stops: it is 20, and at 60 a circle has one or two
fewer and takes 9% longer. `uvm2_bent_fast_codes` is the speed, 110. `uvm2_bent_fast = 0` goes back to
the other way, between any two curves: on a button, the two can be compared on the tube.
`uvm2_bent_speed`, `uvm2_bent_steep_max`, `uvm2_bent_joins`, `uvm2_bent_end_dim` and
`uvm2_bent_speed_z` do not act on it.

## How it is done, and why

The X velocity is the DAC itself. The Y velocity is a sample-and-hold that the same DAC charges, so
to change Y the DAC must leave X for a moment, and during that moment the beam moves along X with
Y's number. Drawn naively, every change of Y shears the curve a little. Two rules avoid it:

1. **Y is written only while the ramp is stopped**, and held 11 cycles before it starts again. The
   path is cut into segments of one Y velocity each. A steep stretch is cut by its height, a flat
   one so that its single straight line stays within 0.12 units of the curve (`uvm2_bent_tol`).
2. **Inside a segment only X changes, and never from a negative number to a positive one.** The
   DAC's sign bit goes through a saturated transistor (Q303) that lets go late: for a couple of
   microseconds the DAC would still see a negative number. A path that goes left and then right is cut
   where it turns, and the change of sign happens with the ramp stopped.

A curve loads its own zero reference (`uvm2_bent_zero`), so it does not inherit a drift from what
was drawn before it.

The older method writes Y in the middle of the ramp and corrects the error afterwards. It closes
small figures, and its long outlines end some units away from where they started.

### How accurate

Fifteen parallel lines drawn as one serpentine stroke of 2647 units stay within about one unit of
where they should be. In the simulated beam, the worst point of a 3 minutes 40 of animation is 5.9
units off, in a crowded frame.

## Each board has its own numbers

The integrators are the console's, but each board puts its writes on the bus at its own pace, so
the joints need different care. The SDK sets these by board at start-up:

| | UVMC2 | PiTrex, Zero 2 | PiTrex, first Zero |
|---|---|---|---|
| `uvm2_bent_joins` (1: some segments join without stopping, and corners come out cut) | 0 | 0 | 0 |
| `uvm2_bent_off_y` (hundredths of a DAC code added to Y) | 0 | 3 | 0 |

They were measured with a camera, **on one console per board**. Yours may differ a little. The
screen's calibration ([calibration.md](calibration.md)) applies to curves as well, and it comes
first: a console whose zero is off bends straight lines too.

The header has many more `uvm2_curve_*` variables. They are the instruments of the older method and
of its measurements, most of them marked "under test". A game does not need to touch any of them.

## When a curve is wrong

* **It has brighter points.** That is expected: [the bright dots](#the-bright-dots).
* **It is a polygon.** It was given as a few far points: use a bezier or a spline.
* **It does not close, or leans.** Draw straight parallel lines as one serpentine stroke
  (`examples/curve_demo` in the starter kit does, on its third page: button 1) and look for where
  they stop being parallel; [camera.md](camera.md) says how to look. If ordinary strokes are off as well, calibrate
  the console.
* **The whole picture flickers.** The frame does not fit. Count it with the table above.
* **Something is missing.** `uvm2_stats.dropped` must be 0: if not, the command list is full and
  everything after that point was not drawn. Raise `UVM2_CMD_CAPACITY`, or
  `PITREX_CMD_CAPACITY` for the PiTrex alone.
