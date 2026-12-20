# Measuring with a camera

The command list can be right and the picture wrong: the integrators, the DAC and the tube are
analog, and no simulator has yours. A webcam in front of the screen answers the questions about
shape: does it close, is it parallel, does it stay where it was. It is how every constant of the
curves ([curves.md](curves.md)) was set.

It also lets an assistant such as Claude Code see the console. With a camera, and a way to send a
program and change a variable, it can try a value, look, and try the next one on its own.

## Setting it up

* Any webcam that shows up on the computer. Fix it: a tripod or a clamp, not a hand. Everything
  here compares one picture with another, and a camera that moved changes all of them.
* **Square to the tube**, at its height, the screen filling the frame. A camera looking from one
  side turns parallel lines into converging ones. We lost an evening to a drift that was the
  camera's.
* **Dark room**, and the overlay off. Turn the console's brightness down until the lines are thin
  and the joints do not bloom.

## Taking a picture

On macOS, `tools/bench/photo.sh`:

```sh
tools/bench/photo.sh out.png                     # lists the cameras
tools/bench/photo.sh out.png "Camera name"       # any part of the name
FRAMES=1 AVG=1 tools/bench/photo.sh out.png "Camera name"
```

By default it takes 24 frames, lets the exposure settle on the first ones and averages the last 8:
the beam is never caught half way. One frame alone is what you need to see **one** picture of
something that moves or flickers.

It runs the capture from Terminal. macOS gives a camera's frames only to an app you have allowed,
and one running in the background gets no frames and no error. The first time, Terminal asks.

Elsewhere `ffmpeg` does it. On Linux:

```sh
ffmpeg -f v4l2 -i /dev/video0 -frames:v 24 frame%02d.png
```

Whatever you use, **stop it cleanly**: a process that dies holding the camera can leave it busy
until it is unplugged.

## What a photo can tell you

**Geometry, and nothing else.** Where a stroke is, whether two ends meet, whether a line that
should be vertical leans. Differences inside one picture are solid, since perspective bends
neighbours alike.

**Brightness is not data.** The phosphor fades, the shutter opens when it likes, and the camera
adjusts itself: the same list gives a bright stroke in one photo and a faint one in the next. A
faint second copy of a figure is an earlier pass fading, not a figure drawn twice.

## The method

1. **Freeze it.** Stop the animation on one frame, the same one always. Motion hides everything.
2. **Draw a pattern that shows the fault.** The most useful one: a **serpentine**, N parallel lines
   joined by half circles, all in a single stroke. Nothing covers up for an error: if the beam
   gains a little on each line, the last one shows it many times over, and a lean is seen by eye
   against its neighbour. Draw it with vertical lines and with horizontal ones, because the two
   axes fail in different ways. `examples/curve_demo` in the starter kit has it.

   ![Two serpentines. The first is right: parallel lines, equally spaced, ending inside the mark. The second drifts a little on every line and ends outside](img/serpentine.svg)

   The second is a drawing of the fault, exaggerated: the same path with a small error added at each
   line.
3. **One variable at a time, live.** Rebuilding for each value is slow, and changes other things.
   Make the variable a global and write it in the running program:

   | board | how |
   |---|---|
   | UVMC2, built with `UVM2_USB_MONITOR=1` | `tools/uvmc2_var.py game.elf NAME` reads, `NAME=VALUE` writes |
   | PiTrex on the network | `wifi/tools/wifimem.py <address> game.elf NAME [value]`, in the PiTrex repository |

   The ELF must be the one that is running: another build has the variable somewhere else, and you
   would be writing over something.
4. **Sweep, with a picture for each value**, the first value again at the end. If the two pictures
   of the same value differ, the console is moving on its own and the sweep means nothing yet.
5. **Try the winner on something else**: another figure, another size, another place on the screen,
   and another console if there is one. A constant fitted to one picture fits that picture.
6. **Write down what was measured**, on which board and when, beside the constant.

## Traps

* A picture of the screen before your program started. Check for something only the new build shows.
* A frame rate that beats with the camera's: a band that is dark in one frame. Average, or change
  the exposure.
* Reading a game's memory while you judge its smoothness. The reading costs time, and the fault you
  see may be yours. Measure, or look; not both.
* Chasing in software what calibration fixes. If ordinary strokes are wrong too, see
  [calibration.md](calibration.md).
