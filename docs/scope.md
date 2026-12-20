# Measuring with an oscilloscope

**You probably do not need this.** A camera ([camera.md](camera.md)) settles questions of shape, and
the counters settle most of the others. A scope is for when the *cause* is in question: whether a
write lands where it should within the CPU's cycle, how long a transistor takes to let go, how far
the beam really went.

## Before touching anything

* **A probe goes only on the end pin of a chip, or on a component's lead with room around it.
  Never between two pins in the middle.** A tip that slips joins them, with the console on, and that
  is how one of ours died. If the signal is in the middle, find the same net somewhere else: a
  resistor, a test point, an end pin of another chip.
* Use a clip, not a hand. Connect and disconnect with the **console off**.
* The probe's ground clip goes to the console's ground and nowhere else. The scope's ground is the
  mains' earth.
* The tube works at thousands of volts and stays charged after it is switched off. Everything here
  is on the **logic board**. If you are not used to working on CRT sets, do not open one.

## Where to connect

| to see | where |
|---|---|
| the beam's position: X | IC303 (LF347), pin 14, the integrator's output |
| the beam's position: Y | IC303 (LF347), pin 1 |
| the CPU's clock, E | the 6809's E, or cartridge pin 12, which carries it inverted |
| the DAC's number, bit 7 | the AY-3-8912's pin 21, which shares the VIA's port A |

Both are end pins of the LF347. With X and Y on the two channels, the scope's XY mode draws the
picture itself.

## Reading it from the computer

We use a Hantek DSO5102P over USB; `tools/bench/` has two small programs for it. They need
`pyusb`, `numpy`, and a library that speaks its protocol:

```sh
pip install pyusb numpy
git clone https://github.com/titos-carrasco/DSO5102P-Python
export DSO_PY=$PWD/DSO5102P-Python

tools/bench/scope_grab.py name      # name_ch1.csv, name_ch2.csv: the samples of both channels
tools/bench/scope_shot.py name      # name.png: what is on its screen, with its settings
```

It needs no driver, on macOS or Linux. Another brand will want other programs, but most newer ones
speak SCPI, which this one does not, and are easier. Everything that follows is the same.

The timebase and the volts per division are set by hand on the scope, and the samples do not carry
them. Take a `scope_shot` with each capture that matters.

## The method

1. **E is the ruler.** Keep the CPU's clock on one channel. Its period is 667 ns on every Vectrex,
   so it tells you how long a sample is, whatever the timebase. If E comes out flat or odd, the
   capture is worthless: the channel is off, the probe is loose, or the timebase is too slow.
2. **Reference first, on the same rig.** Capture what is known to work, then the suspect, with the
   same probes, settings and trigger, one after the other. A number alone says nothing; "this writes
   at 245 ns into the cycle and that one at 465" does.
3. **Check the capture before believing it.** `scope_grab` prints how many distinct values each
   channel has. A logic signal rests on two; with tens, the volts per division are wrong or the probe
   is off its pin.
4. **Never compare raw sample values between captures.** Scale and offset differ each time. Compare
   times measured against E, or differences within one capture.
5. **Real time, not equivalent time; normal, not average.** A frame has hundreds of strokes, and the
   scope would splice different ones into a wave that never existed.

### Measuring the beam

Put a mark in the picture that the scope can trigger on: a dark jump to a far corner at the start of
every frame, held still. Then hold the beam, dark, on the first and on the last point of what is
being measured (`uvm2_draw_dwell`). Each hold is a flat step in the capture, and the difference
between the two steps is how far the figure missed, to a fraction of a unit.

Take several captures, close together. The console drifts as it warms: forty minutes apart, the same
list gave answers several units away from each other.

## What it found here

* The DAC's sign bit is inverted by a saturated transistor, Q303. It takes about 30 ns to go one way
  and 600 to 700 ns the other, so a stroke that goes from negative to positive starts with the wrong
  sign. That is the reason for a rule of [curves.md](curves.md), and for the
  [bright dot](curves.md#the-bright-dots) at the left of every circle.
* Writing the VIA in consecutive E cycles works if the address changes while E is low, and fails
  outright if it changes while E is high.
