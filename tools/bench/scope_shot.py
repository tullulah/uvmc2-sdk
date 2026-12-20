#!/usr/bin/env python3
"""scope_shot.py OUT -- the screen of a Hantek DSO5102P over USB, as OUT.png: what the scope
shows, timebase and V/div included, without a photo (scope_grab.py takes the samples, which
carry no settings). Needs what scope_grab.py needs, and sips (macOS) or ImageMagick to turn the
picture into a PNG; without either it leaves OUT.ppm. docs/scope.md is the method.

The scope sends 800x480 palette codes, not colours; the codes of the background, CH1 and CH2
come from the library's own screenshot program. Every other code is drawn light grey, so text
and menus read without a full palette."""
import os
import shutil
import subprocess
import sys
import types
sys.modules.setdefault("cv2", types.ModuleType("cv2"))
sys.path.insert(0, os.environ.get("DSO_PY", os.path.expanduser("~/src/DSO5102P-Python")))
try:
    from rcr.dso5102p.DSO5102P import DSO5102P
except ImportError:
    sys.exit("the scope's library is missing: see scope_grab.py")

BLACK = {0, 160, 108}
CH1 = {224, 102, 198, 64}                       # yellow
CH2 = {255, 115, 217, 223, 230, 249}            # cyan
out = sys.argv[1] if len(sys.argv) > 1 else "scope"
img = DSO5102P(0x049f, 0x505a, False).Screenshot()
h, w = img.shape
px = bytearray()
for row in img:
    for c in row:
        c = int(c)
        px += (b"\0\0\0" if c in BLACK else b"\xff\xe0\x00" if c in CH1 else
               b"\x00\xe0\xff" if c in CH2 else b"\xc8\xc8\xc8")
with open(out + ".ppm", "wb") as f:
    f.write(b"P6 %d %d 255\n" % (w, h) + px)
to = (["sips", "-s", "format", "png", out + ".ppm", "--out", out + ".png"] if shutil.which("sips")
      else ["convert", out + ".ppm", out + ".png"] if shutil.which("convert") else None)
if to and subprocess.run(to, capture_output=True).returncode == 0:
    os.remove(out + ".ppm")
    print(out + ".png")
else:
    print(out + ".ppm")
