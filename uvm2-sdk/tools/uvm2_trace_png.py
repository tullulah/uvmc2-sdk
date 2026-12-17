"""The lit beam from tools/uvm2_runs_replay.c (TRACE=file) as a picture: an SVG, Y up, the
Vectrex's -128..127 square, a blank line in the trace lifting the pen. No libraries; on the
Mac, `qlmanage -t -s 800 -o DIR file.svg` makes it a PNG.
    python3 tools/uvm2_trace_png.py trace.txt out.svg"""
import sys
segs, cur = [], []
for line in open(sys.argv[1]):
    if not line.strip():
        if cur: segs.append(cur); cur = []
        continue
    f = line.split(); x, y = float(f[0]), float(f[1]); cur.append((x, y))
if cur: segs.append(cur)
out = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="-128 -128 256 256" width="800" height="800">',
       '<rect x="-128" y="-128" width="256" height="256" fill="black"/>']
for s in segs:
    s = s[::max(1, len(s) // 2000)] + [s[-1]]
    out.append('<polyline fill="none" stroke="white" stroke-width="0.7" points="%s"/>'
               % " ".join("%.2f,%.2f" % (x, -y) for x, y in s))
out.append('</svg>')
open(sys.argv[2], "w").write("\n".join(out))
