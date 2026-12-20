#!/usr/bin/env python3
"""shot -- pictures of what a game draws, with no console.

    shot.py GAME_DIR FRAME[,FRAME...] [--out DIR] [--input "100:1 200-220:x127"] [--size N]

Compiles the game's own sources for this computer, runs it at 50 pictures a second, and writes each
frame asked for as GAME_FRAME.svg. GAME_DIR is the folder with the game's Makefile, which says what
the sources are (UVM2_SRCS) and their flags. Needs cc, make and Python 3.

--input plays the game: "FRAMES:WHAT", separated by spaces. FRAMES is one or first-last, WHAT is
buttons (1..4, several together: 14) and x or y with the stick's value (x127, y-100).

It prints how many strokes and curves each frame had. The picture is what the game ASKS FOR: the
beam's errors, flicker and brightness are the console's, and only a console shows them.

A game that reads the card, plays recorded music or calls the SDK's bus directly may not link: put
those parts behind #ifdef VPY_RP2350, which is not defined here.
"""
import argparse, os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SDK = os.path.dirname(os.path.dirname(HERE))
UNIT = 127                              # deflection units in a device unit
HALF = 128 * UNIT                       # the picture's half side: the whole addressable screen
BEAM = 1.1 * UNIT                       # a line's width
INK = '#bfe3ff'

# Flags that belong to the cartridge's build and must not reach this one.
NOT_HERE = re.compile(r'-D(VPY_RP2350|VPY_DUAL_CORE|UVM2_|PICO)')


def curve_code():
    """The bezier and spline code of uvm2_draw.c, as it is. uvm2_draw_curve, where they all end,
    is shot_host.c's."""
    src = open(os.path.join(SDK, 'uvm2-sdk', 'uvm2_draw.c')).read()
    size = re.search(r'^#define BENT_MAX.*$', src, re.M).group(0)

    def function(name):
        a = re.search(r'^(?:int|void) %s\(' % name, src, re.M).start()
        return src[a:src.index('\n}\n', a) + 3]
    a = src.index('volatile float uvm2_bz_step')
    last = function('uvm2_draw_spline')
    return '\n'.join([size, function('uvm2_curve_resample'), src[a:src.index(last)], last])


def makefile_says(game):
    """UVM2_SRCS and UVM2_CFLAGS, as the game's Makefile leaves them."""
    with tempfile.NamedTemporaryFile('w', suffix='.mk') as f:
        f.write('include Makefile\n.PHONY: shot-says\nshot-says:\n'
                '\t@echo "SRCS $(UVM2_SRCS)"\n\t@echo "FLAGS $(UVM2_CFLAGS)"\n')
        f.flush()
        r = subprocess.run(['make', '-s', '-f', f.name, 'shot-says', 'UVMC2_SDK=' + SDK,
                            'UVM2_SDK=' + SDK + '/uvm2-sdk', 'VPY_C_SDK=' + SDK + '/vpy-c',
                            'RP2350_SDK=' + SDK + '/rp2350-sdk', 'UVM2_NO_PITREX=1',
                            'PITREX_INC=' + SDK + '/pitrex-sim/include'],
                           cwd=game, capture_output=True, text=True)
    said = dict(l.split(' ', 1) for l in r.stdout.splitlines() if re.match('(SRCS|FLAGS) ', l))
    if len(said) != 2:
        sys.exit('shot: the Makefile did not say its sources:\n' + r.stderr)
    return said['SRCS'].split(), [f for f in said['FLAGS'].split()
                                  if f.startswith(('-D', '-I')) and not NOT_HERE.match(f)]


def run(sources, flags, cwd, frames, inputs=''):
    """{frame: (items, strokes, curves)}; an item is (brightness, [(x, y), ...], is it a curve)."""
    with tempfile.TemporaryDirectory() as tmp:
        open(tmp + '/shot_curves.inc', 'w').write(curve_code())
        exe, out = tmp + '/game', tmp + '/out'
        # libvpy ends its frames with the host's calls when VPY_RP2350 is not defined
        c = subprocess.run(['cc', '-O2', '-w', '-std=gnu11', '-DUVM2_HOST', '-DUVM2_BENCH_NO_CORE1', '-I' + tmp, *flags,
                            '-I' + SDK + '/uvm2-sdk', '-I' + SDK + '/vpy-c/include',
                            '-I' + SDK + '/pitrex-sim/include', *sources,
                            HERE + '/shot_host.c', '-lm', '-o', exe], cwd=cwd,
                           capture_output=True, text=True)
        if c.returncode:
            sys.exit('shot: it does not compile here:\n' + c.stderr[-3000:])
        env = dict(os.environ, SHOT_FRAMES=','.join(map(str, frames)), SHOT_INPUT=inputs, SHOT_OUT=out)
        subprocess.run([exe], cwd=cwd, env=env, check=True, timeout=300)
        shots, items = {}, []
        for l in open(out):
            k, *v = l.split()
            v = list(map(int, v))
            if k == 'F':
                shots[v[0]] = (items, v[1], v[2])
                items = []
            else:
                pts = list(zip(v[1::2], v[2::2]))
                if k == 'L' and items and not items[-1][2] and items[-1][0] == v[0] and items[-1][1][-1] == pts[0]:
                    items[-1][1].append(pts[1])         # chained: one path
                else:
                    items.append((v[0], pts, k == 'C'))
        return shots


def svg(items, size=600, over='', box=(-HALF, -HALF, HALF, HALF)):
    x0, y0, x1, y1 = box
    w, h = x1 - x0, y1 - y0
    o = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="%d %d %d %d" width="%d" height="%d">'
         % (x0, -y1, w, h, size, size * h // w),
         '<rect x="%d" y="%d" width="%d" height="%d" rx="%d" fill="#05070a"/>' % (x0, -y1, w, h, w // 40),
         '<g fill="none" stroke="%s" stroke-width="%d" stroke-linecap="round" stroke-linejoin="round">'
         % (INK, BEAM)]
    for b, p, _ in items:
        if b <= 0:
            continue
        o.append('<path opacity="%.2f" d="M%s"/>' % (min(1, 0.25 + 0.75 * b / 100),
                 'L'.join('%d %d' % (x, -y) for x, y in p)))
    o += ['</g>', over, '</svg>\n']
    return '\n'.join(o)


def parse_input(s):
    out = []
    for part in s.split():
        when, what = part.split(':')
        a, _, b = when.partition('-')
        k = x = y = 0
        for t in re.findall(r'[xy]-?\d+|\d', what):
            if t[0] == 'x': x = int(t[1:])
            elif t[0] == 'y': y = int(t[1:])
            else: k |= 1 << (int(t) - 1)
        out.append('%d %d %d %d %d' % (int(a), int(b or a), k, x, y))
    return ';'.join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('game')
    ap.add_argument('frames', help='frame numbers, separated by commas')
    ap.add_argument('--out', default='.')
    ap.add_argument('--input', default='')
    ap.add_argument('--size', type=int, default=600)
    a = ap.parse_args()
    game = os.path.abspath(a.game)
    frames = [int(f) for f in a.frames.split(',')]
    sources, flags = makefile_says(game)
    shots = run(sources, flags, game, frames, parse_input(a.input))
    os.makedirs(a.out, exist_ok=True)
    for f, (items, strokes, curves) in shots.items():
        p = os.path.join(a.out, '%s_%d.svg' % (os.path.basename(game), f))
        open(p, 'w').write(svg(items, a.size))
        print('%s  %d strokes, %d curves' % (p, strokes, curves))


if __name__ == '__main__':
    main()
