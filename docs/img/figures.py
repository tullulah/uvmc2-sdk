#!/usr/bin/env python3
"""The pictures of docs/*.md, made by running the code those pages show.

    docs/img/figures.py          (Python 3 with numpy, and cc)

The snippets are read out of the pages and compiled with tools/shot, so a picture cannot show
anything but what its code draws. The marks on top (orange) are added here. Run it again after
changing a snippet.
"""
import math, os, re, subprocess, sys, tempfile

IMG = os.path.dirname(os.path.abspath(__file__))
DOCS, SDK = os.path.dirname(IMG), os.path.dirname(os.path.dirname(IMG))
sys.dont_write_bytecode = True
sys.path[:0] = [SDK + '/tools/shot', SDK + '/tools/anim']
import shot

U = shot.UNIT
MARK = '#ff9f43'


def blocks(page, lang):
    return re.findall(r'```%s\n(.*?)```' % lang, open(os.path.join(DOCS, page)).read(), re.S)


def numbers(src, name):
    return [float(v) for v in re.search(name + r'\[\d+\] = \{([^}]*)\}', src).group(1).split(',')]


def dots(pts, r=1.9):
    return ''.join('<circle cx="%d" cy="%d" r="%d" fill="%s"/>' % (x * U, -y * U, r * U, MARK) for x, y in pts)


def dashed(pts, colour=MARK, width=0.7):
    return '<path fill="none" stroke="%s" stroke-width="%d" stroke-dasharray="%d %d" d="M%s"/>' % (
        colour, width * U, 3 * U, 3 * U, 'L'.join('%d %d' % (x * U, -y * U) for x, y in pts))


def words(x, y, s):
    return '<text x="%d" y="%d" font-size="%d" font-family="sans-serif" fill="#8b98a5" ' \
           'text-anchor="middle">%s</text>' % (x * U, -y * U, 7 * U, s)


def save(name, items, over='', box=(-100, -60, 100, 60), size=640):
    open(os.path.join(IMG, name + '.svg'), 'w').write(
        shot.svg(items, size, over, tuple(v * U for v in box)))
    print(name + '.svg')


def serpentine(lines, x0, drift=0.0):
    """The pattern as a polyline, each line `drift` further off than the one before."""
    half, gap = 40.0, 80.0 / (lines - 1)
    r, p = gap / 2, []
    reach = half - r
    for i in range(lines):
        x, way = -half + gap * i, -1 if i % 2 == 0 else 1
        p += [(x, -way * reach), (x, way * reach)]
        if i + 1 < lines:
            p += [(x + r - r * math.cos(a * math.pi / 24), way * (reach + r * math.sin(a * math.pi / 24)))
                  for a in range(1, 24)]
    total, out, gone = len(p), [], 0.0
    for k, (x, y) in enumerate(p):
        lean = drift * lines * k / total            # it gains all along the way
        out.append((x0 + x + lean * 0.25, y - lean))
    return out


def stops(joins, off_y, radius):
    """The points where the beam stops along a circle that starts at its right, going up:
    [(x, y, does X go from negative to positive there)], and how many segments it has."""
    u = SDK + '/uvm2-sdk/'
    lib = SDK + '/vectrex-draw/cabi/target/release/libvectrex_draw_cabi.a'
    if not os.path.exists(lib):
        subprocess.run(['cargo', 'build', '--release', '-q'], cwd=SDK + '/vectrex-draw/cabi', check=True)
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(['cc', '-O2', '-w', '-DUVM2_HOST', '-DUVM2_BENCH_NO_CORE1', '-DUVM2_SUBUNITS',
                        '-DUVM2_HZ=0', '-DUVM2_CMD_CAPACITY=65536u', '-I' + u, IMG + '/stops.c',
                        u + 'uvm2_draw.c', u + 'uvm2_hud.c', u + 'uvm2_text.c',
                        u + 'tools/uvm2_host_stubs.c', lib, '-o', tmp + '/stops'], check=True)
        said = subprocess.run([tmp + '/stops', str(joins), str(off_y), str(radius)], check=True,
                              env=dict(os.environ, BENT_DEBUG='1'), capture_output=True, text=True).stderr
    start = re.findall(r'^seg \d+: \w+ +pts \S+ \(([-.\d]+),([-.\d]+)\)->', said, re.M)
    how = re.findall(r'^seg \d+: Y .* X ([-+])\.\.([-+]) (JOINS RUNNING|starts stopped)', said, re.M)
    out = [(float(x), float(y), g > 0 and how[g - 1][1] == '-' and h[0] == '+')
           for g, ((x, y), h) in enumerate(zip(start, how)) if h[2] == 'starts stopped']
    return out, len(how)


def spots(pts, x0, colour='#ffffff'):
    return ''.join('<circle cx="%d" cy="%d" r="%d" fill="%s"/>'
                   % ((x0 + x) * U, -y * U, 1.5 * U, colour) for x, y in pts)


def main():
    bezier, ring, stadium, spline = blocks('curves.md', 'c')[1:5]
    plain = lambda s: s.replace('#include "uvm2_draw.h"', '')
    src = '''#include <vpy.h>
#include "uvm2_draw.h"
%s
%s
static int n;
static void setup(void) { uvm2_draw_curves_long(); }
static void loop(void)
{
    vpy_draw_line(-127, -127, -126, -127, 1);
    switch (n++) {
    case 0: { %s } break;
    case 1: ring(0, 0, 50, 90); break;
    case 2: stadium(90); break;
    case 3: { %s } break;
    }
}
int main(void) { vpy_run(setup, loop); }
''' % (ring, stadium, plain(bezier), spline)
    with tempfile.TemporaryDirectory() as tmp:
        open(tmp + '/main.c', 'w').write(src)
        shots = shot.run([tmp + '/main.c', SDK + '/vpy-c/vpy.c'], [], tmp, range(0, 7))
    drawn = [items for items, _, curves in shots.values() if curves]
    assert len(drawn) == 4, len(drawn)
    curves = [[i for i in items if i[2]] for items in drawn]

    a = list(zip(numbers(bezier, 'ax'), numbers(bezier, 'ay')))
    save('curve-bezier', curves[0], dashed(a[:2]) + dashed(a[2:]) + dots(a), (-80, -14, 80, 62))
    save('curve-ring', curves[1], dots([(50, 0), (0, 50), (-50, 0), (0, -50)]), (-80, -58, 80, 58))
    save('curve-stadium', curves[2], '', (-80, -40, 80, 40))
    s = list(zip(numbers(spline, 'sx'), numbers(spline, 'sy')))
    save('curve-spline', curves[3], dashed(s, '#5b6b7a') + dots(s), (-100, -50, 100, 60))

    # The stops of a circle, as the SDK decides them for each board, and the same circle in straight
    # strokes that leave it by no more than a curve's do (uvm2_bent_tol, 0.12 units).
    r = 50
    sides = math.ceil(math.pi / math.acos(1 - 0.12 / r))
    poly = [(r * math.cos(2 * math.pi * t / sides), r * math.sin(2 * math.pi * t / sides)) for t in range(sides + 1)]
    circle = [(r * math.cos(t * math.pi / 180), r * math.sin(t * math.pi / 180)) for t in range(361)]
    at = lambda x0, p: (90, [(int((x0 + x) * U), int(y * U)) for x, y in p], True)
    pitrex, n = stops(0, 3, r)
    uvmc2, m = stops(1, -12, r)
    print('circle of %d: %d straight strokes; PiTrex %d segments, %d stops; UVMC2 %d, %d'
          % (r, sides, n, len(pitrex), m, len(uvmc2)))
    over = spots(poly[:-1], -125)
    for x0, found in ((0, pitrex), (125, uvmc2)):
        over += spots([(x, y) for x, y, sign in found if not sign], x0)
        over += spots([(x, y) for x, y, sign in found if sign], x0, MARK)
    over += words(-125, -68, '%d straight strokes' % sides) + words(0, -68, 'a curve, PiTrex')
    over += words(125, -68, 'a curve, UVMC2')
    save('curve-stops', [at(-125, poly), at(0, circle), at(125, circle)], over, (-184, -76, 184, 60), 800)
    for k in (10, 20, 35, 80, 110):
        p, q = stops(0, 3, k), stops(1, -12, k)
        print('  radius %d: PiTrex %d stops, UVMC2 %d' % (k, len(p[0]), len(q[0])))

    good, bad = serpentine(7, -50), serpentine(7, 50, 2.0)
    up = lambda p: (90, [(int(x * U), int(y * U)) for x, y in p], True)
    ex, ey = good[-1]
    tick = lambda x0: [(60, [((x0 + ex + 50 + d) * U, ey * U), ((x0 + ex + 50 + d * 2.2) * U, ey * U)], False)
                       for d in (-2.5, 2.5)]
    save('serpentine', [up(good), up(bad)] + tick(-50) + tick(50),
         words(-50, -62, 'right') + words(50, -62, 'drifting'), (-100, -66, 106, 46))

    code = [b for b in blocks('animation.md', 'python') if 'from silhouette' in b][0]
    space = {}
    exec(code, space)
    from silhouette import svg as paths_svg
    open(os.path.join(IMG, 'animation-frame.svg'), 'w').write(tidy(paths_svg(space['frame'](0))))
    print('animation-frame.svg')


def tidy(s):
    return s if s.endswith('\n') else s + '\n'


if __name__ == '__main__':
    main()
