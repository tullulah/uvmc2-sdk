"""silhouette.py -- flat shapes made of beziers, what is in front hiding what is behind, as the
paths of a recording (the bezier kind: vpy-c/vpy.c, rec_bezier). docs/animation.md is the guide.

NOTHING IS TRACED FROM PIXELS. A picture is a list of items, back to front: a closed outline with a
colour (any number: two that touch show an edge only if their colours differ, so parts of one colour
are one silhouette), or an open line. What stays to be drawn of each outline is found by cutting its
own beziers, so a shape that does not move is the same curve in every frame."""
import math
import struct

import numpy as np

EDGE = 125.0            # units: what is further out is not drawn
SAMPLES = 14            # points a bezier is looked at in
BISECT = 12
JOIN = 0.35             # units: two ends this near are one
SHORTEST = 1.2          # units
CRUMB = 8.0             # units: a hole or a rest of an outline smaller than this is not drawn
QUARTERS, LEG_MAX, PIECES_MAX = 4, 31.0, 255
INTENSITY = 95


def spline(points, closed=True, corners=(), tension=1.0):
    """Beziers through the points (Catmull-Rom); `corners`: the indexes where it may turn."""
    p = np.asarray(points, float)
    n = len(p)
    out = [p[0]]
    for i in range(n if closed else n - 1):
        a, b = p[i], p[(i + 1) % n]
        def leg(k, sign):
            if k in corners or (not closed and k in (0, n - 1)):
                return (b - a) / 3 * sign
            before, after = p[k - 1], p[(k + 1) % n]
            d = after - before
            near = np.hypot(*(b - a))
            total = np.hypot(*(p[k] - before)) + np.hypot(*(after - p[k]))
            return d * (near / total if total else 0) / 3 * tension * sign
        out += [a + leg(i, 1), b + leg((i + 1) % n, -1), b]
    return np.array(out)


K = 0.5522847


def ellipse(cx, cy, rx, ry=None):
    ry = rx if ry is None else ry
    u = np.array([[1, 0], [1, K], [K, 1], [0, 1], [-K, 1], [-1, K], [-1, 0], [-1, -K], [-K, -1], [0, -1], [K, -1], [1, -K], [1, 0]])
    return u * [rx, ry] + [cx, cy]


def line(*points):
    p = np.asarray(points, float)
    out = [p[0]]
    for a, b in zip(p, p[1:]):
        out += [a + (b - a) / 3, b - (b - a) / 3, b]
    return np.array(out)


def rounded(x0, y0, x1, y1, r):
    """Clockwise from its top left; r: one radius, or (top, bottom)."""
    rt, rb = r if isinstance(r, tuple) else (r, r)
    m = min((x1 - x0) / 2, (y1 - y0) / 2)
    rt, rb = min(rt, m), min(rb, m)
    h = 1 - K
    def seg(a, b):
        a, b = np.array(a, float), np.array(b, float)
        return [a + (b - a) / 3, b - (b - a) / 3, b]
    def arc(c1, c2, e):
        return [np.array(c1, float), np.array(c2, float), np.array(e, float)]
    p = [np.array([x0 + rt, y1], float)]
    p += seg((x0 + rt, y1), (x1 - rt, y1)) + arc((x1 - rt * h, y1), (x1, y1 - rt * h), (x1, y1 - rt))
    p += seg((x1, y1 - rt), (x1, y0 + rb)) + arc((x1, y0 + rb * h), (x1 - rb * h, y0), (x1 - rb, y0))
    p += seg((x1 - rb, y0), (x0 + rb, y0)) + arc((x0 + rb * h, y0), (x0, y0 + rb * h), (x0, y0 + rb))
    p += seg((x0, y0 + rb), (x0, y1 - rt)) + arc((x0, y1 - rt * h), (x0 + rt * h, y1), (x0 + rt, y1))
    return np.array(p)


def place(path, x=0.0, y=0.0, scale=1.0, deg=0.0, sx=1.0, sy=1.0):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    q = np.asarray(path, float) * [sx, sy] * scale
    return np.stack([q[:, 0] * c - q[:, 1] * s + x, q[:, 0] * s + q[:, 1] * c + y], 1)


def cubics(path):
    return [path[i:i + 4] for i in range(0, len(path) - 1, 3)]


def at(c, t):
    t = np.atleast_1d(t)[:, None]
    u = 1 - t
    return u ** 3 * c[0] + 3 * u * u * t * c[1] + 3 * u * t * t * c[2] + t ** 3 * c[3]


def part(c, t0, t1):
    def left(c, t):
        a, b, d = c[0] + (c[1] - c[0]) * t, c[1] + (c[2] - c[1]) * t, c[2] + (c[3] - c[2]) * t
        e, f = a + (b - a) * t, b + (d - b) * t
        return np.array([c[0], a, e, e + (f - e) * t])
    if t1 < 1:
        c = left(c, t1)
    if t0 > 0:
        c = left(c[::-1], 1 - t0 / t1)[::-1]
    return c


class Area:
    def __init__(self, path):
        t = np.linspace(0, 1, 13)[:-1]
        self.p = np.vstack([at(c, t) for c in cubics(path)])
        self.q = np.roll(self.p, -1, 0)
        self.lo, self.hi = self.p.min(0), self.p.max(0)

    def holds(self, pts):
        out = ((pts >= self.lo) & (pts <= self.hi)).all(1)
        if out.any():
            x, y = pts[out, 0][:, None], pts[out, 1][:, None]
            x0, y0, x1, y1 = self.p[:, 0], self.p[:, 1], self.q[:, 0], self.q[:, 1]
            across = (y0 > y) != (y1 > y)
            dy = np.where(y1 == y0, 1, y1 - y0)
            out[out] = (across & (x < (x1 - x0) * (y - y0) / dy + x0)).sum(1) % 2 == 1
        return out


class Picture:
    def __init__(self):
        self.items = []

    def fill(self, path, colour, within=None, hidden=False):
        """`within`: only where that closed path is. `hidden`: it covers, its own edge is not drawn."""
        self.items.append(('fill', np.asarray(path, float), colour, None if within is None else Area(within), hidden, INTENSITY))

    def line(self, path, intensity=INTENSITY, within=None):
        self.items.append(('line', np.asarray(path, float), None, None if within is None else Area(within), False, intensity))

    def level(self, intensity):
        """The last item's own brightness."""
        self.items[-1] = self.items[-1][:5] + (intensity,)

    def paths(self):
        """What is seen: (intensity, beziers)."""
        areas = [Area(i[1]) if i[0] == 'fill' else None for i in self.items]
        out, whole = [], []
        for k, (kind, path, colour, within, hidden, level) in enumerate(self.items):
            if hidden or level < 4:
                continue
            def seen(pts):
                ok = (np.abs(pts) <= EDGE).all(1)
                if within is not None:
                    ok &= within.holds(pts)
                under = np.zeros(len(pts))
                for j, area in enumerate(areas):
                    if area is None or j == k:
                        continue
                    w = self.items[j][3]
                    h = area.holds(pts)
                    if w is not None and h.any():
                        h &= w.holds(pts)
                    if j > k:
                        ok &= ~h
                    else:
                        under[h] = self.items[j][2]
                return ok if kind == 'line' else ok & (under != colour)
            runs, run = [], []
            ts = np.linspace(0, 1, SAMPLES + 1)
            inner = np.clip(ts, 1e-3, 1 - 1e-3)
            cs = cubics(path)
            flags = seen(np.vstack([at(c, inner) for c in cs])).reshape(len(cs), -1)
            for c, f in zip(cs, flags):
                start = 0.0 if f[0] else None
                if not f[0] and run:
                    runs.append(run)
                    run = []
                for i in range(SAMPLES):
                    if f[i] == f[i + 1]:
                        continue
                    a, b = ts[i], ts[i + 1]
                    for _ in range(BISECT):
                        m = (a + b) / 2
                        if seen(at(c, m))[0] == f[i]:
                            a = m
                        else:
                            b = m
                    if f[i]:
                        run.append(part(c, start, a))
                        runs.append(run)
                        run, start = [], None
                    else:
                        start = b
                if start is not None:
                    run.append(part(c, start, 1.0))
            if run:
                runs.append(run)
            if kind == 'fill' and len(runs) > 1 and flags[0][0] and flags[-1][-1]:
                runs[0] = runs.pop() + runs[0]
            (whole if kind == 'line' or flags.all() else out).extend((level, r) for r in runs)
        pieces = joined([o for o in out if length(o[1]) >= SHORTEST])
        return [o for o in whole if length(o[1]) >= SHORTEST] + [o for o in pieces if length(o[1]) >= CRUMB]


def length(cs):
    return sum(np.hypot(*np.diff(c, axis=0).T).sum() for c in cs)


def joined(paths):
    """Ends that meet (two outlines that cross) are one path: one start of the beam less."""
    done = []
    rest = list(paths)
    while rest:
        level, run = rest.pop(0)
        again = True
        while again and np.hypot(*(run[-1][3] - run[0][0])) > JOIN:
            again = False
            for i, (l, r) in enumerate(rest):
                if l != level or np.hypot(*(r[-1][3] - r[0][0])) <= JOIN:
                    continue
                back = [c[::-1] for c in r[::-1]]
                for q in (r, back):
                    if np.hypot(*(q[0][0] - run[-1][3])) <= JOIN:
                        run = run + q
                        again = True
                        break
                    if np.hypot(*(q[-1][3] - run[0][0])) <= JOIN:
                        run = q + run
                        again = True
                        break
                if again:
                    rest.pop(i)
                    break
        done.append((level, run))
    return done


# what a path takes of the beam's 20 ms on the slower board (measured on a PiTrex; docs/curves.md)
MS_CURVE, MS_UNIT, MS_DASH, DASH_UNITS = 0.32, 0.0031, 0.17, 8.0


def milliseconds(paths):
    return sum(MS_DASH if len(r) == 1 and length(r) < DASH_UNITS else MS_CURVE + MS_UNIT * length(r) for _, r in paths)


def packed(paths):
    """A frame of the recording's table."""
    blob, count = b'', 0
    for level, run in paths:
        small = []
        for c in run:
            n = max(1, math.ceil(np.abs(np.diff(c, axis=0)).max() / LEG_MAX))
            small += [part(c, i / n, (i + 1) / n) for i in range(n)]
        for a in range(0, len(small), PIECES_MAX):
            piece = small[a:a + PIECES_MAX]
            pts = np.vstack([piece[0][:1]] + [c[1:] for c in piece])
            q = np.clip(np.round(pts * QUARTERS), -127 * QUARTERS, 127 * QUARTERS).astype(int)
            whole = q[0] // QUARTERS
            blob += struct.pack('<bbBBBB', int(whole[0]), int(whole[1]), int(level) | 0x80, len(piece), int(q[0][0] - whole[0] * QUARTERS), int(q[0][1] - whole[1] * QUARTERS))
            blob += np.diff(q, axis=0).astype(np.int8).tobytes()
            count += 1
    return struct.pack('<H', count) + blob


def recording(frames):
    at_, offsets = 4 + 4 * len(frames), []
    for b in frames:
        offsets.append(at_)
        at_ += len(b)
    return struct.pack('<I', len(frames)) + struct.pack('<%dI' % len(frames), *offsets) + b''.join(frames)


def c_table(name, table):
    """The recording as a C header, for a game that links it (vpy_draw_recording(NAME, ...))."""
    rows = [', '.join(map(str, table[i:i + 24])) for i in range(0, len(table), 24)]
    return '/* %d bytes, made by silhouette.py: see docs/animation.md */\nstatic const unsigned char %s[] __attribute__((aligned(4))) = {\n%s\n};\n' % (len(table), name, ',\n'.join(rows))


def svg(paths, width=1.4):
    """One picture as an SVG, to look at before any console does."""
    d = ''.join('<path opacity="%.2f" d="M%s%s"/>' % (
        min(1.0, level / INTENSITY), '%.2f %.2f' % tuple(run[0][0]),
        ''.join('C' + ' '.join('%.2f %.2f' % tuple(q) for q in c[1:]) for c in run)) for level, run in paths)
    return ('<svg xmlns="http://www.w3.org/2000/svg" width="600" height="600" viewBox="-130 -130 260 260">'
            '<rect x="-130" y="-130" width="260" height="260" fill="#05070c"/>'
            '<g transform="scale(1,-1)" fill="none" stroke="#bfe8ff" stroke-linecap="round" stroke-width="%s">%s</g></svg>' % (width, d))
