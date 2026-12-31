/* WHAT A CURVE COSTS, AND WHERE ITS TIME GOES. The same path as straight strokes, as uvm2_draw_bent
 * draws it and the fast way (uvm2_draw_curves_fast), counted on the lists the SDK builds for each and
 * played on a model of the console.
 *
 *   tools/build_host_tools.sh
 *   /tmp/uvm2-tools/uvm2_curve_cost            the table
 *   /tmp/uvm2-tools/uvm2_curve_cost 200        200 paths at random of each kind: the averages, and the rules
 *
 * Built with -DUVM2_CMD_MIN_CYCLES=2u it is a PiTrex's pace, two cycles a write.
 *
 *   cycles   the path by itself, from the center and back: 1500 are 1 ms
 *   moving   of them, the beam lit and the ramp running
 *   stops    places on the path where the beam stands still, and the cycles it is lit there: the dots
 *   rest     what is left: the jump, the zero reference, the reset, the beam dark at a stop
 *   off      units: the farthest that the light gets from the path, or a point of the path from the light. Not
 *            for strokes: they run on the card's zero, which this model does not know
 *   BROKEN   a list that asks the console for what it cannot do, by the rules at uvm2_draw_bent: a hold loaded
 *            with the ramp running; X from a negative code to one >= 0 with the ramp running, or a ramp begun
 *            inside the pulse that step makes; two writes of the shift register too close; the zero clamp with
 *            the beam lit. There must be none, and then this returns 0.
 *
 * THE MODEL is the SDK's own numbers: the ramp's tail, X's and Y's offsets and the negative side of X are
 * read from uvm2_draw.c's variables; Y's hold charges with BENT_HOLD_TAU; after a step from a negative code
 * to one >= 0 the DAC reads 128 codes low for 2.35 us (BENT_SIGN_PULSE_CYCLES; docs/curves.md, "The bright
 * dots"); the shift register gives a bit every 2 cycles, from 2 cycles after its write. ONE IS A GUESS: the
 * deflection follows the integrators with a time constant of 6.5 cycles. It fits the sweep at BENT_END_LIT
 * (a corner reached with X at ~70 codes is 0.4 units short after 12 cycles, 0.2 after 16), but it has not
 * been measured.
 *
 * For a console that is NOT as the SDK thinks: TAIL, OFF_X, OFF_Y (cycles, codes) and LAG in the environment
 * change the model and leave the lists as they are. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "uvm2_bus.h"
#include "uvm2_draw.h"

uvm2_stats_t uvm2_stats;
uint32_t uvm2_exec(const uint8_t *c, uint32_t n) { (void)c; (void)n; return 0; }
extern volatile uint32_t DRAW_SCALE;
extern volatile int32_t uvm2_zero_every;
extern volatile float uvm2_bent_tail, uvm2_bent_off_x, uvm2_bent_xneg, uvm2_bent_fast_xneg;

#ifndef UVM2_CMD_MIN_CYCLES
#define UVM2_CMD_MIN_CYCLES 1u
#endif
#define PULSE    (2.35 / 0.6667)        /* cycles */
#define HOLD_TAU 0.7
#define SR_BUSY  19                     /* BENT_SR_BUSY */
#define STEPS    10                     /* of a cycle */
#define TURN     6.2831853f
#define POINTS   4096                   /* a curve takes 1024 */
enum { STROKES, BENT, FAST, WAYS };

static float s_x[POINTS + 1], s_y[POINTS + 1];
static int s_n;
static float s_step = 1.5f;             /* units between points: a baked bezier's */
static double s_tail, s_ox, s_oy, s_lag;

typedef struct { double cycles, moving, lit, off; int stops, broken; } cost_t;

static double env(const char *name, double usual) { return getenv(name) ? atof(getenv(name)) : usual; }

static double distance(double x, double y, int i)               /* to the path's segment i */
{
    const double dx = s_x[i + 1] - s_x[i], dy = s_y[i + 1] - s_y[i], l = dx * dx + dy * dy;
    double f = l > 1e-9 ? ((x - s_x[i]) * dx + (y - s_y[i]) * dy) / l : 0;
    f = f < 0 ? 0 : f > 1 ? 1 : f;
    return hypot(x - s_x[i] - dx * f, y - s_y[i] - dy * f);
}

/* the list so far, the path's own commands being those from `from` on */
static cost_t play(uint32_t from)
{
    static float tx[60000], ty[60000];
    const uint8_t *list = uvm2_list_buffer();
    const uint32_t to = uvm2_list_commands();
    const double h = 1.0 / STEPS, charge = 1 - exp(-h / HOLD_TAU), follow = s_lag > 0 ? 1 - exp(-h / s_lag) : 1;
    double t = 0, begins = 0, end = -99, hold = 0, x = 0, y = 0, bx = 0, by = 0, pulse = -99, shift = -99, still = 0, dark = 0;
    int dac = 0, mux = 0, channel = 0, t1 = 0, sr = 0, lit = 0, mine = 0, begun = 0, n = 0;
    cost_t w;
    memset(&w, 0, sizeof w);
    for (uint32_t i = 0; i < to; i++) {
        const uint32_t v = list[i * 3] | (uint32_t)list[i * 3 + 1] << 8 | (uint32_t)list[i * 3 + 2] << 16, d = v & 255u;
        const uint32_t gap = UVM2_CMD_DELAY(v), lasts = gap + 1u < UVM2_CMD_MIN_CYCLES ? UVM2_CMD_MIN_CYCLES : gap + 1u;
        const int ramp = t < end + s_tail;
        if (i == from) mine = 1, begins = t;
        switch (v >> 8 & 15u) {
        case UVM2_VIA_PORTA:
            if (dac < 0 && (int8_t)d >= 0) pulse = t + PULSE, w.broken |= ramp && begun;
            w.broken |= mux && ramp;
            dac = (int8_t)d;
            break;
        case UVM2_VIA_PORTB: mux = !(d & 1u), channel = d >> 1 & 3, w.broken |= mux && ramp; break;
        case UVM2_VIA_T1CL: t1 = (int)d; break;
        case UVM2_VIA_T1CH: w.broken |= mux || (begun && t < pulse); end = t + (double)(d << 8 | (uint32_t)t1); break;
        case UVM2_VIA_SR: w.broken |= t - shift < SR_BUSY && (d || sr); sr = (int)d, shift = t; break;
        case UVM2_VIA_PCR: if (!(d & 2u)) x = y = 0, w.broken |= lit; break;
        }
        for (uint32_t s = 0; s < lasts * STEPS; s++) {
            const double now = t + (s + 0.5) * h, out = now < pulse ? dac - 128 : dac;
            const int runs = now < end + s_tail, bit = (int)floor((now - shift) / 2) - 1;
            if (bit >= 0) lit = sr >> (bit > 7 ? 0 : 7 - bit) & 1;
            if (mux && channel == 0) hold += (out - hold) * charge;
            if (runs) {
                x += ((out < 0 ? out * (1 + (uvm2_bent_fast ? uvm2_bent_fast_xneg : uvm2_bent_xneg) * 0.01) : out) + s_ox) * h / DRAW_SCALE;
                y += (hold + s_oy) * h / DRAW_SCALE;
            }
            bx += (x - bx) * follow, by += (y - by) * follow;
            if (!mine) continue;
            if (!begun) {                                       /* lit for the first time since the jump */
                dark = lit ? (dark > 8 ? dark : 0) : dark + h;
                begun = lit && dark > 8;
            }
            if (!begun) continue;
            if (lit && runs) {
                if (still > 2) w.stops++;
                w.moving += h, still = 0;
            } else still += h, w.lit += lit ? h : 0;
            if (lit && s % 5 == 0 && n < 60000) tx[n] = (float)bx, ty[n++] = (float)by;
        }
        t += lasts;
    }
    w.cycles = t - begins;
    for (int k = 0; k < n; k++) {
        double least = 1e9;
        for (int i = 0; i + 1 < s_n; i++) { const double q = distance(tx[k], ty[k], i); if (q < least) least = q; }
        if (least > w.off) w.off = least;
    }
    for (int i = 0; i < s_n; i++) {
        double least = 1e9;
        for (int k = 0; k < n; k++) { const double q = hypot(tx[k] - s_x[i], ty[k] - s_y[i]); if (q < least) least = q; }
        if (least > w.off) w.off = least;
    }
    return w;
}

/* the path as straight strokes that leave it by no more than a curve's flat segments do. Returns how many */
static int strokes(void)
{
    int x = (int)lroundf(s_x[0] * 16), y = (int)lroundf(s_y[0] * 16), many = 0;
    uvm2_draw_penup();
    uvm2_draw_move_abs_q4(x, y);
    for (int a = 0, b; a < s_n - 1; a = b) {
        for (b = a + 1; b < s_n - 1; b++) {
            const double dx = s_x[b + 1] - s_x[a], dy = s_y[b + 1] - s_y[a], l = hypot(dx, dy);
            int k = a + 1;
            while (k <= b && l > 1e-3 && fabs((s_x[k] - s_x[a]) * dy - (s_y[k] - s_y[a]) * dx) <= uvm2_bent_tol * l) k++;
            if (k <= b) break;
        }
        const int nx = (int)lroundf(s_x[b] * 16), ny = (int)lroundf(s_y[b] * 16);
        uvm2_draw_delta_q4(nx - x, ny - y);
        x = nx, y = ny, many++;
    }
    return many;
}

static cost_t cost(int way, int *many)
{
    uvm2_frame_begin();
    uvm2_draw_intensity(90);
    uvm2_draw_reset();
    const uint32_t from = uvm2_list_commands();
    uvm2_bent_fast = way == FAST;
    if (way == STROKES) *many = strokes();
    else uvm2_draw_curve(s_x, s_y, s_n);
    uvm2_draw_reset();
    const cost_t w = play(from);
    uvm2_frame_end();
    return w;
}

/* ── paths ───────────────────────────────────────────────────────────────────────────────── */
static void to(float x, float y) { if (s_n < POINTS) s_x[s_n] = x, s_y[s_n] = y, s_n++; }
static void line(float x, float y)
{
    const float x0 = s_x[s_n - 1], y0 = s_y[s_n - 1], n = ceilf(hypotf(x - x0, y - y0) / s_step);
    for (float i = 1; i <= n; i++) to(x0 + (x - x0) * i / n, y0 + (y - y0) * i / n);
}
/* an ellipse's arc, turned by `lean` */
static void arc(float x, float y, float rx, float ry, float a0, float a1, float lean)
{
    const float n = ceilf(fabsf(a1 - a0) * fmaxf(rx, ry) / s_step) + 2, c = cosf(lean), s = sinf(lean);
    for (float i = 0; i <= n; i++) {
        const float a = a0 + (a1 - a0) * i / n, u = rx * cosf(a), v = ry * sinf(a);
        to(x + u * c - v * s, y + u * s + v * c);
    }
}
static void box(float w, float h, float r)
{
    arc(w - r, h - r, r, r, 0, TURN / 4, 0), arc(r - w, h - r, r, r, TURN / 4, TURN / 2, 0);
    arc(r - w, r - h, r, r, TURN / 2, TURN * 0.75f, 0), arc(w - r, r - h, r, r, TURN * 0.75f, TURN, 0);
    to(w, h - r);
}
/* the starter kit's curve_demo, its third page */
static void serpentine(float lines)
{
    const float gap = 160.f / (lines - 1), r = gap / 2, reach = 80 - r;
    to(-80, reach);
    for (int i = 0; i < (int)lines; i++) {
        const float x = -80 + gap * (float)i;
        line(x, i & 1 ? reach : -reach);
        if (i + 1 < (int)lines) arc(x + r, i & 1 ? reach : -reach, r, r, TURN / 2, i & 1 ? 0 : TURN, 0);
    }
}

static const char *const KIND[] = { "ellipses", "arcs", "rounded boxes", "waves", "zigzags", "spirals", "lines", "far points" };
#define KINDS (int)(sizeof KIND / sizeof *KIND)
static float any(float a, float b) { return a + (b - a) * (float)(rand() % 32768) / 32767.f; }
static void random_path(int kind)
{
    const float x = any(-40, 40), y = any(-40, 40), a = any(0, TURN), r = any(1, 70);
    s_n = 0;
    switch (kind) {
    case 0: arc(x, y, r, any(1, 70), a, a + (rand() & 1 ? TURN : -TURN), any(0, TURN)); break;
    case 1: arc(x, y, r, r, a, a + any(0.3f, 5), 0); break;
    case 2: { const float w = any(5, 90), h = any(5, 90); box(w, h, any(0.5f, 0.95f * fminf(w, h))); break; }
    case 3: { const float k = any(0.03f, 0.4f), c = cosf(a), s = sinf(a);
              for (int i = 0; i <= 130; i++) { const float u = (float)i * 1.3f - 85, v = r / 2 * sinf(k * u); to(u * c - v * s, u * s + v * c); } break; }
    case 4: { const int n = 3 + rand() % 12; to(-90, -r); for (int i = 1; i <= n; i++) line(-90 + 180.f * (float)i / (float)n, i & 1 ? r : -r); break; }
    case 5: for (int i = 0; i <= 200; i++) to(r * (float)i / 200 * cosf(a + (float)i * 0.12f), r * (float)i / 200 * sinf(a + (float)i * 0.12f)); break;
    case 6: to(any(-110, 110), any(-110, 110)); line(any(-110, 110), any(-110, 110)); to(s_x[s_n - 1] + 1, s_y[s_n - 1]); break;
    default: { const int n = 3 + rand() % 9; for (int i = 0; i < n; i++) to(any(-100, 100), any(-100, 100)); break; }
    }
    if (s_n > 1024) s_n = 1024;
}

/* ── what it says ────────────────────────────────────────────────────────────────────────── */
static void row(const char *name, cost_t w)
{
    printf("  %-22s %6.0f %6.2f ms %7.0f %6d %6.0f %7.0f", name, w.cycles, w.cycles / 1500, w.moving, w.stops, w.lit, w.cycles - w.moving - w.lit);
}
static int table(const char *name, void (*path)(float), float size)
{
    char s[40];
    int many = 0, broken = 0;
    s_step = 0.5f, s_n = 0, path(size);                         /* strokes may join anywhere */
    cost_t w = cost(STROKES, &many);
    printf("%s %.0f\n", name, size);
    sprintf(s, "%d straight strokes", many);
    row(s, w), printf("\n");
    s_step = 1.5f, s_n = 0, path(size);
    for (int way = BENT; way <= FAST; way++) {
        w = cost(way, 0), broken += w.broken;
        row(way == FAST ? "a fast curve" : "a curve", w), printf(" %7.2f%s\n", w.off, w.broken ? "  BROKEN" : "");
    }
    return broken;
}
static void circle(float r) { arc(0, 0, r, r, 0, TURN, 0); }
static void stadium(float r) { arc(35, 0, r, r, -TURN / 4, TURN / 4, 0), line(-35, r), arc(-35, 0, r, r, TURN / 4, TURN * 0.75f, 0), line(35, -r); }
static void round_box(float r) { box(60, 40, r); }

int main(int argc, char **argv)
{
    static const float R[] = { 8, 20, 40, 60, 100 };
    int broken = 0;
    uvm2_draw_init();
    uvm2_set_refresh(0);
    uvm2_zero_every = 0;
    uvm2_curve_bent = 1;
    s_tail = env("TAIL", uvm2_bent_tail), s_ox = env("OFF_X", uvm2_bent_off_x), s_oy = env("OFF_Y", uvm2_bent_off_y * 0.01), s_lag = env("LAG", 6.5);
    if (argc > 1) {
        const int many = atoi(argv[1]);
        double all[2] = { 0, 0 };
        printf("%d paths of each kind, a curve and a fast curve\n%-16s %15s %6s %14s %14s %14s\n", many, "", "cycles", "", "stops", "lit there", "off, average");
        for (int kind = 0; kind < KINDS; kind++) {
            cost_t sum[2];
            memset(sum, 0, sizeof sum);
            for (int i = 0; i < many; i++) {
                srand((unsigned)(kind * 100003 + i));
                random_path(kind);
                for (int k = 0; k < 2; k++) {
                    const cost_t w = cost(k ? FAST : BENT, 0);
                    sum[k].cycles += w.cycles, sum[k].stops += w.stops, sum[k].lit += w.lit, sum[k].off += w.off;
                    if (w.broken) sum[k].broken++, printf("  BROKEN: %s %d, %s\n", KIND[kind], i, k ? "fast" : "not fast");
                }
            }
            for (int k = 0; k < 2; k++) all[k] += sum[k].cycles, broken += sum[k].broken;
            const double n = many;
            printf("%-16s %7.0f %7.0f %5.0f%% %7.1f %6.1f %7.0f %6.0f %7.2f %6.2f\n", KIND[kind], sum[0].cycles / n, sum[1].cycles / n, 100 * sum[1].cycles / sum[0].cycles,
                   sum[0].stops / n, sum[1].stops / n, sum[0].lit / n, sum[1].lit / n, sum[0].off / n, sum[1].off / n);
        }
        printf("all of them: %.0f%% of the cycles, %d lists broken\n", 100 * all[1] / all[0], broken);
        return broken != 0;
    }
    printf("  %-22s %6s %9s %7s %6s %6s %7s %7s\n", "", "cycles", "", "moving", "stops", "lit", "rest", "off");
    for (unsigned i = 0; i < sizeof R / sizeof *R; i++) broken += table("a circle of radius", circle, R[i]);
    broken += table("the stadium of docs/curves.md, its ends of radius", stadium, 30);
    broken += table("a box of 120 by 80, its corners of radius", round_box, 8);
    broken += table("the serpentine of the starter kit's curve_demo, lines:", serpentine, 7);
    return broken != 0;
}
