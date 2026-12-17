#include <time.h>
/* RUNS REPLAYED ON THE HOST: the command list the real emitter builds for one of tramos'
 * pieces, decoded, and played through the analog section as the scope measured it on the
 * UVMC2 (tramos, 2026-12-17):
 *
 *   - every command takes (1 + delay) bus cycles of 0.4165 us, T1 counts the same cycles;
 *   - X integrates the DAC (+0.77 codes: what code 0 really gives) while the ramp is on, and
 *     1.2 us more after T1 runs out (RAMP's slow fall);
 *   - 62.6 code x us is one unit (a stroke of known length against a DAC ramp, same probes);
 *   - each DAC step from a negative code to one >= 0 moves X 1.35 units towards -X (Q303);
 *   - Y integrates its sample-and-hold, loaded with the DAC while the mux is on (PB0 = 0).
 *
 *   cc -O2 -w -DUVM2_HOST -DUVM2_BENCH_NO_CORE1 -DUVM2_SUBUNITS -DUVM2_HZ=0 \
 *      -DUVM2_CMD_CAPACITY=65536u -I. -o /tmp/replay tools/uvm2_runs_replay.c uvm2_draw.c \
 *      uvm2_hud.c uvm2_text.c tools/uvm2_host_stubs.c <vectrex-draw cabi .a>
 *   /tmp/replay PIECE METHOD [-v]      METHOD 0 runs, 2 strokes
 *   /tmp/replay E [PATH] [-v]          ENCAJE's figures (hardware/pitrex/encaje), walked as it
 *                                      walks them; prints each path's lit start and end, and
 *                                      with TRACE=file the lit beam, for tools/uvm2_trace_png.py
 *
 * The figure mode also needs what a piece never met: the zero clamp (PCR CA2 low: X and Y
 * back to 0), the blank (the SR, or PCR CB2) and the mux's select (PB1-2: only 00 loads Y).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include "uvm2_bus.h"
#include "uvm2_draw.h"

uvm2_stats_t uvm2_stats;
extern volatile uint32_t DRAW_SCALE;
uint32_t uvm2_exec(const uint8_t *c, uint32_t n);
void     uvm2_bus_delay(uint32_t c) { (void)c; }
void     uvm2_via_write(uint32_t r, uint32_t d) { (void)r; (void)d; }
static const uint8_t *g_list; static uint32_t g_n;
uint32_t uvm2_exec(const uint8_t *c, uint32_t n){ g_list = c; g_n = n; return 0; }

#define US_PER_CYCLE 0.4165
#define TAIL_US      1.2
#define CODE_US_UNIT 63.2
#define CODE_US_UNIT_Y 64.6
#define OFF_X        0.84
#define OFF_Y        2.1
#define CROSS        1.35

#include "../../hardware/pitrex/encaje/src/encaje_vec.h"

/* encaje.c's draw_vec_path, its smooth paths and its strokes, without the knobs */
static void encaje_path(const uint8_t *p, int ox, int oy)
{
    uvm2_draw_reset();
    uvm2_draw_intensity(p[0]);
    if (p[3] & 1) {
        static float x[128], y[128];
        int n = 0;
        float px = (float)((int8_t)p[2] + ox), py = (float)((int8_t)p[1] + oy);
        x[n] = px, y[n] = py, n++;
        const uint8_t *c = p + 5;
        for (; *c != 0x02; ) {
            if (*c == 0xFF) {
                py += (float)(int8_t)c[1], px += (float)(int8_t)c[2];
                if (n < 128) x[n] = px, y[n] = py, n++;
                c += 3;
            } else c++;
        }
        if (p[3] & 2) {
            c++;
            int m = c[0] > 128 ? 128 : c[0];
            c++;
            for (int i = 0; i < m; i++, c += 4) {
                x[i] = (float)ox + (float)(int16_t)(c[0] | c[1] << 8) * (1.f / 16.f);
                y[i] = (float)oy + (float)(int16_t)(c[2] | c[3] << 8) * (1.f / 16.f);
            }
            n = m;
        }
        if (getenv("IDEAL")) { FILE *f = fopen(getenv("IDEAL"), "a"); for (int i = 0; i < n; i++) fprintf(f, "%.3f %.3f\n", x[i], y[i]); fprintf(f, "\n"); fclose(f); }
        if (getenv("LINES")) {   /* the reference: the same points as the SDK's strokes */
            uvm2_draw_penup();
            uvm2_draw_move_abs((int)lrintf(x[0]), (int)lrintf(y[0]));
            for (int i = 1; i < n; i++) uvm2_draw_delta((int)lrintf(x[i]) - (int)lrintf(x[i - 1]), (int)lrintf(y[i]) - (int)lrintf(y[i - 1]));
            return;
        }
        if (n >= 2) { if (getenv("BENT")) uvm2_draw_bent(x, y, n); else uvm2_draw_curve(x, y, n); }
        return;
    }
    uvm2_draw_penup();
    uvm2_draw_move_abs((int8_t)p[2] + ox, (int8_t)p[1] + oy);
    for (const uint8_t *c = p + 5; *c != 0x02; ) {
        if (*c == 0xFF) { uvm2_draw_delta((int8_t)c[2], (int8_t)c[1]); c += 3; }
        else c++;
    }
}

static int piece_points(int p, float r, float *x, float *y)
{
    float a0 = 45.f * (float)p, a1 = a0 + 45.f;
    int n = (int)((a1 - a0) / 5.f + 0.5f) + 1;
    const float am = (a0 + a1) * 0.5f * 0.017453293f;
    const float cx = -r * sinf(am), cy = -r * cosf(am);
    for (int i = 0; i < n; i++) {
        const float a = (a0 + (a1 - a0) * (float)i / (float)(n - 1)) * 0.017453293f;
        x[i] = cx + r * sinf(a), y[i] = cy + r * cosf(a);
    }
    return n;
}

/* the generated shapes of ENCAJE, for the bezier builder (mode K: the knot, F: one petal) */
typedef struct { float tube, cy, sy, cx, sx; } rk_t;
static void rk_at(void *ctx, float t, float *ox, float *oy)
{
    const rk_t *q = (const rk_t *)ctx;
    const float r = 2.f + q->tube * cosf(5.f * t);
    float x = r * cosf(3.f * t), y = r * sinf(3.f * t), z = q->tube * sinf(5.f * t);
    float x1 = x * q->cy + z * q->sy, z1 = -x * q->sy + z * q->cy;
    float y1 = y * q->cx - z1 * q->sx, z2 = y * q->sx + z1 * q->cx;
    const float persp = 9.f / (9.f + z2);
    *ox = 30.f * x1 * persp, *oy = 30.f * y1 * persp + 8.f;
}
typedef struct { float r0, r1, w, phi; } rp_t;
static void rp_at(void *ctx, float t, float *x, float *y)
{
    const rp_t *q = (const rp_t *)ctx;
    const float u = q->r0 + (q->r1 - q->r0) * 0.5f * (1.f - cosf(t)), v = q->w * sinf(t);
    const float rr = sqrtf(u * u + v * v), a = q->phi + atan2f(v, u) + 0.006f * rr;
    *x = rr * cosf(a), *y = rr * sinf(a) + 10.f;
}

int main(int argc, char **argv)
{
    const int fig = argc > 1 && argv[1][0] == 'E';
    const int yprobe = argc > 1 && argv[1][0] == 'P';   /* P YCODE XCODE NWRITES: tramos' probe 2 */
    const int p = argc > 1 ? atoi(argv[1]) : 5, m = argc > 2 ? atoi(argv[2]) : (fig ? -1 : 0);
    const int verbose = argc > 3 && !yprobe;
    /* the SDK's defaults, each one overridable from the environment to try another */
    if (getenv("L"))    uvm2_runs_len = atof(getenv("L"));
    if (getenv("YONCE")) uvm2_runs_yonce = atof(getenv("YONCE"));
    if (getenv("YUP"))  uvm2_runs_yup = atof(getenv("YUP"));
    if (getenv("YDN"))  uvm2_runs_ydn = atof(getenv("YDN"));
    if (getenv("WIN"))  uvm2_runs_win = atof(getenv("WIN"));
    if (getenv("WNEG")) uvm2_runs_wneg = atof(getenv("WNEG"));
    if (getenv("YC"))   uvm2_runs_cross = atof(getenv("YC"));
    if (getenv("OX"))   uvm2_runs_off_x = atof(getenv("OX"));
    if (getenv("OY"))   uvm2_runs_off_y = atof(getenv("OY"));
    if (getenv("AUTODIR")) uvm2_curve_autodir = atoi(getenv("AUTODIR"));
    if (getenv("SMOOTH")) uvm2_bent_smooth = atoi(getenv("SMOOTH"));
    if (getenv("STRAIGHT")) uvm2_curve_straight = atoi(getenv("STRAIGHT"));
    if (getenv("DIM")) uvm2_bent_end_dim = atoi(getenv("DIM"));
    if (getenv("SMAX")) uvm2_bent_steep_max = atof(getenv("SMAX"));
    if (getenv("SPEED")) uvm2_bent_speed = atof(getenv("SPEED"));
    uvm2_draw_init();
    if (getenv("SCALE")) DRAW_SCALE = (uint32_t)atoi(getenv("SCALE")); else DRAW_SCALE = 152;
    uvm2_frame_begin();
    float x[16], y[16];
    const int n = (fig || yprobe) ? 0 : piece_points(p, getenv("RAD") ? (float)atof(getenv("RAD")) : 40.f, x, y);
    if (argc > 1 && (argv[1][0] == 'K' || argv[1][0] == 'F')) {
        uvm2_draw_reset();
        uvm2_draw_intensity(100);
        uvm2_bz_begin();
        if (argv[1][0] == 'K') {
            rk_t q = { 0.95f, 1.f, 0.f, cosf(0.6f), sinf(0.6f) };
            if (getenv("KPTS")) {     /* the knot sampled densely, drawn as plain points */
                static float x[1024], y[1024]; int kn = atoi(getenv("KPTS"));
                for (int k = 0; k < kn; k++) rk_at(&q, 6.28318531f * k / (kn - 1), &x[k], &y[k]);
                fprintf(stderr, "pieces %d\n", uvm2_draw_curve(x, y, kn));
                goto drawn;
            }
            uvm2_bz_fn(rk_at, &q, 0.f, 6.28318531f, argc > 2 ? atoi(argv[2]) : 90);
        } else {
            float sc_ = getenv("SC") ? (float)atof(getenv("SC")) : 1.f;
            rp_t q = { 10.f * sc_, 84.f * sc_ * (getenv("BR") ? (float)atof(getenv("BR")) : 1.f), 11.f * sc_, argc > 2 ? (float)atof(argv[2]) : 0.f };
            if (getenv("PTS")) {      /* the petal as ENCAJE sampled it: 25 points */
                static float x[25], y[25];
                for (int k = 0; k < 25; k++) rp_at(&q, 6.28318531f * k / 24.f, &x[k], &y[k]);
                uvm2_bz_begin();
                fprintf(stderr, "pieces %d\n", uvm2_draw_curve(x, y, 25));
                goto drawn;
            }
            uvm2_bz_fn(rp_at, &q, 0.f, 6.28318531f, 8);
        }
        if (getenv("IDEAL")) {    /* the function itself, finely */
            FILE *f = fopen(getenv("IDEAL"), "w");
            for (int i = 0; i <= 2000; i++) { float x, y; float t = 6.28318531f * i / 2000.f;
                if (argv[1][0] == 'K') { rk_t q = { 0.95f, 1.f, 0.f, cosf(0.6f), sinf(0.6f) }; rk_at(&q, t, &x, &y); }
                else { float sc_ = getenv("SC") ? (float)atof(getenv("SC")) : 1.f;
            rp_t q = { 10.f * sc_, 84.f * sc_ * (getenv("BR") ? (float)atof(getenv("BR")) : 1.f), 11.f * sc_, argc > 2 ? (float)atof(argv[2]) : 0.f }; rp_at(&q, t, &x, &y); }
                fprintf(f, "%.3f %.3f\n", x, y); }
            fclose(f);
        }
        fprintf(stderr, "pieces %d\n", uvm2_bz_draw());
        int reps_ = getenv("REPEAT") ? atoi(getenv("REPEAT")) : 0, pcs_ = 0;
        clock_t c0_ = clock();
        for (int rep = reps_; rep > 0; rep--) {   /* for a profiler */
            uvm2_draw_reset();
            uvm2_bz_begin();
            if (argv[1][0] == 'K') { rk_t q = { 0.95f, 1.f, 0.f, cosf(0.6f), sinf(0.6f) }; uvm2_bz_fn(rk_at, &q, 0.f, 6.28318531f, 90); }
            else { rp_t q = { 10.f, 84.f, 11.f, 0.5f }; uvm2_bz_fn(rp_at, &q, 0.f, 6.28318531f, 8); }
            pcs_ += uvm2_bz_draw();
            uvm2_list_rewind(0, 0);
        }
        if (reps_) fprintf(stderr, "repeat: %.1f us a draw, %d pieces a draw\n", (double)(clock() - c0_) * 1e6 / CLOCKS_PER_SEC / reps_, pcs_ / reps_);
    drawn:;
    } else if (yprobe) {
        uvm2_draw_ywrite_probe(0.f, 0.f, atoi(argv[3]), atoi(argv[2]), 16, 40, atoi(argv[4]));
    } else if (fig) {
        uvm2_curve_runs = getenv("CURVE") ? 0 : 1;
        if (m >= 0) {                 /* enc_path: the dark mark first, as encaje.c does */
            uvm2_draw_reset();
            uvm2_draw_intensity(0);
            uvm2_draw_penup();
            uvm2_draw_move_abs(0, 120);
            uvm2_draw_dwell(150);
        }
        for (int i = 0; i < VEC_ENCAJE_PATHS; i++)
            if (m < 0 || m == i) encaje_path(vec_encaje[i], getenv("DX") ? atoi(getenv("DX")) : 0,
                                             getenv("DY") ? atoi(getenv("DY")) : 0);
    } else {
    uvm2_draw_reset();
    uvm2_draw_intensity(0x7F);
    if (m == 2) {
        uvm2_draw_penup();
        int cx = (int)lroundf(x[0]), cy = (int)lroundf(y[0]);
        uvm2_draw_move_abs(cx, cy);
        for (int k = 1; k < n; k++) {
            const int nx = (int)lroundf(x[k]), ny = (int)lroundf(y[k]);
            uvm2_draw_delta(nx - cx, ny - cy);
            cx = nx, cy = ny;
        }
    } else {
        uvm2_curve_runs = 1;
        uvm2_draw_curve(x, y, n);
    }
    }
    uvm2_frame_end();
    if (getenv("SAVE")) { FILE *f = fopen(getenv("SAVE"), "wb"); fwrite(g_list, 3, g_n, f); fclose(f); }
    static uint8_t lbuf[65536 * 3];
    if (getenv("LIST")) {             /* play a list read off the console (list_dump.py) instead */
        FILE *f = fopen(getenv("LIST"), "rb");
        g_n = (uint32_t)(fread(lbuf, 1, sizeof lbuf, f) / 3); fclose(f); g_list = lbuf;
    }

    /* play it */
    const double tau = getenv("TAU") ? atof(getenv("TAU")) : 0.3;      /* the hold's charge, us */
    const int ret_on = getenv("RET") ? atoi(getenv("RET")) : 0;
    const double a_up = getenv("AUP") ? atof(getenv("AUP")) : 0.055, t_up = getenv("TUP") ? atof(getenv("TUP")) : 70;
    const double a_dn = getenv("ADN") ? atof(getenv("ADN")) : 0.14, t_dn = getenv("TDN") ? atof(getenv("TDN")) : 150;
    double ydev = 0;
    const double da_r = getenv("DAR") ? atof(getenv("DAR")) : 0, da_t = getenv("DAT") ? atof(getenv("DAT")) : 100;
    const double da_r2 = getenv("DAR2") ? atof(getenv("DAR2")) : 0, da_t2 = getenv("DAT2") ? atof(getenv("DAT2")) : 1000;
    double vb = 0, vb2 = 0;
    const double leak_y = getenv("LEAKY") ? atof(getenv("LEAKY")) : 0.0;   /* us, 0: none */
    const double leak_x = getenv("LEAKX") ? atof(getenv("LEAKX")) : 0.0;
    const double creep = getenv("CREEP") ? atof(getenv("CREEP")) : 0.0;  /* codes/us, < 0 */
    /* Q303'S TURN-OFF, MEASURED (2026-12-17, second console, VOUT at IC304 pin 1 against E): when
     * the DAC goes from negative to >= 0 it gives (new - 128) for 2.35 us at a new value of 1,
     * 2.16 at 30, ~1.7 at 100 -- the new value sets it, the old one does not. In E cycles here,
     * since this simulator's time unit is US_PER_CYCLE per cycle (fitted), not 0.667 us.
     * GLITCH (us of real time) overrides with a fixed length; GLITCH_OLD=1 is the old 0.67. */
    const double gl = getenv("GLITCH") ? atof(getenv("GLITCH")) : -1.0;
    const double E_US = 0.6667;
    /* a bus write costs 1 cycle on the UVMC2, 2 on the PiTrex (BOARD=pitrex) */
    const int write_cycles = getenv("BOARD") && getenv("BOARD")[0] == 'p' ? 2 : 1;
    double t = 0, t1_end = -1, X = 0, Y = 0, hold = 0, glitch_until = -1;
    /* SIM_OY: what Y's DAC code 0 moves. 2.1 was runs' (Y written with the ramp running); the
     * console's photos of uvm2_draw_bent (Y loaded with the ramp stopped) put it at ~1.05 */
    const double off_y_sim = getenv("SIM_OY") && *getenv("SIM_OY") ? atof(getenv("SIM_OY")) : OFF_Y;
    int dac = 0, mux = 0, ramps = 0, sel = 0, zero = 0, lit = 0, lit_sr = 0, sr_used = 0, pcr = 0;
    FILE *tr = getenv("TRACE") ? fopen(getenv("TRACE"), "w") : NULL;
    int was_lit = 0, path = 0;
    double lx0 = 0, ly0 = 0, lt0 = 0;
    double jump_x = 0, jump_y = 0; int jumped = 0;
    uint32_t t1l = 0;
    for (uint32_t i = 0; i < g_n; i++) {
        uint32_t v = (uint32_t)g_list[i*3] | ((uint32_t)g_list[i*3+1] << 8) | ((uint32_t)g_list[i*3+2] << 16);
        uint32_t reg = (v >> 8) & 0xF, d = UVM2_CMD_DELAY(v), data = v & 0xFF;
        const double dt = ((1 + d) < (uint32_t)write_cycles ? write_cycles : (1 + d)) * US_PER_CYCLE;
        if (getenv("DUMP") && fig && t > (getenv("DUMP_T") ? atof(getenv("DUMP_T")) : 300)) {
            static const char *rn[16] = { "ORB","ORA","DDRB","DDRA","T1CL","T1CH","T1LL","T1LH","T2L","T2H","SR","ACR","PCR","IFR","IER","ORA2" };
            printf("W %7.2f us %-4s %4d  X %6.2f Y %6.2f\n", t, rn[reg], reg == UVM2_VIA_PORTA ? (int)(int8_t)data : (int)data, X, Y);
        }
        if (reg == UVM2_VIA_PORTA) {
            const int nd = (int8_t)data;
            /* the sign bit stays on for `gl` us when it falls: the DAC sees nd - 128 */
            if (dac < 0 && nd >= 0) {
                const double real_us = getenv("GLITCH_OLD") && *getenv("GLITCH_OLD") ? 0.67 * E_US / US_PER_CYCLE
                                     : gl >= 0 ? gl : 2.35 - 0.0054 * nd;
                glitch_until = t + real_us / E_US * US_PER_CYCLE;
            }
            dac = nd;
        } else if (reg == UVM2_VIA_PORTB) {
            mux = (data & 1) == 0, sel = (data >> 1) & 3;
        } else if (reg == UVM2_VIA_PCR) {
            pcr = data, zero = !(data & UVM2_PCR_ZERO_OFF);
        } else if (reg == UVM2_VIA_SR) {
            sr_used = 1, lit_sr = data != 0;
        } else if (reg == UVM2_VIA_T1CL) {
            t1l = data;
        } else if (reg == UVM2_VIA_T1CH) {
            const double was = t1_end;
            t1_end = t + ((data << 8) | t1l) * US_PER_CYCLE;
            if (!(t < was + TAIL_US)) {
                ramps++;
                if (ramps == 2 && !jumped) { jump_x = X; jump_y = Y; jumped = 1; }
            }
        }
        for (double s = 0; s < dt; s += 0.01) {
            const double h = s + 0.01 > dt ? dt - s : 0.01, now = t + s;
            const double out = now < glitch_until ? (double)dac - 128.0 : (double)dac;
            if (mux && sel == 0) hold += (out - hold) * (1.0 - exp(-h / tau));
            else if (hold < 0) hold += creep * h;   /* a negative hold creeps further out */
            if (zero && fig) X = Y = 0, ydev = 0;
            else if (now < t1_end + TAIL_US) {
                X += (out + OFF_X) * h / CODE_US_UNIT;
                Y += (hold + off_y_sim) * h / CODE_US_UNIT_Y;
                if (leak_y > 0) Y -= Y * h / leak_y;   /* towards the centre while RAMP is on */
                if (leak_x > 0) X -= X * h / leak_x;
            }
            /* C312'S MEMORY (dielectric absorption, the textbook model: a series Rda-Cda
             * branch across the integrator capacitor). Measured 2026-12-18 with the hold and the
             * zero reference held still on the scope (C304, C305): the Y output still moves,
             * ~+0.3 u/us at the start of a ramp, fading over ~150 us, towards where it had been.
             * The branch keeps its charge through a zero (it discharges only through Rda), so it
             * is history, not position: it CAN open a closed figure. DAR = Cda/C, DAT = Rda*Cda. */
            if (da_r > 0) {
                if (!(zero && fig)) Y -= da_r * (Y - vb) * h / da_t;
                vb += (Y - vb) * h / da_t;
                if (da_r2 > 0) { if (!(zero && fig)) Y -= da_r2 * (Y - vb2) * h / da_t2; vb2 += (Y - vb2) * h / da_t2; }
            }
            /* Y'S RETURN (measured, tramos tr_probe 7, two consoles, 2026-12-18): what the Y
             * integrator shows goes back towards the centre by a part of where it is, up
             * (Y > 0) ~5.5% with ~70 us, down ~14% with ~150 us; neither hold nor zero
             * reference moves with it (C304, C305 on the scope). Cause unknown: modelled as
             * the output = the integral + ydev, ydev settling towards -a * Y. */
            if (ret_on) {
                const double Yo = Y + ydev;
                const double a = Yo > 0 ? a_up : a_dn, tc = Yo > 0 ? t_up : t_dn;
                ydev += (-a * Y - ydev) * h / tc;
            }
            const double YO = Y + ydev;
            lit = (sr_used ? lit_sr : (pcr & UVM2_PCR_BLANK_OFF) != 0) && !zero;
            if (tr && (lit || getenv("TRACE_ALL"))) fprintf(tr, "%.3f %.3f %.2f %d\n", X, YO, now, lit);
            if (lit && !was_lit) lx0 = X, ly0 = YO, lt0 = now;
            if (!lit && was_lit) {
                if (tr) fprintf(tr, "\n");
                if (fig && hypot(X - lx0, YO - ly0) > 0.5 || fig && verbose)
                    printf("lit %d: %.1f..%.1f us  (%.2f, %.2f) -> (%.2f, %.2f)  gap %.2f\n", path, lt0, now,
                           lx0, ly0, X, YO, hypot(X - lx0, YO - ly0));
                path++;
            }
            was_lit = lit;
        }
        if (verbose && !fig)
            printf("%8.2f us  reg %2u data %4d delay %3u   ramp %s  X %7.2f Y %7.2f hold %6.1f\n", t, reg,
                   (int8_t)data, d, t < t1_end + TAIL_US ? "on " : "off", X, Y, hold);
        t += dt;
    }
    if (tr) fclose(tr);
    if (fig) return 0;
    if (yprobe) return 0;
    printf("piece %d method %d: ideal (%.2f,%.2f) -> (%.2f,%.2f), move (%.2f, %.2f)\n", p, m,
           x[0], y[0], x[n-1], y[n-1], x[n-1] - x[0], y[n-1] - y[0]);
    printf("  played: %d ramps, end (%.2f, %.2f); after the first ramp (the jump): (%.2f, %.2f) -> drawn (%.2f, %.2f)\n",
           ramps, X, Y, jump_x, jump_y, X - jump_x, Y - jump_y);
    /* AUTODIR draws some pieces backwards: the error against whichever way it went */
    const double dx = X - jump_x, dy = Y - jump_y, mx = x[n-1] - x[0], my = y[n-1] - y[0];
    const double ef = hypot(dx - mx, dy - my), eb = hypot(dx + mx, dy + my);
    if (ef <= eb) printf("ERR %.2f %.2f\n", dx - mx, dy - my);
    else printf("ERR %.2f %.2f R\n", -(dx + mx), -(dy + my));
    return 0;
}
