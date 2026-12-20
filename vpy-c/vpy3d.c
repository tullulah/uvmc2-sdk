/*
 * vpy3d.c — see vpy3d.h. Integer only, like the rest of libvpy.
 *
 * The three parts, in the order they run:
 *   BUILD (once)  vertices and faces in, normals + an edge table with
 *                 adjacency and straight-run links out.
 *   DRAW (frame)  transform the vertices, test every face against the camera,
 *                 decide each edge, merge straight runs, push strokes.
 *   The strokes go to libvpy's buffer, so 3D shares the frame, the priorities
 *   and the flush with the rest of the game.
 */
#include "vpy3d.h"
#include <string.h>

/* ── pools, shared by every mesh ─────────────────────────────────────────── */
typedef struct {
    uint16_t a, b;      /* its two vertices, mesh-local */
    int16_t  f0, f1;    /* the faces either side, mesh-local; f1 < 0 = boundary */
    int16_t  ca, cb;    /* edge continuing the straight run past a / past b */
    uint8_t  hard;      /* the faces meet sharply: keep it when one is visible */
    uint8_t  seam;      /* a rim that another mesh continues flat: not a line (vpy3d_mesh_seam) */
} vpy3d_edge;

static int16_t     PV[VPY3D_POOL_V][3];
static int16_t     PN[VPY3D_POOL_F][3];     /* face normals, Q14 unit vectors */
static uint16_t    PFs[VPY3D_POOL_F];       /* where the face's indices start */
static uint8_t     PFn[VPY3D_POOL_F];       /* how many it has */
static uint16_t    PFV[VPY3D_POOL_FV];
static vpy3d_edge  PE[VPY3D_POOL_E];
static int nPV, nPF, nPFV, nPE;

static vpy_mesh   *B;                        /* the mesh being built */
static uint32_t    s_build_overflow;         /* the overflow count when it began */
static vpy3d_stats_t s_stats;

/* per-draw scratch */
static int32_t TC[VPY3D_MESH_MAXV][3];       /* vertices in camera space */
static uint8_t FV[VPY3D_MESH_MAXF];          /* 1 = face turned toward us */
/* Two tables that are never alive together share their memory: the edges' marks (ED, ES), done
 * with once the runs are built, and the runs' links (RN), used only from there on. RN holds
 * MESH_MAXE / 2 runs this way; a mesh with more picks its next run by searching, the same order
 * slower. Apart, RN took 8 KB more with a pool of 2048 edges, and games without 2.5 KB to spare
 * stopped linking (physics_demo, 2026-12-20). */
static union {
    struct { uint8_t ed[VPY3D_MESH_MAXE], es[VPY3D_MESH_MAXE]; } e;
    int16_t rn[VPY3D_MESH_MAXE];
} s_er;
#define ED s_er.e.ed                         /* 0 skip, 1 draw, 2 already drawn */
#define ES s_er.e.es                         /* 1 = silhouette, 0 = interior */
#define RN s_er.rn
/* the runs of one mesh, as vertex pairs, before they are put in an order */
static uint16_t RA[VPY3D_MESH_MAXE], RB[VPY3D_MESH_MAXE];
static uint8_t  RU[VPY3D_MESH_MAXE];            /* already emitted */
/* the runs meeting at each vertex, by run (end 2i is RA[i]'s, 2i + 1 RB[i]'s), lowest run first */
static int16_t  RH[VPY3D_MESH_MAXV];
static int      s_chain = 1;                 /* follow connectivity when emitting */
static int      s_wire;                      /* draw hidden edges too: see the header */
static int      s_mesh_occl;                 /* meshes go through the occluder: see the header */
static int32_t  s_sfog_full, s_sfog_gone;    /* scenery fog; gone_at 0 = off */

/* ── camera and lens ─────────────────────────────────────────────────────── */
static vpy_xf  s_cam;
static int     s_cam_set;
static int32_t s_focal = 28000;   /* deflection units per unit of x/z (~58 deg) */
static int32_t s_near  = 600;     /* world units */
/* Half the visible window, per axis, in deflection units. The default is still
 * the 15500 square every vpy3d game has been composed against. The glass is
 * bigger and portrait — about +-18000 x +-20500 on the one console photographed
 * (2026-10-01, examples/geometry_card) — but one console does not set a default:
 * a game that wants the tall window says so with vpy3d_set_clip_xy, and a second
 * console's photograph is what moves these two numbers. */
static int32_t s_clip_x = 15500;
static int32_t s_clip_y = 15500;

/* ── small integer maths ─────────────────────────────────────────────────── */
static int64_t isqrt64(int64_t n)
{
    if (n <= 0) return 0;
    int64_t r = 0, bit = (int64_t)1 << 62;
    while (bit > n) bit >>= 2;
    while (bit) {
        if (n >= r + bit) { n -= r + bit; r = (r >> 1) + bit; }
        else              { r >>= 1; }
        bit >>= 2;
    }
    return r;
}

/* Scale (x,y,z) to a Q14 unit vector. 0 if it has no length to speak of. */
static int norm_q14(int64_t x, int64_t y, int64_t z, int32_t *out)
{
    int64_t len = isqrt64(x * x + y * y + z * z);
    if (len == 0) return 0;
    out[0] = (int32_t)((x * VPY3D_ONE) / len);
    out[1] = (int32_t)((y * VPY3D_ONE) / len);
    out[2] = (int32_t)((z * VPY3D_ONE) / len);
    return 1;
}

static void cross64(const int64_t *a, const int64_t *b, int64_t *o)
{
    o[0] = a[1] * b[2] - a[2] * b[1];
    o[1] = a[2] * b[0] - a[0] * b[2];
    o[2] = a[0] * b[1] - a[1] * b[0];
}

/* ── transforms ──────────────────────────────────────────────────────────── */
vpy_xf vpy3d_identity(void)
{
    vpy_xf r;
    r.m[0] = VPY3D_ONE; r.m[1] = 0;          r.m[2] = 0;
    r.m[3] = 0;         r.m[4] = VPY3D_ONE;  r.m[5] = 0;
    r.m[6] = 0;         r.m[7] = 0;          r.m[8] = VPY3D_ONE;
    r.t[0] = r.t[1] = r.t[2] = 0;
    return r;
}

vpy_xf vpy3d_mul(const vpy_xf *a, const vpy_xf *b)   /* a applied after b */
{
    vpy_xf r;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            int64_t s = 0;
            for (int k = 0; k < 3; k++)
                s += (int64_t)a->m[i * 3 + k] * b->m[k * 3 + j];
            r.m[i * 3 + j] = (int32_t)(s >> 14);
        }
        int64_t t = 0;
        for (int k = 0; k < 3; k++) t += (int64_t)a->m[i * 3 + k] * b->t[k];
        r.t[i] = (int32_t)(t >> 14) + a->t[i];
    }
    return r;
}

vpy_xf vpy3d_rot_x(int ang)
{
    int32_t c = vpy_cos_q14(ang), s = vpy_sin_q14(ang);
    vpy_xf r = vpy3d_identity();
    r.m[4] = c; r.m[5] = -s;
    r.m[7] = s; r.m[8] =  c;
    return r;
}
vpy_xf vpy3d_rot_y(int ang)
{
    int32_t c = vpy_cos_q14(ang), s = vpy_sin_q14(ang);
    vpy_xf r = vpy3d_identity();
    r.m[0] =  c; r.m[2] = s;
    r.m[6] = -s; r.m[8] = c;
    return r;
}
vpy_xf vpy3d_rot_z(int ang)
{
    int32_t c = vpy_cos_q14(ang), s = vpy_sin_q14(ang);
    vpy_xf r = vpy3d_identity();
    r.m[0] = c; r.m[1] = -s;
    r.m[3] = s; r.m[4] =  c;
    return r;
}
vpy_xf vpy3d_translate(int32_t x, int32_t y, int32_t z)
{
    vpy_xf r = vpy3d_identity();
    r.t[0] = x; r.t[1] = y; r.t[2] = z;
    return r;
}

/* ── the camera ──────────────────────────────────────────────────────────── */
static void console_aspect(void);
void vpy3d_set_camera(const vpy_xf *c) { s_cam = *c; s_cam_set = 1; console_aspect(); }
const vpy_xf *vpy3d_camera(void)
{
    if (!s_cam_set) { s_cam = vpy3d_identity(); s_cam_set = 1; }
    return &s_cam;
}
void vpy3d_eye(int32_t *out)
{
    const vpy_xf *c = vpy3d_camera();
    /* R is orthonormal, so its inverse is its transpose: eye = -R^T * t. */
    for (int i = 0; i < 3; i++) {
        int64_t s = (int64_t)c->m[0 * 3 + i] * c->t[0]
                  + (int64_t)c->m[1 * 3 + i] * c->t[1]
                  + (int64_t)c->m[2 * 3 + i] * c->t[2];
        out[i] = (int32_t)(-(s >> 14));
    }
}

void vpy3d_set_focal(int32_t f) { if (f > 0) s_focal = f; }
void vpy3d_set_near(int32_t n)  { if (n > 0) s_near  = n; }
void vpy3d_set_clip(int32_t h)  { if (h > 0) s_clip_x = s_clip_y = h; }
void vpy3d_set_clip_xy(int32_t hx, int32_t hy)
{
    if (hx > 0) s_clip_x = hx;
    if (hy > 0) s_clip_y = hy;
}

int vpy3d_look_at(int32_t ex, int32_t ey, int32_t ez,
                  int32_t tx, int32_t ty, int32_t tz,
                  int32_t ux, int32_t uy, int32_t uz)
{
    /* Camera basis: f forward (+z into the screen), r right (+x), u up (+y).
     * The rotation that takes world into camera space has those as its ROWS,
     * because it is the inverse of the rotation that would orient the camera —
     * and the inverse of an orthonormal matrix is its transpose. */
    int32_t f[3], r[3], u[3];
    int64_t fv[3] = { (int64_t)tx - ex, (int64_t)ty - ey, (int64_t)tz - ez };
    if (!norm_q14(fv[0], fv[1], fv[2], f)) return 0;

    int64_t upv[3] = { ux, uy, uz }, rv[3];
    int64_t fq[3] = { f[0], f[1], f[2] };
    cross64(upv, fq, rv);                       /* right = up x forward */
    if (!norm_q14(rv[0], rv[1], rv[2], r)) return 0;   /* looking straight up */

    int64_t rq[3] = { r[0], r[1], r[2] }, uv[3];
    cross64(fq, rq, uv);                        /* true up = forward x right */
    if (!norm_q14(uv[0], uv[1], uv[2], u)) return 0;

    vpy_xf c;
    c.m[0] = r[0]; c.m[1] = r[1]; c.m[2] = r[2];
    c.m[3] = u[0]; c.m[4] = u[1]; c.m[5] = u[2];
    c.m[6] = f[0]; c.m[7] = f[1]; c.m[8] = f[2];
    /* translation = -R * eye */
    for (int i = 0; i < 3; i++) {
        int64_t s = (int64_t)c.m[i * 3 + 0] * ex
                  + (int64_t)c.m[i * 3 + 1] * ey
                  + (int64_t)c.m[i * 3 + 2] * ez;
        c.t[i] = (int32_t)(-(s >> 14));
    }
    vpy3d_set_camera(&c);
    return 1;
}

void vpy3d_to_camera(int32_t wx, int32_t wy, int32_t wz, int32_t *out)
{
    const vpy_xf *c = vpy3d_camera();
    for (int i = 0; i < 3; i++) {
        int64_t s = (int64_t)c->m[i * 3 + 0] * wx
                  + (int64_t)c->m[i * 3 + 1] * wy
                  + (int64_t)c->m[i * 3 + 2] * wz;
        out[i] = (int32_t)(s >> 14) + c->t[i];
    }
}

/* ── projection and clipping ─────────────────────────────────────────────── */
static int64_t lim(int64_t v)
{
    const int64_t L = (int64_t)1 << 30;
    return v > L ? L : (v < -L ? -L : v);
}

/* ONE UNIT IS ONE UNIT ON BOTH AXES. The glass is portrait; the UNITS are not.
 *
 * MEASURED 2026-10-01, one console, by photograph (examples/geometry_card in the
 * starter kit: device units straight to v_directDraw32, no vpy3d in between). A
 * 16000 x 16000 square came out 0.92 as wide as it was tall, and the circle
 * inscribed in it round to the eye. So a y unit covers about the same glass as
 * an x unit — the residual ~10% is that console's size pots or the camera, and
 * one console is not evidence for a default.
 *
 * WHAT THAT REPLACED. From 2026-09-30 to 2026-10-01 this file multiplied x by
 * 4/3, on the argument that R401/R408 (horizontal and vertical SIZE) stretch
 * each axis to its own edge of a 4:3 tube, so a y unit would be 1.33 x units.
 * It was derived from the service manual and never measured, and it disagreed
 * with the PiTrex contract (vectrexInterface.h: the same units on both axes, a
 * portrait WINDOW), with the BIOS (one scale factor for x and y, round circles)
 * and with every emulator. The photograph settled it: the portrait shape of the
 * tube lives in the WINDOW — see the per-axis clip below — not in the scale.
 *
 * The ratio stays a knob, because a console whose size pots are off is real and
 * a game may want to undo it. Not because the default is in doubt. */
/* Overridable at build time ONLY so a host harness can compare pictures:
 * `cc -DVPY3D_ASPECT_NUM=4 -DVPY3D_ASPECT_DEN=3 ...` reruns the 4:3 picture. */
#ifndef VPY3D_ASPECT_NUM
#define VPY3D_ASPECT_NUM 1
#endif
#ifndef VPY3D_ASPECT_DEN
#define VPY3D_ASPECT_DEN 1
#endif
static int32_t s_asp_num = VPY3D_ASPECT_NUM, s_asp_den = VPY3D_ASPECT_DEN;

/* THE CONSOLE'S OWN SHAPE, when there is one: the calibration screen stores an aspect and a
 * visible window per console (uvm2_config.h, aspect_q8 / win_x / win_y). Weak, so a build
 * without the UVMC2 SDK in it — the host, the PiTrex, a game under the debug cartridge's
 * BIOS — simply has none and keeps the defaults. The aspect is taken on its own unless the
 * game set one; the window only when the game asks (vpy3d_use_console_window), because it
 * changes what a game composed in the 15500 square shows. */
/* Weak DEFINITIONS at 0 ("no console shape"), not weak references: uvm2_config.c's strong
 * ones replace them in a .um2, and a linker that will not take an undefined weak reference
 * (the host's) still links. */
__attribute__((weak)) volatile int32_t uvm2_screen_aspect_q8 = 0;
__attribute__((weak)) volatile int32_t uvm2_screen_win_x = 0;
__attribute__((weak)) volatile int32_t uvm2_screen_win_y = 0;
static int s_asp_user;

static void console_aspect(void)
{
    if (s_asp_user || uvm2_screen_aspect_q8 <= 0) return;
    s_asp_num = uvm2_screen_aspect_q8; s_asp_den = 256;
}

int vpy3d_use_console_window(void)
{
    if (uvm2_screen_win_x <= 0 || uvm2_screen_win_y <= 0) return 0;
    s_clip_x = uvm2_screen_win_x; s_clip_y = uvm2_screen_win_y;
    return 1;
}

void vpy3d_set_aspect(int32_t num, int32_t den)
{
    if (num > 0 && den > 0) { s_asp_num = num; s_asp_den = den; s_asp_user = 1; }
}
void vpy3d_aspect(int32_t *num, int32_t *den) { *num = s_asp_num; *den = s_asp_den; }

/* STEREO: one eye half the separation to its side of the camera, looking parallel,
 * and the picture moved back so that the convergence plane has no parallax. What is
 * nearer than it comes out of the screen, what is further goes in. 0 = one eye. */
static int32_t s_eye_off, s_converge = 1;

void vpy3d_set_stereo(int eye, int32_t half_separation, int32_t converge)
{
    s_eye_off = eye < 0 ? -half_separation : (eye > 0 ? half_separation : 0);
    s_converge = converge > 0 ? converge : 1;
}

static inline int64_t proj_x(int64_t x, int64_t z)
{
    if (s_eye_off)
        return lim((x - s_eye_off) * s_focal * s_asp_num / (z * s_asp_den)
                   + (int64_t)s_eye_off * s_focal * s_asp_num / ((int64_t)s_converge * s_asp_den));
    return lim(x * s_focal * s_asp_num / (z * s_asp_den));
}
static inline int64_t proj_y(int64_t y, int64_t z) { return lim(y * s_focal / z); }

int vpy3d_project(const int32_t *p, int32_t *sx, int32_t *sy)
{
    if (p[2] < s_near) return 0;
    *sx = (int32_t)proj_x(p[0], p[2]);
    *sy = (int32_t)proj_y(p[1], p[2]);
    return 1;
}

/* How wide the picture actually is, in the Q14 trig's units — so a game that
 * needs to know what is on screen (a light cone, a ray fan, a cull) reads it
 * instead of writing 58 degrees down a second time and drifting from it.
 *
 * tan(half) = clip / (focal * num/den), with each axis's own clip. Found by bisection over the same sine
 * table the renderer uses, once, so the answer cannot disagree with the picture. */
static int half_angle(int32_t clip, int32_t num, int32_t den)
{
    int lo = 0, hi = VPY_Q14_TURN / 4;       /* a quarter turn is the limit */
    for (int i = 0; i < 14; i++) {
        const int mid = (lo + hi) / 2;
        /* sin/cos >= clip*den / (focal*num)  ->  the angle is at least mid */
        const int64_t l = (int64_t)vpy_sin_q14(mid) * (int64_t)s_focal * num;
        const int64_t r = (int64_t)vpy_cos_q14(mid) * (int64_t)clip * den;
        if (l < r) lo = mid; else hi = mid;
    }
    return lo;
}
int vpy3d_h_half_angle(void) { return half_angle(s_clip_x, s_asp_num, s_asp_den); }
int vpy3d_v_half_angle(void) { return half_angle(s_clip_y, 1, 1); }

static int outcode(int64_t x, int64_t y)
{
    return (x < -s_clip_x) | ((x > s_clip_x) << 1) | ((y < -s_clip_y) << 2) | ((y > s_clip_y) << 3);
}

/* Where a finished stroke goes: libvpy's buffer, or the game's (vpy3d_set_line_sink). */
static void (*s_sink)(int32_t, int32_t, int32_t, int32_t, int);
void vpy3d_set_line_sink(void (*sink)(int32_t x0, int32_t y0, int32_t x1, int32_t y1, int br)) { s_sink = sink; }

/* VPY3D_FAST: where a build puts the per-stroke and per-cell code, when it runs from slow
 * memory (MGS's cartridge: internal SRAM, its code otherwise in the PSRAM behind a cache the
 * whole game shares) */
#ifndef VPY3D_FAST
#define VPY3D_FAST
#endif
/* Cohen-Sutherland against the visible square, then into libvpy's buffer. */
VPY3D_FAST static void line_screen(int64_t x0, int64_t y0, int64_t x1, int64_t y1, int br)
{
    int c0 = outcode(x0, y0), c1 = outcode(x1, y1);
    for (int guard = 0; guard < 8; guard++) {
        if (!(c0 | c1)) {
            if (s_sink) s_sink((int32_t)x0, (int32_t)y0, (int32_t)x1, (int32_t)y1, br);
            else vpy_draw_line_dev((int32_t)x0, (int32_t)y0, (int32_t)x1, (int32_t)y1, br);
            s_stats.strokes++;
            return;
        }
        if (c0 & c1) return;                 /* wholly outside the same edge */
        int c = c0 ? c0 : c1;
        int64_t x, y, dx = x1 - x0, dy = y1 - y0;
        if      (c & 8) { y =  s_clip_y; x = x0 + (dy ? dx * (y - y0) / dy : 0); }
        else if (c & 4) { y = -s_clip_y; x = x0 + (dy ? dx * (y - y0) / dy : 0); }
        else if (c & 2) { x =  s_clip_x; y = y0 + (dx ? dy * (x - x0) / dx : 0); }
        else            { x = -s_clip_x; y = y0 + (dx ? dy * (x - x0) / dx : 0); }
        if (c == c0) { x0 = x; y0 = y; c0 = outcode(x0, y0); }
        else         { x1 = x; y1 = y; c1 = outcode(x1, y1); }
    }
}

void vpy3d_line_cam(const int32_t *a, const int32_t *b, int br)
{
    int64_t x0 = a[0], y0 = a[1], z0 = a[2];
    int64_t x1 = b[0], y1 = b[1], z1 = b[2];
    if (z0 < s_near && z1 < s_near) return;          /* all of it is behind us */
    if (z0 < s_near) {                                /* cut it at the near plane */
        int64_t k = ((s_near - z0) << 16) / (z1 - z0);
        x0 += ((x1 - x0) * k) >> 16;
        y0 += ((y1 - y0) * k) >> 16;
        z0 = s_near;
    }
    if (z1 < s_near) {
        int64_t k = ((s_near - z1) << 16) / (z0 - z1);
        x1 += ((x0 - x1) * k) >> 16;
        y1 += ((y0 - y1) * k) >> 16;
        z1 = s_near;
    }
    line_screen(proj_x(x0, z0), proj_y(y0, z0),
                proj_x(x1, z1), proj_y(y1, z1), br);
}

void vpy3d_line_world(int32_t ax, int32_t ay, int32_t az,
                      int32_t bx, int32_t by, int32_t bz, int br)
{
    int32_t a[3], b[3];
    vpy3d_to_camera(ax, ay, az, a);
    vpy3d_to_camera(bx, by, bz, b);
    vpy3d_line_cam(a, b, br);
}

/* A CHAIN OF POINTS AS ONE SMOOTH STROKE (vpy_draw_curve_dev, the SDK's uvm2_draw_curve): a
 * rope, a row of a cloth, a blob's rim. world 1: x y z triples in world units, projected as
 * vpy3d_line_world would; 0: x y z with z ignored, already in deflection units. -1 when the
 * chain cannot be one curve -- too long, a point behind the near plane or off the screen (a
 * curve is not clipped) -- and the caller draws it as its lines, which are. */
#ifndef VPY3D_CURVE_MAX
#define VPY3D_CURVE_MAX 128
#endif
/* vpy3d_curve_chunk > 1: a chain is drawn as curves of at most this many points, each one
 * started by its own exact jump. A curve carries its error all along it, and the error depends on
 * its shape: a cloth's rows, a different shape every frame, ended long one frame and short the
 * next (PiTrex, 2026-12-12). Pieces of a few points stay round and take their error no further.
 * 0: one curve for the whole chain. */
int vpy3d_curve_chunk;
int vpy3d_curve_points(const int32_t *xyz, int n, int br, int world)
{
    static int32_t xy[2 * VPY3D_CURVE_MAX];
    if (n < 2 || n > VPY3D_CURVE_MAX) return -1;
    for (int i = 0; i < n; i++) {
        int32_t sx = xyz[3 * i], sy = xyz[3 * i + 1];
        if (world) {
            int32_t c[3];
            vpy3d_to_camera(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2], c);
            if (!vpy3d_project(c, &sx, &sy)) return -1;
        }
        if (sx > s_clip_x || sx < -s_clip_x || sy > s_clip_y || sy < -s_clip_y) return -1;
        xy[2 * i] = sx; xy[2 * i + 1] = sy;
    }
    if (vpy3d_curve_chunk > 1 && n > vpy3d_curve_chunk) {
        const int c = vpy3d_curve_chunk;
        int r = 0;
        for (int k = 0; k + 1 < n; k += c - 1) {   /* each chunk shares its first point with the last's end */
            const int m = n - k < c ? n - k : c;
            if (vpy_draw_curve_dev(&xy[2 * k], m, br) != 0) r = -1;
        }
        return r;
    }
    return vpy_draw_curve_dev(xy, n, br);
}

/* ── building a mesh ─────────────────────────────────────────────────────── */
int vpy3d_mesh_begin(vpy_mesh *m)
{
    m->v0 = (uint16_t)nPV; m->nv = 0;
    m->f0 = (uint16_t)nPF; m->nf = 0;
    m->e0 = (uint16_t)nPE; m->ne = 0;
    m->open = 0;
    m->scenery = 0;
    s_build_overflow = s_stats.overflow;
    /* full already: nothing can be built. Said here, as the header always promised
     * (it returned 1 regardless, and the build went on to fail piece by piece) */
    if (nPV >= VPY3D_POOL_V || nPF >= VPY3D_POOL_F || nPFV >= VPY3D_POOL_FV || nPE >= VPY3D_POOL_E) {
        s_stats.overflow++; B = 0; return 0;
    }
    B = m;
    return 1;
}

int vpy3d_vertex(int x, int y, int z)
{
    if (!B || nPV >= VPY3D_POOL_V || B->nv >= VPY3D_MESH_MAXV) {
        s_stats.overflow++; return -1;
    }
    PV[nPV][0] = (int16_t)x; PV[nPV][1] = (int16_t)y; PV[nPV][2] = (int16_t)z;
    nPV++;
    return B->nv++;
}

int vpy3d_face(const int *idx, int n)
{
    if (!B || n < 3 || nPF >= VPY3D_POOL_F || B->nf >= VPY3D_MESH_MAXF
           || nPFV + n > VPY3D_POOL_FV) {
        s_stats.overflow++; return -1;
    }
    /* An index that is not one of this mesh's vertices — most often the -1 of a
     * vpy3d_vertex that did not fit, passed straight on — is refused: stored, it
     * became 65535 and mesh_geometry read far outside the pool (a crash on the
     * host, memory read at random on the cartridge; Spike 3D, 2026-10-05). */
    for (int i = 0; i < n; i++)
        if (idx[i] < 0 || idx[i] >= B->nv) { s_stats.overflow++; return -1; }
    PFs[nPF] = (uint16_t)nPFV;
    PFn[nPF] = (uint8_t)n;
    for (int i = 0; i < n; i++) PFV[nPFV++] = (uint16_t)idx[i];
    nPF++;
    return B->nf++;
}
int vpy3d_quad(int a, int b, int c, int d) { int i[4] = {a,b,c,d}; return vpy3d_face(i, 4); }
int vpy3d_tri (int a, int b, int c)        { int i[3] = {a,b,c};   return vpy3d_face(i, 3); }

void vpy3d_mesh_open(vpy_mesh *m, int open) { m->open = (uint8_t)(open ? 1 : 0); }

static const int16_t *MV(const vpy_mesh *m, int i) { return PV[m->v0 + i]; }

/* Read-only access to a built mesh's edges, in MODEL space: what breaking it
 * into pieces (vpyfx_shatter) needs. Every edge, not only the visible ones. */
int vpy3d_mesh_edge_count(const vpy_mesh *m) { return m ? m->ne : 0; }
int vpy3d_mesh_edge(const vpy_mesh *m, int e, int32_t a[3], int32_t b[3])
{
    if (!m || e < 0 || e >= m->ne) return 0;
    const vpy3d_edge *E = &PE[m->e0 + e];
    const int16_t *pa = MV(m, E->a), *pb = MV(m, E->b);
    for (int k = 0; k < 3; k++) { a[k] = pa[k]; b[k] = pb[k]; }
    return 1;
}

/* Find the edge (a,b) inside the mesh, or add it. */
static int edge_of(vpy_mesh *m, int a, int b, int face)
{
    int lo = a < b ? a : b, hi = a < b ? b : a;
    for (int e = 0; e < m->ne; e++) {
        vpy3d_edge *E = &PE[m->e0 + e];
        if (E->a == lo && E->b == hi) {
            if (E->f1 < 0) E->f1 = (int16_t)face;
            return e;
        }
    }
    if (nPE >= VPY3D_POOL_E) { s_stats.overflow++; return -1; }
    vpy3d_edge *E = &PE[nPE++];
    E->a = (uint16_t)lo; E->b = (uint16_t)hi;
    E->f0 = (int16_t)face; E->f1 = -1;
    E->ca = E->cb = -1; E->hard = 0; E->seam = 0;
    return m->ne++;
}

/* SEAMS: a model cut into meshes (a level's floor in slabs, a wall in panels)
 * leaves every cut a rim on both sides, and a rim is drawn whenever its face is
 * visible -- so a flat floor shows the lines of its slabs. The mesh cannot see
 * its neighbour; the game can, and while the neighbour is drawn too it marks the
 * rims that one continues within the crease angle. A marked rim is drawn as an
 * interior edge whose two faces look the same way: not at all (wire mode still
 * draws it). Edge e must be a rim from vertex a to b (either way round), or
 * nothing is changed and it returns 0: the caller's edge numbers are checked,
 * not trusted. on = 0 clears it, and is how to check them once after building. */
int vpy3d_mesh_seam(vpy_mesh *m, int e, int a, int b, int on)
{
    if (!m || e < 0 || e >= m->ne) return 0;
    vpy3d_edge *E = &PE[m->e0 + e];
    int lo = a < b ? a : b, hi = a < b ? b : a;
    if (E->a != lo || E->b != hi || E->f1 >= 0) return 0;
    E->seam = (uint8_t)(on ? 1 : 0);
    return 1;
}

/* NORMALS, CREASES AND STRAIGHT RUNS, from the mesh's vertices as they are now.
 * mesh_end runs it once; vpy3d_mesh_dent runs it again after moving vertices,
 * because a dent changes all three: a flat face folds into a crease, and two
 * edges that were one straight line stop being one — merging them into a single
 * stroke would then draw a line that is not there. */
/* vpy3d_set_winding: 0 = guess each face's side by the centroid, 1 = anticlockwise
 * from outside, -1 = clockwise from outside, both taken as they are */
static int s_winding;
void vpy3d_set_winding(int w) { s_winding = w > 0 ? 1 : (w < 0 ? -1 : 0); }

static void mesh_geometry(vpy_mesh *m)
{
    /* --- face normals, by Newell's method ---------------------------------
     * Newell rather than a cross product of the first three vertices: it uses
     * every vertex, so it survives a quad that is slightly non-planar and a
     * face whose first three corners are nearly in line. Wind anticlockwise
     * seen from outside and it points outward. */
    int64_t cx = 0, cy = 0, cz = 0;
    for (int i = 0; i < m->nv; i++) {
        const int16_t *v = MV(m, i);
        cx += v[0]; cy += v[1]; cz += v[2];
    }
    if (m->nv) { cx /= m->nv; cy /= m->nv; cz /= m->nv; }

    for (int f = 0; f < m->nf; f++) {
        int fi = m->f0 + f;
        int n = PFn[fi];
        const uint16_t *iv = &PFV[PFs[fi]];
        int64_t nx = 0, ny = 0, nz = 0, gx = 0, gy = 0, gz = 0;
        for (int i = 0; i < n; i++) {
            const int16_t *p = MV(m, iv[i]);
            const int16_t *q = MV(m, iv[(i + 1) % n]);
            nx += (int64_t)(p[1] - q[1]) * (p[2] + q[2]);
            ny += (int64_t)(p[2] - q[2]) * (p[0] + q[0]);
            nz += (int64_t)(p[0] - q[0]) * (p[1] + q[1]);
            gx += p[0]; gy += p[1]; gz += p[2];
        }
        gx /= n; gy /= n; gz /= n;
        int32_t u[3];
        if (!norm_q14(nx, ny, nz, u)) { u[0] = 0; u[1] = 0; u[2] = VPY3D_ONE; }
        /* A winding the game vouches for (vpy3d_set_winding) is taken as it is */
        if (s_winding) {
            if (s_winding < 0) { u[0] = -u[0]; u[1] = -u[1]; u[2] = -u[2]; }
            PN[fi][0] = (int16_t)u[0]; PN[fi][1] = (int16_t)u[1]; PN[fi][2] = (int16_t)u[2];
            continue;
        }
        /* A normal pointing back at the middle of the mesh is inside-out. This
         * rescues a face wound the wrong way; it cannot rescue one whose plane
         * runs through the centroid, so winding still matters. */
        int64_t outward = (int64_t)u[0] * (gx - cx)
                        + (int64_t)u[1] * (gy - cy)
                        + (int64_t)u[2] * (gz - cz);
        if (outward < 0) { u[0] = -u[0]; u[1] = -u[1]; u[2] = -u[2]; }
        PN[fi][0] = (int16_t)u[0]; PN[fi][1] = (int16_t)u[1]; PN[fi][2] = (int16_t)u[2];
    }

    /* --- which edges are creases ------------------------------------------ */
    for (int e = 0; e < m->ne; e++) {
        vpy3d_edge *E = &PE[m->e0 + e];
        if (E->f1 < 0) { E->hard = 1; continue; }        /* a rim is always a line */
        const int16_t *p = PN[m->f0 + E->f0], *q = PN[m->f0 + E->f1];
        int32_t dot = ((int32_t)p[0] * q[0] + (int32_t)p[1] * q[1]
                     + (int32_t)p[2] * q[2]) >> 14;
        E->hard = (uint8_t)(dot < m->hard_cos);
    }

    /* --- straight-run links ------------------------------------------------
     * Two edges meeting at a vertex continue one straight line when their
     * directions away from that vertex are exactly opposite. Exact integer
     * test, no tolerance: these are lattice points. If more than one candidate
     * meets there the run is ambiguous and stops, which is the safe answer. */
    for (int e = 0; e < m->ne; e++) {
        vpy3d_edge *E = &PE[m->e0 + e];
        for (int side = 0; side < 2; side++) {
            int v     = side ? E->b : E->a;
            int other = side ? E->a : E->b;
            const int16_t *pv = MV(m, v), *po = MV(m, other);
            int64_t d1[3] = { po[0]-pv[0], po[1]-pv[1], po[2]-pv[2] };
            int found = -1, count = 0;
            for (int g = 0; g < m->ne; g++) {
                if (g == e) continue;
                vpy3d_edge *G = &PE[m->e0 + g];
                int w;
                if      (G->a == v) w = G->b;
                else if (G->b == v) w = G->a;
                else continue;
                const int16_t *pw = MV(m, w);
                int64_t d2[3] = { pw[0]-pv[0], pw[1]-pv[1], pw[2]-pv[2] };
                int64_t cr[3]; cross64(d1, d2, cr);
                int64_t dp = d1[0]*d2[0] + d1[1]*d2[1] + d1[2]*d2[2];
                if (cr[0] == 0 && cr[1] == 0 && cr[2] == 0 && dp < 0) {
                    found = g; count++;
                }
            }
            int16_t link = (count == 1) ? (int16_t)found : (int16_t)-1;
            if (side) E->cb = link; else E->ca = link;
        }
    }

}

int vpy3d_mesh_end(int hard_cos_q14)
{
    if (!B) return 0;
    vpy_mesh *m = B;
    B = 0;
    m->hard_cos = (int16_t)hard_cos_q14;
    /* A BUILD THAT DID NOT FIT is left empty — it draws nothing — rather than half a
     * mesh with faces missing or pointing at nothing. The pool it took is not given
     * back (vpy3d_pool_release does that); overflow says it happened. */
    if (s_stats.overflow != s_build_overflow) { m->nv = 0; m->nf = 0; m->ne = 0; return 0; }

    /* --- the edge table, with the face either side ------------------------ */
    for (int f = 0; f < m->nf; f++) {
        int fi = m->f0 + f;
        int n = PFn[fi];
        const uint16_t *iv = &PFV[PFs[fi]];
        for (int i = 0; i < n; i++)
            if (edge_of(m, iv[i], iv[(i + 1) % n], f) < 0) break;
    }

    if (s_stats.overflow != s_build_overflow) { m->nv = 0; m->nf = 0; m->ne = 0; return 0; }   /* the edges did not fit */
    mesh_geometry(m);

    if (nPV > s_stats.verts)    s_stats.verts    = (uint16_t)nPV;
    if (nPF > s_stats.faces)    s_stats.faces    = (uint16_t)nPF;
    if (nPFV > s_stats.face_idx) s_stats.face_idx = (uint16_t)nPFV;
    if (nPE > s_stats.edges)    s_stats.edges    = (uint16_t)nPE;
    return 1;
}

/* ── giving the pools back ───────────────────────────────────────────────── */
vpy3d_pool_mark_t vpy3d_pool_mark(void)
{
    vpy3d_pool_mark_t k;
    k.v = (uint16_t)nPV; k.f = (uint16_t)nPF; k.fv = (uint16_t)nPFV; k.e = (uint16_t)nPE;
    return k;
}

int vpy3d_pool_release(vpy3d_pool_mark_t k)
{
    /* not in the middle of a build, and only backwards: a mark from before an
     * earlier release would hand out space that is in use again */
    if (B || k.v > nPV || k.f > nPF || k.fv > nPFV || k.e > nPE) return 0;
    nPV = k.v; nPF = k.f; nPFV = k.fv; nPE = k.e;
    return 1;
}

/* ── a mesh of its own, and dents in it ─────────────────────────────────── */
int vpy3d_mesh_copy(vpy_mesh *dst, const vpy_mesh *src)
{
    if (!dst || !src) return 0;
    const int same = dst->nv == src->nv && dst->nf == src->nf && dst->ne == src->ne
                  && dst->v0 != src->v0 && dst->nv;
    if (!same) {
        int fv = 0;
        for (int f = 0; f < src->nf; f++) fv += PFn[src->f0 + f];
        if (nPV + src->nv > VPY3D_POOL_V || nPF + src->nf > VPY3D_POOL_F ||
            nPFV + fv > VPY3D_POOL_FV || nPE + src->ne > VPY3D_POOL_E) {
            s_stats.overflow++;
            return 0;
        }
        dst->v0 = (uint16_t)nPV; nPV += src->nv;
        dst->f0 = (uint16_t)nPF; nPF += src->nf;
        dst->e0 = (uint16_t)nPE; nPE += src->ne;
        dst->nv = src->nv; dst->nf = src->nf; dst->ne = src->ne;
        for (int f = 0; f < src->nf; f++) {                    /* the faces' vertex lists */
            const int sf = src->f0 + f, df = dst->f0 + f;
            PFs[df] = (uint16_t)nPFV; PFn[df] = PFn[sf];
            for (int i = 0; i < PFn[sf]; i++) PFV[nPFV++] = PFV[PFs[sf] + i];
        }
        if (nPV > s_stats.verts) s_stats.verts = (uint16_t)nPV;
        if (nPF > s_stats.faces) s_stats.faces = (uint16_t)nPF;
        if (nPFV > s_stats.face_idx) s_stats.face_idx = (uint16_t)nPFV;
        if (nPE > s_stats.edges) s_stats.edges = (uint16_t)nPE;
    }
    /* reset (or fill) everything that depends on the shape */
    for (int i = 0; i < src->nv; i++)
        for (int k = 0; k < 3; k++) PV[dst->v0 + i][k] = PV[src->v0 + i][k];
    for (int f = 0; f < src->nf; f++)
        for (int k = 0; k < 3; k++) PN[dst->f0 + f][k] = PN[src->f0 + f][k];
    for (int e = 0; e < src->ne; e++) PE[dst->e0 + e] = PE[src->e0 + e];
    dst->open = src->open;
    dst->hard_cos = src->hard_cos;
    dst->scenery = src->scenery;
    return 1;
}

void vpy3d_mesh_dent(vpy_mesh *m, int32_t px, int32_t py, int32_t pz,
                     int32_t dx, int32_t dy, int32_t dz, int32_t depth, int32_t radius)
{
    if (!m || radius <= 0 || depth == 0) return;
    const int64_t dl = isqrt64((int64_t)dx * dx + (int64_t)dy * dy + (int64_t)dz * dz);
    if (dl == 0) return;
    int moved = 0;
    for (int i = 0; i < m->nv; i++) {
        int16_t *v = PV[m->v0 + i];
        const int64_t ex = v[0] - px, ey = v[1] - py, ez = v[2] - pz;
        const int64_t d = isqrt64(ex * ex + ey * ey + ez * ez);
        if (d >= radius) continue;
        const int64_t push = (int64_t)depth * (radius - d) / radius;    /* falls off to the rim */
        const int64_t mv[3] = { dx * push / dl, dy * push / dl, dz * push / dl };
        for (int k = 0; k < 3; k++) {
            int64_t c = v[k] + mv[k];
            if (c > 32767) c = 32767;
            if (c < -32768) c = -32768;
            v[k] = (int16_t)c;
        }
        moved = 1;
    }
    if (moved) mesh_geometry(m);
}

int vpy3d_mesh_blend(vpy_mesh *dst, const vpy_mesh *a, const vpy_mesh *b, int32_t t_q14)
{
    if (!dst || !a || !b || a->nv != b->nv || a->nf != b->nf || dst->nv != a->nv || dst->v0 == a->v0) return 0;
    if (t_q14 < 0) t_q14 = 0;
    if (t_q14 > VPY3D_ONE) t_q14 = VPY3D_ONE;
    for (int i = 0; i < a->nv; i++)
        for (int k = 0; k < 3; k++) {
            const int32_t pa = PV[a->v0 + i][k], pb = PV[b->v0 + i][k];
            PV[dst->v0 + i][k] = (int16_t)(pa + (((int64_t)(pb - pa) * t_q14) >> 14));
        }
    mesh_geometry(dst);
    return 1;
}

void vpy3d_world_to_model(const vpy_xf *place, int32_t wx, int32_t wy, int32_t wz,
                          int32_t *mx, int32_t *my, int32_t *mz)
{
    /* the rotation is orthonormal, so its inverse is its transpose */
    const int64_t r[3] = { (int64_t)wx - place->t[0], (int64_t)wy - place->t[1], (int64_t)wz - place->t[2] };
    *mx = (int32_t)((place->m[0] * r[0] + place->m[3] * r[1] + place->m[6] * r[2]) >> 14);
    *my = (int32_t)((place->m[1] * r[0] + place->m[4] * r[1] + place->m[7] * r[2]) >> 14);
    *mz = (int32_t)((place->m[2] * r[0] + place->m[5] * r[1] + place->m[8] * r[2]) >> 14);
}

/* ── the depth buffer (vpy3d.h: vpy3d_set_zbuf) ─────────────────────────────
 * The knobs are the Virtua Fighter port's (m1_dl.c), where they were set on its
 * attract mode; its cell was 3 pixels of a 496-pixel picture, so they are given
 * here in CELLS and carry over whatever the window is in deflection units.
 *   VPY3D_ZTOL_Q16  a sample is in front if its 1/z is within this fraction of the
 *                   farthest round it (VF: 0.5%; at 2% a thigh's top ring showed
 *                   through the shorts)
 *   VPY3D_ZGAP_Q8   hidden stretches up to this many cells are bridged, so an
 *                   outline grazing another part stays whole (VF: 3 px = 1 cell)
 *   VPY3D_ZMIN_Q8   visible pieces shorter than this are dropped, whole strokes
 *                   too (VF: 2 px = 2/3 of a cell: a finger, an eye's corner) */
/* VPY3D_PROF_NOW(): a microsecond clock a build may give (MGS's cartridge: TIMER0), and then
 * vpy3d_prof_us adds up where draw_surface's time goes: [0] placing the vertices and judging
 * the faces, [1] the depth fill, [2] choosing and chaining the strokes, [3] the strokes
 * through the depth buffer. Read over SWD; nothing reads it in the build */
#ifdef VPY3D_PROF_NOW
volatile uint32_t vpy3d_prof_us[4];
#define PROF_T(v) uint32_t v = VPY3D_PROF_NOW()
#define PROF_ADD(i, v) (vpy3d_prof_us[i] += VPY3D_PROF_NOW() - (v))
#else
#define PROF_T(v) (void)0
#define PROF_ADD(i, v) (void)0
#endif
static int s_zmode;
static int32_t s_zjump;                 /* vpy3d_set_zjump: 0 = every visible stroke */
static int     s_zouter;                /* vpy3d_set_zouter: the jumps between tagged surfaces left out */
static unsigned s_ztag;                 /* vpy3d_set_ztag: the bit FILL writes with a surface */
#if defined(VPY3D_ZBUF_W) && defined(VPY3D_ZBUF_H)
#ifndef VPY3D_ZBUF_ATTR
#define VPY3D_ZBUF_ATTR
#endif
#ifndef VPY3D_ZTOL_Q16
#define VPY3D_ZTOL_Q16 328             /* 0.5% */
#endif
#ifndef VPY3D_ZGAP_Q8
#define VPY3D_ZGAP_Q8 256              /* 1 cell */
#endif
#ifndef VPY3D_ZMIN_Q8
#define VPY3D_ZMIN_Q8 171              /* 2/3 of a cell */
#endif
#define ZW VPY3D_ZBUF_W
#define ZH VPY3D_ZBUF_H
/* 1/z in 16 bits: the near plane is the top of the range, so nothing drawn
 * saturates, and a step is 1/(65535 * near / z) of the depth -- at fifty times
 * the near distance still a tenth of ZTOL */
#ifdef VPY3D_ZBUF_ADDR
/* VPY3D_ZBUF_ADDR: the buffer at an address the build owns, outside every section -- SRAM a
 * PSRAM image's linker script does not hand out (MGS on the UVMC2: the gap between its loader
 * and the program's window). Read and written at random every frame, it must not be behind the
 * XIP cache: there it cost MGS ~31 ms a frame (2026-11-09). The build checks nothing overlaps. */
#define s_zb (*(uint16_t (*)[ZH][ZW])(uintptr_t)(VPY3D_ZBUF_ADDR))
#else
static uint16_t s_zb[ZH][ZW] VPY3D_ZBUF_ATTR;
#endif
#ifdef VPY3D_ZBUF_V3D
static int s_gnv, s_gnt;                /* the GPU's vertices and triangles this fill (VPY3D_ZBUF_V3D, below) */
static void gpu_flush(void);
/* WHAT THE TEST READS. The unit's buffer as it is (s_gzb), when it filled every face of the round:
 * folding it into s_zb first cost 884 us a frame for the unit's 418 (MGS's cell, 2026-12-10).
 * s_zb only when the ARM filled faces too; and it is cleared only then (s_zb_stale). */
static const uint32_t *s_gzb;
static int s_gstride, s_zb_stale, s_arm_used;
#endif
#ifdef VPY3D_ZBUF_V3D
/* a cell of the unit's buffer as s_zb holds one: 1/z in 16 bits, bit 0 the tag; 0 nothing */
static inline unsigned gz(uint32_t w)
{
    return (w >> 24) ? ((((0xFFFFFFu - (w & 0xFFFFFFu)) >> 8) & ~1u) | ((w >> 24) == 2u)) : 0u;
}
#define ZB(Y, X) (s_gzb ? gz(s_gzb[(Y) * s_gstride + (X)]) : (unsigned)s_zb[Y][X])
#else
#define ZB(Y, X) ((unsigned)s_zb[Y][X])
#endif

/* THE FILL'S PLACING, KEPT FOR THE DRAW. A depth-buffered frame places every mesh twice, once
 * to fill the buffer and once to draw against it, with the same matrix: the vertices in camera
 * space and which faces look at us are written here by the fill and read back by the draw when
 * the mesh and its matrix are the same (MGS: 7 ms a frame placing, half of it again, on the
 * debug cart, 2026-11-01). A frame that outgrows it places the rest twice, as before. */
#ifndef VPY3D_XCACHE_V
#define VPY3D_XCACHE_V 8192
#endif
#ifndef VPY3D_XCACHE_F
#define VPY3D_XCACHE_F 8192
#endif
#define XC_N 192
#ifdef VPY3D_XCACHE_ADDR
/* VPY3D_XCACHE_ADDR: the placed vertices at an address the build owns, as VPY3D_ZBUF_ADDR, for a
 * PSRAM image (MGS on the UVMC2): written by the fill and read back by the draw, every frame */
#define s_xc_tc (*(int32_t (*)[VPY3D_XCACHE_V][3])(uintptr_t)(VPY3D_XCACHE_ADDR))
#else
static int32_t s_xc_tc[VPY3D_XCACHE_V][3];
#endif
static uint8_t s_xc_fv[VPY3D_XCACHE_F];
static struct { const vpy_mesh *m; vpy_xf mv; int v, f; } s_xc[XC_N];
static int s_xc_n, s_xc_v, s_xc_f, s_xc_next;
/* how full the fill's cache is (vertices, faces, meshes): to size VPY3D_XCACHE_V/F to a game */
void vpy3d_xcache_fill(int *v, int *f, int *n) { *v = s_xc_v; *f = s_xc_f; *n = s_xc_n; }
/* VPY3D_ZCLEAR_SWEEP (a measuring build): vpy3d_zclear_mode 1 clears from the last word down
 * instead of with memset. A Cortex-A53 that sees whole cache lines written in ascending order
 * stops allocating them and sends them straight to memory; the fill then reads them back. On a
 * PiTrex that traffic is what delays the other core's bus writes (MGS, 2026-12-07). */
#ifdef VPY3D_ZCLEAR_SWEEP
int vpy3d_zclear_mode, vpy3d_zclear_bytes;
__attribute__((noinline, optimize("no-tree-loop-distribute-patterns")))
static void z_clear_down(void)
{
    volatile uint16_t *p = &s_zb[0][0] + ZH * ZW;
    while (p != &s_zb[0][0]) *--p = 0;
}
#endif
void vpy3d_zbuf_clear(void)
{
#ifdef VPY3D_ZCLEAR_SWEEP
    /* mode 2: not cleared at all (what the fill and the test cost by themselves; the picture
     * is wrong); mode 3: only the first vpy3d_zclear_bytes of it, with memset */
    if (vpy3d_zclear_mode == 1) z_clear_down();
    else if (vpy3d_zclear_mode == 2) { }
    else if (vpy3d_zclear_mode == 3) memset(s_zb, 0, (size_t)vpy3d_zclear_bytes);
    else
#endif
#ifdef VPY3D_ZBUF_V3D
    { s_zb_stale = 1; s_arm_used = 0; s_gzb = 0; } /* cleared when the ARM first writes it, if it does */
#else
    memset(s_zb, 0, sizeof s_zb);
#endif
    s_stats.z_cut = 0; s_stats.z_hidden = 0;
#ifdef VPY3D_ZBUF_V3D
    s_gnv = s_gnt = 0;
#endif
    s_xc_n = s_xc_v = s_xc_f = s_xc_next = 0;
}
static int xc_same(const vpy_xf *a, const vpy_xf *b)
{
    for (int i = 0; i < 9; i++) if (a->m[i] != b->m[i]) return 0;
    return a->t[0] == b->t[0] && a->t[1] == b->t[1] && a->t[2] == b->t[2];
}
/* the fill's placing of M at MV, or -1 */
static int xc_find(const vpy_mesh *m, const vpy_xf *mv)
{
    for (int k = 0; k < s_xc_n; k++) {          /* the draw comes in the fill's order: from the last */
        const int j = (s_xc_next + k) % s_xc_n;
        if (s_xc[j].m == m && xc_same(&s_xc[j].mv, mv)) { s_xc_next = j + 1; return j; }
    }
    return -1;
}
void vpy3d_set_zbuf(int mode)
{
#ifdef VPY3D_ZBUF_V3D
    if (s_zmode == VPY3D_Z_FILL && mode != VPY3D_Z_FILL) gpu_flush();      /* the fill is over: the test reads s_zb */
#endif
    s_zmode = mode;
}
void vpy3d_set_zjump(int32_t q16) { s_zjump = q16 > 0 ? q16 : 0; }
void vpy3d_set_zouter(int on) { s_zouter = on != 0; }
void vpy3d_set_ztag(int on) { s_ztag = on ? 1u : 0u; }
/* VPY3D_ZBUF_DEBUG: the buffer itself, to look at under the strokes (MGS's gallery_svg draws
 * it): what is in front where, when a stroke stays that should not */
#ifdef VPY3D_ZBUF_DEBUG
const uint16_t *vpy3d_zbuf_debug(int *w, int *h) { *w = ZW; *h = ZH; return &s_zb[0][0]; }
#endif

static inline float z_inv(int32_t z) { return 65535.0f * (float)s_near / (float)z; }
/* a camera-space point to buffer cells (x, y) and its 1/z, as proj_x / proj_y place it */
VPY3D_FAST static void z_cell(const int32_t *p, float *o)
{
    const float z = (float)p[2], fx = (float)s_focal * (float)s_asp_num / (float)s_asp_den;
    float x = ((float)p[0] - (float)s_eye_off) * fx / z;
    if (s_eye_off) x += (float)s_eye_off * fx / (float)s_converge;
    o[0] = (x + (float)s_clip_x) * (float)ZW / (2.0f * (float)s_clip_x);
    o[1] = ((float)s_clip_y - (float)p[1] * (float)s_focal / z) * (float)ZH / (2.0f * (float)s_clip_y);
    o[2] = z_inv(p[2]);
}

/* One triangle in: corners in cells, [2] = 1/z. Edge functions stepped across
 * the bounding box, cell centres in (m1_dl.c's ztri). */
/* VPY3D_ZSTATS: what the depth buffer's two passes do, counted (a measuring build; MGS's
 * HOST_CULL_LOG prints them): [0] triangles given, [1] triangles with cells, [2] rows, [3] cells
 * visited, [4] cells written (nearer than what was there), [5] strokes tested, [6] samples. */
#ifdef VPY3D_ZSTATS
uint32_t vpy3d_zstats[8];
#define ZSTAT(i, n) (vpy3d_zstats[i] += (uint32_t)(n))
#else
#define ZSTAT(i, n) (void)0
#endif
VPY3D_FAST static void z_tri_arm(const float *a, const float *b, const float *c)
{
#ifdef VPY3D_ZBUF_V3D
    if (s_zb_stale) { memset(s_zb, 0, sizeof s_zb); s_zb_stale = 0; }
    s_arm_used = 1;
#endif
    float area = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
    if (area > -1e-4f && area < 1e-4f) return;
    if (area < 0) { const float *t = b; b = c; c = t; area = -area; }
    float fx0 = a[0], fx1 = a[0], fy0 = a[1], fy1 = a[1];
    if (b[0] < fx0) fx0 = b[0]; if (c[0] < fx0) fx0 = c[0];
    if (b[0] > fx1) fx1 = b[0]; if (c[0] > fx1) fx1 = c[0];
    if (b[1] < fy0) fy0 = b[1]; if (c[1] < fy0) fy0 = c[1];
    if (b[1] > fy1) fy1 = b[1]; if (c[1] > fy1) fy1 = c[1];
    ZSTAT(0, 1);
    if (fx1 < 0 || fy1 < 0 || fx0 > ZW - 1 || fy0 > ZH - 1) return;
    int x0 = fx0 < 0 ? 0 : (int)fx0, x1 = fx1 > ZW - 1 ? ZW - 1 : (int)fx1;
    ZSTAT(1, 1);
    int y0 = fy0 < 0 ? 0 : (int)fy0, y1 = fy1 > ZH - 1 ? ZH - 1 : (int)fy1;
    const float inv = 1.0f / area;
    const float e0x = (b[1] - c[1]) * inv, e0y = (c[0] - b[0]) * inv;
    const float e1x = (c[1] - a[1]) * inv, e1y = (a[0] - c[0]) * inv;
    const float px = x0 + 0.5f, py = y0 + 0.5f;
    float w0r = ((b[0] - px) * (c[1] - py) - (c[0] - px) * (b[1] - py)) * inv;
    float w1r = ((c[0] - px) * (a[1] - py) - (a[0] - px) * (c[1] - py)) * inv;
    /* EACH ROW'S SPAN, solved, not searched. The three weights are linear in x, so where each
     * is >= 0 is a range of cells; their overlap is the triangle's span on the row, and 1/z
     * along it is linear too. Testing every cell of the bounding box (m1_dl.c's way) visited
     * twice the cells a triangle covers, each with three weights and a blend: the depth fill
     * was 38-48 ms of MGS's submarine frame on the debug cart (2026-10-31) */
    const float e2x = -e0x - e1x, e2y = -e0y - e1y;
    const float dzx = e0x * (a[2] - c[2]) + e1x * (b[2] - c[2]);
    const float dzy = e0y * (a[2] - c[2]) + e1y * (b[2] - c[2]);
    float w2r = 1.0f - w0r - w1r;
    float izr = c[2] + w0r * (a[2] - c[2]) + w1r * (b[2] - c[2]);
    const int last = x1 - x0;
    const unsigned tag = s_ztag;
    const float e[3] = { e0x, e1x, e2x };
    const float r[3] = { e0x != 0.0f ? 1.0f / e0x : 0.0f, e1x != 0.0f ? 1.0f / e1x : 0.0f,
                         e2x != 0.0f ? 1.0f / e2x : 0.0f };    /* a division per triangle, not per row */
    for (int y = y0; y <= y1; y++, w0r += e0y, w1r += e1y, w2r += e2y, izr += dzy) {
        /* w(k) = w + k * e >= 0: from ceil(-w / e) when e > 0, up to floor(-w / e) when e < 0 */
        float lo = 0.0f, hi = (float)last;
        const float w[3] = { w0r, w1r, w2r };
        for (int i = 0; i < 3; i++) {
            if (e[i] > 0.0f)      { const float k = -w[i] * r[i]; if (k > lo) lo = k; }
            else if (e[i] < 0.0f) { const float k = -w[i] * r[i]; if (k < hi) hi = k; }
            else if (w[i] < 0.0f) { lo = 1.0f; hi = 0.0f; }
        }
        if (lo > hi) continue;
        int k0 = (int)lo;
        if ((float)k0 < lo) k0++;
        const int k1 = (int)hi;
        uint16_t *row = s_zb[y] + x0;
        float iz = izr + (float)k0 * dzx;
        ZSTAT(2, 1); ZSTAT(3, k1 - k0 + 1);
        for (int k = k0; k <= k1; k++, iz += dzx) {
            const unsigned q = iz >= 65535.0f ? 65535u : (unsigned)iz;
            if (q > row[k]) { row[k] = (uint16_t)((q & ~1u) | tag); ZSTAT(4, 1); }
        }
    }
}

#ifdef VPY3D_ZBUF_V3D
/* VPY3D_ZBUF_V3D: THE FILL ON THE PITREX'S GPU (uvmc2-sdk/pitrex/uvm2_pitrex_v3d.h). The faces go
 * to the Zero 2's 3D unit instead of the loop above, and before the first test the unit's buffer
 * is folded into s_zb: the test, its tags and its margins are the same as the ARM's. The unit
 * takes 1/z linear on the screen as the ARM does (its depth 1 - 1/z * near, 0 = near), cells
 * as its pixels, and a tag byte: 1 a surface, 2 one vpy3d_set_ztag marked, 0 nothing.
 * A unit that fails is not used again: the faces it had are filled here, and so are the rest.
 * (MGS: the fill was ~15 ms of the ARM's frame, 2026-12-09.) */
#include <stdio.h>
#include "uvm2_pitrex_v3d.h"
extern unsigned long uvm2_now_us(void);
#ifndef VPY3D_V3D_GUARD
#define VPY3D_V3D_GUARD 1024            /* cells past each edge: the unit's range is +-2048 */
#endif
static int s_gpu;                       /* 0 not tried, 1 in use, -1 off */
static uint32_t *s_gv;
static uint16_t *s_gi;
static int s_gmax_v, s_gmax_t;
uint32_t vpy3d_gpu_stats[6];            /* frames, triangles, on the ARM (no room / failed), fails, merge us, the unit's us */
static int gpu_ready(void)
{
    if (s_gpu == 0) {
        s_gpu = uvm2_v3d_init() == 0 ? 1 : -1;
        if (s_gpu > 0) { s_gv = uvm2_v3d_vertex_memory(&s_gmax_v); s_gi = uvm2_v3d_index_memory(&s_gmax_t); }
        printf("vpy3d: depth fill on the %s: %s\n", s_gpu > 0 ? "GPU" : "ARM", uvm2_v3d_report());
    }
    return s_gpu > 0;
}
static void gpu_put(const float *p, unsigned tag)
{
    float z = 1.0f - p[2] * (1.0f / 65535.0f);
    if (z < 0.0f) z = 0.0f; else if (z > 1.0f) z = 1.0f;
    uvm2_v3d_pack(s_gv + s_gnv * UVM2_V3D_VERT_WORDS, p[0], p[1], z, (float)tag * (1.0f / 255.0f));
    s_gnv++;
}
/* one side of the guard band: the polygon IN (n corners) cut to (axis, k, sign), into OUT */
static int gpu_cut(float (*in)[3], int n, float (*out)[3], int axis, float k, float sign)
{
    int m = 0;
    for (int i = 0; i < n; i++) {
        const float *a = in[i], *b = in[(i + 1) % n];
        const float da = (a[axis] - k) * sign, db = (b[axis] - k) * sign;
        if (da <= 0) { out[m][0] = a[0]; out[m][1] = a[1]; out[m][2] = a[2]; m++; }
        if ((da < 0) != (db < 0) && da != db) {      /* 1/z is linear on the screen: so is the cut */
            const float t = da / (da - db);
            for (int j = 0; j < 3; j++) out[m][j] = a[j] + (b[j] - a[j]) * t;
            m++;
        }
    }
    return m;
}
VPY3D_FAST static void z_tri(const float *a, const float *b, const float *c)
{
    if (!gpu_ready()) { z_tri_arm(a, b, c); return; }
    const float lo_x = -VPY3D_V3D_GUARD, hi_x = ZW + VPY3D_V3D_GUARD, lo_y = -VPY3D_V3D_GUARD, hi_y = ZH + VPY3D_V3D_GUARD;
    float p[10][3], q[10][3];
    int n = 3;
    p[0][0] = a[0]; p[0][1] = a[1]; p[0][2] = a[2];
    p[1][0] = b[0]; p[1][1] = b[1]; p[1][2] = b[2];
    p[2][0] = c[0]; p[2][1] = c[1]; p[2][2] = c[2];
    int outside = 0;
    for (int i = 0; i < 3; i++) outside |= p[i][0] < lo_x || p[i][0] > hi_x || p[i][1] < lo_y || p[i][1] > hi_y;
    if (outside) {
        n = gpu_cut(p, n, q, 0, lo_x, -1.0f); n = gpu_cut(q, n, p, 0, hi_x, 1.0f);
        n = gpu_cut(p, n, q, 1, lo_y, -1.0f); n = gpu_cut(q, n, p, 1, hi_y, 1.0f);
        if (n < 3) return;
    }
    if (s_gnv + n > s_gmax_v || s_gnt + n - 2 > s_gmax_t) {     /* no room left this frame: here, not lost */
        vpy3d_gpu_stats[2]++;
        z_tri_arm(a, b, c);
        return;
    }
    const unsigned tag = 1u + s_ztag;
    const int v0 = s_gnv;
    for (int i = 0; i < n; i++) gpu_put(p[i], tag);
    for (int i = 1; i + 1 < n; i++) {                           /* a fan: the cut is convex */
        uint16_t *t = s_gi + s_gnt * 3;
        t[0] = (uint16_t)v0; t[1] = (uint16_t)(v0 + i); t[2] = (uint16_t)(v0 + i + 1);
        s_gnt++;
    }
    vpy3d_gpu_stats[1] += (uint32_t)(n - 2);
}
/* the unit's frame, folded into s_zb (where the ARM may have filled some faces itself) */
static void gpu_flush(void)
{
    s_gzb = 0;
    if (s_gpu <= 0 || !s_gnt) {
        if (s_zb_stale) { memset(s_zb, 0, sizeof s_zb); s_zb_stale = 0; }   /* (the test reads s_zb: empty) */
        s_gnv = s_gnt = 0;
        return;
    }
    const uint32_t *zb = uvm2_v3d_frame_packed(ZW, ZH, s_gnv, s_gnt);
    if (!zb) {                          /* off from now on; this frame's faces filled here */
        printf("vpy3d: the GPU failed, the depth fill goes back to the ARM: %s\n", uvm2_v3d_report());
        vpy3d_gpu_stats[3]++;
        s_gpu = -1;
        const unsigned keep = s_ztag;
        for (int t = 0; t < s_gnt; t++) {
            float v[3][3];
            for (int k = 0; k < 3; k++) {
                const uint32_t *w = s_gv + s_gi[t * 3 + k] * UVM2_V3D_VERT_WORDS;
                union { uint32_t u; float f; } z, g;
                z.u = w[1]; g.u = w[3];
                v[k][0] = (float)(int16_t)(w[0] & 0xFFFFu) * (1.0f / 16.0f);
                v[k][1] = (float)(int16_t)(w[0] >> 16) * (1.0f / 16.0f);
                v[k][2] = (1.0f - z.f) * 65535.0f;
                s_ztag = g.f * 255.0f > 1.5f;
            }
            z_tri_arm(v[0], v[1], v[2]);
        }
        s_ztag = keep;
        s_gnv = s_gnt = 0;
        return;
    }
    const uint32_t t0 = (uint32_t)uvm2_now_us();
    const int stride = uvm2_v3d_stride();
    if (!s_arm_used) { s_gzb = zb; s_gstride = stride; }       /* read as it is */
    else for (int y = 0; y < ZH; y++) {
        const uint32_t *src = zb + y * stride;
        uint16_t *row = s_zb[y];
        for (int x = 0; x < ZW; x++) {
            const uint32_t w = src[x];
            if (!(w >> 24)) continue;                       /* nothing there */
            const unsigned q = (0xFFFFFFu - (w & 0xFFFFFFu)) >> 8;
            const unsigned v = (q & ~1u) | ((w >> 24) == 2u);
            if (q > row[x]) row[x] = (uint16_t)v;
        }
    }
    const uvm2_v3d_times *tm = uvm2_v3d_last_times();
    vpy3d_gpu_stats[0]++;
    vpy3d_gpu_stats[4] = (uint32_t)uvm2_now_us() - t0;
    vpy3d_gpu_stats[5] = tm->build_us + tm->bin_us + tm->render_us + tm->sync_us;
    s_gnv = s_gnt = 0;
}
#else
#define z_tri z_tri_arm
#endif

/* One face in (TC: the mesh's vertices in camera space), cut at the near plane
 * first. m1_dl.c dropped a face with a corner behind it, which Virtua Fighter's
 * ring never shows; a room seen from inside does: MGS's dock, from the ground,
 * had its walls and floor run past the camera and hid nothing behind them. */
#define Z_FACE_MAX 32                   /* corners after the cut: n + 1 at most */
VPY3D_FAST static void z_face(const vpy_mesh *m, int f, int32_t (*tc)[3])
{
    const int n = PFn[m->f0 + f];
    const uint16_t *ix = &PFV[PFs[m->f0 + f]];
    int32_t cut[Z_FACE_MAX][3];
    float P[3], Q[3], R[3];
    int nc = 0, behind = 0;
    if (n < 3 || n >= Z_FACE_MAX) return;
    for (int k = 0; k < n; k++) behind += tc[ix[k]][2] < s_near;
    if (behind == n) return;
    for (int k = 0; k < n; k++) {               /* Sutherland-Hodgman against z = s_near */
        const int32_t *a = tc[ix[k]], *b = tc[ix[(k + 1) % n]];
        const int ain = a[2] >= s_near, bin = b[2] >= s_near;
        if (ain) { cut[nc][0] = a[0]; cut[nc][1] = a[1]; cut[nc][2] = a[2]; nc++; }
        if (ain != bin) {
            const int64_t t = ((int64_t)(s_near - a[2]) << 16) / (b[2] - a[2]);
            cut[nc][0] = a[0] + (int32_t)(((int64_t)(b[0] - a[0]) * t) >> 16);
            cut[nc][1] = a[1] + (int32_t)(((int64_t)(b[1] - a[1]) * t) >> 16);
            cut[nc][2] = s_near;
            nc++;
        }
    }
    z_cell(cut[0], P);
    z_cell(cut[1], Q);
    for (int k = 2; k < nc; k++) {              /* a fan: the faces are convex, and so is the cut */
        z_cell(cut[k], R);
        z_tri(P, Q, R);
        Q[0] = R[0]; Q[1] = R[1]; Q[2] = R[2];
    }
}

/* the farthest of the 3x3 cells round (x, y), 0 = empty; *out set when one of them is not a
 * tagged (vpy3d_set_ztag) surface: background, or something else's */
static int s_out;
VPY3D_FAST static unsigned z_far(int x, int y)
{
    unsigned m = 65535;
    if (x >= 1 && x < ZW - 1 && y >= 1 && y < ZH - 1) {   /* inside: no edge to test */
        const unsigned z[9] = { ZB(y - 1, x - 1), ZB(y - 1, x), ZB(y - 1, x + 1), ZB(y, x - 1), ZB(y, x), ZB(y, x + 1),
                                ZB(y + 1, x - 1), ZB(y + 1, x), ZB(y + 1, x + 1) };
        unsigned all = 1;
        for (int i = 0; i < 9; i++) { if (z[i] < m) m = z[i]; all &= z[i]; }
        s_out = !(all & 1u);
        return m;
    }
    s_out = 0;
    for (int dy = -1; dy <= 1; dy++) {
        const int Y = y + dy;
        if (Y < 0 || Y >= ZH) { s_out = 1; return 0; }
        for (int dx = -1; dx <= 1; dx++) {
            const int X = x + dx;
            if (X < 0 || X >= ZW) { s_out = 1; return 0; }
            const unsigned z = ZB(Y, X);
            if (z < m) m = z;
            if (!(z & 1u)) s_out = 1;
        }
    }
    return m;
}

/* A line in camera space, as vpy3d_line_cam draws it, minus what is behind a
 * nearer surface: sampled once per cell, short hidden stretches bridged, short
 * survivors dropped (m1_dl.c's ztest_filter). 1/z is linear on the screen, so
 * the samples' depths are the ends' interpolated. */
VPY3D_FAST static void z_line_cam(const int32_t *a, const int32_t *b, int br)
{
    int64_t x0 = a[0], y0 = a[1], z0 = a[2];
    int64_t x1 = b[0], y1 = b[1], z1 = b[2];
    static uint8_t vis[256];
    if (z0 < s_near && z1 < s_near) return;
    if (z0 < s_near) {
        int64_t k = ((s_near - z0) << 16) / (z1 - z0);
        x0 += ((x1 - x0) * k) >> 16; y0 += ((y1 - y0) * k) >> 16; z0 = s_near;
    }
    if (z1 < s_near) {
        int64_t k = ((s_near - z1) << 16) / (z0 - z1);
        x1 += ((x0 - x1) * k) >> 16; y1 += ((y0 - y1) * k) >> 16; z1 = s_near;
    }
    const int64_t sx0 = proj_x(x0, z0), sy0 = proj_y(y0, z0), sx1 = proj_x(x1, z1), sy1 = proj_y(y1, z1);
    /* the part inside the window (Liang-Barsky): samples off it would read outside the buffer */
    float t0 = 0, t1 = 1;
    {
        const float dx = (float)(sx1 - sx0), dy = (float)(sy1 - sy0);
        const float p[4] = { -dx, dx, -dy, dy };
        const float q[4] = { (float)(sx0 + s_clip_x), (float)(s_clip_x - sx0),
                             (float)(sy0 + s_clip_y), (float)(s_clip_y - sy0) };
        for (int i = 0; i < 4; i++) {
            if (p[i] == 0) { if (q[i] < 0) return; continue; }
            const float r = q[i] / p[i];
            if (p[i] < 0) { if (r > t1) return; if (r > t0) t0 = r; }
            else          { if (r < t0) return; if (r < t1) t1 = r; }
        }
    }
    const float cx = (float)ZW / (2.0f * (float)s_clip_x), cy = (float)ZH / (2.0f * (float)s_clip_y);
    const float ex = (float)(sx1 - sx0) * cx, ey = (float)(sy1 - sy0) * cy;
    const float L = __builtin_sqrtf(ex * ex + ey * ey) * (t1 - t0);     /* cells */
    int steps = (int)L + 1;
    if (steps > 255) steps = 255;
    const float iz0 = z_inv((int32_t)z0), iz1 = z_inv((int32_t)z1);
    const float keep = 1.0f - (float)VPY3D_ZTOL_Q16 / 65536.0f;
    const float jump = 1.0f + (float)s_zjump / 65536.0f;
    int any = 0, all = 1;
    ZSTAT(5, 1); ZSTAT(6, steps + 1);
    /* the samples' cells and depths by steps, not each a division */
    const float dt = (t1 - t0) / (float)steps;
    const float xa = ((float)sx0 + (float)s_clip_x) * cx, xd = (float)(sx1 - sx0) * cx;
    const float ya = ((float)s_clip_y - (float)sy0) * cy, yd = -(float)(sy1 - sy0) * cy;
    for (int j = 0; j <= steps; j++) {
        const float t = t0 + dt * (float)j;
        const float x = xa + xd * t;
        const float y = ya + yd * t;
        const unsigned far = z_far((int)x, (int)y);
        const float iz = iz0 + (iz1 - iz0) * t;
        if (!s_zjump) {
            vis[j] = (uint8_t)(far == 0 || iz >= (float)far * keep);
        } else {
            /* only where the depth JUMPS: the farthest of the 3x3 round it clearly behind, or
             * one of them not a tagged surface (its model's outline) -- vpy3d_set_zjump. Not
             * its own cell's depth: a silhouette's face, seen edge on, is nearer at the cell's
             * centre than the edge itself, and the outline came out in dashes. The untagged
             * neighbour counts only when the stroke is not behind it: a guard wholly behind a
             * wall has nothing but the wall's cells round him (MGS's dock, 2026-10-31) */
            vis[j] = (uint8_t)(far == 0 || (!s_zouter && iz >= (float)far * jump) || (s_out && iz >= (float)far * keep));
        }
        any |= vis[j]; all &= vis[j];
    }
    const float zmin = (float)VPY3D_ZMIN_Q8 / 256.0f;
    if (!any) { s_stats.z_hidden++; return; }
    if (all) { if (L >= zmin) line_screen(sx0, sy0, sx1, sy1, br); return; }
    s_stats.z_cut++;
    const int gap = (int)((float)VPY3D_ZGAP_Q8 / 256.0f * (float)steps / (L > 1 ? L : 1));
    for (int j = 0; j <= steps; ) {             /* bridge the short hidden stretches */
        if (vis[j]) { j++; continue; }
        int e = j;
        while (e <= steps && !vis[e]) e++;
        if (j > 0 && e <= steps && e - j <= gap)
            for (int k = j; k < e; k++) vis[k] = 1;
        j = e;
    }
    for (int j = 0; j <= steps; ) {             /* and draw what is left */
        if (!vis[j]) { j++; continue; }
        int e = j;
        while (e <= steps && vis[e]) e++;
        const float ta = t0 + (t1 - t0) * (float)j / (float)steps, tb = t0 + (t1 - t0) * (float)(e - 1) / (float)steps;
        if ((tb - ta) * L / (t1 - t0) >= zmin)
            line_screen(sx0 + (int64_t)((float)(sx1 - sx0) * ta), sy0 + (int64_t)((float)(sy1 - sy0) * ta),
                        sx0 + (int64_t)((float)(sx1 - sx0) * tb), sy0 + (int64_t)((float)(sy1 - sy0) * tb), br);
        j = e;
    }
}
/* THE TAGGED SURFACES' OUTLINE, FROM THE DEPTH BUFFER ITSELF (vpy3d_outline_tagged). The cells
 * the fill marked (vpy3d_set_ztag) and that nothing nearer covers are a mask; its border is
 * walked cell edge by cell edge, a loop per shape (and per hole in one), simplified
 * (Douglas-Peucker) and drawn. MGS's soldiers are 30-48 cells wide in a 320x240 buffer, their
 * arms and rifles 3-4: the depth-jump rule above kept any edge with a cell of background
 * beside it, and 29-49% of each soldier's cells had one (console, s03d, 2026-12-10). */
/* The mask is read from the buffer where it is wanted, and the corners' four bits go two to a
 * byte: kept whole (a byte each, and the mask beside them) they took 150 KB below the
 * PiTrex's 16 MB, and MGS's "load game" screen then found its heap 20 KB short and hung
 * (console, 2026-12-10). */
static inline int om(int y, int x) { const unsigned v = ZB(y, x); return v && (v & 1u); }
static uint8_t s_od[((ZH + 1) * (ZW + 1) + 1) / 2];   /* each cell corner's border edges going out: bit = direction */
#define OD(c)        ((unsigned)(s_od[(c) >> 1] >> (((c) & 1) * 4)) & 15u)
#define OD_SET(c, b) (s_od[(c) >> 1] |= (uint8_t)((b) << (((c) & 1) * 4)))
#define OD_CLR(c, b) (s_od[(c) >> 1] &= (uint8_t)~((b) << (((c) & 1) * 4)))
#define OL_MAX 2048                             /* corners kept of one loop */
static int16_t s_olx[OL_MAX], s_oly[OL_MAX];
static uint8_t s_olk[OL_MAX];
static const int s_odx[4] = { 1, 0, -1, 0 }, s_ody[4] = { 0, 1, 0, -1 };   /* E S W N, y down */
static void ol_emit(int a, int b, int br)
{
    const int64_t ax = (int64_t)s_olx[a] * 2 * s_clip_x / ZW - s_clip_x, ay = s_clip_y - (int64_t)s_oly[a] * 2 * s_clip_y / ZH;
    const int64_t bx = (int64_t)s_olx[b] * 2 * s_clip_x / ZW - s_clip_x, by = s_clip_y - (int64_t)s_oly[b] * 2 * s_clip_y / ZH;
    line_screen(ax, ay, bx, by, br);
}
/* keep, between corners a and b (b > a, or the loop's end), the farthest one off the chord
 * when it is farther than tol (squared, cells) */
static void ol_simplify(int a, int b, int n, float tol2)
{
    int st[64][2], sp = 0;
    st[sp][0] = a; st[sp][1] = b; sp++;
    while (sp) {
        sp--;
        const int i0 = st[sp][0], i1 = st[sp][1];
        const int j1 = i1 % n;
        const float x0 = s_olx[i0], y0 = s_oly[i0], dx = s_olx[j1] - x0, dy = s_oly[j1] - y0;
        const float L2 = dx * dx + dy * dy;
        float best = 0; int bi = -1;
        for (int i = i0 + 1; i < i1; i++) {
            const float px = s_olx[i] - x0, py = s_oly[i] - y0;
            float d2;
            if (L2 > 0) { const float c = px * dy - py * dx; d2 = c * c / L2; }
            else d2 = px * px + py * py;
            if (d2 > best) { best = d2; bi = i; }
        }
        if (bi >= 0 && best > tol2 && sp < 62) {
            s_olk[bi] = 1;
            st[sp][0] = i0; st[sp][1] = bi; sp++;
            st[sp][0] = bi; st[sp][1] = i1; sp++;
        }
    }
}
/* vpy3d_outline_curves 1: each loop of the traced outline is ONE smooth stroke through its kept
 * corners (vpy_draw_curve_dev, the SDK's uvm2_draw_curve), started and ended mid-way along its
 * longest side, where the closing error lies along the line. 0, the default: its straight sides. */
int vpy3d_outline_curves;
static int32_t s_olxy[2 * (OL_MAX + 2)];
static void ol_curve(int n, int br)
{
    /* the kept corners, in deflection units as ol_emit puts them */
    int m = 0;
    for (int i = 0; i < n; i++) {
        if (!s_olk[i]) continue;
        s_olxy[2 * m]     = (int32_t)((int64_t)s_olx[i] * 2 * s_clip_x / ZW - s_clip_x);
        s_olxy[2 * m + 1] = (int32_t)(s_clip_y - (int64_t)s_oly[i] * 2 * s_clip_y / ZH);
        m++;
    }
    if (m < 2) return;
    /* the longest side (the closing one included) */
    int best = 0; int64_t bl = -1;
    for (int i = 0; i < m; i++) {
        const int j = (i + 1) % m;
        const int64_t dx = s_olxy[2 * j] - s_olxy[2 * i], dy = s_olxy[2 * j + 1] - s_olxy[2 * i + 1];
        if (dx * dx + dy * dy > bl) { bl = dx * dx + dy * dy; best = i; }
    }
    /* from its middle round the loop and back: mid, best+1 .. best, mid */
    static int32_t out[2 * (OL_MAX + 2)];
    const int b1 = (best + 1) % m;
    const int32_t mx = (s_olxy[2 * best] + s_olxy[2 * b1]) / 2, my = (s_olxy[2 * best + 1] + s_olxy[2 * b1 + 1]) / 2;
    int k = 0;
    out[2 * k] = mx; out[2 * k + 1] = my; k++;
    for (int i = 0; i < m; i++) {
        const int j = (b1 + i) % m;
        out[2 * k] = s_olxy[2 * j]; out[2 * k + 1] = s_olxy[2 * j + 1]; k++;
    }
    out[2 * k] = mx; out[2 * k + 1] = my; k++;
    vpy_draw_curve_dev(out, k, br);
    s_stats.strokes++;
}
int vpy3d_outline_tagged(int br, int tol_q8, int min_edges)
{
    int loops = 0;
    memset(s_od, 0, sizeof s_od);
    const int CW = ZW + 1;
    for (int y = 0; y < ZH; y++)
        for (int x = 0; x < ZW; x++) {
            if (!om(y, x)) continue;            /* the shape on the left of every edge */
            if (y == 0 || !om(y - 1, x))        OD_SET(y * CW + x + 1, 1u << 2);         /* top: W */
            if (y == ZH - 1 || !om(y + 1, x))   OD_SET((y + 1) * CW + x, 1u << 0);       /* bottom: E */
            if (x == 0 || !om(y, x - 1))        OD_SET(y * CW + x, 1u << 1);             /* left: S */
            if (x == ZW - 1 || !om(y, x + 1))   OD_SET((y + 1) * CW + x + 1, 1u << 3);   /* right: N */
        }
    const float tol = (float)tol_q8 / 256.0f;
    for (int c0 = 0; c0 < CW * (ZH + 1); c0++) {
        while (OD(c0)) {
            int cx = c0 % CW, cy = c0 / CW, d = -1, n = 0, edges = 0;
            for (int k = 0; k < 4; k++) if (OD(c0) & (1u << k)) { d = k; break; }
            int prev = -1;
            for (;;) {                          /* walk; a corner kept where the direction turns */
                const int c = cy * CW + cx;
                if (!OD(c)) break;
                if (prev >= 0) {                /* the left turn first: shapes touching corner to corner stay apart */
                    const int pref[3] = { (prev + 3) & 3, prev, (prev + 1) & 3 };
                    d = -1;
                    for (int k = 0; k < 3; k++) if (OD(c) & (1u << pref[k])) { d = pref[k]; break; }
                    if (d < 0) break;
                }
                OD_CLR(c, 1u << d);
                if (d != prev && n < OL_MAX) { s_olx[n] = (int16_t)cx; s_oly[n] = (int16_t)cy; n++; }
                prev = d;
                cx += s_odx[d]; cy += s_ody[d];
                edges++;
            }
            if (edges < min_edges || n < 3) continue;     /* a speck */
            /* the loop's corners, simplified: the first and the one farthest from it anchor it */
            int far_i = 0; float fd = -1;
            for (int i = 0; i < n; i++) {
                const float dx = s_olx[i] - s_olx[0], dy = s_oly[i] - s_oly[0];
                if (dx * dx + dy * dy > fd) { fd = dx * dx + dy * dy; far_i = i; }
                s_olk[i] = 0;
            }
            s_olk[0] = s_olk[far_i] = 1;
            ol_simplify(0, far_i, n, tol * tol);
            ol_simplify(far_i, n, n, tol * tol);
            if (vpy3d_outline_curves) {
                ol_curve(n, br);
            } else {
                int first = 0, last = 0;
                for (int i = 1; i < n; i++)
                    if (s_olk[i]) { ol_emit(last, i, br); last = i; }
                ol_emit(last, first, br);
            }
            loops++;
        }
    }
    return loops;
}
#define Z_ON 1
#else
void vpy3d_zbuf_clear(void) { }
void vpy3d_set_zbuf(int mode) { (void)mode; }
void vpy3d_set_zjump(int32_t q16) { (void)q16; }
void vpy3d_set_zouter(int on) { (void)on; }
int vpy3d_outline_tagged(int br, int tol_q8, int min_edges) { (void)br; (void)tol_q8; (void)min_edges; return 0; }
int vpy3d_outline_curves;
void vpy3d_set_ztag(int on) { (void)on; }
#define Z_ON 0
#endif

/* ── drawing a mesh ──────────────────────────────────────────────────────── */
static void draw_scenery(const vpy_mesh *m, const vpy_xf *place, int br);
static uint16_t rd16(const unsigned char *p);
static void draw_surface(const vpy_mesh *m, const vpy_xf *place, int br);

void vpy3d_draw_mesh(const vpy_mesh *m, const vpy_xf *place, int br)
{
    if (m->nf) draw_surface(m, place, br);
    if (m->scenery && !(Z_ON && s_zmode == VPY3D_Z_FILL)) draw_scenery(m, place, br);   /* lines: no faces */
}

void vpy3d_set_scenery_fog(int32_t full_until, int32_t gone_at)
{
    s_sfog_full = full_until;
    s_sfog_gone = gone_at > full_until ? gone_at : 0;
}

static int32_t rds32(const unsigned char *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

/* A scenery point (x, y, z in the image: i16 each when `sh`, else i32) through `x`
 * (Q14 rotation + translation). 64-bit: a room's coordinates run to a million and a
 * Q14 product of that does not fit in 32 bits. */
static int16_t rds16(const unsigned char *p);
static void scenery_point(const vpy_xf *x, const unsigned char *p, int sh, int32_t out[3])
{
    const int64_t v[3] = { sh ? rds16(p) : rds32(p), sh ? rds16(p + 2) : rds32(p + 4), sh ? rds16(p + 4) : rds32(p + 8) };
    for (int r = 0; r < 3; r++)
        out[r] = (int32_t)((x->m[r*3+0] * v[0] + x->m[r*3+1] * v[1] + x->m[r*3+2] * v[2]) >> 14) + x->t[r];
}

static void draw_scenery(const vpy_mesh *m, const vpy_xf *place, int br)
{
    const vpy_xf mv = vpy3d_mul(vpy3d_camera(), place);   /* model -> camera */
    const unsigned char *d = m->scenery;
    unsigned nl = rd16(d); d += 2;
    for (unsigned l = 0; l < nl; l++) {
        unsigned n = d[0], pct = d[1], closed = d[2] & 1, fog = !(d[2] & 2), sh = (d[2] & 4) != 0;
        const unsigned ps = sh ? 6 : 12;            /* bytes a point */
        d += 3;
        const int lbr = br * (int)pct / 100;
        int32_t first[3], a[3], b[3];
        scenery_point(&mv, d, sh, first);
        a[0] = first[0]; a[1] = first[1]; a[2] = first[2];
        for (unsigned k = 1; k <= n - 1 + closed; k++) {
            if (k < n) scenery_point(&mv, d + k * ps, sh, b);
            else { b[0] = first[0]; b[1] = first[1]; b[2] = first[2]; }
            int sb = lbr;
            if (s_sfog_gone && fog) {               /* faded by the depth of its middle */
                const int32_t z = (int32_t)(((int64_t)a[2] + b[2]) / 2);
                if (z >= s_sfog_gone) sb = 0;
                else if (z > s_sfog_full)
                    sb = (int)((int64_t)lbr * (s_sfog_gone - z) / (s_sfog_gone - s_sfog_full));
                if (sb < 4) sb = 0;                 /* too dim to see, still costs the beam */
            }
#if Z_ON
            if (sb > 0 && s_zmode == VPY3D_Z_TEST) z_line_cam(a, b, sb > 127 ? 127 : sb);
            else
#endif
            if (sb > 0) vpy3d_occl_line_cam(a, b, sb > 127 ? 127 : sb);
            a[0] = b[0]; a[1] = b[1]; a[2] = b[2];
        }
        d += n * ps;
    }
    unsigned no = rd16(d); d += 2;
    if (Z_ON && s_zmode == VPY3D_Z_TEST) return;   /* the buffer is the occluder */
    for (unsigned o = 0; o < no; o++) {
        const unsigned n = *d & 0x7f, sh = (*d & 0x80) != 0, ps = sh ? 6 : 12;
        d++;
        int32_t c[8][3];
        for (unsigned k = 0; k < n; k++) scenery_point(place, d + k * ps, sh, c[k]);   /* world space */
        vpy3d_occl_add((const int32_t (*)[3])c, (int)n);
        d += n * ps;
    }
}

VPY3D_FAST static void draw_surface(const vpy_mesh *m, const vpy_xf *place, int br)
{
    if (m->nv > VPY3D_MESH_MAXV || m->nf > VPY3D_MESH_MAXF || m->ne > VPY3D_MESH_MAXE) { s_stats.overflow++; return; }
    const vpy_xf *cam = vpy3d_camera();
    vpy_xf mv = vpy3d_mul(cam, place);         /* model -> camera, in one go */
    PROF_T(pt0);
    int32_t (*tc)[3] = TC;
    uint8_t *fv = FV;
    int placed = 0;
#if Z_ON
    if (s_zmode == VPY3D_Z_FILL) {             /* placed straight into the cache, if it has room */
        if (s_xc_n < XC_N && s_xc_v + m->nv <= VPY3D_XCACHE_V && s_xc_f + m->nf <= VPY3D_XCACHE_F) {
            s_xc[s_xc_n].m = m; s_xc[s_xc_n].mv = mv; s_xc[s_xc_n].v = s_xc_v; s_xc[s_xc_n].f = s_xc_f;
            tc = &s_xc_tc[s_xc_v]; fv = &s_xc_fv[s_xc_f];
            s_xc_v += m->nv; s_xc_f += m->nf; s_xc_n++;
        }
    } else if (s_zmode == VPY3D_Z_TEST) {
        const int j = xc_find(m, &mv);
        if (j >= 0) { tc = &s_xc_tc[s_xc[j].v]; fv = &s_xc_fv[s_xc[j].f]; placed = 1; }
    }
#endif

    if (!placed) {
    for (int i = 0; i < m->nv; i++) {
        const int16_t *p = MV(m, i);
        for (int r = 0; r < 3; r++) {
            int32_t s = (mv.m[r*3+0] * p[0] + mv.m[r*3+1] * p[1] + mv.m[r*3+2] * p[2]) >> 14;
            tc[i][r] = s + mv.t[r];
        }
    }

    /* A face is turned toward us when its normal leans back at the camera —
     * the camera sits at the origin, so the vector to any of its vertices IS
     * the view direction and the sign of the dot product decides. */
    for (int f = 0; f < m->nf; f++) {
        const int16_t *n = PN[m->f0 + f];
        int64_t nx = (int64_t)(mv.m[0]*n[0] + mv.m[1]*n[1] + mv.m[2]*n[2]) >> 14;
        int64_t ny = (int64_t)(mv.m[3]*n[0] + mv.m[4]*n[1] + mv.m[5]*n[2]) >> 14;
        int64_t nz = (int64_t)(mv.m[6]*n[0] + mv.m[7]*n[1] + mv.m[8]*n[2]) >> 14;
        const int32_t *v = tc[PFV[PFs[m->f0 + f]]];
        fv[f] = (uint8_t)((nx*v[0] + ny*v[1] + nz*v[2]) < 0);
    }
    }
    PROF_ADD(0, pt0);
#if Z_ON
    if (s_zmode == VPY3D_Z_FILL) {            /* the front faces in, nothing drawn */
        /* a plate's too, one-sided: the back of a ceiling seen from above hid the whole floor
         * under it (MGS's dock, 2026-10-27), and the PS1 culled it as a back face */
        PROF_T(pt1);
        for (int f = 0; f < m->nf; f++)
            if (fv[f]) z_face(m, f, tc);
        PROF_ADD(1, pt1);
        return;
    }
#endif
    PROF_T(pt2);

    for (int e = 0; e < m->ne; e++) {
        const vpy3d_edge *E = &PE[m->e0 + e];
        int draw;
        if (E->seam)           draw = 0;                         /* a cut the next mesh continues */
        else if (E->f1 < 0)    draw = m->open ? 1 : fv[E->f0];   /* a rim */
        else if (E->hard)      draw = fv[E->f0] | fv[E->f1];     /* a crease */
        else                   draw = fv[E->f0] != fv[E->f1];    /* a silhouette */
        ES[e] = (uint8_t)(!E->seam && (E->f1 < 0 || fv[E->f0] != fv[E->f1]));
        if (s_wire) draw = 1;             /* a cage keeps what the solid hides */
        ED[e] = (uint8_t)draw;
        if (!draw) s_stats.culled++;
    }

    /* Emit, folding straight runs into one stroke. A straight line in 3D
     * projects to a straight line in 2D, so this is exact, not an approximation
     * — and a stroke costs the beam the same whatever its length. */
    int ns = 0;
    for (int e = 0; e < m->ne; e++) {
        if (ED[e] != 1) continue;
        int c = e, v = PE[m->e0 + e].a;
        for (int g = 0; g < 64; g++) {               /* walk back to the start */
            const vpy3d_edge *C = &PE[m->e0 + c];
            int nb = (C->a == v) ? C->ca : C->cb;
            if (nb < 0 || ED[nb] != 1) break;
            const vpy3d_edge *N = &PE[m->e0 + nb];
            v = (N->a == v) ? N->b : N->a;
            c = nb;
        }
        int start = v;
        for (int g = 0; g < 64; g++) {               /* ...then on to the end */
            const vpy3d_edge *C = &PE[m->e0 + c];
            ED[c] = 2;
            if (g) s_stats.merged++;
            v = (C->a == v) ? C->b : C->a;
            int nb = (C->a == v) ? C->ca : C->cb;
            if (nb < 0 || ED[nb] != 1) break;
            c = nb;
        }
        if (ns < VPY3D_MESH_MAXE) { RA[ns] = (uint16_t)start; RB[ns] = (uint16_t)v; RU[ns] = 0; ns++; }
    }

    /* One of the mesh's strokes, in camera space. Through the occluder when the
     * game asked for it, so a mesh drawn after a silhouette is cut by it like any
     * line; otherwise exactly what it always was. With occlusion on and no
     * occluder added this is still vpy3d_line_cam plus one compare. */
#if Z_ON
#define MESH_LINE(p, q) do { PROF_T(pl); \
        (s_zmode == VPY3D_Z_TEST ? z_line_cam((p), (q), br) : \
         s_mesh_occl ? vpy3d_occl_line_cam((p), (q), br) : vpy3d_line_cam((p), (q), br)); \
        PROF_ADD(3, pl); } while (0)
#else
#define MESH_LINE(p, q) (s_mesh_occl ? vpy3d_occl_line_cam((p), (q), br) \
                                     : vpy3d_line_cam((p), (q), br))
#endif

    /* Put them in an order the BEAM likes. A stroke that starts where the last
     * one ended pays no blanked jump (~48 cycles), and — the part that is not
     * just cost — no re-centre either: the SDK re-zeroes the integrators before
     * any jump over uvm2_zero_jump, and on a small object nearly every jump is
     * over it. Emitting in edge-index order measured 1 of 9 strokes chained and
     * 78% of jumps forcing a re-zero, and because WHICH edges survive changes as
     * the object turns, that pattern changed every frame and the figure shook.
     *
     * This is not the nearest-neighbour reordering that is known to backfire: it
     * follows the mesh's own connectivity, which is exact — two runs meet or they
     * do not — so it cannot invent a join that is not there. */
    if (!s_chain) {
        for (int i = 0; i < ns; i++) MESH_LINE(tc[RA[i]], tc[RB[i]]);
        PROF_ADD(2, pt2);
        return;
    }
    /* The next run is the lowest-numbered unused one with an end where the beam is (its start
     * before its end when both are), else the lowest unused: found through the runs at each
     * vertex rather than by searching them all, which was a run's every pick over every run
     * (MGS's submarine and dock, 2026-10-31) */
    const int links = 2 * ns <= VPY3D_MESH_MAXE;    /* they fit in RN (see s_er) */
    if (links) for (int i = 0; i < ns; i++) RH[RA[i]] = RH[RB[i]] = -1;
    if (links) for (int i = ns - 1; i >= 0; i--) {
        RN[2 * i + 1] = RH[RB[i]]; RH[RB[i]] = (int16_t)(2 * i + 1);
        RN[2 * i]     = RH[RA[i]]; RH[RA[i]] = (int16_t)(2 * i);
    }
    int cur = -1, lowest = 0;
    for (int done = 0; done < ns; done++) {
        int pick = -1, flip = 0;
        if (cur >= 0 && !links) {
            for (int i = lowest; i < ns; i++)
                if (!RU[i] && (RA[i] == cur || RB[i] == cur)) { pick = i; flip = RA[i] != cur; break; }
        } else if (cur >= 0) {
            while (RH[cur] >= 0 && RU[RH[cur] >> 1]) RH[cur] = RN[RH[cur]];
            if (RH[cur] >= 0) { pick = RH[cur] >> 1; flip = RA[pick] != cur; }
        }
        if (pick < 0) {                       /* nothing meets the beam: lift it */
            while (lowest < ns && RU[lowest]) lowest++;
            if (lowest >= ns) break;
            pick = lowest; flip = 0;
        } else {
            s_stats.chained++;
        }
        RU[pick] = 1;
        int a = flip ? RB[pick] : RA[pick];
        int b = flip ? RA[pick] : RB[pick];
        /* A run that loses its start to an occluder no longer begins where the
         * beam is, so `chained` counts the joins the mesh offers, not the ones
         * that survived the cut. */
        MESH_LINE(tc[a], tc[b]);
        cur = b;
    }
    PROF_ADD(2, pt2);
#undef MESH_LINE
}

/* ── loading a compiled .vmesh ───────────────────────────────────────────
 * The layout is in vmeshres.rs; it is little-endian and byte-packed, so it is
 * read a byte at a time rather than cast over — the image may sit at any
 * alignment in ROM and a Cortex-M would not forgive a misaligned i16 load
 * through a struct pointer. */
static vpy3d_error_t s_err;
vpy3d_error_t vpy3d_error(void) { return s_err; }

static uint16_t rd16(const unsigned char *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static int16_t  rds16(const unsigned char *p) { return (int16_t)rd16(p); }

/* Past a version-2 image's lines: where its occluder count sits. */
static const unsigned char *scenery_occluders(const unsigned char *q)
{
    unsigned nl = rd16(q); q += 2;
    for (unsigned l = 0; l < nl; l++) q += 3 + q[0] * ((q[2] & 4) ? 6 : 12);
    return q;
}

/* The scenery tables after the faces, checked once here so the draw can walk them
 * without asking again; 0 if they do not hold together. */
static const unsigned char *scenery_checked(const unsigned char *s)
{
    const unsigned char *q = s;
    unsigned nl = rd16(q); q += 2;
    for (unsigned l = 0; l < nl; l++) {
        if (q[0] < 2 || q[1] < 1 || q[1] > 100) return 0;
        q += 3 + q[0] * ((q[2] & 4) ? 6 : 12);
    }
    unsigned no = rd16(q); q += 2;
    for (unsigned o = 0; o < no; o++) {
        const unsigned n = q[0] & 0x7f;
        if (n < 3 || n > 8) return 0;
        q += 1 + n * ((q[0] & 0x80) ? 6 : 12);
    }
    return s;
}

int vpy3d_load_mesh(vpy_mesh *m, const unsigned char *d)
{
    s_err = VPY3D_OK;
    if (!d || d[0] != 'V' || d[1] != 'M' || d[2] != 'S' || d[3] != 'H') {
        s_err = VPY3D_ERR_MAGIC; return 0;
    }
    const unsigned version = d[4];
    if (version != 1 && version != 2) { s_err = VPY3D_ERR_VERSION; return 0; }

    int      open      = d[5] & 1;
    int      hard_cos  = rds16(d + 6);
    unsigned nv        = rd16(d + 8);
    unsigned nf        = rd16(d + 10);
    unsigned nidx      = rd16(d + 12);

    /* Scenery only: nothing goes into the pools, so nothing is built -- it
     * loads even when the pools are full. */
    if (version == 2 && nv == 0 && nf == 0) {
        if (nidx) { s_err = VPY3D_ERR_DATA; return 0; }
        const unsigned char *sc = scenery_checked(d + 16);
        if (!sc) { s_err = VPY3D_ERR_DATA; return 0; }
        memset(m, 0, sizeof *m);
        m->open = (uint8_t)open;
        m->hard_cos = (int16_t)hard_cos;
        m->scenery = sc;
        return 1;
    }

    uint32_t before = s_stats.overflow;
    vpy3d_mesh_begin(m);

    const unsigned char *v = d + 16;
    for (unsigned i = 0; i < nv; i++, v += 6)
        if (vpy3d_vertex(rds16(v), rds16(v + 2), rds16(v + 4)) < 0) {
            s_err = VPY3D_ERR_POOL; B = 0; return 0;
        }

    const unsigned char *f = v;
    unsigned seen = 0;
    int idx[VPY3D_MESH_MAXV];
    for (unsigned i = 0; i < nf; i++) {
        unsigned n = *f++;
        if (n < 3 || n > VPY3D_MESH_MAXV || seen + n > nidx) {
            s_err = VPY3D_ERR_DATA; B = 0; return 0;
        }
        for (unsigned k = 0; k < n; k++, f += 2) {
            unsigned vi = rd16(f);
            if (vi >= nv) { s_err = VPY3D_ERR_DATA; B = 0; return 0; }
            idx[k] = (int)vi;
        }
        seen += n;
        if (vpy3d_face(idx, (int)n) < 0) { s_err = VPY3D_ERR_POOL; B = 0; return 0; }
    }
    if (seen != nidx) { s_err = VPY3D_ERR_DATA; B = 0; return 0; }

    /* version 2: the scenery that follows the faces, checked once here so the
     * draw can walk it without asking again */
    const unsigned char *scenery = 0;
    if (version == 2 && !(scenery = scenery_checked(f))) { s_err = VPY3D_ERR_DATA; B = 0; return 0; }

    if (!vpy3d_mesh_end(hard_cos)) {
        s_err = (s_stats.overflow != before) ? VPY3D_ERR_POOL : VPY3D_ERR_DATA;
        return 0;
    }
    vpy3d_mesh_open(m, open);
    m->scenery = (scenery && (rd16(scenery) || rd16(scenery_occluders(scenery)))) ? scenery : 0;
    return 1;
}

void vpy3d_set_wire(int on) { s_wire = on ? 1 : 0; }
int  vpy3d_get_wire(void)   { return s_wire; }

void vpy3d_set_mesh_occlusion(int on) { s_mesh_occl = on ? 1 : 0; }
int  vpy3d_get_mesh_occlusion(void)   { return s_mesh_occl; }
void vpy3d_set_chaining(int on) { s_chain = on ? 1 : 0; }
int  vpy3d_get_chaining(void)    { return s_chain; }

/* ── counters ────────────────────────────────────────────────────────────── */
const vpy3d_stats_t *vpy3d_stats(void) { return &s_stats; }
void vpy3d_reset_counts(void)
{
    s_stats.strokes = 0; s_stats.culled = 0; s_stats.merged = 0;
    s_stats.occl_cut = 0; s_stats.occl_refused = 0; s_stats.occl_full = 0;
    s_stats.z_cut = 0; s_stats.z_hidden = 0;
}

/* ── one solid hiding another ─────────────────────────────────────────────────
 *
 * Everything above removes hidden lines WITHIN a mesh: it knows which of a
 * cube's own faces are turned away and drops their edges. It knows nothing
 * about a second cube in front of the first, and on a display with no depth
 * buffer that means the second cube is not there at all — you see straight
 * through it. Every game with more than one solid on screen has this, and none
 * of them will find it by reading the code: it looks like "the picture is
 * dirty".
 *
 * So: a screen-space occluder. A convex solid's silhouette is the convex hull
 * of its projected corners, and a line behind it is that line minus the part
 * inside the hull. Both cheap, both exact for convex occluders, and neither
 * needs anything this module does not already have.
 *
 * WITH NO OCCLUDERS ADDED vpy3d_occl_line IS vpy3d_line_world and costs one
 * compare, which is why every stroke in a game can go through it.
 *
 * It came from kuroishi (2026-09-24), where the symptom was "the waves look
 * transparent while they move", and it lived in that game until hakaba needed
 * exactly the same thing. A second copy is how two versions of one algorithm
 * start to disagree; this is the third place it would have been written out.
 */

/* THE TABLE, and it is a budget rather than a count: past it nothing more hides
 * anything, which is the picture we had before this code existed and never a
 * wrong one. Add the nearest solids first — they hide the most. */
#define OCC_MAX 64
/* The silhouette of a box is a hexagon. The hull drops collinear points (the
 * `<= 0` in occ_hull_of), so eight corners give at most eight vertices; ten is
 * slack, and occ_hull_of refuses rather than overrun it. */
#define OCC_MAXV 10

typedef struct {
    int32_t x[OCC_MAXV], y[OCC_MAXV];
    int     n;
    int32_t bx0, by0, bx1, by1;     /* screen bounds: the cheap reject */
    int32_t znear;                  /* camera z of its nearest corner */
} occ_hull;

static occ_hull s_occ[OCC_MAX];
static int      s_nocc;

void vpy3d_occl_reset(void) { s_nocc = 0; }
int  vpy3d_occl_count(void) { return s_nocc; }

static int64_t occ_cross(int32_t ox, int32_t oy, int32_t ax, int32_t ay,
                         int32_t bx, int32_t by)
{
    return (int64_t)(ax - ox) * (by - oy) - (int64_t)(ay - oy) * (bx - ox);
}

/* Andrew's monotone chain, on at most eight points. Anticlockwise, which is
 * what the clipper below assumes when it takes an edge's outward normal. */
static int occ_hull_of(occ_hull *h, int32_t *px, int32_t *py, int n)
{
    /* sort by x then y — insertion, because n is eight */
    for (int i = 1; i < n; i++) {
        const int32_t x = px[i], y = py[i];
        int j = i - 1;
        while (j >= 0 && (px[j] > x || (px[j] == x && py[j] > y))) {
            px[j + 1] = px[j]; py[j + 1] = py[j]; j--;
        }
        px[j + 1] = x; py[j + 1] = y;
    }
    int32_t hx[OCC_MAXV * 2], hy[OCC_MAXV * 2];
    int k = 0;
    for (int i = 0; i < n; i++) {                       /* lower */
        while (k >= 2 && occ_cross(hx[k-2], hy[k-2], hx[k-1], hy[k-1], px[i], py[i]) <= 0) k--;
        if (k >= OCC_MAXV * 2) return 0;
        hx[k] = px[i]; hy[k] = py[i]; k++;
    }
    for (int i = n - 2, t = k + 1; i >= 0; i--) {       /* upper */
        while (k >= t && occ_cross(hx[k-2], hy[k-2], hx[k-1], hy[k-1], px[i], py[i]) <= 0) k--;
        if (k >= OCC_MAXV * 2) return 0;
        hx[k] = px[i]; hy[k] = py[i]; k++;
    }
    k--;                                                 /* the first point twice */
    if (k < 3 || k > OCC_MAXV) return 0;                 /* degenerate, or too many */
    h->n = k;
    h->bx0 = h->bx1 = hx[0]; h->by0 = h->by1 = hy[0];
    for (int i = 0; i < k; i++) {
        h->x[i] = hx[i]; h->y[i] = hy[i];
        if (hx[i] < h->bx0) h->bx0 = hx[i];
        if (hx[i] > h->bx1) h->bx1 = hx[i];
        if (hy[i] < h->by0) h->by0 = hy[i];
        if (hy[i] > h->by1) h->by1 = hy[i];
    }
    return 1;
}

int vpy3d_occl_add(const int32_t (*corners)[3], int n)
{
    if (s_nocc >= OCC_MAX) { s_stats.occl_full++; return 0; }
    if (n < 3 || n > 8) { s_stats.occl_refused++; return 0; }
    int32_t px[8], py[8];
    int32_t znear = 0x7fffffff;
    for (int i = 0; i < n; i++) {
        int32_t cam[3];
        vpy3d_to_camera(corners[i][0], corners[i][1], corners[i][2], cam);
        if (cam[2] < znear) znear = cam[2];
        /* A corner behind the near plane makes the hull meaningless — the
         * silhouette of a solid the camera is inside of is not a polygon. Take
         * the whole occluder out rather than clip it: it is one frame of the
         * picture we already had, never a wrong one. */
        if (!vpy3d_project(cam, &px[i], &py[i])) { s_stats.occl_refused++; return 0; }
    }
    if (!occ_hull_of(&s_occ[s_nocc], px, py, n)) { s_stats.occl_refused++; return 0; }
    s_occ[s_nocc].znear = znear;
    s_nocc++;
    return 1;
}

int vpy3d_occl_add_mesh(const vpy_mesh *m, const vpy_xf *place)
{
    /* The mesh's own vertices, placed, as the corner set. Only the HULL of them
     * matters, so a mesh of more than eight vertices cannot go through here —
     * and that is the honest limit rather than a silent approximation: give it
     * the eight corners of the box you mean. */
    if (!m || m->nv < 3 || m->nv > 8) { s_stats.occl_refused++; return 0; }
    int32_t c[8][3];
    for (int i = 0; i < m->nv; i++) {
        const int16_t *p = MV(m, i);                     /* model space */
        for (int r = 0; r < 3; r++)
            c[i][r] = ((place->m[r*3+0] * p[0] + place->m[r*3+1] * p[1] +
                        place->m[r*3+2] * p[2]) >> 14) + place->t[r];
    }
    return vpy3d_occl_add(c, m->nv);
}

/* Q16 along the segment. */
#define OCC_ONE_T 65536
/* A piece shorter than this is not a line, it is a dot: the beam pays a blanked
 * jump to reach it and then barely moves. Slivers left along an occluder's own
 * edge are exactly that, and they are the least trustworthy part of the answer
 * anyway — the hull is the silhouette to within a pixel, not to within nothing. */
#define OCC_MIN_T (OCC_ONE_T / 48)

/* Where the segment is INSIDE the hull, as [ta, tb] in Q16. Cyrus-Beck: clip
 * the parameter against each edge's half plane and what survives is the inside.
 * 0 if it never enters. */
static int occ_inside_span(const occ_hull *h, int64_t px, int64_t py,
                           int64_t dx, int64_t dy, int32_t *ta, int32_t *tb)
{
    int64_t t0 = 0, t1 = OCC_ONE_T;
    for (int i = 0; i < h->n; i++) {
        const int j = (i + 1 == h->n) ? 0 : i + 1;
        /* anticlockwise, so the outward normal of A->B is (dy, -dx) */
        const int64_t nx = h->y[j] - h->y[i], ny = -(int64_t)(h->x[j] - h->x[i]);
        const int64_t den = nx * dx + ny * dy;
        const int64_t num = nx * (px - h->x[i]) + ny * (py - h->y[i]);
        if (den == 0) { if (num > 0) return 0; continue; }   /* parallel, outside */
        const int64_t t = (-num * OCC_ONE_T) / den;
        if (den < 0) { if (t > t0) t0 = t; }                 /* coming in */
        else         { if (t < t1) t1 = t; }                 /* going out */
        if (t0 >= t1) return 0;
    }
    *ta = (int32_t)t0; *tb = (int32_t)t1;
    return 1;
}

/* The camera-space point at SCREEN fraction t.
 *
 * NOT the camera-space point at fraction t: a projection is not linear, and
 * lerping the camera points by the screen t would put the cut in the wrong
 * place — most wrongly on the longest strokes, which are the ones that most
 * need cutting. The perspective-correct inverse is
 *   u = t * z0 / (z1 + t * (z0 - z1))
 * and handing camera points back to vpy3d_line_cam is what keeps the near
 * plane, the screen clip and the stroke count in ONE place. */
static void occ_at_t(const int32_t *a, const int32_t *b, int32_t t, int32_t *out)
{
    const int64_t z0 = a[2], z1 = b[2];
    const int64_t den = z1 * OCC_ONE_T + (int64_t)t * (z0 - z1);
    const int64_t u = den ? ((int64_t)t * z0 * OCC_ONE_T) / den : t;
    for (int i = 0; i < 3; i++)
        out[i] = (int32_t)(a[i] + (((int64_t)(b[i] - a[i]) * u) >> 16));
}

void vpy3d_occl_line(int32_t ax, int32_t ay, int32_t az,
                     int32_t bx, int32_t by, int32_t bz, int br)
{
    int32_t a[3], b[3];
    vpy3d_to_camera(ax, ay, az, a);
    vpy3d_to_camera(bx, by, bz, b);
    vpy3d_occl_line_cam(a, b, br);
}

void vpy3d_occl_line_cam(const int32_t *ca, const int32_t *cb, int br)
{
    if (s_nocc == 0) { vpy3d_line_cam(ca, cb, br); return; } /* nothing to hide behind */
    /* Copies: the near-plane cut below moves the ends, and the caller's points
     * (a mesh's transformed vertices among them) are shared with other edges. */
    int32_t a[3] = { ca[0], ca[1], ca[2] }, b[3] = { cb[0], cb[1], cb[2] };

    /* CUT AT THE NEAR PLANE FIRST, with vpy3d_line_cam's own arithmetic, so the
     * pieces handed back to it are the ones it would have drawn anyway. Without
     * this a line with an end behind the camera could not be projected, and it
     * was drawn whole straight through every occluder — a ground line starting
     * under the camera is the common case, and the commonest thing to hide. */
    if (a[2] < s_near && b[2] < s_near) return;      /* all of it is behind us */
    if (a[2] < s_near) {
        const int64_t k = ((int64_t)(s_near - a[2]) << 16) / ((int64_t)b[2] - a[2]);
        a[0] += (int32_t)((((int64_t)b[0] - a[0]) * k) >> 16);
        a[1] += (int32_t)((((int64_t)b[1] - a[1]) * k) >> 16);
        a[2] = s_near;
    }
    if (b[2] < s_near) {
        const int64_t k = ((int64_t)(s_near - b[2]) << 16) / ((int64_t)a[2] - b[2]);
        b[0] += (int32_t)((((int64_t)a[0] - b[0]) * k) >> 16);
        b[1] += (int32_t)((((int64_t)a[1] - b[1]) * k) >> 16);
        b[2] = s_near;
    }
    int32_t s0x = 0, s0y = 0, s1x = 0, s1y = 0;
    /* both ends are at or past the near plane now, so both project; if one ever
     * did not, the line is drawn whole rather than cut with garbage */
    if (!vpy3d_project(a, &s0x, &s0y) || !vpy3d_project(b, &s1x, &s1y)) { vpy3d_line_cam(a, b, br); return; }
    const int64_t dx = (int64_t)s1x - s0x, dy = (int64_t)s1y - s0y;

    /* Every span the line spends inside an occluder, then the gaps between
     * them. Collected first and sorted, because two occluders can overlap and
     * cutting them one at a time would re-draw what the other already hid. */
    int32_t sa[OCC_MAX], sb[OCC_MAX];
    int ns = 0;
    for (int i = 0; i < s_nocc; i++) {
        const occ_hull *h = &s_occ[i];
        /* IN FRONT OF THE WHOLE SOLID: it cannot be behind it. Not a depth
         * test — there is none here, and there is no need for one while the
         * caller draws near to far — but the one case a silhouette gets
         * catastrophically wrong is a thing standing in front of it, so the
         * cheapest guard against being used out of order lives here. */
        if (a[2] < h->znear && b[2] < h->znear) continue;
        if ((s0x < h->bx0 && s1x < h->bx0) || (s0x > h->bx1 && s1x > h->bx1) ||
            (s0y < h->by0 && s1y < h->by0) || (s0y > h->by1 && s1y > h->by1)) continue;
        int32_t t0, t1;
        if (!occ_inside_span(h, s0x, s0y, dx, dy, &t0, &t1)) continue;
        if (t0 < 0) t0 = 0;
        if (t1 > OCC_ONE_T) t1 = OCC_ONE_T;
        if (t1 <= t0) continue;
        int k = ns++;
        while (k > 0 && sa[k - 1] > t0) { sa[k] = sa[k-1]; sb[k] = sb[k-1]; k--; }
        sa[k] = t0; sb[k] = t1;
    }
    if (ns == 0) { vpy3d_line_cam(a, b, br); return; }
    s_stats.occl_cut++;

    int32_t cur = 0;
    for (int i = 0; i < ns && cur < OCC_ONE_T; i++) {
        if (sa[i] - cur > OCC_MIN_T) {
            int32_t p[3], q[3];
            occ_at_t(a, b, cur, p); occ_at_t(a, b, sa[i], q);
            vpy3d_line_cam(p, q, br);
        }
        if (sb[i] > cur) cur = sb[i];
    }
    if (OCC_ONE_T - cur > OCC_MIN_T) {
        int32_t p[3];
        occ_at_t(a, b, cur, p);
        vpy3d_line_cam(p, b, br);
    }
}

/* ── shading the world: depth, shadows, size ─────────────────────────────── */
int vpy3d_fog(int br, int32_t x, int32_t y, int32_t z, int32_t full_until, int32_t gone_at)
{
    int32_t c[3];
    vpy3d_to_camera(x, y, z, c);
    const int32_t d = c[2];                      /* depth: what perspective divides by */
    if (d <= full_until) return br;
    if (d >= gone_at || gone_at <= full_until) return 0;
    return (int)((int64_t)br * (gone_at - d) / (gone_at - full_until));
}

int vpy3d_shadow(const int32_t (*corners)[3], int n, int32_t lx, int32_t ly, int32_t lz,
                 int32_t floor_y, int br)
{
    if (n < 3 || n > 8 || ly >= 0) return 0;     /* the light has to come down */
    int32_t px[8], pz[8];
    for (int i = 0; i < n; i++) {
        /* slide the corner down the light ray to the floor */
        const int64_t h = (int64_t)corners[i][1] - floor_y;
        if (h < 0) return 0;                     /* a corner below the floor: no shadow */
        px[i] = (int32_t)(corners[i][0] + (int64_t)lx * h / -ly);
        pz[i] = (int32_t)(corners[i][2] + (int64_t)lz * h / -ly);
    }
    occ_hull hull;
    if (!occ_hull_of(&hull, px, pz, n)) return 0;
    /* a hair above the floor, so the floor's own lines do not fight it */
    const int32_t y = floor_y + 2;
    for (int i = 0; i < hull.n; i++) {
        const int j = (i + 1 == hull.n) ? 0 : i + 1;
        vpy3d_occl_line(hull.x[i], y, hull.y[i], hull.x[j], y, hull.y[j], br);
    }
    return hull.n;
}

int32_t vpy3d_screen_size(int32_t x, int32_t y, int32_t z, int32_t radius)
{
    int32_t c[3];
    vpy3d_to_camera(x, y, z, c);
    if (c[2] < s_near) return 0;
    return (int32_t)((int64_t)radius * s_focal / c[2]);
}

/* ── terrain, by the floating horizon ────────────────────────────────────── */
#ifndef VPY3D_HORIZON_COLS
#define VPY3D_HORIZON_COLS 256     /* columns across the screen the horizon is kept in */
#endif
static int32_t s_hz[VPY3D_HORIZON_COLS];
/* THE ROW RAISES THE HORIZON WHEN IT IS DONE, not segment by segment. Raising it
 * as each segment went made a row hide bits of ITSELF where its segments meet —
 * rounding at the shared column — and the lines came out with small gaps. A row
 * hides what is behind it, never itself. */
static int32_t s_row[VPY3D_HORIZON_COLS];

static int hz_col(int64_t x)        /* screen x -> horizon column, clamped */
{
    const int64_t c = (x + s_clip_x) * (VPY3D_HORIZON_COLS - 1) / (2 * (int64_t)s_clip_x);
    return c < 0 ? 0 : (c >= VPY3D_HORIZON_COLS ? VPY3D_HORIZON_COLS - 1 : (int)c);
}

/* One segment of a row, on screen: the parts above the horizon are drawn, then
 * the horizon rises to it. Returns strokes drawn. */
static int hz_segment(int64_t x0, int64_t y0, int64_t x1, int64_t y1, int br)
{
    if (x1 < x0) { int64_t t = x0; x0 = x1; x1 = t; t = y0; y0 = y1; y1 = t; }
    const int c0 = hz_col(x0), c1 = hz_col(x1);
    int strokes = 0, run = -1;
    int64_t rx = 0, ry = 0;
    for (int c = c0; c <= c1 + 1; c++) {
        int vis = 0; int64_t x = 0, y = 0;
        if (c <= c1) {
            /* this column's x, and the segment's y there */
            x = c == c0 ? x0 : (c == c1 ? x1 : -(int64_t)s_clip_x + (int64_t)c * 2 * s_clip_x / (VPY3D_HORIZON_COLS - 1));
            y = x1 == x0 ? (y0 > y1 ? y0 : y1) : y0 + (y1 - y0) * (x - x0) / (x1 - x0);
            vis = y >= s_hz[c];
        }
        if (vis && run < 0) { run = c; rx = x; ry = y; }
        if (!vis && run >= 0) {
            /* the run ended at the previous column */
            const int pc = c - 1;
            const int64_t px = pc == c1 ? x1 : -(int64_t)s_clip_x + (int64_t)pc * 2 * s_clip_x / (VPY3D_HORIZON_COLS - 1);
            const int64_t py = x1 == x0 ? y1 : y0 + (y1 - y0) * (px - x0) / (x1 - x0);
            if (px != rx || py != ry) { line_screen(rx, ry, px, py, br); strokes++; }
            run = -1;
        }
    }
    for (int c = c0; c <= c1; c++) {
        const int64_t x = -(int64_t)s_clip_x + (int64_t)c * 2 * s_clip_x / (VPY3D_HORIZON_COLS - 1);
        const int64_t xc = x < x0 ? x0 : (x > x1 ? x1 : x);
        const int64_t y = x1 == x0 ? (y0 > y1 ? y0 : y1) : y0 + (y1 - y0) * (xc - x0) / (x1 - x0);
        if (y > s_row[c]) s_row[c] = (int32_t)y;
    }
    return strokes;
}

int vpy3d_terrain(const int16_t *h, int cols, int rows, int32_t x0, int32_t z0, int32_t cell, int br)
{
    if (!h || cols < 2 || rows < 1) return 0;
    for (int c = 0; c < VPY3D_HORIZON_COLS; c++) s_hz[c] = INT32_MIN;
    /* near to far: the row whose middle is nearest the camera first */
    int32_t mid0[3], mid1[3];
    vpy3d_to_camera(x0 + cell * (cols - 1) / 2, 0, z0, mid0);
    vpy3d_to_camera(x0 + cell * (cols - 1) / 2, 0, z0 + cell * (rows - 1), mid1);
    const int forward = mid0[2] <= mid1[2];
    int strokes = 0;
    for (int k = 0; k < rows; k++) {
        const int r = forward ? k : rows - 1 - k;
        int64_t px = 0, py = 0; int have = 0;
        for (int c = 0; c < VPY3D_HORIZON_COLS; c++) s_row[c] = INT32_MIN;
        for (int c = 0; c < cols; c++) {
            int32_t cam[3], sx, sy;
            vpy3d_to_camera(x0 + cell * c, h[r * cols + c], z0 + cell * r, cam);
            if (!vpy3d_project(cam, &sx, &sy)) { have = 0; continue; }   /* behind us: break the row */
            if (have) strokes += hz_segment(px, py, sx, sy, br);
            px = sx; py = sy; have = 1;
        }
        for (int c = 0; c < VPY3D_HORIZON_COLS; c++) if (s_row[c] > s_hz[c]) s_hz[c] = s_row[c];
    }
    return strokes;
}

/* ── a ray against a mesh ────────────────────────────────────────────────── */
/* The ray goes into the mesh's own space, where the vertices and normals already
 * are, and comes back out with the answer. Positions in Q8 there, so a hit near
 * an edge is decided on fractions of a unit and not rounded onto the wrong face. */
#define RQ 8
#define EDGE_TOL (1 << RQ)   /* one unit, Q8: what the rounding of a hit point can be off by */
int vpy3d_ray_mesh(const vpy_mesh *m, const vpy_xf *place,
                   int32_t ox, int32_t oy, int32_t oz, int32_t dx, int32_t dy, int32_t dz,
                   int32_t max_dist, vpy3d_hit *out)
{
    if (!m || !place) return -1;
    /* A SHORT DIRECTION IS SCALED UP before it is normalised: (3,-3,0) has a
     * length isqrt calls 4, and a "unit" vector 6% short put the hit 100 units
     * inside the box (found by tools/mesh_check.c). */
    int64_t d[3] = { dx, dy, dz };
    if (!(d[0] | d[1] | d[2])) return -1;
    while ((d[0] < 0 ? -d[0] : d[0]) < ((int64_t)1 << 24) && (d[1] < 0 ? -d[1] : d[1]) < ((int64_t)1 << 24)
           && (d[2] < 0 ? -d[2] : d[2]) < ((int64_t)1 << 24)) { d[0] <<= 1; d[1] <<= 1; d[2] <<= 1; }
    const int64_t dl = isqrt64(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    /* origin and unit direction into model space: the transpose undoes the turn */
    const int64_t r[3] = { (int64_t)ox - place->t[0], (int64_t)oy - place->t[1], (int64_t)oz - place->t[2] };
    const int64_t uw[3] = { d[0] * VPY3D_ONE / dl, d[1] * VPY3D_ONE / dl, d[2] * VPY3D_ONE / dl };
    int64_t o[3], u[3];
    for (int k = 0; k < 3; k++) {
        o[k] = ((place->m[k] * r[0] + place->m[3 + k] * r[1] + place->m[6 + k] * r[2]) << RQ) >> 14;   /* Q8 */
        u[k] = (place->m[k] * uw[0] + place->m[3 + k] * uw[1] + place->m[6 + k] * uw[2]) >> 14;       /* Q14 */
    }
    int64_t best = (int64_t)max_dist << RQ;
    int hit = -1, flip = 0;
    for (int f = 0; f < m->nf; f++) {
        const int fi = m->f0 + f, nvf = PFn[fi];
        const uint16_t *iv = &PFV[PFs[fi]];
        const int16_t *n = PN[fi];
        int64_t den = ((int64_t)n[0] * u[0] + (int64_t)n[1] * u[1] + (int64_t)n[2] * u[2]) >> 14;   /* Q14 */
        int back = 0;
        if (den >= 0) { if (!m->open || den == 0) continue; back = 1; }
        const int16_t *v0 = MV(m, iv[0]);
        const int64_t num = (int64_t)n[0] * (((int64_t)v0[0] << RQ) - o[0]) + (int64_t)n[1] * (((int64_t)v0[1] << RQ) - o[1])
                          + (int64_t)n[2] * (((int64_t)v0[2] << RQ) - o[2]);                        /* Q14 × Q8 */
        const int64_t t = num / den;                                                                  /* Q8 */
        if (t < 0 || t > best) continue;
        /* the point, and is it inside the polygon: crossings, in the plane the
         * face is most nearly flat in (its normal's largest axis dropped) */
        int64_t p[3];
        for (int k = 0; k < 3; k++) p[k] = o[k] + ((u[k] * t) >> 14);
        const int64_t an[3] = { n[0] < 0 ? -n[0] : n[0], n[1] < 0 ? -n[1] : n[1], n[2] < 0 ? -n[2] : n[2] };
        const int drop = an[0] >= an[1] ? (an[0] >= an[2] ? 0 : 2) : (an[1] >= an[2] ? 1 : 2);
        const int a = drop == 0 ? 1 : 0, b = drop == 2 ? 1 : 2;
        int inside = 0, on_edge = 0;
        for (int i = 0, j = nvf - 1; i < nvf && !on_edge; j = i++) {
            const int16_t *pi = MV(m, iv[i]), *pj = MV(m, iv[j]);
            const int64_t ia = (int64_t)pi[a] << RQ, ib = (int64_t)pi[b] << RQ;
            const int64_t ja = (int64_t)pj[a] << RQ, jb = (int64_t)pj[b] << RQ;
            if ((ib > p[b]) != (jb > p[b]) && p[a] < ia + (ja - ia) * (p[b] - ib) / (jb - ib)) inside = !inside;
            /* ON AN EDGE COUNTS. The crossing rule gives a point on the edge
             * between two faces of one plane to exactly one of them, but on the
             * edge between two faces that MEET AT AN ANGLE it can give it to
             * neither: a ray straight through a box's edge passed through the box
             * (tools/mesh_check.c). Within EDGE_TOL of an edge is inside. */
            {
                const int64_t ea = ja - ia, eb = jb - ib, qa = p[a] - ia, qb = p[b] - ib;
                const int64_t l2 = ea * ea + eb * eb, dot = qa * ea + qb * eb;
                if (l2 && dot >= 0 && dot <= l2) {
                    const int64_t cr = qa * eb - qb * ea;          /* |cr| / |e| is the distance */
                    if ((cr < 0 ? -cr : cr) <= EDGE_TOL * isqrt64(l2)) on_edge = 1;   /* not cr²: 2^98 */
                }
            }
        }
        if (!inside && !on_edge) continue;
        best = t; hit = f; flip = back;
    }
    if (hit < 0) return -1;
    if (out) {
        const int16_t *n = PN[m->f0 + hit];
        const int64_t nm[3] = { flip ? -n[0] : n[0], flip ? -n[1] : n[1], flip ? -n[2] : n[2] };
        out->face = hit;
        out->x = ox + (int32_t)((uw[0] * best) >> (14 + RQ));
        out->y = oy + (int32_t)((uw[1] * best) >> (14 + RQ));
        out->z = oz + (int32_t)((uw[2] * best) >> (14 + RQ));
        out->nx = (int16_t)((place->m[0] * nm[0] + place->m[1] * nm[1] + place->m[2] * nm[2]) >> 14);
        out->ny = (int16_t)((place->m[3] * nm[0] + place->m[4] * nm[1] + place->m[5] * nm[2]) >> 14);
        out->nz = (int16_t)((place->m[6] * nm[0] + place->m[7] * nm[1] + place->m[8] * nm[2]) >> 14);
        out->dist = (int32_t)(best >> RQ);
    }
    return hit;
}

/* ── marks where a shot landed ───────────────────────────────────────────── */
/* The maths is examples/physics_demo's, as it was checked on the console
 * (2026-10-01), moved here so a game does not carry its own copy. */
#define MARK_SEG    6     /* a ring of six: round at the size a mark is on the tube, and cheap */
#define MARK_LIFT   3     /* units off the face, so the face's own edges never cut the mark */
/* An odd count, so no two spokes line up into one straight stroke through the
 * point — which reads as a scratch and not as a crack. */
#define CRACK_SPOKES 5

void vpy3d_marks_clear(vpy3d_marks *mk) { if (mk) { mk->n = 0; mk->next = 0; } }

void vpy3d_marks_add(vpy3d_marks *mk, const vpy_xf *place,
                     int32_t x, int32_t y, int32_t z, int32_t nx, int32_t ny, int32_t nz)
{
    if (!mk || !place) return;
    int32_t p[3], n[3];
    vpy3d_world_to_model(place, x, y, z, &p[0], &p[1], &p[2]);
    vpy_xf turn = *place; turn.t[0] = turn.t[1] = turn.t[2] = 0;   /* a direction: no translation */
    vpy3d_world_to_model(&turn, nx, ny, nz, &n[0], &n[1], &n[2]);
    const int s = mk->next;
    for (int k = 0; k < 3; k++) { mk->p[s][k] = (int16_t)p[k]; mk->nrm[s][k] = (int16_t)n[k]; }
    mk->next = (uint8_t)((s + 1) % VPY3D_MARKS);
    if (mk->n < VPY3D_MARKS) mk->n++;
}

int vpy3d_marks_draw(const vpy3d_marks *mk, const vpy_xf *place, int32_t radius, int br, int style)
{
    if (!mk || !place) return 0;
    int32_t eye[3]; vpy3d_eye(eye);
    int drawn = 0;
    for (int k = 0; k < mk->n; k++) {
        int32_t c[3], n[3];
        for (int r = 0; r < 3; r++) {
            const int64_t mp = (int64_t)place->m[r*3] * mk->p[k][0] + (int64_t)place->m[r*3+1] * mk->p[k][1] + (int64_t)place->m[r*3+2] * mk->p[k][2];
            const int64_t mn = (int64_t)place->m[r*3] * mk->nrm[k][0] + (int64_t)place->m[r*3+1] * mk->nrm[k][1] + (int64_t)place->m[r*3+2] * mk->nrm[k][2];
            c[r] = place->t[r] + (int32_t)(mp >> 14);
            n[r] = (int32_t)(mn >> 14);
        }
        const int64_t facing = (int64_t)n[0] * (eye[0] - c[0]) + (int64_t)n[1] * (eye[1] - c[1]) + (int64_t)n[2] * (eye[2] - c[2]);
        if (facing <= 0) continue;
        /* two directions across the face: from the axis least along n */
        const int32_t a0 = n[0] < 0 ? -n[0] : n[0], a1 = n[1] < 0 ? -n[1] : n[1], a2 = n[2] < 0 ? -n[2] : n[2];
        const int ax = a0 < a1 ? (a0 < a2 ? 0 : 2) : (a1 < a2 ? 1 : 2);
        int64_t e[3] = { 0, 0, 0 }; e[ax] = VPY3D_ONE;
        int64_t u[3] = { n[1] * e[2] - n[2] * e[1], n[2] * e[0] - n[0] * e[2], n[0] * e[1] - n[1] * e[0] };
        const int64_t ul = isqrt64(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
        for (int r = 0; r < 3; r++) u[r] = ul ? u[r] * VPY3D_ONE / ul : 0;
        const int64_t w[3] = { (n[1] * u[2] - n[2] * u[1]) >> 14, (n[2] * u[0] - n[0] * u[2]) >> 14, (n[0] * u[1] - n[1] * u[0]) >> 14 };
        int32_t ctr[3];
        for (int r = 0; r < 3; r++) ctr[r] = c[r] + (int32_t)(((int64_t)n[r] * MARK_LIFT) >> 14);
        if (style == VPY3D_MARK_CRACK) {
            for (int s = 0; s < CRACK_SPOKES; s++) {
                const int a = s * VPY_Q14_TURN / CRACK_SPOKES;
                const int64_t cs = vpy_cos_q14(a), sn = vpy_sin_q14(a);
                /* every other spoke shorter: a star of equal arms reads as a drawn symbol */
                const int64_t len = (s & 1) ? radius * 2 / 3 : radius;
                int32_t q[3];
                for (int r = 0; r < 3; r++) q[r] = ctr[r] + (int32_t)((((u[r] * cs + w[r] * sn) >> 14) * len) >> 14);
                vpy3d_occl_line(ctr[0], ctr[1], ctr[2], q[0], q[1], q[2], br);
            }
        } else {
            int32_t prev[3] = { 0, 0, 0 };
            for (int s = 0; s <= MARK_SEG; s++) {
                const int a = s * VPY_Q14_TURN / MARK_SEG;
                const int64_t cs = vpy_cos_q14(a), sn = vpy_sin_q14(a);
                int32_t q[3];
                for (int r = 0; r < 3; r++) q[r] = ctr[r] + (int32_t)((((u[r] * cs + w[r] * sn) >> 14) * radius) >> 14);
                if (s) vpy3d_occl_line(prev[0], prev[1], prev[2], q[0], q[1], q[2], br);
                prev[0] = q[0]; prev[1] = q[1]; prev[2] = q[2];
            }
        }
        drawn++;
    }
    return drawn;
}

/* ── level of detail ─────────────────────────────────────────────────────── */
int vpy3d_lod_pick(const vpy_xf *place, int32_t radius, const int32_t *min_size, int n)
{
    if (!place || !min_size || n <= 0) return -1;
    const int32_t size = vpy3d_screen_size(place->t[0], place->t[1], place->t[2], radius);
    if (size <= 0) return -1;                      /* behind the near plane */
    for (int i = 0; i < n; i++) if (size >= min_size[i]) return i;
    return -1;
}
int vpy3d_draw_lod(const vpy_mesh *const *meshes, const int32_t *min_size, int n,
                   const vpy_xf *place, int32_t radius, int br)
{
    const int i = vpy3d_lod_pick(place, radius, min_size, n);
    if (i >= 0 && meshes[i]) vpy3d_draw_mesh(meshes[i], place, br);
    return i;
}

/* ── text in the world ─────────────────────────────────────────────────────────
 * The glyphs are the font's own streams (vpy_font_glyph), walked exactly as vpy.c's
 * font_draw_string walks them, but each point is put on the plane instead of on the
 * screen. GLYPH_CAP is a capital's height in the font's delta units ('A' climbs
 * 45 + 45), so `height` means what a reader means by it. */
#define GLYPH_CAP 90

static int glyph_width(const char *s)
{
    int x = 0;
    while (*s) {
        const signed char *g = vpy_font_glyph(vpy_font_next(&s));
        do { x += g[2]; g += 3; } while ((int)g[0] <= 0);
    }
    return x;
}

int vpy3d_text(const char *s, const vpy_xf *place, int32_t height, int br, int flags)
{
    if (!s || !place || height <= 0) return 0;
    if (flags & VPY3D_TEXT_FRONT) {
        /* read from -z: the eye must be on that side of the plane */
        int32_t eye[3]; vpy3d_eye(eye);
        const int64_t nz = (int64_t)place->m[2] * (eye[0] - place->t[0]) + (int64_t)place->m[5] * (eye[1] - place->t[1])
                         + (int64_t)place->m[8] * (eye[2] - place->t[2]);
        if (nz >= 0) return 0;
    }
    int32_t gx = (flags & VPY3D_TEXT_CENTRE) ? -glyph_width(s) / 2 : 0, gy = 0;
    int n = 0;
    int32_t pw[3] = { 0, 0, 0 };
    while (*s) {
        const signed char *g = vpy_font_glyph(vpy_font_next(&s));
        do {
            const int32_t nx = gx + g[2], ny = gy + g[1];
            if (g[0] != 0) {
                int32_t a[3], b[3];
                const int32_t la[2] = { (int32_t)((int64_t)gx * height / GLYPH_CAP), (int32_t)((int64_t)gy * height / GLYPH_CAP) };
                const int32_t lb[2] = { (int32_t)((int64_t)nx * height / GLYPH_CAP), (int32_t)((int64_t)ny * height / GLYPH_CAP) };
                for (int r = 0; r < 3; r++) {
                    a[r] = place->t[r] + (int32_t)(((int64_t)place->m[r * 3] * la[0] + (int64_t)place->m[r * 3 + 1] * la[1]) >> 14);
                    b[r] = place->t[r] + (int32_t)(((int64_t)place->m[r * 3] * lb[0] + (int64_t)place->m[r * 3 + 1] * lb[1]) >> 14);
                }
                if (flags & VPY3D_TEXT_OCCLUDE) vpy3d_occl_line(a[0], a[1], a[2], b[0], b[1], b[2], br);
                else                             vpy3d_line_world(a[0], a[1], a[2], b[0], b[1], b[2], br);
                n++;
            }
            gx = nx; gy = ny;
            g += 3;
        } while ((int)g[0] <= 0);
    }
    (void)pw;
    return n;
}

/* ── a vector sprite in the world ───────────────────────────────────────────────
 * The stream is walked exactly as vpy.c's draw_vec_stream walks it (a u16 path
 * count; per path its intensity, start y, start x and two padding bytes, then 0xFF
 * dy dx line steps and 0xFE cubic Beziers in absolute sprite units, 0x02 to end),
 * each point carried onto the plane instead of the screen. */
static void vec_point(const vpy_xf *place, int32_t scale, int32_t sx, int32_t sy, int32_t out[3])
{
    const int64_t lx = (int64_t)sx * scale, ly = (int64_t)sy * scale;
    for (int r = 0; r < 3; r++)
        out[r] = place->t[r] + (int32_t)(((int64_t)place->m[r * 3] * lx + (int64_t)place->m[r * 3 + 1] * ly) >> 14);
}

int vpy3d_draw_vec(const unsigned char *vec, const vpy_xf *place, int32_t scale, int br, int flags)
{
    if (!vec || !place || scale <= 0) return 0;
    if (flags & VPY3D_TEXT_FRONT) {
        int32_t eye[3]; vpy3d_eye(eye);
        const int64_t nz = (int64_t)place->m[2] * (eye[0] - place->t[0]) + (int64_t)place->m[5] * (eye[1] - place->t[1])
                         + (int64_t)place->m[8] * (eye[2] - place->t[2]);
        if (nz >= 0) return 0;
    }
    const int occ = flags & VPY3D_TEXT_OCCLUDE;
    const int paths = (int)vec[0] | ((int)vec[1] << 8);
    const unsigned char *p = vec + 2;
    int n = 0;
    for (int k = 0; k < paths; k++) {
        const int b = br > 0 ? br : p[0];
        int32_t cx = (int8_t)p[2], cy = (int8_t)p[1];   /* the path starts here */
        vpy_beam_rezero();                              /* each path from zero */
        p += 5;
        int32_t a[3], c[3];
        vec_point(place, scale, cx, cy, a);
        for (;;) {
            const unsigned char marker = *p++;
            if (marker == 0x02) break;
            if (marker == 0xFE) {                  /* a cubic Bezier: absolute control points */
                const int32_t P0x = (int8_t)p[0], P0y = (int8_t)p[1], P1x = (int8_t)p[2], P1y = (int8_t)p[3];
                const int32_t P2x = (int8_t)p[4], P2y = (int8_t)p[5], P3x = (int8_t)p[6], P3y = (int8_t)p[7];
                p += 8;
                vec_point(place, scale, P0x, P0y, a);
                for (int t = 1; t <= 8; t++) {
                    const int32_t abx = P0x + (P1x - P0x) * t / 8, aby = P0y + (P1y - P0y) * t / 8;
                    const int32_t bcx = P1x + (P2x - P1x) * t / 8, bcy = P1y + (P2y - P1y) * t / 8;
                    const int32_t cdx = P2x + (P3x - P2x) * t / 8, cdy = P2y + (P3y - P2y) * t / 8;
                    const int32_t ux = abx + (bcx - abx) * t / 8, uy = aby + (bcy - aby) * t / 8;
                    const int32_t vx = bcx + (cdx - bcx) * t / 8, vy = bcy + (cdy - bcy) * t / 8;
                    cx = ux + (vx - ux) * t / 8; cy = uy + (vy - uy) * t / 8;
                    vec_point(place, scale, cx, cy, c);
                    if (occ) vpy3d_occl_line(a[0], a[1], a[2], c[0], c[1], c[2], b);
                    else     vpy3d_line_world(a[0], a[1], a[2], c[0], c[1], c[2], b);
                    a[0] = c[0]; a[1] = c[1]; a[2] = c[2];
                    n++;
                }
                continue;
            }
            cy += (int8_t)p[0];                    /* a line: dy, dx */
            cx += (int8_t)p[1];
            p += 2;
            vec_point(place, scale, cx, cy, c);
            if (occ) vpy3d_occl_line(a[0], a[1], a[2], c[0], c[1], c[2], b);
            else     vpy3d_line_world(a[0], a[1], a[2], c[0], c[1], c[2], b);
            a[0] = c[0]; a[1] = c[1]; a[2] = c[2];
            n++;
        }
    }
    return n;
}

int vpy3d_text_billboard(const char *s, int32_t x, int32_t y, int32_t z, int32_t height, int br, int flags)
{
    /* the camera's own axes, turned back into the world: the rows of world→camera
     * are the camera's right, up and forward as seen from the world */
    const vpy_xf *c = vpy3d_camera();
    vpy_xf at;
    for (int r = 0; r < 3; r++) for (int k = 0; k < 3; k++) at.m[r * 3 + k] = c->m[k * 3 + r];
    at.t[0] = x; at.t[1] = y; at.t[2] = z;
    return vpy3d_text(s, &at, height, br, flags & ~VPY3D_TEXT_FRONT);
}

/* ── scenes (.vscene) ───────────────────────────────────────────────────────
 * The layout is in vsceneres.rs. Each item: flags, group, br %, axis, at[3],
 * follow[3] (Q16), step, count, window min/max, then its mesh indices. */
#define SCENE_HEAD 16
#define SCENE_ITEM 42                 /* an item before its mesh indices */

/* the solid pieces of every scene: a mesh with faces needs its geometry built */
static vpy_mesh s_solid[VPY3D_SCENE_SOLIDS];
static const unsigned char *s_solid_img[VPY3D_SCENE_SOLIDS];
static unsigned s_nsolid;

int vpy3d_load_scene(vpy_scene *s, const unsigned char *d, const unsigned char *const *meshes)
{
    s_err = VPY3D_OK;
    if (d[0] != 'V' || d[1] != 'S' || d[2] != 'C' || d[3] != 'N') { s_err = VPY3D_ERR_MAGIC; return 0; }
    if (d[4] != 1) { s_err = VPY3D_ERR_VERSION; return 0; }
    const unsigned nm = d[5], ni = rd16(d + 6);
    if (nm == 0 || nm > VPY3D_SCENE_MESHES || !meshes) { s_err = VPY3D_ERR_DATA; return 0; }
    /* every item is checked here so the draw can walk them without asking again */
    const unsigned char *q = d + SCENE_HEAD;
    for (unsigned i = 0; i < ni; i++) {
        const unsigned flags = q[0], group = q[1], pct = q[2], axis = q[3];
        const unsigned n = q[SCENE_ITEM - 1];
        if (pct < 1 || pct > 100 || axis > 2 || (group != 255 && group > 31) || q[32] == 0 || n == 0) {
            s_err = VPY3D_ERR_DATA; return 0;
        }
        if ((flags & 1) && rds32(q + 28) <= 0) { s_err = VPY3D_ERR_DATA; return 0; }
        for (unsigned k = 0; k < n; k++)
            if (q[SCENE_ITEM + k] >= nm) { s_err = VPY3D_ERR_DATA; return 0; }
        q += SCENE_ITEM + n;
    }
    /* the meshes: scenery only is checked and read in place later; a solid takes a slot,
       claimed for good only when the whole scene has loaded */
    vpy_scene t;
    unsigned claimed = s_nsolid;
    for (unsigned k = 0; k < nm; k++) {
        const unsigned char *m = meshes[k];
        vpy_mesh tmp;
        if (!m) { s_err = VPY3D_ERR_DATA; return 0; }
        if (m[0] != 'V' || m[1] != 'M' || m[2] != 'S' || m[3] != 'H') { s_err = VPY3D_ERR_MAGIC; return 0; }
        if (m[4] == 2 && !rd16(m + 8) && !rd16(m + 10)) {
            if (!vpy3d_load_mesh(&tmp, m)) return 0;         /* checks it; builds nothing */
            t.slot[k] = 255;
            continue;
        }
        unsigned j = 0;
        while (j < claimed && s_solid_img[j] != m) j++;
        if (j == claimed) {
            if (claimed >= VPY3D_SCENE_SOLIDS) { s_err = VPY3D_ERR_POOL; return 0; }
            if (!vpy3d_load_mesh(&s_solid[j], m)) return 0;
            s_solid_img[j] = m;
            claimed++;
        }
        t.slot[k] = (uint8_t)j;
    }
    s_nsolid = claimed;
    t.meshes = meshes;
    t.data = d;
    *s = t;
    return 1;
}

/* floor(a / b) for b > 0, whatever a's sign: the copies must wrap the same way
 * on both sides of the origin */
static int64_t floor_div(int64_t a, int64_t b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }

void vpy3d_draw_scene(const vpy_scene *s, const vpy_xf *place, const int32_t pos[3], uint32_t groups, int br)
{
    if (!s->data) return;
    const unsigned char *d = s->data;
    const unsigned ni = rd16(d + 6);
    const int32_t full = rds32(d + 8), gone = rds32(d + 12);
    const int32_t keep_full = s_sfog_full, keep_gone = s_sfog_gone;
    static const int32_t zero[3] = { 0, 0, 0 };
    if (!pos) pos = zero;
    const vpy_xf id = vpy3d_identity();
    if (!place) place = &id;

    const unsigned char *q = d + SCENE_HEAD;
    for (unsigned i = 0; i < ni; i++) {
        const unsigned flags = q[0], group = q[1], axis = q[3];
        const unsigned nmesh = q[SCENE_ITEM - 1];
        const unsigned char *idx = q + SCENE_ITEM;
        const unsigned char *it = q;
        q += SCENE_ITEM + nmesh;
        if (group != 255 && !((groups >> group) & 1) != !!(flags & 8)) continue;

        int64_t p[3];
        for (int a = 0; a < 3; a++)
            p[a] = rds32(it + 4 + a * 4) + (((int64_t)rds32(it + 16 + a * 4) * pos[a]) >> 16);
        const int32_t step = rds32(it + 28);
        const unsigned count = it[32];
        const int32_t wmin = rds32(it + 33), wmax = rds32(it + 37);
        /* a repeat: the first copy within one step past `at`, numbered along the whole run */
        int64_t n0 = 0;
        if (flags & 1) {
            const int64_t moved = p[axis] - rds32(it + 4 + axis * 4);
            n0 = floor_div(-moved, step);
            p[axis] += n0 * step;
        }
        const int whole = (flags & 16) && gone;   /* each copy faded as one, by its origin */
        s_sfog_full = full;
        s_sfog_gone = (flags & (2 | 16)) ? 0 : gone;
        const int pbr = br * (int)it[2] / 100;
        for (unsigned k = 0; k < count; k++, p[axis] += step) {
            vpy_xf at = *place;              /* place, after a move to p */
            for (int r = 0; r < 3; r++)
                at.t[r] = place->t[r] + (int32_t)((place->m[r*3+0] * p[0] + place->m[r*3+1] * p[1] + place->m[r*3+2] * p[2]) >> 14);
            if ((flags & 4) && (at.t[2] < wmin || at.t[2] > wmax)) continue;   /* its z in the world */
            const int64_t n = n0 + k;
            const unsigned mi = idx[nmesh > 1 ? (unsigned)(n - floor_div(n, nmesh) * nmesh) : 0];
            vpy_mesh lines;                  /* scenery only: a mesh of nothing but its tables, in ROM */
            const vpy_mesh *m = &lines;
            if (s->slot[mi] != 255) m = &s_solid[s->slot[mi]];
            else { memset(&lines, 0, sizeof lines); lines.scenery = s->meshes[mi] + 16; }
            int cbr = pbr;
            if (whole) {
                cbr = vpy3d_fog(pbr, at.t[0], at.t[1], at.t[2], full, gone);
                if (cbr < 4) continue;               /* too dim to see, still costs the beam */
            }
            vpy3d_draw_mesh(m, &at, cbr);
        }
    }
    s_sfog_full = keep_full;
    s_sfog_gone = keep_gone;
}
