/*
 * uvm2_draw.h — Vectrex analog beam control, recorded as a VIA command stream.
 *
 * This is the port of the multicart author's VectrexHaltCommandWriter: the
 * sequences a 6809 would write to the VIA to move, light and blank the beam,
 * emitted into a buffer instead of onto the bus.  uvm2_frame_end() hands the
 * whole buffer to uvm2_exec(), so the beam draws with no gaps and the CPU never
 * blocks on a clock edge while composing a frame.
 *
 * Coordinates are VPy/Vectrex units, roughly -127..127 with +Y up, and deltas
 * are what the SYS_MOVE / SYS_DRAW_DELTA syscalls carry.  Intensity is 0..127.
 */
#ifndef UVM2_DRAW_H
#define UVM2_DRAW_H

/* A build with the USB debug monitor redraws the last picture while no new one comes
 * (UVM2_REPLAY_LAST): a game held at a breakpoint stays on screen instead of going dark. */
#if defined(UVM2_USB_MONITOR) && !defined(UVM2_REPLAY_LAST)
#define UVM2_REPLAY_LAST 1
#endif

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Configure the VIA and prime the integrators.  Call once, after uvm2_bus_init. */
void uvm2_draw_init(void);

/* SYS_RESET0REF — beam back to centre, blanked (zero the integrators). */
void uvm2_draw_reset(void);
/* Drop the cached DAC/mux state — see the note in uvm2_draw.c. */
void uvm2_draw_invalidate(void);
/* Re-charge the zero-reference / Y / Z holds after an analog read. */
void uvm2_draw_prime_holds(void);

/* SYS_SET_INTENSITY — Z-axis DAC, 0..127. */
void uvm2_draw_intensity(int brightness);
/* 0 = off. What a brightness of 0 would become: the dim ones are raised, 127 stays (60: 20 -> 70, 55 -> 88). */
extern volatile int uvm2_bright_low;

/* Rotates the drawing 90 degrees (clockwise): for a horizontal arcade game on a
 * vertical screen. It applies to everything that goes through this layer, text
 * included. */
void uvm2_draw_rotate(int enable);
int  uvm2_draw_rotated(void);

/* ── THE GAME'S PICTURE, FITTED TO THE TUBE, IN EITHER ORIENTATION ───────────────────────
 *
 * A game declares the box it draws in (x0..x1, y0..y1, in the units v_directDraw32 takes)
 * and the SHAPE that box had on its own monitor, aw:ah (4:3 for a landscape arcade cabinet;
 * 0:0 = the box's own proportions, when its units were square). From then on everything
 * v_directDraw32 draws is scaled and centred so that picture is as large as the tube shows
 * WITHOUT CHANGING ITS SHAPE: upright, its width across the tube; with SCREEN HORIZONTAL
 * (uvm2_draw_rotate, the console on its side), its width along the tube.
 *
 * "What the tube shows" is the console's calibration (uvm2_config.h: win_x, win_y, aspect_q8,
 * the calibration screen's WIN X / WIN Y / ASPECT). A console that never set them keeps the
 * stock 15500 square, which is a safe area and not the tube: that one gets
 * UVM2_VIEW_REF_WIN_X/Y instead, the tube measured on a console by photograph.
 *
 * Without a call nothing changes. UVMC2 only (the calibration lives there). */
#define UVM2_HAS_VIEW_FIT 1     /* from v1.4.11: a game can test for it */
void uvm2_view_field(int x0, int x1, int y0, int y1, int aw, int ah);
void uvm2_view_map(int32_t *x, int32_t *y);
/* The field the game declared: 1 and { x0, x1, y0, y1 } in its units, or 0 if it declared none.
 * The calibration screen draws it as the edge of the game's screen while STAGE is edited. */
int  uvm2_view_field_get(int32_t f[4]);

/* ── THE GAME'S STAGE: SIZE AND POSITION ON THE TUBE, PER GAME ────────────────────────────
 *
 * For an OVERLAY: the plastic sheet in front of the tube is fixed, and the picture has to be
 * stretched and moved until it sits under it. Four numbers: width and height in per mille
 * (1000 = as drawn), and the offset in device units (+x right, +y up on the tube). Applied to
 * everything this layer draws, after the rotation and after uvm2_view_map.
 *
 * FOUR SLOTS, because a game can have one overlay per screen (Donkey Kong has four, 25 m to
 * 100 m). The game says which one is in force with uvm2_stage_slot(); one that never calls it
 * uses slot 0, and that is the one the calibration screen edits. The values live in
 * uvm2_stage[slot][0..3] = { w, h, x, y }; after changing them, uvm2_stage_refresh() (which
 * uvm2_config_apply calls). They are a GAME setting (UVM2_SETTING_STAGE), saved in
 * config/<GAME>.CFG as stage1_w ... stage4_y.
 *
 * A game that must also build against an SDK without it: `#ifdef UVM2_HAS_STAGE`. */
#define UVM2_HAS_STAGE      1
#define UVM2_STAGE_SLOTS    4
#define UVM2_STAGE_UNIT     1000
#define UVM2_STAGE_MIN      500     /* half the size ...           */
#define UVM2_STAGE_MAX      1500    /* ... to half as big again     */
#define UVM2_STAGE_OFF_MAX  64      /* half the tube's half-width   */
extern volatile int32_t uvm2_stage[UVM2_STAGE_SLOTS][4];
void uvm2_stage_slot(int slot);
int  uvm2_stage_slot_current(void);
void uvm2_stage_refresh(void);
/* The half extents of what a Vectrex's tube shows, in deflection units (a device unit is 127
 * of them), when the console has not been told its own (WIN X / WIN Y in the calibration
 * screen): what one console showed, measured by photograph. uvm2_draw.c says how it is used. */
#ifndef UVM2_VIEW_REF_WIN_X
#define UVM2_VIEW_REF_WIN_X 18000
#endif
#ifndef UVM2_VIEW_REF_WIN_Y
#define UVM2_VIEW_REF_WIN_Y 20500
#endif

/* SYS_MOVE / SYS_DRAW_DELTA — relative, blanked and lit respectively. */
void uvm2_draw_move(int dx, int dy);
void uvm2_draw_delta(int dx, int dy);

/* THE SAME ONES IN 1/16 OF A DEVICE UNIT. The integer grid is too coarse, and that deforms
 * glyphs: 0.22 units of error per axis measured in
 * mhavoc, with 3.6% of the vectors entirely sub-unit. They need -DUVM2_SUBUNITS to have any
 * effect; without it they round and behave exactly like the integer ones. */
void uvm2_draw_delta_q4(int dx_q4, int dy_q4);
void uvm2_draw_move_abs_q4(int x_q4, int y_q4);
/* A jump is a whole speed for a time, so it lands on a grid that is coarse when the jump is long:
 * rows of text at equal distances came out with one wider. With this on, a short ramp in front of
 * each jump makes up what is missing. It costs some 35 cycles a jump: for the jumps that show. */
void uvm2_draw_jump_exact(int on);
void uvm2_draw_move_q4(int dx_q4, int dy_q4);      /* relative jump, 1/16 (SYS_MOVE_Q4) */

/* The same straight line but with blanked sections, in ONE ramp. `gaps` are (start, end)
 * pairs as fractions 0..255 of the line. n = how many pairs. */
void uvm2_draw_delta_patterned(int dx, int dy, const unsigned char *gaps, int n);

/* Like the one above, but the VIA produces the gaps by itself: one byte of `pattern` = 8
 * dots. This is the BIOS's text, and it REQUIRES the SR dialect (BEAM_VIA_SR). See
 * uvm2_draw.c.
 *
 * Returns HOW MANY bytes it drew: the cell is the SR's 8 shifts and cannot be stretched, so
 * if the ramp rate does not reach, fewer characters fit. The caller carries on from there. */
int uvm2_draw_sweep_sr(int dx, int dy, const unsigned char *pattern, int n, int step);
/* the same along X at a given speed (the DAC's value): rows of text that must keep in step */
int uvm2_draw_sweep_sr_speed(int speed, const unsigned char *pattern, int n, int step);

/* Cap on the DURATION of one sweep, in T1 counts: it is set by the leakage of the Y
 * integrator, not by the number of characters. See uvm2_draw.c. */
extern volatile uint32_t uvm2_sweep_t1_max;

/* SYS_MOVE_ABS — absolute position, measured from centre. */
void uvm2_draw_move_abs(int x, int y);

/* Frame period in BUS CYCLES. 0 = free: it redraws as soon as the list is built, the way
 * the arcade machines did. 30000 = locked to 50 Hz. It starts at whatever UVM2_HZ says.
 * It is a variable and not a #define so it can be switched with the game running: the
 * question "is this shimmer a beat against the mains?" is either answered in seconds or it
 * is not answered at all. */
extern volatile uint32_t uvm2_pacer_cycles;
/* For a program slower than the refresh on a board of one core (the first Pi Zero): called now and
 * then while it computes, it draws the last picture again when its time has come, so the tube is
 * lit at even intervals. Nothing on the other boards. Not while a timed access to the bus is on. */
void uvm2_redraw_poll(void);
/* ...and for a long wait on the card (installing): between keep(1) and keep(0) a picture is handed
 * over without being waited for, and the last one is drawn every period by uvm2_redraw_wait. */
void uvm2_redraw_keep(int on);
void uvm2_redraw_wait(void);
int  uvm2_redraw_keeping(void);

/* ── THE DIAGNOSTICS HUD (uvm2_hud.c) ─────────────────────────────────────────────────────
 * The figures stats.py reads over SWD, drawn on the tube over any game, two lines:
 * "F<fps> C<game's cycles> D<dropped> Z<ramps_clamped>" ("!!" when D or Z is not 0) and
 * "S<core 0 stack> <core 1 stack> N<commands> V<vectors>" ("!" after the stacks on an
 * overflow), each a mean over about a second so it can be read. It costs ~7000 bus cycles a frame: see uvm2_hud.c. Hold buttons 1 and 4 — only those — for two seconds to switch it on or off,
 * or poke `uvm2_hud` over SWD. Not in a BIOS build. */
extern volatile uint8_t uvm2_hud;                  /* 0 off, 1 on */
typedef struct {
    uint32_t cmds, cycles, vectors;  /* what the HUD added to the last frame */
    uint32_t drawn;                  /* frames it was drawn on */
    uint32_t skipped;                /* frames it was on but the list had no room for it */
    uint32_t toggles;                /* times the combo switched it */
} uvm2_hud_stats_t;
extern uvm2_hud_stats_t uvm2_hud_stats;
void     uvm2_hud_frame(void);       /* called by uvm2_frame_end; not for games */
extern char uvm2_hud_text[4][32];    /* the lines last drawn, as text (2-3: the game's) */
/* The figures are means over `uvm2_hud_window_us` of frames (1 s; 0 = every frame), D and Z
 * the worst frame in it. A game adds up to two lines of its own by defining this; it is
 * called once per window with the frames and microseconds it covered. */
extern volatile uint32_t uvm2_hud_window_us;
void uvm2_hud_game(uint32_t frames, uint32_t us, char lines[2][32]);
uint32_t uvm2_list_room(void);       /* commands the game may still add this frame */
/* 1 (default): the inter-frame filler runs with the zero clamp on (the beam held at the
 * centre); 0: the old filler, ramp free — which sweeps a dark diagonal that shows with
 * the brightness up. See frame_filler. */
extern volatile uint8_t  uvm2_filler_clamp;

/* ── THE REFRESH RATE, IN HERTZ ──────────────────────────────────────────────────────
 *
 * AND WHY IT IS A GAME OPTION AND NOT A CONSTANT: mains ripple moves the beam, and it only
 * stays STATIONARY — that is, invisible — if the drawing repeats at the SAME frequency as
 * the wall socket. 50 Hz in Europe, 60 in America. A 60 Hz console running a drawing locked
 * to 50 sees a 10 Hz beat: a slow, very visible wobble. With the lock set to ITS frequency,
 * the ripple lands in the same phase every frame and goes from moving to being a fixed bias.
 *
 * `hz` = 0 leaves the frame free: it is presented as soon as the list is built, like the
 * arcade machine. It runs faster and shimmers with the mains; that is what a measurement
 * bench wants.
 *
 * LOCKING ONLY HELPS IF THE DRAWING FITS. A frame that overruns the period loses the lock
 * and lasts twice as long, and alternating 20 and 40 ms shimmers WORSE than not locking at
 * all. That is what `uvm2_refresh_fits()` is for: asking it after a typical frame says
 * whether the game can afford that frequency. `uvm2_stats.overrun` counts it too.
 *
 * This is the first entry in the GAME SETTINGS surface. Whatever comes after it (scale,
 * brightness, region) goes here and in the same shape: a function with a real name and real
 * units, not a global in cycles that each game interprets its own way. */
int      uvm2_draw_intensity_current(void);

/** Lift the pen without moving: call it BEFORE a `uvm2_draw_move_abs`, and it only has an
 *  effect if that jump measures zero. See the note on `s_penup_pending`. */
void     uvm2_draw_penup(void);

/* ── SMOOTH STROKES ───────────────────────────────────────────────────────────────────────
 * The polyline through n points (x[i], y[i]), device units from the centre, drawn lit as ONE
 * ramp that never stops: the integrators round its corners, so a curve given as points comes
 * out as a curve. A circle, an arc, handwriting. The pen jumps (blanked) to the first point,
 * and the beam is re-zeroed at the end. Returns the pieces drawn.
 *
 * Segments are cut into pieces of at most UVM2_CURVE_STEP units, and every piece takes the
 * same bus time (~17 cycles on a PiTrex), so the beam's speed follows the piece's length: give
 * it points UVM2_CURVE_STEP apart (uvm2_curve_resample) for an even brightness. Per piece it
 * is cheaper than a straight stroke, which stops the ramp at every vertex.
 *
 * docs/curves.md is the guide: which call, the limits, what fits in a frame, each board's
 * numbers. Seen on the UVMC2 and on both PiTrex boards (uvm2_draw.c says what was measured on
 * which). It honours the rotation and the stage, not uvm2_draw_set_scale. */
#define UVM2_CURVE_STEP 4.5f
int  uvm2_draw_curve(const float *x, const float *y, int n);
/* Pole Position's way: one ramp, Y sampled once (points evenly spaced in Y), only X rewritten. Under test. */
int  uvm2_draw_xonly(const float *x, const float *y, int n);
int  uvm2_draw_bent(const float *x, const float *y, int n);   /* curves by the strokes' rules */
/* Every curve a cubic bezier: control points A C C A ... (n = 3k + 1), baked to points ~1.5 units
 * apart and drawn as one curve. The builder: uvm2_bz_begin, then pieces -- uvm2_bz_fn (a shape's
 * function of t, nseg bezier segments from t0 to t1, controls from its derivative) and uvm2_bz_line
 * (a straight segment) -- then uvm2_bz_draw. */
/* FAST TRIG for shapes built every frame. The C library's sinf/cosf took ~10 us each on the
 * UVMC2: ENCAJE's knot spent 25 ms a frame on 360 points and 35 ms on its bezier controls
 * (2026-12-17), over a 20 ms frame. These are polynomials on the FPU, within ~1e-6 (sin, cos)
 * and ~1e-5 rad (atan2) -- 0.001 units at 100 units from the centre. */
static inline float uvm2_fsin(float x)
{
    const float inv2pi = 0.159154943f, twopi = 6.28318531f, pi = 3.14159265f;
    float k = x * inv2pi;
    k = (float)(int)(k + (k >= 0.f ? 0.5f : -0.5f));
    x -= k * twopi;                                   /* -pi..pi */
    if (x > 0.5f * pi) x = pi - x;                    /* -pi/2..pi/2 */
    else if (x < -0.5f * pi) x = -pi - x;
    const float x2 = x * x;
    return x * (1.f + x2 * (-1.6666667e-1f + x2 * (8.3333331e-3f + x2 * (-1.9841270e-4f + x2 * (2.7557314e-6f - x2 * 2.5052108e-8f)))));
}
static inline float uvm2_fcos(float x) { return uvm2_fsin(x + 1.57079633f); }
static inline float uvm2_fatan2(float y, float x)
{
    const float ax = x < 0.f ? -x : x, ay = y < 0.f ? -y : y;
    if (ax + ay == 0.f) return 0.f;
    const int swap = ay > ax;
    const float z = swap ? ax / ay : ay / ax, z2 = z * z;   /* 0..1 */
    float a = z * (0.99997726f + z2 * (-0.33262347f + z2 * (0.19354346f + z2 * (-0.11643287f + z2 * (0.05265332f - z2 * 0.01172120f)))));
    if (swap) a = 1.57079633f - a;
    if (x < 0.f) a = 3.14159265f - a;
    return y < 0.f ? -a : a;
}

int  uvm2_draw_bezier(const float *x, const float *y, int n);
extern volatile float uvm2_bz_step;
extern volatile float uvm2_bent_steep_max;
extern volatile float uvm2_bent_speed;   /* bent's beam speed, times UVM2_CURVE_STEP a piece (1) */   /* |dx/dy| a by-height bent segment carries on to */   /* units between a bezier's baked points */
void uvm2_bz_begin(void);
void uvm2_bz_fn(void (*f)(void *ctx, float t, float *x, float *y), void *ctx, float t0, float t1, int nseg);
void uvm2_bz_line(float x, float y);
int  uvm2_bz_draw(void);
/* A bezier through points (Catmull-Rom tangents): for curves that are samples, not formulas.
 * Last point = first: closed and smooth. A point given twice: a corner. */
int  uvm2_draw_spline(const float *x, const float *y, int n);
extern volatile int uvm2_bent_off_y;   /* Y's DAC offset for uvm2_draw_bent, hundredths of a code */
extern volatile int uvm2_bent_smooth;   /* 1: the points as samples of a smooth path (Catmull-Rom), not a polyline */
extern volatile float uvm2_bent_tol;   /* units a flat stretch of a curve may leave its one straight line by (0.12) */
extern volatile int uvm2_bent_speed_z;   /* 1: Z per run of segments by its speed, set at stops */
extern volatile int uvm2_bent_end_dim;   /* % of Z kept while a segment's ramp has stopped (100: unchanged) */
extern volatile uint32_t uvm2_bent_min_gap;   /* least gap per write in uvm2_draw_bent (1 = the PiTrex's 2 cycles) */
extern volatile uint32_t uvm2_xonly_wait;
extern volatile float uvm2_xonly_len, uvm2_xonly_cross;
/* uvm2_draw_curve by Y runs (Y rewritten only when it must; UVMC2 1, PiTrex 0), its tolerance in
 * units (and how far a new Y looks ahead, in pieces), and the Y writes of the last curve so drawn */
extern volatile int uvm2_curve_runs, uvm2_curve_ywrites_last;
extern volatile float uvm2_curve_ytol, uvm2_curve_ylook;
extern volatile float uvm2_curve_ypiece;
extern volatile int uvm2_curve_keep;
extern volatile float uvm2_runs_yup, uvm2_runs_ydn;   /* % on run curves' Y codes, up / down */
extern volatile float uvm2_runs_yonce;                /* >0: one Y per steep stretch, max |dx/dy| */
extern volatile int uvm2_runs_corner_cut;   /* runs: 1 cuts at corners (each part re-zeroes), 0 one ramp */
extern volatile float uvm2_curve_straight_tol;   /* units off the chord a straight stretch allows */
extern volatile int uvm2_curve_bent;   /* 1: uvm2_draw_curve draws with uvm2_draw_bent's rules (UVMC2 default) */
extern volatile int uvm2_curve_straight;   /* run-drawn curves: straight stretches as one piece (1) */
extern volatile float uvm2_runs_ycross;   /* codes the Y hold keeps less after a negative X -> Y >= 0 */
extern volatile float uvm2_runs_off_x, uvm2_runs_off_y, uvm2_runs_cross, uvm2_runs_win, uvm2_runs_wneg, uvm2_runs_len;   /* Y runs' measured constants */
/* A test's tool: one lit ramp of t1 cycles from (x0, y0) with these raw X and Y DAC codes. */
void uvm2_draw_ywrite_probe(float x0, float y0, int xcode, int ycode, int pieces, int piece_t, int nwrites);
void uvm2_draw_dac_probe(float x0, float y0, int xcode, int ycode, int t1);   /* % of the modelled Y-write cycles they really take */   /* per cent on both velocities; units lost per X sign change */
/* Points `step` apart along the polyline, first and last kept, at most `max`. Returns how many. */
/* One smooth path of a VPy .vec image (its bytes as DRAW_VECTOR walks them), as one curve
 * at (ox, oy). The pieces drawn, 0 if none. */
int  uvm2_draw_vec_path(const uint8_t *path, int ox, int oy);
int  uvm2_curve_resample(const float *x, const float *y, int n, float step,
                         float *ox, float *oy, int max);
/* X's push per mid-ramp update, DAC units x cycles; 56 closed a circle on a PiTrex. */
extern volatile float uvm2_curve_kick;
/* when a curve's end is blanked, cycles from its ramp's end: + later, - earlier */
extern volatile int32_t uvm2_curve_off;
/* per cent added to every X velocity of a curve (under test) */
extern volatile float uvm2_curve_xgain;
/* cycles the beam is lit before a curve's first ramp starts (0: after it, as before; under test) */
extern volatile int32_t uvm2_curve_lead;
/* a curve longer than this (units) is drawn in pieces of about this length, each its own exact
 * jump; 0 = one curve however long (under test) */
extern volatile float uvm2_curve_max_len;
/* For a program whose curves are long outlines (Bad Apple): from here on they go by uvm2_draw_bent on
 * the PiTrex too, which keeps its place along thousands of units in one stroke. The UVMC2 always does. */
void uvm2_draw_curves_long(void);
/* THE FAST WAY, by Alberto Nanini: called once, at start-up, every curve is drawn in about a third less of the beam's time,
 * with about as many bright dots (docs/curves.md, "The fast way"). A curve is then as bright as a straight
 * stroke of the same intensity; without this it is up to twice as bright. The call above is made too.
 * uvm2_bent_fast = 0 goes back, between any two curves. On a PiTrex it is so without the call; on the
 * UVMC2 it has been seen in one game, steady, and is still the program's to ask for. */
void uvm2_draw_curves_fast(void);
extern volatile int uvm2_bent_fast;             /* 1: the fast way */
extern volatile int uvm2_bent_fast_codes;       /* its speed: the most X and Y are asked for, codes (110) */
extern volatile int uvm2_bent_fast_stop;        /* higher, fewer dots and a longer curve (20 cycles) */
extern volatile int uvm2_bent_fast_wait;        /* cycles from a ramp's end to the next Y (4) */
extern volatile float uvm2_bent_fast_xneg;      /* % more that a negative X moves the beam (2.7): a curve that ends left of its start wants more */
extern volatile uint32_t uvm2_bent_fast_segs;   /* segments drawn so, counting up: at 0 it never ran */
/* cycles added to the window X is corrected for: the DAC's slew from Y to X (under test) */
extern volatile float uvm2_curve_win;
/* under test: the kick along the piece's X (1) or always +X (0); and how much of the window's
 * compensation goes ahead of it (1, as before) or after it (0) */
extern volatile int32_t uvm2_curve_kick_dir;
extern volatile float uvm2_curve_wsplit;
/* under test: 1 = a steep first/last piece changes piece as at a corner (no window leak) */
extern volatile int32_t uvm2_curve_end_stop;
/* under test: 1 = LEAK X weighed by the piece's share along X */
extern volatile int32_t uvm2_curve_leak_dir;
/* X's correction for its drift with |y| over the window, per cent (under test) */
extern volatile float uvm2_curve_abs;
/* units of X lost, towards -X, each time a curve's DAC code changes sign inside a piece; measured
 * per console with hardware/pitrex/curvecal's bend (tools/cruce.py). 0 = no correction. */
extern volatile float uvm2_curve_cross;
/* 1 (the default): a curve cut into pieces of equal length along each run between corners;
 * 0: each segment cut on its own */
extern volatile int32_t uvm2_curve_even;
/* 1 (the default): a curve piece's rounding to a whole DAC code is carried into the next piece */
extern volatile int32_t uvm2_curve_dither;
/* the integrators' leak towards the centre, taken back per unit of a piece's position (/100) */
extern volatile float uvm2_curve_leak_x, uvm2_curve_leak_y;
/* cycles the Y sample-and-hold is kept connected beyond its write, per curve piece */
extern volatile uint32_t uvm2_curve_mux;
extern volatile uint32_t uvm2_curve_muxoff;   /* cycles after the mux-off write, before ORA=X (0) */
extern volatile int32_t uvm2_curve_ddrb;      /* rewrite DDRB: 0 never, 1 a curve's start, 2 every piece (test) */
extern volatile uint32_t uvm2_curve_wgap;     /* extra cycles after every write of a curve's piece (PiTrex 0, UVMC2 1) */
extern volatile int uvm2_curve_autodir;       /* an open curve going mostly down is drawn the other way (PiTrex 0, UVMC2 1) */
extern volatile float uvm2_curve_wneg;        /* cycles more in X's window for a negative Y (PiTrex 0, UVMC2 9.8) */
/* Fitting a curve to the strokes it meets: cycles added to its last piece, and DAC units added
 * to every piece's velocity per axis (an integrator zero off the DAC's 0). 0 = as designed. */
extern volatile int32_t uvm2_curve_tail;
/* A turn sharper than this (its cosine; 0.707 = 45 degrees) is drawn as a corner: the ramp
 * runs out there and the next piece starts from the same point, still lit. */
extern volatile float uvm2_curve_corner;
extern volatile float uvm2_curve_zero_x, uvm2_curve_zero_y;
/* Cycles waited after the jump to a curve's start, before it is lit (60). */
extern volatile uint32_t uvm2_curve_settle;
/* Pieces whose velocity had to be clipped to the DAC's range: a clipped piece travels less
 * than the corrections count on. Counts up; a game clears it. */
extern int uvm2_curve_clipped;

void     uvm2_set_refresh(unsigned hz);
unsigned uvm2_current_refresh(void);
/** 1 if the last frame fit inside the period (or if the refresh is free-running). */
int      uvm2_refresh_fits(void);

/* COLOUR, IN STEP WITH THE LIST (SYS_SET_COLOR, svc #31; colour builds of VPy).
 *
 * The Vectrex draws in white; a colour cartridge, a colour LCD frame over the screen or a
 * colour vector monitor (UVMC2 Elite) needs to know which commands of the list draw in which
 * colour. The list is replayed later and elsewhere (core 1, the PIO and the DMA), so setting
 * a colour "now" says nothing about the bus: the colour has to travel WITH the list.
 *
 * It travels BESIDE it, not in it: one table per list buffer, "from command `cmd` on, colour
 * `rgb`" (0xRRGGBB; 0 = no colour, plain white). The replay is not touched — the executor,
 * the PIO program and the DMA do not know colours exist. Whoever needs them (the IDE's
 * emulator today, the colour hardware tomorrow) reads `uvm2_color_exec`: the table of the
 * list `uvm2_exec` is about to replay, published right before each call, NULL when that
 * list has no colour. A colour still set when a frame opens is carried into it as a mark at
 * command 0, so every table stands on its own. */
/* Table entries per list. A game that changes colour often (the Sega G80 ports change it
 * almost per vector) raises it; each entry is 8 bytes of SRAM per list buffer. A change past
 * the end is lost (uvm2_color_dropped counts them) and its strokes keep the previous colour. */
#ifndef UVM2_COLOR_MARKS
#define UVM2_COLOR_MARKS 64u
#endif
struct uvm2_color_mark  { uint32_t cmd; uint32_t rgb; };
struct uvm2_color_marks { uint32_t n; struct uvm2_color_mark m[UVM2_COLOR_MARKS]; };
void uvm2_draw_color(uint32_t rgb);
extern const struct uvm2_color_marks *volatile uvm2_color_exec;
const struct uvm2_color_marks *uvm2_frame_colors(uint32_t frame);
/* Colour changes lost because a frame had more than UVM2_COLOR_MARKS of them. */
extern uint32_t uvm2_color_dropped;

/* Frame boundary.  uvm2_frame_end() blanks, re-centres, replays the stream and
 * then pads the frame out to exactly 30000 bus cycles (50 Hz), locked to the
 * Vectrex clock rather than to any RP2350 timer. */
void uvm2_frame_begin(void);

/* One raw command into the list. Measurement benches only — see uvm2_draw.c. */
void uvm2_emit_raw(uint32_t reg, uint32_t data, uint32_t gap);
/* blank the beam where it is, keeping the SDK's beam state right */
void uvm2_draw_blank(void);
/* the beam blanked and held where it is for about `cycles` bus cycles (a scope's plateau) */
void uvm2_draw_dwell(uint32_t cycles);
uint32_t uvm2_list_cycles(void);
/* Commands queued so far in the list being built. Measurement benches only. */
uint32_t uvm2_list_commands(void);
const uint8_t *uvm2_list_buffer(void);
void uvm2_list_rewind(uint32_t count, uint32_t cycles);   /* undo what was drawn since */
void uvm2_list_clear_frame(void);   /* undo all the frame's drawing (after its prologue) */
void uvm2_frame_end(void);

/* Frames completed since boot — the only clock a halted Vectrex gives us. */
uint32_t uvm2_frame_count(void);

/* Bus cycles the last frame actually consumed, padding included. Equals
 * UVM2_CYCLES_PER_FRAME for a frame that fit, and more for one that did not —
 * which is how audio keeps its tempo when drawing runs over. */
uint32_t uvm2_frame_bus_cycles(void);

/* ── The command list, to the SD card (uvm2_dump.c) ─────────────────────────
 * Writes the LAST CLOSED frame's list to `path` (header + 3-byte commands; the format is at
 * the top of uvm2_dump.c), for tools/list_from_sd.py and tools/beam_sim.py. CORE 0 ONLY —
 * refused, and counted, from core 1. The screen is dark while the card writes (milliseconds
 * to tens of them): a debug capture, not a per-frame call. 1 if written. */
int uvm2_dump_list(const char *path);
/* Call it once per frame: dumps once each time every button in `mask` (bit 0 = button 1 of
 * the first pad, as uvm2_read_buttons) becomes held together, never again until released.
 * 1 dumped, 0 not triggered, -1 triggered and failed (uvm2_dump_diag says why). */
int uvm2_dump_list_on_buttons(const char *path, uint8_t mask);

#define UVM2_DUMP_VERSION 1
#define UVM2_DUMP_HEADER  32
#define UVM2_DUMP_OK      0
#define UVM2_DUMP_CORE1   1   /* called from core 1: it owns the bus and must not wait on a card */
#define UVM2_DUMP_EMPTY   2   /* no closed frame yet, or (single core) a frame is open over it */
#define UVM2_DUMP_SD      3   /* the card refused: uvm2_sd_error says which way */
typedef struct {
    uint32_t ok, failed;      /* dumps written / refused */
    int32_t  error;           /* UVM2_DUMP_* of the last attempt */
    uint32_t commands;        /* in the last dump written */
} uvm2_dump_diag_t;
extern uvm2_dump_diag_t uvm2_dump_diag;

/* ── Throughput levers (the point of the command-stream model) ──────────────
 * scale is the ramp duration in bus cycles for a full-range delta; it is the
 * dominant per-vector cost.  With scale = 128 a vector costs ~136 cycles, so a
 * 50 Hz frame fits ~220 of them. */
void uvm2_draw_set_scale(uint32_t cycles);

#ifdef __cplusplus
}
#endif

/* SAMPLING TIME OF EACH HOLD, in E cycles, PER CHANNEL.
 *
 * Three holds go through the mux — Y, Z and the zero reference — each with its own
 * capacitor, and a single pair of numbers does not fit all three. PiTrex has four separate
 * times (YSH_A/B, XSH_A/B) for exactly that reason.
 *
 * The minimum is what a tiny jump gets and the maximum is the cap for a full-scale one; in
 * between, the law is still logarithmic (tau*ln2 per bit). Defaults 4 and 15, the same as
 * always, so leaving them alone changes nothing.
 *
 * WHAT THE Y ONE IS FOR: with the `paths` trio on the console, a stroke that only asks for X
 * comes out SLANTED — Y moves where the list asks for vy = 0 exactly. If it is not sampled
 * for long enough, the held value stops half way. */
extern volatile int32_t uvm2_hold_y_min, uvm2_hold_y_max;
extern volatile int32_t uvm2_hold_z_min, uvm2_hold_z_max;

#endif /* UVM2_DRAW_H */
