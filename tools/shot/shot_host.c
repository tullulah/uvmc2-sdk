/* shot_host -- the hardware's side of a game, on the computer: what it draws goes to a file.
 * Built by shot.py, which also says how to use it. Strokes are caught where libvpy hands them to
 * the cartridge (v_directDraw32) and where the SDK's curve calls hand over their sampled path
 * (uvm2_draw_curve), so this is what the GAME asks for. It knows nothing of the beam: no drift, no
 * flicker, no phosphor. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "uvm2_bus.h"
#include "uvm2_draw.h"

#define UNIT 127                        /* deflection units in a device unit */

uvm2_stats_t uvm2_stats;
uint8_t currentButtonState;
int8_t currentJoy1X, currentJoy1Y, currentJoy2X, currentJoy2Y;

static int s_frame, s_last, s_bright = 100;
static int s_strokes, s_curves;
static FILE *s_out;

/* "60,150" holds n? */
static int in_list(const char *s, int n)
{
    while (s && *s) {
        char *end;
        const long v = strtol(s, &end, 10);
        if (end == s) return 0;
        if (v == n) return 1;
        s = *end ? end + 1 : end;
    }
    return 0;
}

static int wanted(void) { return s_out && in_list(getenv("SHOT_FRAMES"), s_frame); }

void v_directDraw32(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint8_t b)
{
    s_strokes++;
    if (wanted()) fprintf(s_out, "L %d %d %d %d %d\n", b, x0, y0, x1, y1);
}

/* ── the SDK's curves: its own code, cut out of uvm2_draw.c by shot.py ────────────────────── */
void uvm2_draw_intensity(int b) { s_bright = b; }
volatile int uvm2_bright_low;           /* a game may set it: a picture here keeps what was asked */
volatile int uvm2_zero_close_first;
int  uvm2_draw_intensity_current(void) { return s_bright; }
void uvm2_draw_curves_long(void) {}
void uvm2_draw_curves_fast(void) {}
volatile int uvm2_bent_fast;            /* a game may choose by it: here every curve is its path */
int uvm2_draw_curve(const float *x, const float *y, int n)
{
    if (n < 2) return 0;
    s_curves++;
    if (wanted()) {
        fprintf(s_out, "C %d", s_bright);
        for (int i = 0; i < n; i++)
            fprintf(s_out, " %d %d", (int)(x[i] * UNIT), (int)(y[i] * UNIT));
        fputc('\n', s_out);
    }
    return 1;
}
#include "shot_curves.inc"

/* ── frames and input ─────────────────────────────────────────────────────────────────────── */
void v_WaitRecal(void)
{
    if (wanted()) fprintf(s_out, "F %d %d %d\n", s_frame, s_strokes, s_curves);
    s_strokes = s_curves = 0;
    if (++s_frame > s_last) { fclose(s_out); exit(0); }
}

/* SHOT_INPUT: "first last buttons x y;..." */
static void input(void)
{
    const char *s = getenv("SHOT_INPUT");
    currentButtonState = 0, currentJoy1X = currentJoy1Y = 0;
    while (s && *s) {
        int a, b, k, x, y;
        if (sscanf(s, "%d %d %d %d %d", &a, &b, &k, &x, &y) == 5 && s_frame >= a && s_frame <= b) {
            currentButtonState |= (uint8_t)k;
            if (x) currentJoy1X = (int8_t)x;
            if (y) currentJoy1Y = (int8_t)y;
        }
        s = strchr(s, ';');
        if (s) s++;
    }
}
uint8_t v_readButtons(void) { input(); return currentButtonState; }
void v_readJoystick1Analog(void) { input(); }
void v_readJoystick1Digital(void) { input(); }

void vectrexinit(int m)
{
    (void)m;
    if (s_out) return;
    const char *f = getenv("SHOT_FRAMES"), *p = getenv("SHOT_OUT");
    for (const char *s = f; s && *s; s = strchr(s, ',') ? strchr(s, ',') + 1 : "")
        if (atoi(s) > s_last) s_last = atoi(s);
    s_out = fopen(p ? p : "/dev/stdout", "w");
    if (!s_out) { perror(p); exit(1); }
}

/* ── what makes no picture ────────────────────────────────────────────────────────────────── */
void v_init(void) {}
void v_setRefresh(int hz) { (void)hz; }
void v_setColour(uint32_t c) { (void)c; }
uint32_t v_millis(void) { return (uint32_t)s_frame * 20u; }
void v_setSoundAY(uint8_t r, uint8_t v) { (void)r; (void)v; }
void v_writePSG(uint8_t r, uint8_t v) { (void)r; (void)v; }
void v_playSample(int a, int b, int c) { (void)a; (void)b; (void)c; }
void v_stopSample(int v) { (void)v; }
int  v_samplePlaying(int v) { (void)v; return 0; }
int  uvm2_jack_init(void) { return 0; }
int  uvm2_jack_space(void) { return 0; }
int  uvm2_jack_queued(void) { return 0; }
void uvm2_jack_write(const int16_t *s, int n) { (void)s; (void)n; }
void uvm2_jack_write_lr(const int16_t *l, const int16_t *r, int n) { (void)l; (void)r; (void)n; }
