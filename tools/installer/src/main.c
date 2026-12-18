/* install — the UVMC2's installer of Universal Vectrex Packages. See the Makefile for what it
 * is for; uvm2_uvp.c for what installing and uninstalling do on the card.
 *
 * Everything on the screen is drawn in every frame (two things on alternate frames show on the
 * tube as both at once, flickering: the PiTrex menu's first uninstall screen did). */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "uvm2_draw.h"
#include "uvm2_text.h"
#include "uvm2_uvp.h"

extern uint32_t uvm2_now_us(void);              /* uvm2_bus.c */

extern volatile uint8_t  uvm2_cached_buttons;    /* active low, J1 in bits 0-3 (uvm2_core1.c) */
extern volatile uint32_t uvm2_cached_axes;       /* J1 X in bits 24-31, Y in 16-23 */

#define BRIGHT        0x7F
#define DIM           0x50
#define SCALE         3
#define LEFT          (-100)
#define TOP_Y         90
#define STEP          22
#define SHOWN         5
#define BAR_HALF      90
#define BAR_Y         (-30)
/* A NEW PICTURE OF THE PROGRESS ONCE A FRAME HAS GONE BY, NOT AT EVERY PIECE. Waiting for the
 * frame at every 4 KB piece capped installing at 4 KB a frame (ESB's 314 KB took ~1.5 s), and
 * between pictures the beam had nothing to draw whenever the card took longer than a frame:
 * the screen flickered. Now the executor redraws the last picture while the card works
 * (UVM2_REPLAY_LAST, in the Makefile), and a piece only waits for the frame when one is due. */
#define PICTURE_US    20000u
#define BUTTON_1      0x01u
#define BUTTON_4      0x08u
#define BUTTONS       0x0Fu
#define STICK_STEP    0x40
#define INSTALLED_MAX 48

static void next_frame(void)
{
    uvm2_frame_end();
    uvm2_frame_begin();
}

static void text(int row, const char *s, int bright)
{
    uvm2_print_text(LEFT, TOP_Y - row * STEP, s, SCALE, bright);
}

/* ── installing ── */
static void progress(const char *title, uint32_t done, uint32_t total)
{
    static uint32_t last;
    const uint32_t now = uvm2_now_us();
    if (done < total && (uint32_t)(now - last) < PICTURE_US) return;
    last = now;
    uvm2_draw_intensity(BRIGHT);
    text(0, "INSTALLING", BRIGHT);
    text(1, title, BRIGHT);
    uvm2_draw_move_abs(-BAR_HALF, BAR_Y);
    uvm2_draw_delta(2 * BAR_HALF, 0); uvm2_draw_delta(0, -10);
    uvm2_draw_delta(-2 * BAR_HALF, 0); uvm2_draw_delta(0, 10);
    const int w = total ? (int)((uint64_t)done * (2 * BAR_HALF) / total) : 0;
    for (int y = 2; w > 0 && y <= 8; y += 3) { uvm2_draw_move_abs(-BAR_HALF, BAR_Y - y); uvm2_draw_delta(w, 0); }
    next_frame();
}

/* ── the installed packages ── */
typedef struct { char id[48], title[48]; } installed_t;
static installed_t s_installed[INSTALLED_MAX];
static int s_n;

static void collect(void *user, const char *menu, const char *title, const char *id,
                    const char *image, const char *param)
{
    (void)user; (void)menu; (void)image; (void)param;
    for (int i = 0; i < s_n; i++) if (strcmp(s_installed[i].id, id) == 0) return;
    if (s_n == INSTALLED_MAX) return;
    snprintf(s_installed[s_n].id, sizeof s_installed[0].id, "%s", id);
    snprintf(s_installed[s_n].title, sizeof s_installed[0].title, "%s", title);
    s_n++;
}

static void read_installed(void)
{
    s_n = 0;
    uvm2_uvp_list(collect, 0);
}

/* a button pressed now that was up the frame before */
static uint8_t pressed(void)
{
    static uint8_t before = BUTTONS;             /* as if held: a press from before is not one */
    const uint8_t now = (uint8_t)(~uvm2_cached_buttons & BUTTONS);
    const uint8_t down = (uint8_t)(now & ~before);
    before = now;
    return down;
}

static int stick_y(void)
{
    const int y = (int8_t)(uvm2_cached_axes >> 16);
    return y > STICK_STEP ? -1 : y < -STICK_STEP ? 1 : 0;
}

int main(void)
{
    char failed[64], line[64];
    const int done = uvm2_uvp_install_pending(progress, failed, sizeof failed);
    int cursor = 0, held = 0, asking = 0;
    read_installed();
    for (;;) {
        uvm2_draw_intensity(BRIGHT);
        if (asking) {
            text(0, "REMOVE THIS GAME?", BRIGHT);
            text(2, s_installed[cursor].title, BRIGHT);
            text(4, "4 YES   1 NO", DIM);
        } else {
            snprintf(line, sizeof line, "INSTALLED NOW: %d", done);
            text(0, failed[0] ? "COULD NOT INSTALL" : line, BRIGHT);
            if (failed[0]) text(1, failed, BRIGHT);
            if (s_n) {
                text(2, "UNINSTALL GAME:", DIM);
                const int first = cursor < SHOWN ? 0 : cursor - SHOWN + 1;
                for (int i = first; i < s_n && i < first + SHOWN; i++) {
                    if (i == cursor) uvm2_print_text(LEFT - 20, TOP_Y - (3 + i - first) * STEP, ">", SCALE, BRIGHT);
                    text(3 + i - first, s_installed[i].title, i == cursor ? BRIGHT : DIM);
                }
                text(4 + SHOWN, s_n > 1 ? "STICK: CHOOSE   4: REMOVE" : "4: REMOVE", DIM);
            } else {
                text(2, "NOTHING INSTALLED", DIM);
            }
            text(5 + SHOWN, "RESET: BACK TO THE MENU", DIM);
        }
        next_frame();
        const int y = stick_y();
        if (!asking && y && !held && s_n) cursor = (cursor + y + s_n) % s_n;
        held = y != 0;
        const uint8_t b = pressed();
        if (asking) {
            if (b & BUTTON_4) {
                uvm2_uvp_uninstall(s_installed[cursor].id);
                read_installed();
                if (cursor >= s_n) cursor = s_n ? s_n - 1 : 0;
                asking = 0;
            } else if (b) asking = 0;
        } else if ((b & BUTTON_4) && s_n) asking = 1;
    }
}
