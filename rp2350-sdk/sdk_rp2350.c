/* sdk_rp2350.c — the RP2350 backend of the libvpy contract.
 *
 * libvpy (vpy.c) and the SBT/AAE ports draw EVERYTHING through v_directDraw32, make sound
 * through v_writePSG, read controllers through v_readButtons / v_readJoystick1Analog and mark
 * the frame with v_WaitRecal. This file is that contract on the two RP2350 boards:
 *
 *   - the UVM2 (.um2, UVM2_PICO_RUNTIME): the SDK (uvm2_draw.c) lives INSIDE the image and is
 *     called directly;
 *   - the Vectrex Studio cartridge (VPY_DUAL_CORE): the SDK lives in the BIOS and the game
 *     calls it through the function table the BIOS publishes (`struct uvm2_api`).
 *
 * ONE GEOMETRY PATH, IN SUBUNITS. Every v_directDraw32 is three calls into the SDK with the
 * coordinates in 1/16 of a unit: intensity, absolute jump, stroke. Everything that used to
 * live here — collinear merging, Douglas-Peucker, reordering strokes by nearest neighbour, an
 * intensity cache, a re-zero budget, clipping short strokes, a ramp with gaps — worked in
 * integers over ANOTHER encoding, and every one of those pieces was measured at some point as
 * a shimmer, a displaced stroke or missing geometry. What was validated as optimal is the
 * list in subunits exactly as uvm2_draw.c generates it, and that is the only path: no knobs.
 * What the game asks for is what gets drawn.
 */
#include <stdint.h>

/* THERE ARE ONLY TWO WAYS TO REACH THE SDK, and a build that does not say which one does not
 * compile: on the .um2 the runtime (UVM2_PICO_RUNTIME) and on our own cartridge the table
 * (VPY_DUAL_CORE). There used to be a third — draw through svc, one call at a time, in
 * integers — and it was what any old rule produced by default; with it the game never went
 * through subunits and had no configuration menu, and nobody noticed until the console. */
#if !defined(VPY_DUAL_CORE) && !defined(UVM2_PICO_RUNTIME)
#error "sdk_rp2350.c: needs -DVPY_DUAL_CORE (Vectrex Studio cartridge, through the BIOS table) or UVM2_PICO_RUNTIME (.um2). Use the rp2350-cart recipe in uvm2.mk."
#endif

/* ── The BIOS svc calls that remain (Thumb `svc #imm`; r0-r3, AAPCS). On the cartridge the
 * drawing does NOT go through svc (it goes through the table); these are sound, music and
 * raster text for the .um2, whose bridge is uvm2_svc.c. ── */
#ifdef UVM2_PITREX
/* A PiTrex runs the .um2's dispatcher (uvm2_svc.c) by a plain call: `svc` there is the
 * baremetal kernel's. Same numbers, same arguments. */
uint32_t uvm2_svc_call(uint32_t num, uint32_t r0, uint32_t r1, uint32_t r2, uint32_t r3);
#define SYS(n, a, b, c, d) uvm2_svc_call((n), (uint32_t)(a), (uint32_t)(b), (uint32_t)(c), (uint32_t)(d))
static inline void sys_reset0ref(void)       { SYS(0, 0, 0, 0, 0); }
static inline void sys_wait_recal(void)      { SYS(1, 0, 0, 0, 0); }
static inline void sys_set_intensity(int b)  { SYS(2, b, 0, 0, 0); }
static inline void sys_psg_write(int reg,int val){ SYS(5, reg, val, 0, 0); }
static inline int  sys_read_buttons(void)    { return (int)SYS(7, 0, 0, 0, 0); }
static inline int  sys_read_axes(void)       { return (int)SYS(13, 0, 0, 0, 0); }
static inline int  sys_sample_pos(int fps)   { return (int)SYS(10, fps, 0, 0, 0); }
static inline void sys_play_music(const void *p){ SYS(21, (uintptr_t)p, 0, 0, 0); }
static inline void sys_stop_music(void)      { SYS(22, 0, 0, 0, 0); }
static inline void sys_play_sfx(const void *p){ SYS(23, (uintptr_t)p, 0, 0, 0); }
static inline void sys_raster_text(int x,int y,const unsigned char*s,int n){ SYS(26, x, y, (uintptr_t)s, n); }
#else
static inline void sys_reset0ref(void)       { __asm__ volatile("svc #0"  ::: "r0","r1","r2","r3","memory"); }
static inline void sys_wait_recal(void)      { __asm__ volatile("svc #1"  ::: "r0","r1","r2","r3","memory"); }
static inline void sys_set_intensity(int b)  { register int r0 __asm__("r0")=b; __asm__ volatile("svc #2" : "+r"(r0) :: "memory"); }
static inline void sys_psg_write(int reg,int val){ register int r0 __asm__("r0")=reg; register int r1 __asm__("r1")=val; __asm__ volatile("svc #5" : "+r"(r0) : "r"(r1) : "memory"); }
static inline int  sys_read_buttons(void)    { register int r0 __asm__("r0"); __asm__ volatile("svc #7"  : "=r"(r0) :: "memory"); return r0; }
static inline int  sys_read_axes(void)       { register int r0 __asm__("r0"); __asm__ volatile("svc #13" : "=r"(r0) :: "memory"); return r0; }
/* SYS_SAMPLE_POS (10): how far voice 0's cursor has got, expressed as a frame number
 * at the `fps` asked for. Asking with fps = the sample's own rate gives the cursor in
 * SAMPLES, which is what a game streaming into a ring buffer needs to know. It goes by
 * svc even on the cartridge -- like sound, music and raster text -- because only the
 * DRAW path uses the BIOS table. */
static inline int sys_sample_pos(int fps){ register int r0 __asm__("r0")=fps; __asm__ volatile("svc #10" : "+r"(r0) :: "memory"); return r0; }
static inline void sys_play_music(const void *p){ register const void *r0 __asm__("r0")=p; __asm__ volatile("svc #21" : "+r"(r0) :: "memory"); }
static inline void sys_stop_music(void)      { __asm__ volatile("svc #22" ::: "r0","r1","r2","r3","memory"); }
static inline void sys_play_sfx(const void *p){ register const void *r0 __asm__("r0")=p; __asm__ volatile("svc #23" : "+r"(r0) :: "memory"); }
/* SYS_RASTER_TEXT = 26 (23 is SYS_PLAY_SFX in the BIOS: with that number a pointer to text
 * arrived at the SFX player as a track and hung the core). */
static inline void sys_raster_text(int x,int y,const unsigned char*s,int n){ register int r0 __asm__("r0")=x; register int r1 __asm__("r1")=y; register const unsigned char* r2 __asm__("r2")=s; register int r3 __asm__("r3")=n; __asm__ volatile("svc #26" :: "r"(r0),"r"(r1),"r"(r2),"r"(r3) : "memory"); }

#endif /* UVM2_PITREX */

/* ── The input, exactly as libvpy and the ports read it (externs). ── */
uint8_t currentButtonState = 0;
int8_t  currentJoy1X = 0;
int8_t  currentJoy1Y = 0;

/* libvpy scales VPy's logical units (screen ±127) by VPY_SCALE; the SDK wants screen units
 * in 1/16. The multiplication was exact, so what the integer used to lose is preserved here:
 * a stroke of 2.5 units is still 2.5. */
#define VPY_SCALE 127
#define VS_Q4(v) ((int)(((v) < 0 ? (long)(v) * 16 - VPY_SCALE / 2 \
                                 : (long)(v) * 16 + VPY_SCALE / 2) / VPY_SCALE))

/* ── Lifecycle (the BIOS or the runtime has already set up clocks, pins and VIA). ── */
#ifndef UVM2_PITREX       /* on a PiTrex this name is the board's own bus bring-up */
void vectrexinit(int mode) { (void)mode; }
#endif
#if defined(VPY_DUAL_CORE) && !defined(UVM2_PICO_RUNTIME)
static void dc_cfg_init(void);          /* below, with the table-based configuration API */
void v_init(void)          { dc_cfg_init(); }
#else
void v_init(void)          {}
#endif
#if !(defined(VPY_DUAL_CORE) && !defined(UVM2_PICO_RUNTIME))
void rp2350_boot(void)     {}   /* rp2350_start.s calls it: the OPTIONS screen is the table's */
#endif
void v_setRefresh(int hz)  { (void)hz; }   /* uvm2_set_refresh sets the pace */

#ifdef VPY_DUAL_CORE
/* THE UVM2 MODEL ON THE VECTREX STUDIO CARTRIDGE. The game runs on core 1 and builds the
 * list by calling the SDK that lives in the BIOS — the SAME functions and the same 32-bit
 * integers uvm2_draw.c receives on the .um2 — through a function table the BIOS publishes at a
 * fixed address (uvm2c.rs, `Uvm2Api`). Core 0 is the executor (uvm2_core1.c): it replays the
 * lists over PIO+DMA, reads the controllers and drains the PSG between lists. No svc per
 * vector and no op ring: what used to be here (DC_OP_*, deltas in i8 and later in packed
 * quarters) was a second encoding and its limits showed (side-to-side girders inverted). The
 * field order is the contract with the BIOS; things are only ever appended at the end. */
#include "uvm2_config.h"
struct uvm2_api {
    unsigned magic, version;
    void (*draw_intensity)(int);
    void (*draw_reset)(void);
    void (*draw_move)(int, int);
    void (*draw_delta)(int, int);
    void (*draw_move_abs_q4)(int, int);
    void (*draw_delta_q4)(int, int);
    void (*draw_delta_patterned)(int, int, const unsigned char *, int);
    void (*print_text)(int, int, const char *, int, int);
    void (*wait_recal)(void);
    unsigned (*read_buttons)(void);
    unsigned (*read_axes)(void);
    void (*psg_queue)(unsigned, unsigned);
    void (*config_current)(int32_t *);
    void (*config_apply)(const int32_t *);
    int  (*config_save)(void);
    void (*set_refresh)(unsigned);
    /* version 2: .vsmp samples (uvm2_smp.c, injected into the list). The order is
     * the contract with uvm2c.rs and only ever grows at the end; callers check
     * `version` first, because a version-1 table ends just above. */
    void (*play_sample)(const void *, unsigned, int);
    void (*stop_sample)(unsigned);
    int  (*sample_playing)(unsigned);
    const void *(*sample_bundle_entry)(unsigned);
    /* version 3: ask the BIOS for the REAL analog axes. `uvm2_read_axes` otherwise
     * returns a digital verdict scaled to the ends of the range (-127, 0, +127), which
     * is all a yoke game like Star Wars ever saw on this board. It is a request rather
     * than the default because core 1 reads the axes every frame whether the game looks
     * at them or not, and the successive-approximation read disturbs the PSG. */
    void (*set_analog)(int);
    /* version 4: a straight line whose gaps the VIA produces by itself — one byte to the
     * shift register = 8 dots. This is the BIOS's text, and in a text-heavy game it brings a
     * character down from 36.4 commands to 21.2 (measured, uvm2_raster_text.c). Check
     * `version >= 4` before calling it: an older BIOS ends at `set_analog`. */
    int (*draw_sweep_sr)(int, int, const unsigned char *, int, int);
    /* versions 5-7, named for the order only: the games that use them (MGS, VF) carry their
     * own declarations */
    void (*set_worker)(void (*)(void));
    int  (*file_read_start)(const char *, unsigned, void *, unsigned);
    int  (*file_read_poll)(void);
    void (*file_set_work)(uint32_t *, unsigned);
    void (*stream_finish)(void);
    int  (*stream_running)(void);
    /* version 8: THE GAME'S OPTIONS SCREEN, the .um2's own, shown by the BIOS (rp2350_boot,
     * below). Check `version >= 8`: an older BIOS ends at `stream_running`. */
    void (*config_title)(const char *);
    void (*config_buttons)(const char *, const char *, const char *, const char *);
    void (*config_game)(const char *, unsigned);
    int  (*config_load)(void);
    void (*config_stick)(const char *, const char *, const char *);
    void (*config_turn)(const char *, const char *, const char *, const char *,
                        const char *, const char *, const char *);
    void (*view_field)(int, int, int, int, int, int);
    int  (*draw_rotated)(void);
    void (*game_boot)(void);
    void (*settings)(int32_t *, int);
    unsigned (*pad_actions)(void);
    /* version 9: the picture fitted to the tube (uvm2_view_field) applied to one point, as the
     * .um2's own draw path does with uvm2_view_map. Without it the field was declared and
     * never used here: Sundance stood off to the left. */
    void (*view_map)(int32_t *, int32_t *);
    /* version 10: the size of the file the last read opened (uvm2_sd_read_rom below) */
    uint32_t (*file_size)(void);
    /* version 11: how much of each of the executor's gaps the card may have (uvm2_cart_file.h) */
    void (*file_set_gap_us)(uint32_t);
    /* version 12: which of the game's stages is in force (uvm2_draw.h, uvm2_stage), and the
     * playfield the calibration screen fits it against (uvm2_config_stage_ref) */
    void (*stage_slot)(int);
    void (*config_stage_ref)(const int16_t *);
};
#define UVM2_API        ((const struct uvm2_api *)0x20077000u)
#define UVM2_API_MAGIC  0x50415356u   /* 'VSAP' */
/* The fit, when this BIOS has it (table version 9); an older one draws the game's own units. */
#define VIEW_MAP2(x0, y0, x1, y1) do {                                                   \
        if (UVM2_API->version >= 9u) { UVM2_API->view_map(&(x0), &(y0));                 \
                                       UVM2_API->view_map(&(x1), &(y1)); } } while (0)
#define BEAM_ZERO()       UVM2_API->draw_reset()
#define BEAM_INTENSITY(b) UVM2_API->draw_intensity((int)(signed char)(b) & 0x7F)
static void api_raster(int x, int y, const unsigned char *s, int n) {
    char t[97]; int k = 0;
    while (k < n && k < 96) { t[k] = (char)s[k]; k++; }
    t[k] = 0;
    UVM2_API->print_text(x, y, t, 1, 0x5F);   /* like SYS_RASTER_TEXT in uvm2_svc.c */
}
#define BEAM_RASTER(x,y,s,n) api_raster((x),(y),(s),(n))
/* THE SDK'S CONFIGURATION API, the same shape as uvm2_config.h, over the table. */
volatile int32_t uvm2_setting_hz = 50, uvm2_setting_menu = 1;
/* A BIOS older than the stage fills the struct only as far as it knows it: the stage's rows
 * start at 1:1 and centred, so what it leaves untouched reads as "not set". */
static void stage_defaults(struct uvm2_config *c) {
    for (int k = 0; k < 4; k++) { c->stage[k][0] = c->stage[k][1] = 1000; c->stage[k][2] = c->stage[k][3] = 0; }
}
void uvm2_config_current(struct uvm2_config *c) {
    stage_defaults(c);
    UVM2_API->config_current((int32_t *)c);
    c->hz = uvm2_setting_hz; c->start_menu = uvm2_setting_menu;
}
void uvm2_stage_slot(int slot)
{
    if (UVM2_API->magic == UVM2_API_MAGIC && UVM2_API->version >= 12u) UVM2_API->stage_slot(slot);
}
/* The figure stays in the game's image; the BIOS's calibration screen reads it from there. */
void uvm2_config_stage_ref(const int16_t *ref)
{
    if (UVM2_API->magic == UVM2_API_MAGIC && UVM2_API->version >= 12u) UVM2_API->config_stage_ref(ref);
}
void uvm2_config_apply(const struct uvm2_config *c) {
    uvm2_setting_hz = (c->hz == 60) ? 60 : (c->hz == 0) ? 0 : 50;
    uvm2_setting_menu = c->start_menu ? 1 : 0;
    UVM2_API->config_apply((const int32_t *)c);
}
int uvm2_config_save(void) {
    struct uvm2_config c; stage_defaults(&c); UVM2_API->config_current((int32_t *)&c);
    c.hz = uvm2_setting_hz; c.start_menu = uvm2_setting_menu;
    UVM2_API->config_apply((const int32_t *)&c);
    return UVM2_API->config_save();
}
void uvm2_set_refresh(unsigned hz) { UVM2_API->set_refresh(hz); }
/* At game startup: the settings the BIOS launched it with. */
static void dc_cfg_init(void) {
    struct uvm2_config c; stage_defaults(&c); UVM2_API->config_current((int32_t *)&c);
    uvm2_setting_hz = c.hz; uvm2_setting_menu = c.start_menu;
}

/* ── THE GAME'S OPTIONS SCREEN ON THIS CARTRIDGE (BIOS API version 8) ──────────────────────
 *
 * The same as on the UVMC2: the game names its settings in uvm2_game_settings() (its main.c,
 * the .um2's weak hook), and before main() runs the calibration combo (2+3 held) and the
 * OPTIONS screen come up -- here drawn by the BIOS, which builds uvm2_options.c, with the
 * declarations passed through the table. The settings a game reads are copies, filled from the
 * BIOS's when the screen closes; the buttons' map is the BIOS's own (read_buttons applies it).
 * On an older BIOS none of this runs and the game starts as it always did. */
volatile int32_t uvm2_setting_rotate = 0, uvm2_setting_audio = 0, uvm2_setting_turn = 0,
                 uvm2_setting_buttons = 0, uvm2_setting_bright = 0;
#define API_HAS_OPTIONS() (UVM2_API->magic == UVM2_API_MAGIC && UVM2_API->version >= 8u)
void uvm2_config_title(const char *t) { if (API_HAS_OPTIONS()) UVM2_API->config_title(t); }
void uvm2_config_buttons(const char *b1, const char *b2, const char *b3, const char *b4)
{
    if (API_HAS_OPTIONS()) UVM2_API->config_buttons(b1, b2, b3, b4);
}
void uvm2_config_game(const char *name, unsigned settings)
{
#ifndef UVM2_USB_JACK
    /* SOUND picks the jack or the console, and this cartridge's jack is USB headphones, which
     * only a build with RP2350_USB_AUDIO=1 drives (rp2350_jack.c): without it, no SOUND line */
    settings &= ~(unsigned)UVM2_SETTING_AUDIO;
#endif
    if (API_HAS_OPTIONS()) UVM2_API->config_game(name, settings);
}
int uvm2_config_load(void) { return API_HAS_OPTIONS() ? UVM2_API->config_load() : 0; }
void uvm2_config_stick(const char *sideways, const char *up, const char *down)
{
    if (API_HAS_OPTIONS()) UVM2_API->config_stick(sideways, up, down);
}
void uvm2_config_turn(const char *b1, const char *b2, const char *b3, const char *b4,
                      const char *sideways, const char *up, const char *down)
{
    if (API_HAS_OPTIONS()) UVM2_API->config_turn(b1, b2, b3, b4, sideways, up, down);
}
void uvm2_view_field(int x0, int x1, int y0, int y1, int aw, int ah)
{
    if (API_HAS_OPTIONS()) UVM2_API->view_field(x0, x1, y0, y1, aw, ah);
}
int uvm2_draw_rotated(void) { return API_HAS_OPTIONS() ? UVM2_API->draw_rotated() : 0; }

/* THE CARD FROM A GAME ON THIS CART (uvm2_cart_file.h): the BIOS's game reader, which does the
 * card's work in the executor's gaps -- a read from this core while the other drives the bus
 * comes back as garbage. */
#include "uvm2_cart_file.h"
#define API_HAS_FILES() (UVM2_API->magic == UVM2_API_MAGIC && UVM2_API->version >= 10u)
/* THE RUNS OF A FILE, LENT TO THE BIOS. Without them it keeps 8 runs of consecutive sectors
 * and refuses a file in more pieces (SD_ERR_FRAGMENTED, 7): Kuroishi's 2 MB pack, copied onto a
 * card that has had files deleted, came out in more and could not be opened. 256 runs, 2 KB;
 * Metal Gear Solid's 21 MB pack lends 1024 the same way (ps1/mgs/host/rp2350.c). */
/* IN SRAM (.sram_fast, the game's SRAM window, NOLOAD): the BIOS writes it from the executor's
 * core while the game runs out of the PSRAM, and its writes into the PSRAM then were measured
 * losing bytes (Starblade's zip directory, 2026-11-22). */
static uint32_t s_runs[2 * 256] __attribute__((section(".sram_fast")));
int uvm2_cart_read_start(const char *path, uint32_t off, void *dst, uint32_t n)
{
    static int lent;
    if (!API_HAS_FILES()) return -100;
    if (!lent) { UVM2_API->file_set_work(s_runs, sizeof s_runs); lent = 1; }
    return UVM2_API->file_read_start(path, off, dst, n);
}
void uvm2_cart_set_gap_us(uint32_t us)
{
    if (UVM2_API->magic == UVM2_API_MAGIC && UVM2_API->version >= 11u) UVM2_API->file_set_gap_us(us);
}
int uvm2_cart_read_poll(void) { return API_HAS_FILES() ? UVM2_API->file_read_poll() : -100; }
int uvm2_cart_file_open(const char *path, uint32_t *size)
{
    unsigned char probe;
    int r;
    if (uvm2_cart_read_start(path, 0, &probe, 1) != 0) return 0;
    while ((r = uvm2_cart_read_poll()) > 0) { }
    if (r < 0) return 0;
    *size = UVM2_API->file_size();
    return 1;
}

/* ── THE UVMC2's CARD API ON THIS CART (uvm2_sd.h), with read-ahead ─────────────────────
 * uvm2_sd_file keeps the path in its opaque FatFs space. Two 8 KB buffers in the game's PSRAM,
 * written by the BIOS and read here through the uncached alias: a sequential reader is served
 * from one while the other is being filled, so after the first block it does not wait. */
#include "uvm2_sd.h"
struct uvm2_sd_diag uvm2_sd_diag;
int uvm2_psram_ready = 1;
void uvm2_qmi_bring_up(void) { }
int  uvm2_psram_init(void) { return 1; }
void uvm2_psram_enable_xip(void) { }

#define RA_N 8192u
static uint8_t s_ra[2][RA_N] __attribute__((aligned(4), section(".sram_fast")));   /* see s_runs */
static struct { const uvm2_sd_file *f; uint32_t off, len; int state; } s_rb[2];   /* 0 empty 1 reading 2 ready */
static int s_ra_pend = -1;
#define CF_PATH(f) ((const char *)(f)->fil)
static uint8_t *ra_mem(int b)
{
    const uintptr_t a = (uintptr_t)s_ra[b];
    return (uint8_t *)((a >> 24) == 0x11u ? a + 0x04000000u : a);   /* PSRAM: its uncached alias */
}
static void ra_poll(void)
{
    if (s_ra_pend < 0) return;
    const int r = uvm2_cart_read_poll();
    if (r > 0) return;
    s_rb[s_ra_pend].state = r == 0 ? 2 : 0;
    s_ra_pend = -1;
}
static void ra_wait(void) { while (s_ra_pend >= 0) ra_poll(); }
static void ra_start(int b, const uvm2_sd_file *f, uint32_t off)
{
    if (s_ra_pend >= 0 || off >= f->len) return;
    const uint32_t n = f->len - off < RA_N ? f->len - off : RA_N;
    if (uvm2_cart_read_start(CF_PATH(f), off, ra_mem(b), n) != 0) { s_rb[b].state = 0; return; }
    s_rb[b].f = f; s_rb[b].off = off; s_rb[b].len = n; s_rb[b].state = 1;
    s_ra_pend = b;
}
static void ra_drop(const uvm2_sd_file *f)
{
    ra_wait();
    for (int b = 0; b < 2; b++) if (s_rb[b].f == f) s_rb[b].state = 0;
}
int uvm2_sd_open(const char *path, uvm2_sd_file *f)
{
    ra_drop(f);
    char *p = (char *)f->fil;
    unsigned k = 0;
    while (path[k] && k < sizeof f->fil - 1) { p[k] = path[k]; k++; }
    p[k] = 0;
    uint32_t n;
    f->pos = 0; f->ok = 0;
    if (!uvm2_cart_file_open(p, &n)) return 0;
    f->len = n; f->ok = 1; f->magic = 0x54524143u;   /* 'CART' */
    return 1;
}
uint32_t uvm2_sd_next(uvm2_sd_file *f, unsigned char *dst, uint32_t max)
{
    if (!f->ok) return 0;
    uint32_t want = f->len - f->pos < max ? f->len - f->pos : max, got = 0;
    while (got < want) {
        ra_poll();
        int b = -1;
        for (int k = 0; k < 2; k++)
            if (s_rb[k].f == f && s_rb[k].state && f->pos >= s_rb[k].off && f->pos < s_rb[k].off + s_rb[k].len) b = k;
        if (b < 0) {                                /* not asked for yet: this block, now */
            ra_wait();
            const int fb = s_rb[0].f == f && s_rb[0].state == 2 ? 1 : 0;
            ra_start(fb, f, f->pos);
            if (s_ra_pend < 0) { f->ok = 0; break; }
            continue;
        }
        if (s_rb[b].state == 1) { ra_wait(); if (s_rb[b].state != 2) { f->ok = 0; break; } }
        uint32_t k = s_rb[b].off + s_rb[b].len - f->pos;
        if (k > want - got) k = want - got;
        const uint8_t *src = ra_mem(b) + (f->pos - s_rb[b].off);
        for (uint32_t i = 0; i < k; i++) dst[got + i] = src[i];     /* no libc in a cart image */
        f->pos += k; got += k;
        const int o = 1 - b;                        /* the next block into the other buffer */
        const uint32_t next = s_rb[b].off + s_rb[b].len;
        if (!(s_rb[o].f == f && s_rb[o].state && s_rb[o].off == next)) ra_start(o, f, next);
    }
    return got;
}
uint32_t uvm2_sd_ready(const void *fv)
{
    const uvm2_sd_file *f = (const uvm2_sd_file *)fv;
    if (!f->ok || f->pos >= f->len) return 0;
    ra_poll();
    for (int k = 0; k < 2; k++)
        if (s_rb[k].f == f && s_rb[k].state && f->pos >= s_rb[k].off && f->pos < s_rb[k].off + s_rb[k].len)
            return s_rb[k].state == 2 ? s_rb[k].off + s_rb[k].len - f->pos : 0;
    if (s_ra_pend < 0) ra_start(s_rb[0].f == f && s_rb[0].state == 2 ? 1 : 0, f, f->pos);   /* nobody asked: ask */
    return 0;
}
int uvm2_sd_seek(uvm2_sd_file *f, uint32_t pos)
{
    if (!f->ok && f->magic != 0x54524143u) return 0;
    f->pos = pos < f->len ? pos : f->len;
    f->ok = 1;
    return 1;
}
void uvm2_sd_close(uvm2_sd_file *f) { ra_drop(f); f->ok = 0; f->magic = 0; }
/* The UVMC2 searches the whole card; here the places a game's file is kept: .roms/, roms/, the root. */
int uvm2_sd_find(const char *name, char *out, int max, void *scratch)
{
    (void)scratch;
    static const char *const where[] = { ".roms/", "roms/", "" };
    for (unsigned w = 0; w < 3; w++) {
        int k = 0;
        for (const char *a = where[w]; *a && k < max - 1; a++) out[k++] = *a;
        for (const char *a = name; *a && k < max - 1; a++) out[k++] = *a;
        out[k] = 0;
        uint32_t n;
        ra_wait();
        if (uvm2_cart_file_open(out, &n)) return 1;
    }
    out[0] = 0;
    return 0;
}

/* THE UVMC2's uvm2_sd_read_rom ON THIS CART: roms/<name> whole into dst, up to max; the bytes
 * read, or 0 (no file, an older BIOS, a read that failed). Opening reads one byte, so that
 * file_size (table version 10) says how much there is: the reader refuses a read past the end.
 * Major Havoc's figures (mhavoc.c, roms/mhavoc_figures.bin). */
uint32_t uvm2_sd_read_rom(const char *name, unsigned char *dst, uint32_t max)
{
    char path[48] = "roms/";
    unsigned k = 5;
    while (*name && k < sizeof path - 1) path[k++] = *name++;
    path[k] = 0;
    uint32_t n;
    int r;
    if (!uvm2_cart_file_open(path, &n)) return 0;
    if (n > max) n = max;
    if (n == 0 || uvm2_cart_read_start(path, 0, dst, n) != 0) return 0;
    while ((r = uvm2_cart_read_poll()) > 0) { }
    return r < 0 ? 0 : n;
}
/* The game's six now, the CONTROLS map applied (aae_pad.h's AP_MAPPED). On an older BIOS, the
 * stick straight, as the map does by default. */
uint8_t uvm2_pad_actions(void)
{
    if (API_HAS_OPTIONS()) return (uint8_t)UVM2_API->pad_actions();
    const uint32_t a = UVM2_API->read_axes();
    const int8_t y = (int8_t)(a >> 16);
    return (uint8_t)((UVM2_API->read_buttons() & 0x0Fu) | (y > UVM2_STICK_UP ? 0x10u : 0u)
                     | (y <= UVM2_STICK_DOWN ? 0x20u : 0u));
}

/* The .um2's hook; a game that declares nothing has this empty one (uvm2_config.c's, there). */
__attribute__((weak)) void uvm2_game_settings(void) { }

/* rp2350_start.s, before main(): the hook, the combo and the screen, then the copies. */
void rp2350_boot(void)
{
    if (!API_HAS_OPTIONS()) return;
    uvm2_game_settings();
    UVM2_API->game_boot();
    int32_t v[7];
    UVM2_API->settings(v, 7);
    uvm2_setting_hz = v[0]; uvm2_setting_menu = v[1]; uvm2_setting_rotate = v[2];
    uvm2_setting_audio = v[3]; uvm2_setting_turn = v[4]; uvm2_setting_buttons = v[5];
    uvm2_setting_bright = v[6];
}
#else
#define BEAM_ZERO()       sys_reset0ref()
#define BEAM_INTENSITY(b) sys_set_intensity(b)
#define BEAM_RASTER(x,y,s,n) sys_raster_text((x),(y),(s),(n)) /* SYS #26 */
#endif

/* Raster text (the BIOS font / uvm2_text.c) in device coordinates (i8). */
void v_rasterText(int x, int y, const unsigned char *s, int n) { BEAM_RASTER(x, y, s, n); }
/* ONE row of raw bytes (8 pixels per byte, bit 7 leftmost), same primitive. */
void v_rasterRow(int x, int y, const unsigned char *s, int n) { BEAM_RASTER(x, y, s, n); }
/* Z intensity for whatever follows (raster rows need it set BEFOREHAND). */
void v_setIntensity(int b) { BEAM_INTENSITY((signed char)b); }

#ifdef UVM2_INPUT_COUNT
unsigned uvm2_input_count;   /* DIAGNOSTIC, see uvm2_frame_end */
#endif

/* ── THE DRAWING: three SDK calls per stroke, in 1/16 of a unit. ────────────────────────
 *
 * It is what the .um2 does and what our own cartridge does, with the same functions and the
 * same integers; only how you reach them changes (directly, or through the table). The SDK is
 * what splits by the REAL ramp limit, what decides the re-zeros (uvm2_zero_every, measured)
 * and what knows the console's calibration. None of that is
 * decided here. */
void uvm2_draw_move_abs_q4(int x_q4, int y_q4);
void uvm2_draw_delta_q4(int dx_q4, int dy_q4);
void uvm2_draw_delta_patterned(int dx, int dy, const unsigned char *gaps, int n);
int uvm2_draw_sweep_sr(int dx, int dy, const unsigned char *pattern, int n, int step);
void uvm2_draw_intensity(int z);
void uvm2_view_map(int32_t *x, int32_t *y);   /* uvm2_draw.c: the game's picture fitted */
/* uvm2_smp.c, inside the image on the .um2 (on the cartridge it is reached
 * through the BIOS table). */
void uvm2_smp_play(const void *data, unsigned voice, int loop);
void uvm2_smp_stop(unsigned voice);
int  uvm2_smp_playing(unsigned voice);
const void *uvm2_smp_bundle_entry(unsigned idx);

/* ── HOW MUCH OF A FRAME IS SPENT INSIDE THE DRAW PATH ──────────────────────
 *
 * Tac/Scan measured 30.1 ms a frame in "vector generation + list building" — 86.7%
 * of everything the builder does, and 11057 M33 cycles per path. That number lumps
 * two different suspects: the port's own walk over the game's vector RAM, and the
 * three calls this function makes into the SDK. On this board those three are
 * INDIRECT calls through the BIOS table at 0x20077000, and an older note here said
 * they land in BIOS code in flash — a second XIP region per path. MEASURED AND
 * UNTRUE (2026-09-19, starwars): every pointer in that table reads back as
 * 0x2000xxxx, i.e. internal SRAM, so the callee side is not XIP at all. What IS in
 * PSRAM is the caller: this file and the port's draw path link into .game_rom.
 *
 * So the split worth having is three ways, and that is what the two counter pairs
 * below give when the port also times its call to us:
 *   port's span  minus  uvm2_us_draw  = the caller-side conversions (a port that
 *                                       hands us floats pays soft-float here)
 *   uvm2_us_draw minus  uvm2_us_api   = VS_Q4 and this function's own body
 *   uvm2_us_api                       = the BIOS list builder, in SRAM
 *
 * Off unless the build asks (-DUVM2_MEASURE_DRAW). The timer reads are APB accesses
 * and there are four per call once both pairs are on, so with 400 paths a frame they
 * add tens of microseconds of their own: the figure is an upper bound, not a
 * hairline. (Measured on starwars: turning one pair on moved a 13 ms span by less
 * than its sample-to-sample spread at ~650 paths a frame.) */
#ifdef UVM2_MEASURE_DRAW
volatile uint32_t uvm2_us_draw;    /* accumulated microseconds inside this function */
volatile uint32_t uvm2_n_draw;     /* calls counted, to get the per-path cost */
/* Of those, the three calls into the BIOS builder, one counter each. They are not the
 * same animal: the intensity call is usually a no-op (a display list rarely changes
 * brightness between segments), the move is a blanked ramp that is often zero-length
 * (connected geometry), and the delta is the lit stroke that always has to happen. A
 * single lumped figure cannot tell "the builder is expensive" from "we are asking it
 * for two ramps per segment when one would do". */
volatile uint32_t uvm2_us_api_i, uvm2_us_api_m, uvm2_us_api_d;
volatile uint32_t uvm2_n_api;
#define DRAW_NOW() (*(volatile uint32_t *)0x400B000CU)   /* TIMER0 TIMELR, 1 MHz */
#endif

/* THIS ONE RUNS FROM SRAM ON THE CART. It is called once per segment -- a thousand
 * times a frame in a dense port -- and it is the last piece of the draw path still
 * linked into .game_rom, which on the cartridge is the PSRAM XIP window. An XIP hit
 * is not an SRAM access, however good the hit rate is. rp2350_start.s copies
 * .sram_text before main(); on the .um2 the whole image already runs from SRAM, so
 * the attribute is empty there. */
#if defined(VPY_DUAL_CORE) && !defined(UVM2_PICO_RUNTIME)
#define SDK_SRAM_TEXT __attribute__((section(".sram_text")))
#else
#define SDK_SRAM_TEXT
#endif

SDK_SRAM_TEXT
void v_directDraw32(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint8_t b)
{
#ifdef UVM2_MEASURE_DRAW
    uint32_t t0 = DRAW_NOW();
#endif
    if (b == 0) return;                       /* z=0 is a blanked jump, not a stroke */
#ifdef UVM2_INPUT_COUNT
    uvm2_input_count++;   /* DIAGNOSTIC: how many drawing calls go INTO the SDK */
#endif
#ifdef VPY_DUAL_CORE
    {
    VIEW_MAP2(x0, y0, x1, y1);
#ifdef UVM2_MEASURE_DRAW
    /* The arguments are evaluated OUTSIDE this span on purpose: VS_Q4 is the caller's
     * own arithmetic, and charging it to the BIOS would hide it. */
    int i_ = (int)b;
    int ax_ = VS_Q4(x0), ay_ = VS_Q4(y0);
    int dx_ = VS_Q4(x1) - ax_, dy_ = VS_Q4(y1) - ay_;
    uint32_t ta_ = DRAW_NOW();
    UVM2_API->draw_intensity(i_);
    uint32_t tb_ = DRAW_NOW();
    UVM2_API->draw_move_abs_q4(ax_, ay_);
    uint32_t tc_ = DRAW_NOW();
    UVM2_API->draw_delta_q4(dx_, dy_);
    uint32_t td_ = DRAW_NOW();
    uvm2_us_api_i += tb_ - ta_;
    uvm2_us_api_m += tc_ - tb_;
    uvm2_us_api_d += td_ - tc_;
    uvm2_n_api++;
#else
    UVM2_API->draw_intensity((int)b);
    UVM2_API->draw_move_abs_q4(VS_Q4(x0), VS_Q4(y0));
    UVM2_API->draw_delta_q4(VS_Q4(x1) - VS_Q4(x0), VS_Q4(y1) - VS_Q4(y0));
#endif
    }
#else
    /* The game's picture fitted to the tube, if it declared one (uvm2_view_field). */
    uvm2_view_map(&x0, &y0); uvm2_view_map(&x1, &y1);
    uvm2_draw_intensity((int)b);
    uvm2_draw_move_abs_q4(VS_Q4(x0), VS_Q4(y0));
    uvm2_draw_delta_q4(VS_Q4(x1) - VS_Q4(x0), VS_Q4(y1) - VS_Q4(y0));
#endif
#ifdef UVM2_MEASURE_DRAW
    uvm2_us_draw += DRAW_NOW() - t0;
    uvm2_n_draw++;
#endif
}

/* A STROKE WITH GAPS, IN A SINGLE RAMP — the same units as v_directDraw32.
 *
 * `gaps` are (start, end) pairs as fractions 0..255 of the stroke; the SDK converts them to
 * T1 counts and toggles BLANK along the way instead of programming one ramp per segment. It
 * is what you need to sweep text: a line of pixels is ONE ramp with the font's gaps in it,
 * not one stroke per run of lit dots.
 *
 * THIS EXISTS BECAUSE `v_rasterText` IS NO USE FOR THAT. On the cartridge it ends in
 * `UVM2_API->print_text(..., 1, 0x5F)`, i.e. the SDK's VECTOR font at a fixed scale: the
 * caller sets the position and the BIOS sets the glyph and the size, so text scaled by the
 * game comes out misaligned. Through here the font and the size belong to the caller, and
 * `draw_delta_patterned` has been in the BIOS table since version 1. */
void v_directGapped(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint8_t b,
                    const unsigned char *gaps, int n)
{
    if (b == 0) return;
#ifdef VPY_DUAL_CORE
    VIEW_MAP2(x0, y0, x1, y1);
    UVM2_API->draw_intensity((int)b);
    UVM2_API->draw_move_abs_q4(VS_Q4(x0), VS_Q4(y0));
    UVM2_API->draw_delta_patterned(VS_Q4(x1) - VS_Q4(x0), VS_Q4(y1) - VS_Q4(y0),
                                   gaps, n);
#else
    uvm2_view_map(&x0, &y0); uvm2_view_map(&x1, &y1);
    uvm2_draw_intensity((int)b);
    uvm2_draw_move_abs_q4(VS_Q4(x0), VS_Q4(y0));
    uvm2_draw_delta_patterned(VS_Q4(x1) - VS_Q4(x0), VS_Q4(y1) - VS_Q4(y0), gaps, n);
#endif
}

/* THE SHIFT-REGISTER SWEEP, same units as v_directDraw32.
 *
 * `pattern` is one byte per 8 dots, bit 7 leftmost; `step` is the T1 counts between writes
 * and is 8, which is how long the 8 shifts take at the Phi2 rate. The width of what gets
 * drawn is NOT chosen with `step` but with the distance: the caller sets (x1-x0) so that n*8
 * counts give the width it wants.
 *
 * IT RETURNS HOW MANY BYTES IT DREW, or 0 if the BIOS does not provide it (a table older than
 * v4). They need not be the `n` asked for: the cell is the SR's 8 shifts and cannot be
 * stretched, so if the ramp speed does not reach, fewer characters fit. The caller carries on
 * from where it stopped. */
int v_directSweepSR(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint8_t b,
                    const unsigned char *pattern, int n, int step)
{
    if (b == 0) return n;
#ifdef VPY_DUAL_CORE
    if (UVM2_API->magic != UVM2_API_MAGIC || UVM2_API->version < 4u) return 0;
    VIEW_MAP2(x0, y0, x1, y1);
    UVM2_API->draw_intensity((int)b);
    UVM2_API->draw_move_abs_q4(VS_Q4(x0), VS_Q4(y0));
    return UVM2_API->draw_sweep_sr(VS_Q4(x1) - VS_Q4(x0), VS_Q4(y1) - VS_Q4(y0),
                                     pattern, n, step);
#else
    uvm2_view_map(&x0, &y0); uvm2_view_map(&x1, &y1);
    uvm2_draw_intensity((int)b);
    uvm2_draw_move_abs_q4(VS_Q4(x0), VS_Q4(y0));
    return uvm2_draw_sweep_sr(VS_Q4(x1) - VS_Q4(x0), VS_Q4(y1) - VS_Q4(y0), pattern, n, step);
#endif
}

void v_WaitRecal(void)
{
#ifdef VPY_DUAL_CORE
    UVM2_API->wait_recal();     /* closes the list, hands it to the executor, opens the next */
#else
    sys_wait_recal();
#endif
}

/* A re-zero at the game's request. The SDK already clamps the zero on its own account every
 * uvm2_zero_every jumps; this only adds one where the game asks for it. */
void v_beamNewStroke(void) { BEAM_ZERO(); }

/* Kept for compatibility: games with vector text call them. They no longer bound anything
 * (there is no merging or clipping to avoid): text is drawn like everything else. */
void v_textBegin(void) {}
void v_textEnd(void)   {}

uint8_t v_readButtons(void)
{
#ifdef VPY_DUAL_CORE
    currentButtonState = (uint8_t)UVM2_API->read_buttons();
#else
    currentButtonState = (uint8_t)sys_read_buttons();
#endif
    return currentButtonState;
}

/* A GAME THAT STEERS WITH THE STICK SAYS SO, ONCE, BEFORE IT READS AN AXIS.
 *
 * Without it the axes come back as -127, 0 or +127 and nothing between: the BIOS's
 * `s_analog` defaults to off and only the .um2 runtime ever set it, so on the cartridge
 * every yoke game got a digital verdict scaled to the ends. Measured on the board with
 * Star Wars in gameplay -- `uvm2_cached_axes` read 0x7f000000, 0x00000000, 0x81000000
 * and never anything else.
 *
 * Harmless on an older BIOS: the table grew at the end, so the version check leaves the
 * game exactly as it was rather than calling into whatever the RAM held. */
/* Voice 0's cursor, as a frame count at `fps`. See sys_sample_pos. */
int v_samplePos(int fps) { return sys_sample_pos(fps); }

void v_setAnalog(int on)
{
#ifdef VPY_DUAL_CORE
    if (UVM2_API->version >= 3) UVM2_API->set_analog(on);
#else
    (void)on;   /* the .um2 runtime turns it on in uvm2_svc.c */
#endif
}

void v_readJoystick1Analog(void)
{
#ifdef VPY_DUAL_CORE
    unsigned int a = UVM2_API->read_axes();
#else
    unsigned int a = (unsigned int)sys_read_axes();
#endif
    currentJoy1X = (int8_t)(a >> 24);
    currentJoy1Y = (int8_t)(a >> 16);
}

__attribute__((weak)) int8_t currentJoy2X = 0;
__attribute__((weak)) int8_t currentJoy2Y = 0;
__attribute__((weak)) void v_readJoystick2Analog(void)
{
#ifdef VPY_DUAL_CORE
    unsigned int a = UVM2_API->read_axes();
#else
    unsigned int a = (unsigned int)sys_read_axes();
#endif
    currentJoy2X = (int8_t)(a >> 8);
    currentJoy2Y = (int8_t)a;
}

void v_writePSG(uint8_t reg, uint8_t val)
{
#ifdef VPY_DUAL_CORE
    UVM2_API->psg_queue(reg, val);
#else
    sys_psg_write(reg, val);
#endif
}

/* ── DIGITISED SAMPLES (AAE Sega G80: Tac/Scan, Star Trek…) ───────────────────────────
 *
 * They sound through the PSG's volume DAC, with the writes PUT INTO THE DRAW LIST —
 * see the uvm2_smp.h header, which is where the model and the measurements live.
 * Only the plumbing is here, and it has one piece that is not obvious:
 *
 * AAE ASKS FOR A SOUND BY NUMBER (`v_playSample(idx, …)`, where idx indexes its own
 * sample table), and the SDK cannot know which .vsmp is which: that belongs to the
 * game. In the simulator the JS side resolves it by reading `samples/samples.json`;
 * on the cartridge `v_sampleData` resolves it, and EACH GAME defines it with its own
 * table. The weak default returns 0, so the 43 ports with no samples keep compiling
 * and keep silent without a line of change. It is the same rule as the rest of the
 * SDK: generalise at the contract, never per program. */
/* THE DEFAULT IS THE BUNDLE, which is what a port normally wants: the sounds ship
 * as a file on the card and the index is the position in it. Who READS that file
 * differs by board and that is the whole reason this is not one line:
 *
 *   - .um2: the game reads it itself at startup (uvm2_smp_bundle_load), because it
 *     owns the bus while it boots.
 *   - Vectrex Studio cartridge: the BIOS reads it in SYS_LAUNCH, next to the
 *     romset. The game runs on core 1 while core 0 drives the bus, and a card read
 *     from the other core returns garbage — so the game must not try.
 *
 * A port that would rather link its own table just defines v_sampleData itself. */
__attribute__((weak)) const void *v_sampleData(int idx)
{
    if (idx < 0) return 0;
#ifdef VPY_DUAL_CORE
    return (UVM2_API->version >= 2u) ? UVM2_API->sample_bundle_entry((unsigned)idx) : 0;
#else
    return uvm2_smp_bundle_entry((unsigned)idx);
#endif
}

void v_playSample(int idx, int voice, int loop)
{
    const void *p = v_sampleData(idx);
    if (!p) return;
#ifdef VPY_DUAL_CORE
    /* A VERSION-1 TABLE ENDS AT `refresco`. Calling `play_sample` on a BIOS from
     * back then would be jumping into whatever that RAM holds, so the number is
     * checked: an old BIOS with a new game stays quiet, which is what it did
     * before any of this. */
    if (UVM2_API->version >= 2u) UVM2_API->play_sample(p, (unsigned)voice, loop);
#else
    uvm2_smp_play(p, (unsigned)voice, loop);
#endif
}

/* A sample BY ITS DATA (a .vsmp table linked into the game), not by bundle index:
 * what libvpy's vpy_play_sample uses, so a C game plays a .vsmp the way VPy's
 * PLAY_SAMPLE does (svc #9 hands the BIOS the same table).
 *
 *   - Vectrex Studio cartridge: the BIOS's player through the table, version >= 2
 *     as in v_playSample. The game is linked into GAME_RAM, which the BIOS reads.
 *   - .um2: NOTHING, on purpose. A sample linked into a .um2 image pushes it past the
 *     loader's line and the console comes up with a solid red LED (uvm2_smp.h, "THE
 *     SAMPLE BUNDLE"); VPy's PLAY_SAMPLE is a no-op there for the same reason
 *     (UVM2_TARGET.md). A .um2 game ships its sounds in an SD bundle and plays
 *     them by index with v_playSample. */
void v_playSampleData(const void *vsmp, int voice, int loop)
{
#ifdef VPY_DUAL_CORE
    if (vsmp && UVM2_API->version >= 2u) UVM2_API->play_sample(vsmp, (unsigned)voice, loop);
#else
    (void)vsmp; (void)voice; (void)loop;
#endif
}

void v_stopSample(int voice)
{
#ifdef VPY_DUAL_CORE
    if (UVM2_API->version >= 2u) UVM2_API->stop_sample((unsigned)voice);
#else
    uvm2_smp_stop((unsigned)voice);
#endif
}

int v_samplePlaying(int voice)
{
#ifdef VPY_DUAL_CORE
    return (UVM2_API->version >= 2u) ? UVM2_API->sample_playing((unsigned)voice) : 0;
#else
    return uvm2_smp_playing((unsigned)voice);
#endif
}

void v_playMusic(const unsigned char *vmus) { sys_play_music(vmus); }
void v_stopMusic(void)                      { sys_stop_music(); }
/* Compiled .vsfx over the music: the BIOS sequencer merges it on channel C
 * (SYS_PLAY_SFX = 23, see the note above about not confusing it with 26). */
void v_playSFX(const unsigned char *vsfx)   { sys_play_sfx(vsfx); }

#include <stddef.h>
#ifndef UVM2_PICO_RUNTIME
/* A WORD AT A TIME where the pointers allow it. A byte a loop, these were 4.3% (memset) of
 * Metal Gear Solid's frame on the debug cart, clearing its 150 KB depth buffer, and its
 * texture scrolls copied through them (2026-10-31, sampled PC). Copies are forward words when
 * both ends share their alignment mod 4, halfwords mod 2, bytes otherwise; a word read before
 * its write keeps the forward copy right for memmove when d < s, and backward when d > s.
 * (The loops must not become calls to themselves: -fno-tree-loop-distribute-patterns, and
 * the attribute for builds that forget it.) */
#if defined(__GNUC__) && !defined(__clang__)
#define MEM_NO_LDP __attribute__((optimize("no-tree-loop-distribute-patterns")))
#else
#define MEM_NO_LDP
#endif
MEM_NO_LDP void *memset(void *d, int c, size_t n)
{
    unsigned char *p = d;
    const uint32_t w = (uint32_t)(unsigned char)c * 0x01010101u;
    while (n && ((uintptr_t)p & 3)) { *p++ = (unsigned char)c; n--; }
    uint32_t *q = (uint32_t *)p;
    for (; n >= 16; n -= 16) { q[0] = w; q[1] = w; q[2] = w; q[3] = w; q += 4; }
    for (; n >= 4; n -= 4) *q++ = w;
    p = (unsigned char *)q;
    while (n--) *p++ = (unsigned char)c;
    return d;
}
MEM_NO_LDP static void mem_fwd(unsigned char *pd, const unsigned char *ps, size_t n)
{
    if ((((uintptr_t)pd ^ (uintptr_t)ps) & 3) == 0) {
        while (n && ((uintptr_t)pd & 3)) { *pd++ = *ps++; n--; }
        uint32_t *qd = (uint32_t *)pd;
        const uint32_t *qs = (const uint32_t *)ps;
        for (; n >= 16; n -= 16) {
            const uint32_t a = qs[0], b = qs[1], c = qs[2], e = qs[3];
            qd[0] = a; qd[1] = b; qd[2] = c; qd[3] = e;
            qd += 4; qs += 4;
        }
        for (; n >= 4; n -= 4) *qd++ = *qs++;
        pd = (unsigned char *)qd; ps = (const unsigned char *)qs;
    } else if ((((uintptr_t)pd ^ (uintptr_t)ps) & 1) == 0) {
        if (n && ((uintptr_t)pd & 1)) { *pd++ = *ps++; n--; }
        uint16_t *hd = (uint16_t *)pd;
        const uint16_t *hs = (const uint16_t *)ps;
        for (; n >= 2; n -= 2) *hd++ = *hs++;
        pd = (unsigned char *)hd; ps = (const unsigned char *)hs;
    }
    while (n--) *pd++ = *ps++;
}
MEM_NO_LDP static void mem_back(unsigned char *pd, const unsigned char *ps, size_t n)
{
    pd += n; ps += n;
    if ((((uintptr_t)pd ^ (uintptr_t)ps) & 3) == 0) {
        while (n && ((uintptr_t)pd & 3)) { *--pd = *--ps; n--; }
        uint32_t *qd = (uint32_t *)pd;
        const uint32_t *qs = (const uint32_t *)ps;
        for (; n >= 4; n -= 4) *--qd = *--qs;
        pd = (unsigned char *)qd; ps = (const unsigned char *)qs;
    } else if ((((uintptr_t)pd ^ (uintptr_t)ps) & 1) == 0) {
        if (n && ((uintptr_t)pd & 1)) { *--pd = *--ps; n--; }
        uint16_t *hd = (uint16_t *)pd;
        const uint16_t *hs = (const uint16_t *)ps;
        for (; n >= 2; n -= 2) *--hd = *--hs;
        pd = (unsigned char *)hd; ps = (const unsigned char *)hs;
    }
    while (n--) *--pd = *--ps;
}
void *memcpy(void *d, const void *s, size_t n) { mem_fwd(d, s, n); return d; }
void *memmove(void *d, const void *s, size_t n)
{
    if ((unsigned char *)d < (const unsigned char *)s) mem_fwd(d, s, n);
    else if ((unsigned char *)d > (const unsigned char *)s) mem_back(d, s, n);
    return d;
}
#endif

/* ── RTT: TEXT FOR THE IDE, OVER THE SWD PROBE ───────────────────────────────────────────
 *
 * A SEGGER RTT control block (`_SEGGER_RTT`, the layout probe-rs reads): one up channel the
 * game writes and the IDE's debugger reads while the game runs -- DEBUG_PRINT, vpy_log().
 * On the Vectrex Studio cartridge, and in a UVMC2 build with the USB debug monitor
 * (UVM2_USB_MONITOR), whose monitor reads the same ring and sends it over USB (uvm2_monitor.c
 * hands it the block). Any other .um2 links the stubs below.
 *
 * IT NEVER WAITS. With nobody reading (no probe, or the IDE not debugging) the ring fills
 * and what does not fit is dropped: the firmware's defmt-rtt blocks instead, and a cartridge
 * with it on and no reader freezes at its first line (bios.rs SMP_TELEM). A game must run the
 * same with or without the debugger. */
#if defined(VPY_RP2350) && (!defined(UVM2_PICO_RUNTIME) || defined(UVM2_USB_MONITOR))
#include <stdarg.h>
typedef struct { const char *name; char *buf; unsigned size; volatile unsigned wr; volatile unsigned rd; unsigned flags; } vpy_rtt_ring;
typedef struct { char id[16]; int up_n, down_n; vpy_rtt_ring up[1], down[1]; } vpy_rtt_cb;
#if defined(UVM2_PICO_RUNTIME)
/* THE UVMC2's RING IS IN THE PSRAM, in the debug monitor's window (uvm2_monitor.c: 256 KB at
 * 0x117C0000, the monitor uses ~30): a big .um2 has not got the 1 KB in SRAM (ROTJ's .bss
 * overflowed by 860 bytes with it). Written through the uncached alias, as everything the
 * game writes there; the monitor reads it the same way. */
#define VPY_RTT_SIZE 4096
#define vpy_rtt_up_buf ((char *)0x157F0000u)
#else
#ifndef VPY_RTT_SIZE
#define VPY_RTT_SIZE 1024
#endif
static char vpy_rtt_up_buf[VPY_RTT_SIZE];
#endif
static char vpy_rtt_down_buf[16];
/* WEAK: a game that keeps its own RTT block (Kuroishi's src/rtt.c, for tools/leer_rtt.sh) has
 * the same SEGGER layout, and its block wins; vpy_rtt_write below then writes into that one. */
__attribute__((used, weak)) vpy_rtt_cb _SEGGER_RTT = {
    "SEGGER RTT", 1, 1,
    { { "Terminal", vpy_rtt_up_buf, VPY_RTT_SIZE, 0, 0, 0 } },
    { { "Terminal", vpy_rtt_down_buf, sizeof vpy_rtt_down_buf, 0, 0, 0 } },
};

void vpy_rtt_write(const char *s, unsigned n)
{
    vpy_rtt_ring *r = &_SEGGER_RTT.up[0];
    unsigned wr = r->wr, rd = r->rd, size = r->size;
    unsigned room = rd > wr ? rd - wr - 1 : size - (wr - rd) - 1;
    if (n > room) return;                         /* nobody reading: dropped, never waited for */
    for (unsigned i = 0; i < n; i++) { r->buf[wr] = s[i]; if (++wr == size) wr = 0; }
    __asm volatile ("dmb" ::: "memory");          /* the bytes before the index */
    r->wr = wr;
}

static unsigned rtt_num(char *out, int32_t v, unsigned base, int is_signed)
{
    char tmp[12]; unsigned n = 0, k = 0;
    uint32_t u = (is_signed && v < 0) ? (uint32_t)(-(v + 1)) + 1u : (uint32_t)v;
    do { unsigned d = u % base; tmp[n++] = (char)(d < 10 ? '0' + d : 'a' + d - 10); u /= base; } while (u);
    if (is_signed && v < 0) out[k++] = '-';
    while (n) out[k++] = tmp[--n];
    return k;
}

/* printf for a log line: %d %i %u %x %c %s %%, no widths. */
void vpy_log(const char *fmt, ...)
{
    char line[160]; unsigned n = 0;
    va_list ap; va_start(ap, fmt);
    for (const char *p = fmt; *p && n < sizeof line - 12; p++) {
        if (*p != '%') { line[n++] = *p; continue; }
        switch (*++p) {
        case 'd': case 'i': n += rtt_num(line + n, va_arg(ap, int32_t), 10, 1); break;
        case 'u': n += rtt_num(line + n, (int32_t)va_arg(ap, uint32_t), 10, 0); break;
        case 'x': n += rtt_num(line + n, (int32_t)va_arg(ap, uint32_t), 16, 0); break;
        case 'c': line[n++] = (char)va_arg(ap, int); break;
        case 's': { const char *s = va_arg(ap, const char *); while (s && *s && n < sizeof line - 2) line[n++] = *s++; break; }
        case '%': line[n++] = '%'; break;
        case 0: p--; break;
        default: line[n++] = '%'; line[n++] = *p; break;
        }
    }
    va_end(ap);
    vpy_rtt_write(line, n);
}

void vpy_debug_print(int32_t v) { vpy_log("%d\n", v); }
void vpy_debug_print_labeled(const char *label, int32_t v) { vpy_log("%s: %d\n", label, v); }
void vpy_debug_print_str(const char *s) { vpy_log("%s\n", s); }
#else
void vpy_log(const char *fmt, ...) { (void)fmt; }
void vpy_debug_print(int32_t v) { (void)v; }
void vpy_debug_print_labeled(const char *label, int32_t v) { (void)label; (void)v; }
void vpy_debug_print_str(const char *s) { (void)s; }
#endif
