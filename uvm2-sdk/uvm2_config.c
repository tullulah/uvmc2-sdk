/* uvm2_config.c — see uvm2_config.h for the reason behind every decision. */
#include "uvm2_config.h"
#include "uvm2_draw.h"
#include "uvm2_sd.h"
#include <string.h>
extern volatile float uvm2_bent_off_x;      /* uvm2_draw.c: a curve's X landing, codes */

/* UVM2_CONFIG_NO_FLASH: a board with no flash of its own (the PiTrex boots from the card).
 * The card is then the only store, and the flash path below is not compiled. */
#ifndef UVM2_CONFIG_NO_FLASH
#include "hardware/flash.h"
#include "hardware/sync.h"
#endif

/* A BIOS that keeps cold code in flash defines UVM2_COLD (the debug cartridge does: this file
 * runs at boot and while calibrating, and the BIOS's RAM code has a size past which its input
 * stops working). Empty everywhere else. */
#ifndef UVM2_COLD
#define UVM2_COLD
#endif

/* The model's knobs live in Rust and come out as symbols; the SDK's live here. */
extern volatile uint32_t DRAW_SCALE, T1_EXTRA_Q8;
extern volatile int32_t  NEG_RATE_X, NEG_RATE_Y;   /* vectrex-draw, see uvm2_config.h */
extern volatile int32_t  uvm2_drift_x, uvm2_drift_y;
extern volatile int32_t  uvm2_zero_offset;
void uvm2_draw_intensity(int brightness);

#define SD_PATH  UVM2_SD_CONF "uvm2.cfg"   /* uvm2_sd.h: where things live on the card */

volatile int uvm2_have_calibration = 0;

/* THE LAST FLASH SECTOR, with the size coming from the SDK itself (4096) instead of by hand.
 * `PICO_FLASH_SIZE_BYTES` is defined by the target's linker script. */
#ifndef UVM2_CONFIG_FLASH_OFF
#define UVM2_CONFIG_FLASH_OFF  (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
#endif

/* A signature to tell "not calibrated" from "calibrated to zeros", which is the classic
 * invisible-contract trap: a zero reads exactly like "not needed". */
#define SIGNATURE  0x43414C31u   /* "CAL1" */

struct saved { uint32_t sig; struct uvm2_config c; uint32_t sum; };

/* THE FIELDS, IN A TABLE, AND NOT A CHAIN OF strcmp.
 *
 * Every new field cost its `strcmp` in the reader and its `put_field` in the writer, and with
 * six more this file went from 1215 to 1981 bytes of code — enough for dkong, which runs
 * ENTIRELY from SRAM, not to link. With the table, adding a field costs ONE line and no code,
 * which is what is needed if this is going to keep growing.
 *
 * The order is the text file's and the struct's; the compiler supplies the offset.
 *
 * TWO FILES, AND THE REASON IS WHOSE SETTINGS THEY ARE.
 *
 * Beam calibration belongs to the CONSOLE: the zero, the brightness, the scale, Y's hold, the
 * negative rates and the drift come from THAT machine's tube and capacitors, and they apply
 * equally to every game. That lives in `config/uvm2.cfg`; the first game to start creates it
 * and the rest use it as their base.
 *
 * The GAME's settings do not: whether the menu appears at power-up, or whether the drawing is
 * rotated, belong to each game. Sharing them forces Donkey Kong — which is vertical — to have a
 * horizontal/vertical switch that means nothing, and makes hiding the menu in one game hide it
 * in all of them. Those live in `config/<GAME>.cfg`, and each game DECLARES which ones it uses
 * (uvm2_config_game): the wizard only shows those, and only those get saved.
 *
 * The `bit` field is 0 for the console's and the setting's bit for the game's. */
#define FIELD(n, b) { #n, (uint16_t)((unsigned char *)&((struct uvm2_config *)0)->n - (unsigned char *)0), (b) }
/* A field whose name in the file is not its C name: the stage's rows are an array. */
#define FIELD_AS(name, m, b) { name, (uint16_t)((unsigned char *)&((struct uvm2_config *)0)->m - (unsigned char *)0), (b) }
#define STAGE_ROW(k) \
    FIELD_AS("stage" #k "_w", stage[k - 1][0], UVM2_SETTING_STAGE), \
    FIELD_AS("stage" #k "_h", stage[k - 1][1], UVM2_SETTING_STAGE), \
    FIELD_AS("stage" #k "_x", stage[k - 1][2], UVM2_SETTING_STAGE), \
    FIELD_AS("stage" #k "_y", stage[k - 1][3], UVM2_SETTING_STAGE)
static const struct { const char *n; uint16_t off; unsigned bit; } FIELDS[] = {
    FIELD(scale, 0), FIELD(t1_tail_q8, 0), FIELD(zero, 0), FIELD(bright, 0),
    FIELD(hold_y_min, 0), FIELD(hold_y_max, 0),
    FIELD(neg_rate_x, 0), FIELD(neg_rate_y, 0),
    FIELD(drift_x, 0), FIELD(drift_y, 0),
    FIELD(hz, UVM2_SETTING_HZ), FIELD(start_menu, UVM2_SETTING_MENU), FIELD(rotate, UVM2_SETTING_ROTATE),
    FIELD(audio, UVM2_SETTING_AUDIO),
    FIELD(aspect_q8, 0), FIELD(win_x, 0), FIELD(win_y, 0),
    FIELD(bright_pct, UVM2_SETTING_BRIGHT),
    FIELD(buttons, UVM2_SETTING_BUTTONS),
    FIELD(turn, UVM2_SETTING_TURN),
    FIELD(usb_volume, 0),
    STAGE_ROW(1), STAGE_ROW(2), STAGE_ROW(3), STAGE_ROW(4),
    FIELD(cal2, 0), FIELD(curve_x, 0), FIELD(curve_y, 0),
    FIELD(size_x, 0), FIELD(size_y, 0), FIELD(pos_x, 0), FIELD(pos_y, 0),
};
/* THE REFRESH STARTS AT THE GAME'S OWN, UVM2_HZ: 50 for most, but an arcade machine can have
 * its own (Armor Attack runs at 38 Hz, and at 50 it played 32% fast). 0 there means "flat
 * out", which keeps 50 as the starting setting, as it always was. */
#if defined(UVM2_HZ) && UVM2_HZ > 0
#define UVM2_HZ_NATIVE UVM2_HZ
#else
#define UVM2_HZ_NATIVE 50
#endif
volatile int32_t uvm2_setting_hz = UVM2_HZ_NATIVE, uvm2_setting_menu = 1, uvm2_setting_rotate = 0;
int uvm2_config_native_hz(void) { return UVM2_HZ_NATIVE; }
volatile int32_t uvm2_setting_audio = 0;   /* 0 = the jack, which is what it already did */
volatile int32_t uvm2_setting_audio_usb = 0;   /* unused since v1.4.18: see uvm2_config.h */
volatile int32_t uvm2_setting_usb_volume = -1;  /* the headphones' volume, 0..16; -1 never saved */
/* the screen's shape: 1:1 and the 15500 square every vpy3d game was composed in */
#define SCREEN_ASPECT_DEFAULT 256
#define UVM2_BRIGHT_MIN 20
#define UVM2_BRIGHT_MAX 300
#define SCREEN_WIN_DEFAULT    15500
volatile int32_t uvm2_screen_aspect_q8 = SCREEN_ASPECT_DEFAULT;
volatile int32_t uvm2_screen_win_x = SCREEN_WIN_DEFAULT, uvm2_screen_win_y = SCREEN_WIN_DEFAULT;

/* ── THE BUTTON MAP (see uvm2_config.h) ──────────────────────────────────────────────── */
volatile int32_t uvm2_setting_buttons = 1234;
/* The game's entry i is physical input [i]: 0-3 the buttons, 4 the stick up, 5 the stick down. */
static uint8_t   s_btn_phys[6] = { 0, 1, 2, 3, 4, 5 };
static uint8_t   s_btn_identity = 1;
static const char *s_btn_name[4];
volatile int32_t uvm2_setting_turn = 0;
/* The names of the two layouts: [0] the stick turns, [1] buttons turn. Buttons 0-3, then the
 * stick's sideways, up, down. */
static const char *s_turn_name[7];
static const char *s_stick_name[3];

int uvm2_buttons_set(int32_t map)
{
    uint8_t phys[6] = { 0, 1, 2, 3, 4, 5 }, seen = 0;
    const int n = map >= 100000 ? 6 : 4;              /* four digits, or six with the stick's */
    int32_t v = map;
    for (int i = n - 1; i >= 0; i--) {                /* the last digit is the game's last entry */
        const int d = (int)(v % 10);
        v /= 10;
        if (d < 1 || d > n || (seen & (1u << (d - 1)))) return 0;
        seen |= (uint8_t)(1u << (d - 1));
        phys[i] = (uint8_t)(d - 1);
    }
    if (v != 0) return 0;                             /* more digits than that */
    int id = 1;
    for (int i = 0; i < 6; i++) { s_btn_phys[i] = phys[i]; id &= phys[i] == i; }
    s_btn_identity = (uint8_t)id;
    /* stored as four digits while the stick's two are as wired: what old files and SDKs read */
    uvm2_setting_buttons = (phys[4] == 4 && phys[5] == 5)
        ? (phys[0] + 1) * 1000 + (phys[1] + 1) * 100 + (phys[2] + 1) * 10 + (phys[3] + 1)
        : map;
    return 1;
}

int uvm2_buttons_phys(int i) { return i >= 0 && i < 6 ? s_btn_phys[i] : i; }

uint8_t uvm2_pad_remap(uint8_t physical)
{
    if (s_btn_identity) return (uint8_t)(physical & 0x3Fu);
    uint8_t out = 0;
    for (int i = 0; i < 6; i++)
        if (physical & (1u << s_btn_phys[i])) out |= (uint8_t)(1u << i);
    return out;
}

/* The four buttons alone (no stick: who calls this has only the buttons); controller 2 as it is. */
uint8_t uvm2_buttons_remap(uint8_t pressed)
{
    if (s_btn_identity) return pressed;
    return (uint8_t)((pressed & 0xF0u) | (uvm2_pad_remap((uint8_t)(pressed & 0x0Fu)) & 0x0Fu));
}

/* THE CONSOLE'S SIX AS THE MAP SEES THEM, from the controller cache (buttons ACTIVE LOW, the
 * axes as uvm2_read_axes packs them): the four buttons (1 = pressed), the stick up (bit 4) and
 * the stick down (bit 5). Down has a hysteresis (pushed fully, released back above
 * UVM2_STICK_REARM): a turn that sags must not drop a coin, which is how the turning ports
 * read it before the stick was in the map. Stateful, but only in the stick's own position, so
 * asking twice in a frame gives the same answer.
 *
 * Here and not in uvm2_svc.c, which had it until 2026-11-22: the debug cart's BIOS answers the
 * game's button reads too and does not build uvm2_svc.c, so both now call this one. */
uint8_t uvm2_pad_six(uint8_t buttons_low, uint32_t axes)
{
    static uint8_t s_down;
    const int8_t y = (int8_t)(axes >> 16);
    if (y <= UVM2_STICK_DOWN) s_down = 1;
    else if (y > UVM2_STICK_REARM) s_down = 0;
    return (uint8_t)((~buttons_low & 0x0Fu) | (y > UVM2_STICK_UP ? 0x10u : 0u) | (s_down ? 0x20u : 0u));
}

/* What the game's own buttons read as (1 = pressed): its four from the six (a stick action
 * given to one of its buttons is that button), controller 2 as it is. */
uint8_t uvm2_pad_game_buttons(uint8_t buttons_low, uint32_t axes)
{
    const uint8_t raw = (uint8_t)~buttons_low;
    return (uint8_t)((raw & 0xF0u) | (uvm2_pad_remap(uvm2_pad_six(buttons_low, axes)) & 0x0Fu));
}

void uvm2_config_buttons(const char *b1, const char *b2, const char *b3, const char *b4)
{
    s_btn_name[0] = b1; s_btn_name[1] = b2; s_btn_name[2] = b3; s_btn_name[3] = b4;
}

const char *uvm2_config_button_name(int i)
{
    static const char *const plain[4] = { "BUTTON 1", "BUTTON 2", "BUTTON 3", "BUTTON 4" };
    if (i < 0 || i > 3) return "";
    if (uvm2_setting_turn && s_turn_name[i]) return s_turn_name[i];
    return s_btn_name[i] ? s_btn_name[i] : plain[i];
}

void uvm2_config_stick(const char *sideways, const char *up, const char *down)
{
    s_stick_name[0] = sideways; s_stick_name[1] = up; s_stick_name[2] = down;
}

void uvm2_config_turn(const char *b1, const char *b2, const char *b3, const char *b4,
                      const char *sideways, const char *up, const char *down)
{
    s_turn_name[0] = b1; s_turn_name[1] = b2; s_turn_name[2] = b3; s_turn_name[3] = b4;
    s_turn_name[4] = sideways; s_turn_name[5] = up; s_turn_name[6] = down;
}

const char *uvm2_config_stick_name(int i)
{
    if (i < 0 || i > 2) return 0;
    return uvm2_setting_turn ? s_turn_name[4 + i] : s_stick_name[i];
}

/* The default is to have no settings of one's own, which is what 43 of the 44 ports want.
 * See the note on uvm2_game_settings in the header for why the hook exists at all. */
__attribute__((weak)) void uvm2_game_settings(void) { }

/* Which game this is and which of its own settings it uses. Declaring nothing behaves as
 * before: a single file, and no game settings in the wizard. */
static char     s_game_path[32];
static unsigned s_game_settings;

unsigned uvm2_config_game_settings(void) { return s_game_settings; }

static const char *s_game_title;
void uvm2_config_title(const char *title) { s_game_title = title; }

static const int16_t *s_stage_ref;
void uvm2_config_stage_ref(const int16_t *ref) { s_stage_ref = ref; }
const int16_t *uvm2_config_stage_ref_get(void) { return s_stage_ref; }
const char *uvm2_config_title_get(void)
{
    /* Without a title, the config name: ".conf/ALPHAONE.CFG" -> "ALPHAONE". */
    static char from_path[16];
    int p = 0, k = (int)sizeof UVM2_SD_CONF - 1;        /* past ".conf/" */
    if (s_game_title) return s_game_title;
    while (s_game_path[k] && s_game_path[k] != '.' && p < 15) from_path[p++] = s_game_path[k++];
    from_path[p] = 0;
    return from_path;
}

void uvm2_config_game(const char *name, unsigned settings)
{
    int p = 0;
    const char *d = UVM2_SD_CONF;
    /* The OPTIONS screen is made of these three; declaring it declares them. */
    if (settings & UVM2_SETTING_OPTIONS)
        settings |= UVM2_SETTING_MENU | UVM2_SETTING_HZ | UVM2_SETTING_BRIGHT
                  | UVM2_SETTING_BUTTONS | UVM2_SETTING_STAGE;
#ifdef UVM2_PITREX
    /* NO SOUND CHOICE ON A PITREX. Its "jack" is not a socket: it is the game's 16-bit mix sent to
     * the console's own DAC (pitrex/uvm2_jack_pitrex.c), so both choices came out of the console,
     * and SOUND VECTREX was silence in a game whose console version is gone (ESB with its packs,
     * 2026-11-29). The line is not offered and the jack's path is the one taken. */
    settings &= ~(unsigned)UVM2_SETTING_AUDIO;
#endif
    s_game_settings = settings;
    if (!name || !*name) { s_game_path[0] = 0; return; }
    while (*d) s_game_path[p++] = *d++;
    /* 8.3 and upper case, which is what the card driver understands. */
    while (*name && p < (int)sizeof UVM2_SD_CONF - 1 + 8) {
        char ch = *name++;
        if (ch >= 'a' && ch <= 'z') ch = (char)(ch - 'a' + 'A');
        s_game_path[p++] = ch;
    }
    d = ".CFG";
    while (*d) s_game_path[p++] = *d++;
    s_game_path[p] = 0;
}
#define N_FIELDS ((int)(sizeof FIELDS / sizeof FIELDS[0]))
UVM2_COLD static int32_t *field_of(struct uvm2_config *c, int i)
{
    return (int32_t *)((unsigned char *)c + FIELDS[i].off);
}

/* THE CHECKSUM, ALSO OVER THE TABLE. It used to be one line per field with its prime, and
 * every new field could be forgotten there without any warning: a saved calibration would pass
 * the check with a field half missing. Walking the table, a new field joins by itself. */
UVM2_COLD static uint32_t sum_of(const struct uvm2_config *c)
{
    uint32_t h = 0x9E3779B9u;
    for (int k = 0; k < N_FIELDS; k++)
        h = h * 16777619u ^ (uint32_t)*field_of((struct uvm2_config *)c, k);
    return h;
}

UVM2_COLD void uvm2_config_current(struct uvm2_config *c)
{
    c->scale  = (int32_t)DRAW_SCALE;
    c->t1_tail_q8 = (int32_t)T1_EXTRA_Q8;
    c->zero    = uvm2_zero_offset;
    c->bright  = uvm2_draw_intensity_current();
    c->hold_y_min = uvm2_hold_y_min;
    c->hold_y_max = uvm2_hold_y_max;
    c->neg_rate_x = NEG_RATE_X;
    c->neg_rate_y = NEG_RATE_Y;
    c->drift_x = uvm2_drift_x;
    c->drift_y = uvm2_drift_y;
    c->hz       = uvm2_setting_hz;
    c->start_menu = uvm2_setting_menu;
    c->rotate     = uvm2_setting_rotate;
    c->audio      = uvm2_setting_audio ? 1 : 0;   /* jack (or USB headphones, plugged in), Vectrex */
    c->aspect_q8  = uvm2_screen_aspect_q8;
    c->win_x      = uvm2_screen_win_x;
    c->win_y      = uvm2_screen_win_y;
    c->bright_pct = uvm2_setting_bright;
    c->buttons    = uvm2_setting_buttons;
    c->turn       = uvm2_setting_turn;
    c->usb_volume = uvm2_setting_usb_volume >= 0 ? uvm2_setting_usb_volume + 1 : 0;
    c->cal2    = 1;
    {   /* the curves' landing (uvm2_draw_bent), hundredths of a code, rounded both ways */
        const float ox = uvm2_bent_off_x * 100.f;
        c->curve_x = (int32_t)(ox < 0.f ? ox - 0.5f : ox + 0.5f);
        c->curve_y = uvm2_bent_off_y;
    }
    c->size_x  = uvm2_screen_size_x;
    c->size_y  = uvm2_screen_size_y;
    c->pos_x   = uvm2_screen_pos_x;
    c->pos_y   = uvm2_screen_pos_y;
    for (int k = 0; k < UVM2_STAGE_SLOTS; k++)
        for (int i = 0; i < 4; i++) c->stage[k][i] = uvm2_stage[k][i];
}

UVM2_COLD void uvm2_config_apply(const struct uvm2_config *c)
{
    if (c->scale > 0)  DRAW_SCALE  = (uint32_t)c->scale;
    T1_EXTRA_Q8     = (uint32_t)c->t1_tail_q8;
    uvm2_zero_offset = c->zero;
    if (c->bright >= 0) uvm2_draw_intensity(c->bright);
    /* A ZERO HERE MEANS "the file is old", not "no hold". A calibration saved before these
     * two fields existed brings them in as zero, and sampling for zero cycles would leave Y
     * uncharged: they are ignored and the usual values stay. It is the invisible-contract trap,
     * and here it can be seen coming. */
    if (c->hold_y_min > 0) uvm2_hold_y_min = c->hold_y_min;
    if (c->hold_y_max > 0) uvm2_hold_y_max = c->hold_y_max;
    /* These CAN be zero: zero means "no correction", which is the honest default. */
    NEG_RATE_X = c->neg_rate_x;
    NEG_RATE_Y = c->neg_rate_y;
    uvm2_drift_x = c->drift_x;
    uvm2_drift_y = c->drift_y;
    /* 0 = flat out (unlocked); otherwise any rate a monitor of the time could have had. It
     * was 50, 60 or 0 only, which could not hold a game's own 38. */
    uvm2_setting_hz   = (c->hz == 0) ? 0 : (c->hz >= 20 && c->hz <= 100) ? c->hz : UVM2_HZ_NATIVE;
    uvm2_setting_menu = c->start_menu ? 1 : 0;
    uvm2_setting_rotate = c->rotate ? 1 : 0;
    uvm2_draw_rotate((int)uvm2_setting_rotate);
    /* The game routes Vectrex-or-cartridge itself (uvm2_setting_audio); the SDK's jack driver
     * sends the cartridge's sound to USB headphones when they are plugged in. 2 (SOUND USB,
     * v1.4.15-17) reads as the cartridge. */
    uvm2_setting_audio = c->audio == 1;
#ifdef UVM2_PITREX
    uvm2_setting_audio = 0;   /* one path on a PiTrex: see uvm2_config_game */
#endif
    /* ZERO IS "AN OLD FILE", as with the holds above: a shape of 0 means nothing was saved. */
    if (c->aspect_q8 > 0) uvm2_screen_aspect_q8 = c->aspect_q8;
    /* WIN X / WIN Y ARE NO LONGER READ (v1.5.2): SIZE X / SIZE Y replaced them on the screen,
     * and a window kept from an old file would go on fitting pictures to a tube the size
     * setting is already scaling. The fields stay in the file and in the struct (the BIOS's
     * contract is the struct's order). */
    if (c->cal2) {
        uvm2_bent_off_x = (float)c->curve_x / 100.f;
        uvm2_bent_off_y = (int)c->curve_y;
        uvm2_screen_size_x = c->size_x >= UVM2_SCREEN_SIZE_MIN && c->size_x <= UVM2_SCREEN_SIZE_MAX ? c->size_x : UVM2_STAGE_UNIT;
        uvm2_screen_size_y = c->size_y >= UVM2_SCREEN_SIZE_MIN && c->size_y <= UVM2_SCREEN_SIZE_MAX ? c->size_y : UVM2_STAGE_UNIT;
        uvm2_screen_pos_x = c->pos_x >= -UVM2_SCREEN_POS_MAX && c->pos_x <= UVM2_SCREEN_POS_MAX ? c->pos_x : 0;
        uvm2_screen_pos_y = c->pos_y >= -UVM2_SCREEN_POS_MAX && c->pos_y <= UVM2_SCREEN_POS_MAX ? c->pos_y : 0;
    }
    if (c->bright_pct >= UVM2_BRIGHT_MIN && c->bright_pct <= UVM2_BRIGHT_MAX)
        uvm2_setting_bright = c->bright_pct;
    /* 0 is "an old file": the map stays as wired. Anything that is not a map is refused. */
    if (c->buttons) uvm2_buttons_set(c->buttons);
    uvm2_setting_turn = c->turn ? 1 : 0;
    uvm2_setting_usb_volume = c->usb_volume > 0 && c->usb_volume <= 17 ? c->usb_volume - 1 : -1;
    /* THE STAGE, row by row. A width or height out of range is "an old file" (0) or a struct
     * from a game built before the field existed: that axis goes back to 1:1. The offsets CAN
     * be zero, and one out of range is dropped the same way. */
    for (int k = 0; k < UVM2_STAGE_SLOTS; k++) {
        const int32_t *r = c->stage[k];
        uvm2_stage[k][0] = r[0] >= UVM2_STAGE_MIN && r[0] <= UVM2_STAGE_MAX ? r[0] : UVM2_STAGE_UNIT;
        uvm2_stage[k][1] = r[1] >= UVM2_STAGE_MIN && r[1] <= UVM2_STAGE_MAX ? r[1] : UVM2_STAGE_UNIT;
        uvm2_stage[k][2] = r[2] >= -UVM2_STAGE_OFF_MAX && r[2] <= UVM2_STAGE_OFF_MAX ? r[2] : 0;
        uvm2_stage[k][3] = r[3] >= -UVM2_STAGE_OFF_MAX && r[3] <= UVM2_STAGE_OFF_MAX ? r[3] : 0;
    }
    uvm2_stage_refresh();
}

/* ── THE TEXT FILE ON THE SD ────────────────────────────────────────────────────────
 *
 * `key value` per line, signed decimal. Text and not binary on purpose: it can be read and
 * edited from the PC, which while we are still tuning the beam is worth more than convenience
 * — and a calibration you cannot read is a calibration you cannot argue about. */
UVM2_COLD static int read_int(const char *s, int32_t *out)
{
    int32_t v = 0; int sign = 1, any = 0;
    if (*s == '-') { sign = -1; s++; }
    while (*s >= '0' && *s <= '9') { v = v * 10 + (*s++ - '0'); any = 1; }
    if (any) *out = v * sign;
    return any;
}

UVM2_COLD static int load_from_sd(struct uvm2_config *c, const char *path, int game_only)
{
    /* THIS FILE'S TWO ENDS CONTRADICTED EACH OTHER, AND NO SIZE SATISFIED BOTH.
     *
     * `uvm2_sd_overwrite` rewrites the WHOLE SECTOR and requires the file to be 512 bytes or
     * more. This asked for `uvm2_sd_read(..., 511)`, and THAT reader fails if the file does not
     * fit ENTIRELY within the maximum — its semantics are the romset loader's, "half a romset is
     * not a romset". At 512 the writer accepts it and the reader throws it away; at 511, the
     * other way round. It saved correctly and never loaded, which is what the console showed.
     *
     * `uvm2_sd_read_from` is the CHUNKED reader and has no such rule: it reads whatever fits
     * from the offset it is given. Here only the first sector matters, which is exactly what
     * the writer touches. */
    unsigned char *const buf = uvm2_sd_sector;   /* the SDK's sector of scratch (uvm2_sd.c) */
    uint32_t n = uvm2_sd_read_from(path, buf, 512, 0);
    if (n == 0) return 0;
    buf[n] = 0;
    int seen = 0;
    for (unsigned char *p = buf; *p; ) {
        unsigned char *ln = p;
        while (*p && *p != '\n') p++;
        if (*p) *p++ = 0;
        while (*ln == ' ' || *ln == '\t') ln++;
        if (*ln == '#' || *ln == 0) continue;
        char *v = (char *)ln;
        while (*v && *v != ' ' && *v != '\t') v++;
        if (!*v) continue;
        *v++ = 0;
        while (*v == ' ' || *v == '\t') v++;
        int32_t x;
        if (!read_int(v, &x)) continue;
        for (int k = 0; k < N_FIELDS; k++) {
            if (strcmp((char *)ln, FIELDS[k].n)) continue;
            /* From the game's file only what that game declares as its own is honoured: that
             * way a stray `rotate` in the folder does not rotate a game that does not use it. */
            if (game_only && !(FIELDS[k].bit & s_game_settings)) break;
            *field_of(c, k) = x; seen = 1; break;
        }
    }
    return seen;
}

/* ── THE FLASH ───────────────────────────────────────────────────────────────────────── */
#ifdef UVM2_CONFIG_NO_FLASH
UVM2_COLD static int load_from_flash(struct uvm2_config *c) { (void)c; return 0; }
#else
UVM2_COLD static const struct saved *in_flash(void)
{
    return (const struct saved *)(XIP_BASE + UVM2_CONFIG_FLASH_OFF);
}

UVM2_COLD static int load_from_flash(struct uvm2_config *c)
{
    const struct saved *g = in_flash();
    if (g->sig != SIGNATURE || g->sum != sum_of(&g->c)) return 0;
    *c = g->c;
    return 1;
}
#endif

/* .conf/<file>, and if it is not there the config/<file> of a card set up before .conf/
 * existed: its settings are kept, and the next save writes them to .conf/. */
UVM2_COLD static int load_conf(struct uvm2_config *c, const char *path, int game_only)
{
    if (load_from_sd(c, path, game_only)) return 1;
    const int k = (int)sizeof UVM2_SD_CONF - 1;
    char old[48];
    int n = 0;
    for (const char *s = UVM2_SD_CONF_OLD; *s; ) old[n++] = *s++;
    for (const char *s = path + k; *s && n < (int)sizeof old - 1; ) old[n++] = *s++;
    old[n] = 0;
    return load_from_sd(c, old, game_only);
}

UVM2_COLD int uvm2_config_load(void)
{
    struct uvm2_config c;
    uvm2_config_current(&c);            /* start from whatever the game was compiled with */
    /* THE SD WINS IF IT EXISTS: that way a setting can be tested by dropping a file in, without
     * going through the wizard or the flash.
     *
     * THE SHARED ONE AS THE BASE — with all its fields, the game ones included: a file from
     * before this separation carries hz or the menu there, and they serve as starting values. */
    int any = load_conf(&c, SD_PATH, 0) || load_from_flash(&c);
    /* AND THE GAME'S ON TOP, which may only touch what the game declared as its own. */
    if (s_game_path[0] && load_conf(&c, s_game_path, 1)) any = 1;
    if (any) uvm2_config_apply(&c);
    return any;
}

/* SAVING TO FLASH, AND THE CONDITION THAT CANNOT BE HIDDEN.
 *
 * Erasing and programming flash STOPS THE XIP: while it lasts, any core executing or reading
 * from flash hangs. Our core 1 runs the list executor, so **the caller must have stopped it** —
 * the wizard does, because it owns the frame loop. I deliberately do not do it here: stopping
 * it on my own account from a configuration function would be exactly the kind of hidden side
 * effect this project has already paid for.
 *
 * It is done in one go with interrupts off: a sector is 4096 bytes and what we write is 24, but
 * flash can only be erased by sectors. */
/* An integer to text, without printf: pulling that in for four numbers costs 20 KB of flash. */
UVM2_COLD static int put_int(char *d, int32_t v)
{
    int p = 0;
    if (v < 0) { d[p++] = '-'; v = -v; }
    char t[8]; int k = 0;
    do { t[k++] = (char)('0' + v % 10); v /= 10; } while (v && k < 7);
    while (k) d[p++] = t[--k];
    return p;
}

UVM2_COLD static int put_field(char *d, const char *name, int32_t v)
{
    int p = 0;
    while (*name) d[p++] = *name++;
    d[p++] = ' ';
    p += put_int(d + p, v);
    d[p++] = '\n';
    return p;
}

/* SAVING: TO THE SD, AND NOT TO THE FLASH.
 *
 * This cartridge's flash IS NOT OURS: the UVM2's firmware occupies ~15.6 MB of the RP2350's 16,
 * so the "last free sector" was very probably theirs and erasing it can leave it unable to
 * boot. See the `#if 0` note further down.
 *
 * It first tries to OVERWRITE IN PLACE — which touches neither the FAT nor the directory and is
 * the cheapest and safest thing — and if the file is not there, it CREATES it, with its folder
 * if need be.
 *
 * Creation touches the FAT and the directory, so it is tested against REAL FAT16 and FAT32
 * images on the host: `fsck_msdos` reports not one error on either, and macOS mounts the images
 * and reads the file. Without that test I would have had no right to write to anyone's card.
 *
 * CREATING THE FILE IS NORMAL AGAIN, AND IT WAS SWITCHED OFF FOR A FEW HOURS.
 *
 * On 2026-09-14 dkong hung on finishing the calibration with a card that had no `config/`: over
 * SWD, the PC pinned at `uvm2_sd.c:108` in THREE consecutive samples. I switched it off while
 * the cause was being looked for, and it was put back in its place: "we cannot depend on it
 * existing and only overwrite in that case. it should be creatable. fat32 is not an unknown
 * filesystem".
 *
 * And it was not a hang, it was `alloc_cluster` reading a SECTOR of the card for every cluster
 * it looked at. Measured on the host with a FAT32 the size of that card and the first gap at
 * 40,000 clusters:
 *
 *     before  80,009 reads, 136 writes
 *     now        326 reads,  73 writes
 *
 * 245 times fewer, and `fsck_msdos` comes out clean in all three phases. */
static int s_allow_create = 1;
void uvm2_config_allow_create(int enable) { s_allow_create = enable != 0; }

/* Writes the fields `mask` asks for (0 = the console's) to `path`. Overwrite in place first,
 * which touches neither the FAT nor the directory; create only if it is not there. */
UVM2_COLD static int save_to(const char *path, const struct uvm2_config *c, unsigned mask)
{
    /* ONE SECTOR, the most uvm2_sd_overwrite writes. The stage's sixteen lines took the
     * game's file past the 256 this used to be; a field that would not fit is left out
     * (it reads back as its default) rather than written past the buffer. */
    char txt[512];
    int p = 0, k;
    for (k = 0; k < N_FIELDS; k++) {
        const unsigned bit = FIELDS[k].bit;
        if (mask ? !(bit & mask) : (bit != 0)) continue;
        /* a stage row still at 1:1 and centred is not written: it is what a missing line reads as */
        if (bit == UVM2_SETTING_STAGE) {
            const int32_t v = *field_of((struct uvm2_config *)c, k);
            const int is_size = FIELDS[k].n[7] == 'w' || FIELDS[k].n[7] == 'h';
            if (v == (is_size ? UVM2_STAGE_UNIT : 0)) continue;
        }
        if (p > (int)sizeof txt - 40) break;      /* a name, a sign, ten digits, a newline */
        p += put_field(txt + p, FIELDS[k].n, *field_of((struct uvm2_config *)c, k));
    }
    if (p == 0) return 1;                       /* nothing to save here: not a failure */
    if (uvm2_sd_overwrite(path, (const unsigned char *)txt, (uint32_t)p)) return 1;
    if (uvm2_sd_error != UVM2_SD_MISSING && uvm2_sd_error != UVM2_SD_TOO_BIG) return 0;
    if (!s_allow_create) return 0;
    return uvm2_sd_create(path, (const unsigned char *)txt, (uint32_t)p);
}

UVM2_COLD int uvm2_config_save(void)
{
    struct uvm2_config c;
    int ok;
    uvm2_config_current(&c);
    /* The console's to the shared file — the first game to start creates it and they all
     * share it. */
    ok = save_to(SD_PATH, &c, 0);
    /* And the game's to its own, only what that game declares it uses. */
    if (s_game_path[0] && s_game_settings)
        ok = save_to(s_game_path, &c, s_game_settings) && ok;
    return ok;
}

/* ── THE FLASH PATH, HALTED ───────────────────────────────────────────────────────── */
#ifndef UVM2_CONFIG_NO_FLASH
static int save_to_flash_DO_NOT_USE(void)

{
    struct saved g;
    memset(&g, 0xFF, sizeof g);        /* the rest of the page, as the erase leaves it */
    g.sig = SIGNATURE;
    uvm2_config_current(&g.c);
    g.sum = sum_of(&g.c);

    static uint8_t page[FLASH_PAGE_SIZE];
    memset(page, 0xFF, sizeof page);
    memcpy(page, &g, sizeof g < sizeof page ? sizeof g : sizeof page);

    /* ── HALTED: THIS CARTRIDGE'S FLASH IS NOT OURS ─────────────────────────────────
     *
     * The UVM2's firmware (Ultimate Vectrex Multicart 2 v1.1.8a) occupies ~15.6 MB of the
     * RP2350's 16, so the "last free sector" this code assumed is very probably THEIRS.
     * Erasing it can leave the cartridge unable to boot — and that is not a fault another flash
     * fixes, because the thing that flashes IS the firmware.
     *
     * Our .um2 images are loaded from the SD into RAM/PSRAM: we do not own that flash and we
     * have no map saying what is spare. Until we have that map, this does NOT write.
     * Persistence goes through the SD, overwriting IN PLACE a file that already exists —
     * without touching the FAT or the directory, which is the only thing a read-only reader can
     * do safely.
     *
     * The code stays, it is not deleted: when we know which region is free, uncomment it and
     * that is that. An `#if 0` with the reason next to it is worth more than a gap. */
#if 0
    uint32_t irq = save_and_disable_interrupts();
    flash_range_erase(UVM2_CONFIG_FLASH_OFF, FLASH_SECTOR_SIZE);
    flash_range_program(UVM2_CONFIG_FLASH_OFF, page, FLASH_PAGE_SIZE);
    restore_interrupts(irq);
#else
    (void)page;
    return 0;                 /* nowhere to save yet: see the block above */
#endif

    /* AND IT IS VERIFIED BY READING. A write that is not read back is an assumption: if the
     * flash was protected or the offset falls outside, this says so now and not three sessions
     * later when somebody notices the calibration "does not save". */
    return load_from_flash(&g.c);
}
#endif /* UVM2_CONFIG_NO_FLASH */
