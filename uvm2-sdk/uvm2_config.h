/* uvm2_config.h — BEAM CALIBRATION, which belongs to the CONSOLE and not to the game.
 *
 * The same tube, the same drift and the same scale error are suffered by all 44 ports, so
 * the calibration is ONE thing and it is shared. What IS the game's own — VCAP, MIN_T1, the
 * scale of its geometry — stays where it is, in its Makefile.
 *
 * THE FLOW: the runtime calls `uvm2_config_load()` before the game's main (uvm2_draw_init).
 * If a calibration exists it is applied; if not, the compiled defaults stay — which were
 * measured on ONE console. No game opens the wizard by itself: the user does, by holding
 * buttons 2 and 3 while launching the game (uvm2_config_boot_combo), and it saves on the way out.
 *
 * WHERE IT COMES FROM AND WHERE IT IS SAVED:
 *
 *   - READS `config/uvm2.cfg` off the SD card if it is there. It is text (`zero 7`, one
 *     field per line), so it can be read and edited from the PC.
 *   - With no file, it reads the RP2350 FLASH, if an earlier build ever wrote there.
 *   - SAVES to the SD card, `config/uvm2.cfg`. Never to flash: see save_to_flash_DO_NOT_USE
 *     in uvm2_config.c for why.
 *
 * WHAT IS INSIDE, and why these four and not the eighteen drawing knobs. The error between
 * what is asked for and what the beam actually travels has TWO terms:
 *
 *     proportional to the length  -> the scale
 *     fixed per stroke            -> the start of the ramp
 *
 * Long vectors are dominated by the first; text, which is many short strokes, by the second.
 * That is why a closed polygon that OPENS accuses the FIXED term: a scale error would make
 * it smaller but it would still be closed. The other two are the zero and the brightness,
 * which do not correct geometry but do change what you see while adjusting it. */
#ifndef UVM2_CONFIG_H
#define UVM2_CONFIG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct uvm2_config {
    int32_t scale;      /* DRAW_SCALE: the divisor. LARGER = SHORTER strokes. */
    int32_t t1_tail_q8; /* T1_EXTRA_Q8: the REAL length of the ramp, in 1/256 of a count.
                         * The 6522 counts t1 + 1.5 on a one-shot, so the honest value is
                         * not 0; measure it by closing a polygon of short strokes. */
    int32_t zero;       /* uvm2_zero_offset: the value primed into the zero reference. */
    int32_t bright;     /* default Z, 0..127. */
    /* SAMPLING OF THE Y SAMPLE-AND-HOLD, in E cycles: the minimum for a tiny jump and the
     * cap for a full-scale one. It belongs to the CONSOLE — the capacitor is C304 and its
     * Ron is that of whichever 4052 is fitted — and it is the only one of the three channels
     * that changes GEOMETRY: if Y is not sampled long enough, a stroke that only asks for X
     * comes out slanted. PiTrex calibrates four hold times for the same reason.
     * Defaults 4 and 15. */
    int32_t hold_y_min;
    int32_t hold_y_max;
    /* FINE TRIM OF THE NEGATIVE RATES, per axis, in 1/256. The DAC does not deviate the same
     * at +k as at -k, so a diagonal where the two axes ask for OPPOSITE numbers does not come
     * out at 45 degrees and the outbound and return legs separate. Neither the zero (which
     * moves both axes together) nor the scale (symmetric) can reach it. See NEG_RATE_X/Y in
     * vectrex-draw. Default 0. */
    int32_t neg_rate_x;
    int32_t neg_rate_y;
    /* PER-JUMP DRIFT, per axis, in 1/256. The beam does not land where it is told and the
     * error accumulates jump after jump: uncompensated, a column of lines asked for at the
     * SAME x comes out cascading to one side. Measured on the console on 2026-08-12:
     * X -16/256 and Y -112/256, seven times more in Y because Y goes
     * through the sample-and-hold and X goes straight to the DAC. Default 0 = no
     * compensation. */
    int32_t drift_x;
    int32_t drift_y;
    /* TWO GAME SETTINGS, not beam ones. They live in the same file because this is the file
     * that already gets read and written; an old file without these lines simply keeps the
     * stock values. */
    int32_t hz;         /* refresh cap: 50 or 60 (the mains), or 0 = flat out, unlocked. */
    int32_t start_menu; /* 1 = menu on power-up; 0 = straight into the game (button 4 forces
                         * the menu) */
    int32_t rotate;     /* 1 = drawing rotated 90 degrees, for horizontal arcade games. */
    /* WHERE THE SOUND COMES OUT: 0 = the 16-bit jack, 1 = the console's own chip.
     *
     * IT GOES AT THE END, not where it would read best. The order of this struct is the
     * contract with the BIOS: `sdk_rp2350.c` hands it over as an `int32_t *` to
     * `UVM2_API->config_current`, so a field inserted in the middle changes the meaning of
     * every field after it. Appending is the only safe change, and a BIOS that does not know
     * about it simply never touches it.
     *
     * NOBODY APPLIES IT HERE, and that is deliberate: the SDK does not route a game's sound.
     * It is a STORED value, and what it means is decided by the game that declares it — for
     * KUROISHI, whether the music and the effects go out of the cartridge's DAC or out of the
     * PSG. All the SDK knows is how to read it, write it and not lose it.
     *
     * ZERO IS THE JACK because zero is what a file written before this existed brings, and on
     * the UVMC2 the jack is what it was already doing. */
    int32_t audio;
    /* THE SCREEN'S SHAPE, per console. `aspect_q8` is how much wider an x unit draws than a
     * y unit should — 256 = the same, which is what one console measured by photograph
     * (2026-10-01, docs/12); a console whose size pots are off differs, and vpy3d multiplies
     * x by it. `win_x`/`win_y` are the half extents of what is visible on the tube, in
     * deflection units (vpy3d's clip): 15500 square is what every vpy3d game was composed
     * in, and that console showed about +-18000 x +-20500. The calibration screen sets them by
     * eye, against a square and a circle and a frame drawn at the window's edges. Appended,
     * like everything after `hz`: a file or a BIOS without them keeps the old behaviour. */
    int32_t aspect_q8;
    int32_t win_x;
    int32_t win_y;
    /* BRIGHTNESS AS A GAIN, per game, in percent: every intensity the game asks for is
     * multiplied by it in uvm2_draw_intensity. `bright` above is not that -- it is only the
     * last intensity set, which a game that sets its own per vector overrides at once.
     * Appended like the others: a file without it keeps 100. */
    int32_t bright_pct;
    /* THE BUTTON MAP, per game: which PHYSICAL button each of the game's four does, written
     * as four digits so the file reads as what it is -- 1234 is as the console wires them,
     * 2134 swaps 1 and 2 (the game's button 1 is pressed with button 2). Applied where the
     * game reads its buttons (uvm2_svc.c), so the SDK's own screens keep the physical ones.
     * Appended like the others: 0, from a file without it, is 1234. UVMC2 only. */
    int32_t buttons;
    /* WHAT TURNS THE SHIP, per game: 0 the stick, 1 buttons 1 and 2 (the arcade cabinets of
     * Asteroids and its kin turned with two buttons, and players who know them asked for it).
     * The SDK only stores it; the game reads uvm2_setting_turn and maps its controls. Appended
     * like the others: 0, from a file without it, is the stick. */
    int32_t turn;
    /* THE USB HEADPHONES' VOLUME, the CONSOLE's (the player's ears, not the game's): the level
     * their own buttons left it at (uvm2_usbaudio.c, 0..16), stored as level + 1 so that 0,
     * from a file without it, keeps the default. Appended like the others. */
    int32_t usb_volume;
    /* THE GAME'S STAGE, per game and per screen: { width, height } in per mille and { x, y }
     * in device units, one row per overlay (uvm2_draw.h, uvm2_stage). Appended like the
     * others; a 0 width or height, from a file without them, is 1000. */
    int32_t stage[4][4];
    /* THE CALIBRATION SCREEN OF v1.5.2: a page per setting (uvm2_wizard.c). Appended like the
     * others; `cal2` says they were saved, so a file written before them (cal2 0) leaves every
     * one of them at its default rather than reading zeros as values.
     *   curve_x, curve_y: where a curve lands against a straight stroke -- uvm2_bent_off_x and
     *     uvm2_bent_off_y (uvm2_draw.c), both in hundredths of a DAC code. The per-board
     *     defaults are right on our consoles and wrong on others: a tester's Atari logo came
     *     apart at its curves (2026-12-21).
     *   size_x, size_y: the whole picture's size on this tube, per mille, every game alike
     *     (they replace WIN X / WIN Y, no longer on the screen); pos_x, pos_y: where it sits,
     *     device units. Applied under each game's own stage (uvm2_draw.c, uvm2_stage_refresh). */
    int32_t cal2;
    int32_t curve_x, curve_y;
    int32_t size_x, size_y;
    int32_t pos_x, pos_y;
};
extern volatile int32_t uvm2_setting_hz, uvm2_setting_menu, uvm2_setting_rotate;
/* The refresh the game was built for (UVM2_HZ; 50 when that is 0 or unset): what
 * uvm2_setting_hz starts at, and the OPTIONS screen's first REFRESH choice. */
int uvm2_config_native_hz(void);
/* The audio one is declared separately: `sdk_rp2350.c` does not define it, because the debug
 * board has no jack and the choice does not exist there. Whoever reads it fences itself off
 * with its own UVM2-only guard. */
extern volatile int32_t uvm2_setting_audio;
/* NO LONGER READ (v1.4.18): the cartridge's sound goes to USB headphones whenever they are
 * plugged into the cartridge's USB-C, and to the jack otherwise (uvm2_jack.c), so there is no
 * SOUND USB to choose. Kept so that code written for v1.4.15-17 still links; a config saved
 * with audio 2 (USB) reads as the jack. */
extern volatile int32_t uvm2_setting_audio_usb;
/* The headphones' volume as last saved, 0..16; -1 never saved (uvm2_usbaudio.c starts at 12). */
extern volatile int32_t uvm2_setting_usb_volume;
/* The screen's shape (see aspect_q8 above), for vpy3d to read. Defaults 256, 15500, 15500. */
extern volatile int32_t uvm2_screen_aspect_q8, uvm2_screen_win_x, uvm2_screen_win_y;
/* The console's picture size (per mille) and position (device units): see size_x above. */
extern volatile int32_t uvm2_screen_size_x, uvm2_screen_size_y, uvm2_screen_pos_x, uvm2_screen_pos_y;
#define UVM2_SCREEN_SIZE_MIN 500
#define UVM2_SCREEN_SIZE_MAX 1500
#define UVM2_SCREEN_POS_MAX  64

/* WHICH OF ITS OWN SETTINGS THIS GAME USES. Beam calibration belongs to the CONSOLE and is
 * shared; this is what belongs to the game, and each one declares only what it has — so
 * Donkey Kong, which is vertical, does not show a horizontal/vertical switch, and hiding the
 * menu in one game does not hide it in all of them. */
enum {
    UVM2_SETTING_HZ     = 1u,  /* refresh 50/60/free */
    UVM2_SETTING_MENU   = 2u,  /* menu on power-up */
    UVM2_SETTING_ROTATE = 4u,  /* drawing rotated 90 degrees */
    UVM2_SETTING_AUDIO  = 8u,  /* where the sound comes out: jack or console */
    UVM2_SETTING_BRIGHT = 16u, /* brightness gain, percent (uvm2_setting_bright) */
    /* THE SDK'S STANDARD OPTIONS SCREEN (uvm2_options.c), shown before the game's main. It
     * brings MENU, HZ and BRIGHT with it -- they are what the screen is made of -- and shows
     * ROTATE and AUDIO only if the game declares them too. */
    UVM2_SETTING_OPTIONS = 32u,
    /* The button map (uvm2_setting_buttons), and the OPTIONS screen's CONTROLS line that
     * edits it. Declared by OPTIONS. */
    UVM2_SETTING_BUTTONS = 64u,
    /* TURN WITH STICK / BUTTONS (uvm2_setting_turn), a line on the OPTIONS screen. Only for a
     * game that can turn both ways and says so; it names both layouts (uvm2_config_turn). */
    UVM2_SETTING_TURN = 128u,
    /* THE STAGE'S SIZE AND POSITION (uvm2_draw.h, uvm2_stage), for fitting the picture under
     * an overlay: STAGE W / H / X / Y on the calibration screen, saved in the game's file.
     * Declared by OPTIONS, so every game with the options screen has it. */
    UVM2_SETTING_STAGE = 256u,
};
/* Brightness gain in percent, 100 = exactly what the game asks for. */
extern volatile int32_t uvm2_setting_bright;

/* ── THE BUTTON MAP ─────────────────────────────────────────────────────────────────────
 *
 * uvm2_setting_buttons is the four digits (1234 = as wired), or six with the stick's up and
 * down (below). uvm2_buttons_set() takes a new map and returns 0, changing nothing, if it is
 * not four or six inputs each once.
 * uvm2_buttons_remap() turns what the console reads (1 = pressed, controller 1 in bits 0-3)
 * into what the game should see; controller 2's bits pass through.
 *
 * uvm2_config_buttons() NAMES the game's four for the CONTROLS screen ("FIRE", "TURRET L",
 * ...). Optional: without it they read BUTTON 1..4. Call it from uvm2_game_settings. */
/* Defined from v1.4.11 on, so a game can name its buttons and still build against an older
 * SDK: `#ifdef UVM2_HAS_BUTTON_MAP uvm2_config_buttons(...); #endif`. */
#define UVM2_HAS_BUTTON_MAP 1
extern volatile int32_t uvm2_setting_buttons;
int     uvm2_buttons_set(int32_t map);
uint8_t uvm2_buttons_remap(uint8_t pressed);
void    uvm2_config_buttons(const char *b1, const char *b2, const char *b3, const char *b4);
const char *uvm2_config_button_name(int i);   /* i = 0..3, in the layout uvm2_setting_turn picks */

/* ── THE STICK'S UP AND DOWN IN THE MAP TOO (v1.4.17 on) ────────────────────────────────
 *
 * A game that names what its stick's up and down do (uvm2_config_stick / uvm2_config_turn: a
 * hyperspace, a coin) gets them in the map as two more entries: SIX, the four buttons and the
 * two stick ACTIONS, any of them on any of the console's four buttons, stick up or stick down.
 * Asked for by a player whose controllers (Victor's) want hyperspace on the stick DOWN. The
 * stick's sideways movement, and any analog use of it, are never mapped.
 *
 * uvm2_setting_buttons keeps four digits while the stick's are as wired (1234 = everything as
 * wired, so old files and old SDKs read it), and six once they move: digit i is the physical
 * input of the game's entry i, 1-4 the buttons, 5 the stick up, 6 the stick down (123465 =
 * up and down swapped).
 *
 * uvm2_pad_actions() is the game's six as they are pressed now, the map applied: bits 0-3 its
 * buttons (what SYS_READ_BUTTONS gives it too), bit 4 its stick-up action, bit 5 its
 * stick-down action. The physical stick counts as UP above UVM2_STICK_UP, and as DOWN pushed
 * fully (UVM2_STICK_DOWN) until it comes back above UVM2_STICK_REARM: the thresholds the
 * turning ports used, so nothing changes in feel and a turn cannot drop in a coin. */
#define UVM2_HAS_STICK_MAP 1
#define UVM2_STICK_UP      40
#define UVM2_STICK_DOWN  (-100)
#define UVM2_STICK_REARM  (-40)
enum { UVM2_ACT_UP = 0x10u, UVM2_ACT_DOWN = 0x20u };
uint8_t uvm2_pad_actions(void);
uint8_t uvm2_pad_remap(uint8_t physical);    /* six bits as the console has them -> the game's */
int     uvm2_buttons_phys(int i);            /* entry i's physical input: 0-3 buttons, 4 up, 5 down */
/* The two above from the controller cache (buttons active low, axes packed as uvm2_read_axes):
 * the six physical inputs, and the game's buttons with the map applied (1 = pressed, P2 in 4-7).
 * What uvm2_svc.c and the debug cart's BIOS answer the game's reads with. */
uint8_t uvm2_pad_six(uint8_t buttons_low, uint32_t axes);
uint8_t uvm2_pad_game_buttons(uint8_t buttons_low, uint32_t axes);

/* ── THE STICK ON THE CONTROLS SCREEN, AND THE SECOND LAYOUT ─────────────────────────────
 *
 * The CONTROLS screen listed the four buttons and nothing else, so no game said where the
 * coin was. uvm2_config_stick() names what the stick does -- side to side, up, down -- and
 * the screen shows those lines under the buttons, read-only (the map only swaps buttons):
 *
 *     uvm2_config_stick("TURN", "THRUST", "COIN START");
 *
 * Any of the three may be 0: that line is not shown.
 *
 * A game that declares UVM2_SETTING_TURN also names its OTHER layout, the one used while
 * uvm2_setting_turn is 1 -- its four buttons and its stick:
 *
 *     uvm2_config_turn("TURN LEFT", "TURN RIGHT", "THRUST", "FIRE",
 *                      0, "HYPERSPACE", "COIN START");
 *
 * Call both from uvm2_game_settings. Defined from v1.4.17 on: `#ifdef UVM2_HAS_TURN`. */
#define UVM2_HAS_TURN 1
extern volatile int32_t uvm2_setting_turn;
void uvm2_config_stick(const char *sideways, const char *up, const char *down);
void uvm2_config_turn(const char *b1, const char *b2, const char *b3, const char *b4,
                      const char *sideways, const char *up, const char *down);
const char *uvm2_config_stick_name(int i);    /* i = 0 sideways, 1 up, 2 down; 0 = none */

/** Declares the game's name (8.3, no extension: "MHAVOC") and which of its own settings it
 *  uses. Call it BEFORE uvm2_config_load. Its settings go in `config/<NAME>.CFG`, layered on
 *  top of `config/uvm2.cfg`, which is the console's. Without calling this you get a single
 *  file and no game settings, which is how this used to behave. */
void uvm2_config_game(const char *name, unsigned settings);
/** The name the OPTIONS screen shows as its title ("ALPHA ONE"). Optional: without it the
 *  screen shows the config name given to uvm2_config_game. Call it from uvm2_game_settings. */
void uvm2_config_title(const char *title);
const char *uvm2_config_title_get(void);
/** THE STAGE'S REFERENCE FIGURE: what the calibration screen draws while STAGE W / H / X / Y
 *  is selected, so the picture is fitted under the overlay against the game's own playfield
 *  and not a generic frame. int16 polylines in v_directDraw32's units, { n, x0, y0, ... } and
 *  a 0 at the end, as uvm2-sdk/tools/stage_ref.py writes them from a frame captured in the
 *  emulator (CAPTURA). Compiled into the game: nothing is read off the card. Optional: without
 *  it the screen draws the window frame. Call it from uvm2_game_settings. */
#define UVM2_HAS_STAGE_REF 1
void uvm2_config_stage_ref(const int16_t *ref);
const int16_t *uvm2_config_stage_ref_get(void);

/** THE STANDARD OPTIONS SCREEN (uvm2_options.c). PLAY, then whichever of SCREEN (ROTATE),
 *  SOUND (AUDIO), REFRESH, BRIGHTNESS the game has, CALIBRATE, and START IN MENU / IN GAME.
 *  Stick up/down picks, left/right or button 1 changes, button 1 on PLAY (or button 4
 *  anywhere) starts the game. Saves to config/<NAME>.CFG when something changed.
 *  The runtime calls uvm2_options_boot() before the game's main when the game declared
 *  UVM2_SETTING_OPTIONS: the screen opens if START IN MENU is set, or if button 4 is held
 *  for a second at launch -- otherwise there would be no way back once it is turned off. */
int  uvm2_options_menu(void);
void uvm2_options_boot(void);
/** The Vectrex Studio card with its jingle (uvm2_intro.c): uvm2_options_boot() shows it first,
 *  so only games with the OPTIONS screen have it. `make uvm2 UVM2_INTRO=0` (UVM2_NO_INTRO)
 *  compiles it out and makes this a no-op. */
void uvm2_intro(void);
unsigned uvm2_config_game_settings(void);

/** Fills `c` with what the knobs are worth RIGHT NOW. */
void uvm2_config_current(struct uvm2_config *c);

/** Applies `c` to the live knobs. */
void uvm2_config_apply(const struct uvm2_config *c);

/** What `uvm2_config_load()` returned inside `uvm2_draw_init`, so the game does not have to
 *  read the card again just to find out whether to open the wizard. */
extern volatile int uvm2_have_calibration;

/** 1 if there was a saved calibration (and it is now applied); 0 if there is none. */
int  uvm2_config_load(void);

/** THE CALIBRATION SCREEN. Runs its own frame loop until the user presses button 4; returns
 *  1 if the calibration was saved.
 *
 *  The game opens it like this:   if (!uvm2_have_calibration) uvm2_config_wizard();
 *
 *  It draws TWO squares of the same size, one from 4 long strokes and one from 40 short
 *  ones: whichever opens up tells you which of the two error terms to move. See
 *  uvm2_wizard.c. */
int  uvm2_config_wizard(void);

/** The same screen, but drawing THE GAME'S OWN FIGURE instead of the SDK pattern.
 *
 *  Calibrating against the drawing that actually bothers you is worth more than calibrating
 *  against a laboratory pattern: the game passes its own figure, already centred and at its
 *  own scale, and the wizard knows nothing about it. With `figure` null this is exactly
 *  `uvm2_config_wizard()`. */
int  uvm2_config_wizard_with(void (*figure)(void));

/** Opens the wizard before the game if buttons 2 and 3 are held while it starts. Called by the
 *  runtime right after core 1 comes up; a game does not call it. The outcome is left in
 *  `uvm2_boot_combo` (-1 never checked, 0 not held, 1 wizard ran, 2 could not check). */
void uvm2_config_boot_combo(void);

/** WHERE A GAME DECLARES ITS OWN SETTINGS, and the only place early enough to matter.
 *
 * The boot wizard (buttons 2+3 held, launch with 4) opens BEFORE the game's main, so a game
 * that called uvm2_config_game() from main got a wizard with only the console's four fields
 * — its own AUDIO or HZ line could not be reached the one way in that exists. Reported on
 * 2026-09-29 for exactly that reason.
 *
 * Define this and the runtime calls it first, on both start-up paths, whether or not the
 * combo is held — so the settings are also loaded before the first sound plays:
 *
 *     void uvm2_game_settings(void)
 *     {
 *         uvm2_config_game("TACSCAN", UVM2_SETTING_AUDIO | UVM2_SETTING_HZ);
 *         uvm2_config_load();
 *     }
 *
 * It is WEAK and empty by default, so a game with no settings of its own is unaffected and
 * needs no change. */
void uvm2_game_settings(void);
extern volatile int32_t uvm2_boot_combo;

/** Saves the current calibration. 1 if it could.
 *
 *  It first tries to write `config/uvm2.cfg` IN PLACE, which touches neither the FAT nor the
 *  directory and is the cheapest thing it can do. If the file does not exist, it CREATES it
 *  — with its folder if need be. */
int  uvm2_config_save(void);

/** Lets (or does not let) `uvm2_config_save` CREATE the file when it does not exist. ON by
 *  default. Turn it off for a card that must not be touched under any circumstances. */
void uvm2_config_allow_create(int enable);

#ifdef __cplusplus
}
#endif
#endif /* UVM2_CONFIG_H */
