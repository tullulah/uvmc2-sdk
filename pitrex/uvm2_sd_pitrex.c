/* uvm2_sd_pitrex.c — the part of uvm2_sd.h the PiTrex build uses, over the baremetal
 * kernel's own FatFs.
 *
 * On the cartridges uvm2_sd.c carries its own SD driver and FatFs. On a PiTrex the card is
 * already mounted by the kernel that booted from it (bareMetalMain.c), read/write, so this
 * is only the SDK's contract mapped onto f_open and friends.
 *
 * Only what the config and the wizard need is here. The rest of uvm2_sd.h (romsets, the
 * open-file reader, streams) arrives with the first game that asks for it.
 */
#include <stdint.h>
#include <string.h>
#include "uvm2_sd.h"
#include "baremetal/ff.h"

/* A config file is one sector of text, so that the cartridges can rewrite it in place
 * (uvm2_sd.h). The same size here keeps a card interchangeable between boards. */
#define CONFIG_BYTES 512u

unsigned char uvm2_sd_sector[520];
int uvm2_sd_error = UVM2_SD_OK;

/* WHERE A PATH IS ON A PITREX'S CARD. A game says "HZOO/intro.pcm" or "mgs/save.dat", as on the
 * cartridges, where its folder is at the top. Here the top is the card's, and what belongs to the
 * games is in gamedata/ (hidden: uvm2_pitrex_tidy_card), both what they read and WHAT THEY WRITE:
 * until 2026-12-18 only reading looked there, and every game that saved something left its folder
 * at the top. So, for a path with no leading '/':
 *
 *   - the card's own folders (SYSTEM) are at the top, whatever folder the program is in;
 *   - anything else is written to gamedata/, and read from there first; not there, from where
 *     the path says (an older card's top).
 *   - a program started in a folder of its own (uvm2_pitrex_main.c, PITREX_GAME_DIR) writes
 *     there: that folder is already in gamedata/.
 *
 * A path that starts with '/' is taken as it is. */
#define GAMES_DIR "/gamedata/"
#define GAMES_PATH_MAX 128
static const char *const SYSTEM[] = { "config", ".conf", "logs", "gamedata", "roms", ".roms", "games",
    "piZero1", "piZero2", "wifi", ".uvp", "vectrex" };

int uvm2_pitrex_own_folder;             /* 1 = the program was started in its own folder */

static int same_letters(const char *a, const char *b, size_t n)      /* FAT's names have no case */
{
    for (size_t i = 0; i < n; i++) {
        const char x = (a[i] >= 'A' && a[i] <= 'Z') ? (char)(a[i] + 32) : a[i];
        const char y = (b[i] >= 'A' && b[i] <= 'Z') ? (char)(b[i] + 32) : b[i];
        if (x != y) return 0;
    }
    return 1;
}
static int is_system(const char *path)
{
    size_t n = 0;
    while (path[n] && path[n] != '/') n++;
    for (size_t i = 0; i < sizeof SYSTEM / sizeof SYSTEM[0]; i++)
        if (strlen(SYSTEM[i]) == n && same_letters(path, SYSTEM[i], n)) return 1;
    return 0;
}
static const char *under(const char *folder, const char *path, char *buf, size_t max)
{
    const size_t n = strlen(folder);
    if (n + strlen(path) >= max) return path;
    memcpy(buf, folder, n);
    strcpy(buf + n, path);
    return buf;
}

/* Whether a path is on the card. "" is the top, which always is; a folder may come with its
 * trailing '/' (the card-wide search, uvm2_romzip.c's scan, opens "kuroishi/"), which f_stat
 * does not take. Both went unseen the first time: the search started in gamedata/ instead of
 * at the top, and never got into a folder — Kuroishi found no KUROISHI.PAK and played its
 * effects without music (2026-11-24). */
static int on_card(const char *path)
{
    FILINFO info;
    char bare[GAMES_PATH_MAX];
    size_t n = strlen(path);
    if (n == 0) return 1;
    if (n >= sizeof bare) return 0;
    memcpy(bare, path, n + 1u);
    while (n > 0 && bare[n - 1u] == '/') bare[--n] = 0;
    return n == 0 || f_stat(bare, &info) == FR_OK;
}

/* Where to read it from. */
static const char *in_games(const char *path, char *buf, size_t max)
{
    if (!path || path[0] == 0 || path[0] == '/') return path;
    if (is_system(path)) return under("/", path, buf, max);
    if (uvm2_pitrex_own_folder && on_card(path)) return path;
    const char *there = under(GAMES_DIR, path, buf, max);
    return on_card(there) ? there : path;
}
/* Where to write it. */
static const char *own_place(const char *path, char *buf, size_t max)
{
    if (!path || path[0] == 0 || path[0] == '/') return path;
    if (is_system(path)) return under("/", path, buf, max);
    return uvm2_pitrex_own_folder ? path : under(GAMES_DIR, path, buf, max);
}

int uvm2_sd_init(void) { return 1; }      /* mounted by the kernel before main() */

uint32_t uvm2_sd_read_from(const char *path, unsigned char *dst, uint32_t max, uint32_t from)
{
    char where[GAMES_PATH_MAX];
    path = in_games(path, where, sizeof where);
    FIL f;
    UINT got = 0;
    if (f_open(&f, path, FA_READ) != FR_OK) return 0;
    if (f_lseek(&f, from) == FR_OK) f_read(&f, dst, (UINT)max, &got);
    f_close(&f);
    return (uint32_t)got;
}

uint32_t uvm2_sd_read(const char *path, unsigned char *dst, uint32_t max)
{
    char where[GAMES_PATH_MAX];
    path = in_games(path, where, sizeof where);
    FIL f;
    UINT got = 0;
    if (f_open(&f, path, FA_READ) != FR_OK) return 0;
    /* Not fitting IS a failure here, unlike uvm2_sd_read_from. */
    if (f_size(&f) <= max) f_read(&f, dst, (UINT)max, &got);
    f_close(&f);
    return (uint32_t)got;
}

/* A file that lives with the romsets: .roms/<name>, else roms/<name>. */
uint32_t uvm2_sd_read_rom(const char *name, unsigned char *dst, uint32_t max)
{
    static const char *const dirs[2] = { UVM2_SD_ROMS, UVM2_SD_ROMS_OLD };
    char path[96];
    for (int d = 0; d < 2; d++) {
        const size_t n = strlen(dirs[d]);
        if (n + strlen(name) >= sizeof path) continue;
        memcpy(path, dirs[d], n);
        strcpy(path + n, name);
        const uint32_t got = uvm2_sd_read(path, dst, max);
        if (got) return got;
    }
    return 0;
}

/* Create every folder on the way to `path`. An existing one is not an error. */
static void make_folders(const char *path)
{
    char dir[GAMES_PATH_MAX];
    for (uint32_t i = 0; path[i] && i < sizeof dir - 1; i++) {
        if (path[i] == '/' && i > 0) {
            memcpy(dir, path, i);
            dir[i] = 0;
            f_mkdir(dir);
        }
    }
}

static int write_file(const char *path, const unsigned char *data, uint32_t n, BYTE mode)
{
    FIL f;
    UINT put = 0;
    if (f_open(&f, path, mode) != FR_OK) return 0;
    FRESULT r = f_write(&f, data, (UINT)n, &put);
    f_close(&f);
    return r == FR_OK && put == (UINT)n;
}

/* The content padded with spaces to one sector, ending in a newline. */
static void pad_sector(const unsigned char *data, uint32_t n)
{
    if (n > CONFIG_BYTES) n = CONFIG_BYTES;
    memset(uvm2_sd_sector, ' ', CONFIG_BYTES);
    memcpy(uvm2_sd_sector, data, n);
    uvm2_sd_sector[CONFIG_BYTES - 1] = '\n';
}

int uvm2_sd_create(const char *path, const unsigned char *data, uint32_t n)
{
    char where[GAMES_PATH_MAX];
    path = own_place(path, where, sizeof where);
    make_folders(path);
    pad_sector(data, n);
    return write_file(path, uvm2_sd_sector, CONFIG_BYTES, FA_WRITE | FA_CREATE_ALWAYS);
}

int uvm2_sd_overwrite(const char *path, const unsigned char *data, uint32_t n)
{
    FILINFO info;
    char where[GAMES_PATH_MAX];
    path = own_place(path, where, sizeof where);
    /* The caller tells these two apart from a card that failed: they mean "create it". */
    if (f_stat(path, &info) != FR_OK)  { uvm2_sd_error = UVM2_SD_MISSING; return 0; }
    if (info.fsize < CONFIG_BYTES)     { uvm2_sd_error = UVM2_SD_TOO_BIG; return 0; }
    uvm2_sd_error = UVM2_SD_OK;
    pad_sector(data, n);
    /* FA_OPEN_EXISTING: it does not create, and writing the first sector of a file that is
     * at least that long does not resize it. */
    return write_file(path, uvm2_sd_sector, CONFIG_BYTES, FA_WRITE | FA_OPEN_EXISTING);
}

int uvm2_sd_write(const char *path, const unsigned char *data, uint32_t n)
{
    char where[GAMES_PATH_MAX];
    path = own_place(path, where, sizeof where);
    make_folders(path);
    return write_file(path, data, n, FA_WRITE | FA_CREATE_ALWAYS);
}

int uvm2_sd_remove(const char *path)
{
    char where[GAMES_PATH_MAX];
    path = in_games(path, where, sizeof where);
    return f_unlink(path) == FR_OK;
}

/* A file written in pieces (uvm2_sd.h): what a package's installer copies out. One at a time. */
static FIL s_stream;
static int s_streaming;
int uvm2_sd_stream_open(const char *path)
{
    char where[GAMES_PATH_MAX];
    path = own_place(path, where, sizeof where);
    if (s_streaming) { f_close(&s_stream); s_streaming = 0; }
    make_folders(path);
    if (f_open(&s_stream, path, FA_WRITE | FA_CREATE_ALWAYS) != FR_OK) return 0;
    s_streaming = 1;
    return 1;
}
int uvm2_sd_stream_put(const unsigned char *data, uint32_t n)
{
    UINT put = 0;
    return s_streaming && f_write(&s_stream, data, (UINT)n, &put) == FR_OK && put == n;
}
int uvm2_sd_stream_close(void)
{
    if (!s_streaming) return 0;
    s_streaming = 0;
    return f_close(&s_stream) == FR_OK;
}

/* ── A FILE READ IN PIECES (uvm2_sd_open / next / seek / close) ───────────────
 *
 * The contract's handle keeps FatFs's FIL in 128 opaque bytes. This kernel's FatFs is built
 * with a sector buffer inside each FIL (_FS_TINY 0), which does not fit there, so the FILs
 * live here and the handle carries which one it is. A handful: a game streams a romset, a
 * pack of sounds, a film — never many at once. */
#define OPEN_FILES 4u
#define OPEN_MAGIC 0x55325344u            /* "U2SD" */

static FIL     s_fil[OPEN_FILES];
static uint8_t s_fil_used[OPEN_FILES];

/* A SEEK BACKWARDS IS NOT A WALK FROM THE FILE'S START. To reach a place behind the current
 * one FatFs follows the file's chain of clusters from its first: nothing in a 21 MB file,
 * and most of a load's time in a 600 MB one read a piece here and a piece there (a game's whole
 * disc, 2026-12-08: "why does it take so long to load now"). FatFs's own answer (its "fast
 * seek") is compiled out of the baremetal tree's library, which is not ours to rebuild.
 *
 * So the handle is REMEMBERED every ANCHOR_STEP bytes: a FIL of a file opened to read is all
 * there is to its place (pointer, cluster, sector, its buffer), and putting a copy back is
 * being there again. A seek starts from the nearest copy at or before its target, never
 * further than ANCHOR_STEP from it; the copies are made on the way, the first time a seek
 * passes them. One file has them at a time (the first opened that is longer than a step):
 * ANCHORS of them, ANCHORS * ANCHOR_STEP bytes of file; past that, seeks walk as before. */
#define ANCHOR_STEP (4u * 1024u * 1024u)
#define ANCHORS     256u
static FIL      s_anchor[ANCHORS];
static uint8_t  s_anchor_ok[ANCHORS];
static int32_t  s_anchor_slot = -1;

static FRESULT seek_anchored(uint32_t slot, uint32_t pos)
{
    FIL *fil = &s_fil[slot];
    const uint32_t at = (uint32_t)f_tell(fil);
    uint32_t want = pos / ANCHOR_STEP, from;
    FRESULT r;
    if ((int32_t)slot != s_anchor_slot || (pos >= at && pos - at < ANCHOR_STEP))
        return f_lseek(fil, pos);                       /* (a short step forwards: FatFs goes on from here) */
    if (want >= ANCHORS) want = ANCHORS - 1u;
    for (from = want; from > 0u && !s_anchor_ok[from]; from--) { }
    if (s_anchor_ok[from] && !(pos >= at && at >= from * ANCHOR_STEP))
        *fil = s_anchor[from];                          /* (unless where it is now is nearer still) */
    else if (!s_anchor_ok[from] && pos < at) {
        if ((r = f_lseek(fil, 0)) != FR_OK) return r;
    }
    for (from = (uint32_t)f_tell(fil) / ANCHOR_STEP + 1u; from <= want; from++) {      /* the copies on the way */
        if ((r = f_lseek(fil, from * ANCHOR_STEP)) != FR_OK) return r;
        s_anchor[from] = *fil;
        s_anchor_ok[from] = 1;
    }
    return f_lseek(fil, pos);
}

static FIL *fil_of(const uvm2_sd_file *f)
{
    const uint32_t slot = (uint32_t)f->fil[0];
    return (f->magic == OPEN_MAGIC && slot < OPEN_FILES && s_fil_used[slot]) ? &s_fil[slot] : 0;
}

void uvm2_sd_close(uvm2_sd_file *f)
{
    FIL *fil = fil_of(f);
    if (fil) {
        f_close(fil);
        s_fil_used[(uint32_t)f->fil[0]] = 0;
        if ((int32_t)f->fil[0] == s_anchor_slot) s_anchor_slot = -1;
    }
    f->magic = 0;
    f->ok = 0;
}

/* UVM2_SD_SLOW_LOG: a call that takes longer than this says so (printf, the program's log): which
 * and where. A diagnostic, off by default (a game, 2026-12-10: a second's stall every five
 * with hundreds of one-sector reads, and no one known to be asking for them). */
#ifdef UVM2_SD_SLOW_LOG
#include <stdio.h>
#define SLOW_US 100000u
#define SLOW_SAY(what, ...) do { const uint32_t us_ = uvm2_now_us() - t0_; if (us_ > SLOW_US) printf("sd: slow " what " %lu ms\n", __VA_ARGS__, (unsigned long)(us_ / 1000u)); } while (0)
uint32_t uvm2_now_us(void);
#define SLOW_T0 const uint32_t t0_ = uvm2_now_us()
#else
#define SLOW_SAY(what, ...) do { } while (0)
#define SLOW_T0 do { } while (0)
#endif

int uvm2_sd_open(const char *path, uvm2_sd_file *f)
{
    uint32_t slot;
    char where[GAMES_PATH_MAX];
    path = in_games(path, where, sizeof where);
    uvm2_sd_close(f);                      /* a reopen closes the old one, as on the cartridges */
    for (slot = 0; slot < OPEN_FILES && s_fil_used[slot]; slot++) { }
    if (slot == OPEN_FILES) { uvm2_sd_error = UVM2_SD_TOO_BIG; return 0; }
    {
        SLOW_T0;
        const FRESULT r_ = f_open(&s_fil[slot], path, FA_READ);
        SLOW_SAY("open %s:", path);
        if (r_ != FR_OK) { uvm2_sd_error = UVM2_SD_MISSING; return 0; }
    }
    if (s_anchor_slot < 0 && f_size(&s_fil[slot]) > ANCHOR_STEP) {
        memset(s_anchor_ok, 0, sizeof s_anchor_ok);
        s_anchor_slot = (int32_t)slot;
    }
    s_fil_used[slot] = 1;
    f->fil[0]  = slot;
    f->cluster = 0;
    f->sec     = 0;
    f->pos     = 0;
    f->len     = (uint32_t)f_size(&s_fil[slot]);
    f->magic   = OPEN_MAGIC;
    f->ok      = 1;
    uvm2_sd_error = UVM2_SD_OK;
    return 1;
}

uint32_t uvm2_sd_next(uvm2_sd_file *f, unsigned char *dst, uint32_t max)
{
    FIL *fil = fil_of(f);
    UINT got = 0;
    SLOW_T0;
    if (!fil || !f->ok) return 0;
    if (f_read(fil, dst, (UINT)max, &got) != FR_OK || got == 0) f->ok = 0;
    SLOW_SAY("read at %lu, %lu bytes:", (unsigned long)f->pos, (unsigned long)max);
    f->pos += (uint32_t)got;
    return (uint32_t)got;
}

int uvm2_sd_seek(uvm2_sd_file *f, uint32_t pos)
{
    FIL *fil = fil_of(f);
    SLOW_T0;
    if (!fil) return 0;
    if (pos > f->len) pos = f->len;
    if (seek_anchored((uint32_t)f->fil[0], pos) != FR_OK) { f->ok = 0; return 0; }
    SLOW_SAY("seek %lu -> %lu:", (unsigned long)f->pos, (unsigned long)pos);
    f->pos = pos;
    f->ok  = 1;
    return 1;
}

/* ── A FOLDER, LISTED (uvm2_sd_dir_open / next / close) ───────────────────────
 * Same arrangement as the open files above: FatFs's DIR lives here, the handle says which.
 * The romset search walks UVM2_SD_FIND_DEPTH folders deep, one open per level. */
#define OPEN_DIRS      (UVM2_SD_FIND_DEPTH + 2u)
#define OPEN_DIR_MAGIC 0x55324452u        /* "U2DR" */

static DIR     s_dir[OPEN_DIRS];
static uint8_t s_dir_used[OPEN_DIRS];

static DIR *dir_of(const uvm2_sd_dir *d)
{
    const uint32_t slot = (uint32_t)d->dir[0];
    return (d->magic == OPEN_DIR_MAGIC && slot < OPEN_DIRS && s_dir_used[slot]) ? &s_dir[slot] : 0;
}

void uvm2_sd_dir_close(uvm2_sd_dir *d)
{
    DIR *dir = dir_of(d);
    if (dir) {
        f_closedir(dir);
        s_dir_used[(uint32_t)d->dir[0]] = 0;
    }
    d->magic = 0;
}

int uvm2_sd_dir_open(const char *path, uvm2_sd_dir *d)
{
    uint32_t slot;
    char where[GAMES_PATH_MAX];
    path = in_games(path, where, sizeof where);
    d->magic = 0;
    for (slot = 0; slot < OPEN_DIRS && s_dir_used[slot]; slot++) { }
    if (slot == OPEN_DIRS) { uvm2_sd_error = UVM2_SD_TOO_BIG; return 0; }
    /* "" and "/" are the root in the contract; FatFs wants "/" for it. A folder comes from the
     * card-wide search with its trailing '/' ("gamedata/"), which this kernel's FatFs does not
     * open: the search never got below the top, and Kuroishi's pack in gamedata/kuroishi/ was
     * "not on the card" (its report, 2026-11-24: found nowhere in 74 ms, 35 pieces missing). */
    char bare[GAMES_PATH_MAX];
    size_t n = strlen(path);
    if (n >= sizeof bare) { uvm2_sd_error = UVM2_SD_TOO_BIG; return 0; }
    memcpy(bare, path, n + 1u);
    while (n > 1u && bare[n - 1u] == '/') bare[--n] = 0;
    if (f_opendir(&s_dir[slot], (bare[0] == 0) ? "/" : bare) != FR_OK) { uvm2_sd_error = UVM2_SD_MISSING; return 0; }
    s_dir_used[slot] = 1;
    d->dir[0] = slot;
    d->count  = 0;
    d->magic  = OPEN_DIR_MAGIC;
    uvm2_sd_error = UVM2_SD_OK;
    return 1;
}

int uvm2_sd_dir_next(uvm2_sd_dir *d, char *name, uint32_t max, uint32_t *size)
{
    DIR *dir = dir_of(d);
    FILINFO info;
    if (!dir || max == 0) return UVM2_SD_DIR_END;
    for (;;) {
        if (f_readdir(dir, &info) != FR_OK || info.fname[0] == 0) return UVM2_SD_DIR_END;
        /* Hidden, system and dot names are skipped, as on the cartridges; but gamedata/, which
         * is hidden from a computer and not from the games: the card-wide search goes in. */
        if (info.fname[0] == '.') continue;
        if ((info.fattrib & (AM_HID | AM_SYS)) && strcmp(info.fname, "gamedata") != 0) continue;
        strncpy(name, info.fname, max - 1u);
        name[max - 1u] = 0;
        if (size) *size = (info.fattrib & AM_DIR) ? 0u : (uint32_t)info.fsize;
        d->count++;
        return (info.fattrib & AM_DIR) ? UVM2_SD_DIR_FOLDER : UVM2_SD_DIR_FILE;
    }
}

/* ── THE CARD PUT IN ORDER (uvm2_pitrex_tidy_card, called by the resident menu as it starts) ──
 *
 * .conf/ -> config/: every file of the older settings folder, over one of the same name in
 * config/ if there is one. A file in .conf/ is always the newer of the two: this empties the
 * folder at every start, so what is in it was written after, by a program from before this.
 * THE FOLDERS THE SDK'S GAMES LEFT AT THE TOP go into gamedata/, where every one of them looks
 * when its folder is not at the top, also the ones built before this. One that is in both stays.
 * gamedata/ gets FAT's hidden attribute, so that a computer shows its owner the folders that
 * are theirs. f_chmod is weak: a baremetal library built without it leaves the folder visible. */
FRESULT f_chmod(const TCHAR *path, BYTE attr, BYTE mask) __attribute__((weak));
void uvm2_pitrex_tidy_card(void)
{
    static DIR dir;                     /* each holds a sector: not on the start-up stack */
    FILINFO info;
    char from[GAMES_PATH_MAX], to[GAMES_PATH_MAX];
    /* one file per pass: a folder is not read on while its entries are taken out of it */
    for (int pass = 0; pass < 1000; pass++) {
        FRESULT r;
        if (f_opendir(&dir, "/.conf") != FR_OK) break;
        do r = f_readdir(&dir, &info);
        while (r == FR_OK && info.fname[0] && (info.fattrib & AM_DIR));
        f_closedir(&dir);
        if (r == FR_NO_FILE) info.fname[0] = 0;                 /* the end too, after a removed entry */
        else if (r != FR_OK) break;
        if (!info.fname[0]) { f_unlink("/.conf"); break; }      /* (not empty: it stays) */
        under("/.conf/", info.fname, from, sizeof from);
        if (info.fname[0] == '.') {                             /* what a Mac leaves beside a file */
            if (f_unlink(from) != FR_OK) break;
            continue;
        }
        under("/config/", info.fname, to, sizeof to);
        if (from[0] != '/' || to[0] != '/') break;              /* a name that does not fit */
        f_mkdir("/config");
        f_unlink(to);
        if (f_rename(from, to) != FR_OK) break;
    }
    static const char *const LEFT[] = { "MGS", "HZOO", "PICNIC", "BADAPPLE", "doom" };
    for (size_t i = 0; i < sizeof LEFT / sizeof LEFT[0]; i++) {
        under("/", LEFT[i], from, sizeof from);
        if (f_stat(from, &info) != FR_OK || !(info.fattrib & AM_DIR)) continue;
        f_mkdir("/gamedata");
        f_rename(from, under(GAMES_DIR, LEFT[i], to, sizeof to));
    }
    if (f_chmod && f_stat("/gamedata", &info) == FR_OK && !(info.fattrib & AM_HID))
        f_chmod("/gamedata", AM_HID, AM_HID);
}

/* ── EACH BOARD ITS OWN CALIBRATION (uvm2_pitrex_board_settings, called by the resident menu) ──
 *
 * One card serves both Pis and the programs of both read config/uvm2.cfg, but the zero reference
 * does not mean the same on the two (uvm2_zero_close_first): a card calibrated on a first Zero,
 * zero 86, drew everything bent on a Zero 2, which wants some 9 (2026-12-19). config/board says
 * whose the file is. On the other board it is put aside as config/uvm2.<board>.cfg and that
 * board's own brought back; the first time there is none, and it starts as a copy with the
 * board's own zero. Done here and not in uvm2_config.c so that the programs already built gain it
 * too: the menu always runs before them. Returns 1 if the file in force has changed. */
#define BOARD_FILE  "/config/board"
#define SHARED_CFG  "/config/uvm2.cfg"
#if defined(__ARM_ARCH) && __ARM_ARCH >= 7
#define BOARD_MINE  "zero2"
#define BOARD_OTHER "zero1"
#else
#define BOARD_MINE  "zero1"
#define BOARD_OTHER "zero2"
#endif

static uint32_t small_file(const char *path, char *to, uint32_t max)     /* 0: not there */
{
    static FIL f;
    UINT n = 0;
    if (f_open(&f, path, FA_READ) != FR_OK) return 0;
    if (f_read(&f, to, max - 1u, &n) != FR_OK) n = 0;
    f_close(&f);
    to[n] = 0;
    return n;
}

extern const int32_t uvm2_zero_factory;      /* uvm2_draw.c */
int uvm2_pitrex_board_settings(void)
{
    static char was[CONFIG_BYTES + 1u], now[CONFIG_BYTES + 1u];
    FILINFO info;
    const uint32_t known = small_file(BOARD_FILE, was, sizeof was);
    if (known && !strncmp(was, BOARD_MINE, sizeof BOARD_MINE - 1u)) return 0;
    int changed = 0;
    if (known && f_stat(SHARED_CFG, &info) == FR_OK) {
        uint32_t n = small_file(SHARED_CFG, was, sizeof was), out = 0;
        if (!n) return 0;                                     /* it is there and does not read: nothing is touched */
        f_unlink("/config/uvm2." BOARD_OTHER ".cfg");
        if (f_rename(SHARED_CFG, "/config/uvm2." BOARD_OTHER ".cfg") != FR_OK) return 0;
        changed = 1;
        if (f_stat("/config/uvm2." BOARD_MINE ".cfg", &info) != FR_OK) {
            /* line by line, but the zero; room is kept for this board's */
            for (const char *p = was; *p; ) {
                const char *e = p;
                while (*e && *e != '\n') e++;
                const uint32_t len = (uint32_t)(e - p);
                if (strncmp(p, "zero ", 5) && len && out + len + 1u < CONFIG_BYTES - 16u) {
                    memcpy(now + out, p, len);
                    out += len;
                    now[out++] = '\n';
                }
                p = *e ? e + 1 : e;
            }
            out += (uint32_t)snprintf(now + out, sizeof now - out, "zero %ld\n", (long)uvm2_zero_factory);
            uvm2_sd_create(SHARED_CFG, (const unsigned char *)now, out);
        }
    }
    if (f_stat("/config/uvm2." BOARD_MINE ".cfg", &info) == FR_OK && f_stat(SHARED_CFG, &info) != FR_OK)
        changed |= f_rename("/config/uvm2." BOARD_MINE ".cfg", SHARED_CFG) == FR_OK;
    uvm2_sd_write(BOARD_FILE, (const unsigned char *)BOARD_MINE "\n", sizeof BOARD_MINE);
    return changed;
}
