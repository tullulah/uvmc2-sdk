/* uvm2_sd.h — read a file off the UVM2's SD card, from inside the game itself.
 *
 * WHY IT EXISTS. The UVM2's firmware loads the .um2 and steps aside: it does not serve
 * romsets. Our own cartridge does — it reads roms/<game>.zip and publishes a descriptor — and
 * without that the 44 AAE ports paint their "no romset" sign on this board. Embedding the zip
 * in the image works but puts the ROM back into the binary, which is exactly what the move to
 * external ROMs removed.
 *
 * So we read it ourselves. After the reset the module owns the machine, the SD included.
 */
#ifndef UVM2_SD_H
#define UVM2_SD_H

#include <stdint.h>

/* WHERE THINGS LIVE ON THE CARD. The UVM2's menu does not list names starting with '.', so
 * settings and romsets go in hidden folders and the card shows the games and nothing else:
 *
 *     .conf/   the console's uvm2.cfg, each game's <NAME>.CFG and .NV, the romsets' .loc
 *     .roms/   the MAME romsets (<set>.zip) and the files that travel with them
 *
 * The visible names from before, config/ and roms/, are still READ when the hidden one does
 * not have the file, so a card set up for an older SDK keeps its settings and its romsets.
 * They are never written: anything saved goes to .conf/, created on the first save.
 *
 * ON A PITREX the settings are in config/, the only folder for them: its menu reads a list, not
 * the card, so there is nothing to hide from it, and the owner's own files (wifi.cfg) were
 * there already. .conf/ is the older card's there, read when config/ does not have the file;
 * the menu moves what it finds in it to config/ (uvm2_pitrex_tidy_card). */
/* FROM THE CARD'S TOP FOLDER on a PiTrex: a program there may change folder (a port of the
 * baremetal tree's starts in its own games/<name>/, uvm2_pitrex_main.c), and the settings, the
 * romsets and the reports are the card's, not the game's. Its FatFs takes "/" as the top. */
#ifdef UVM2_PITREX
#define UVM2_SD_ROOT      "/"
#else
#define UVM2_SD_ROOT      ""
#endif
#ifdef UVM2_PITREX
#define UVM2_SD_CONF      UVM2_SD_ROOT "config/"
#define UVM2_SD_CONF_OLD  UVM2_SD_ROOT ".conf/"
#else
#define UVM2_SD_CONF      UVM2_SD_ROOT ".conf/"
#define UVM2_SD_CONF_OLD  UVM2_SD_ROOT "config/"
#endif
#define UVM2_SD_ROMS      UVM2_SD_ROOT ".roms/"
#define UVM2_SD_ROMS_OLD  UVM2_SD_ROOT "roms/"

/* 0 = no card, or it did not start. Non-zero = ready to read. */
int uvm2_sd_init(void);

/* Copies <path> (for example "roms/dkong.zip") into dst. Returns the bytes read, or 0.
 * FAT12/16/32 or exFAT, long names, any depth, case-insensitive (FatFs underneath). */
uint32_t uvm2_sd_read(const char *path, unsigned char *dst, uint32_t max);

/* uvm2_sd_read of a file that lives with the romsets: .roms/<name>, else roms/<name>. */
uint32_t uvm2_sd_read_rom(const char *name, unsigned char *dst, uint32_t max);

/** Creates a 512-byte text file from up to 512 bytes of content, padded with spaces and a
 *  newline so uvm2_sd_overwrite can rewrite it later. Missing folders are created and an
 *  existing file is replaced. 1 if it was created. */
int uvm2_sd_create(const char *path, const unsigned char *data, uint32_t n);

/** Overwrites IN PLACE the first sector of a file that ALREADY EXISTS (max 512 bytes). It does
 *  not create and does not resize: MISSING if the file is not there, TOO_BIG if it is shorter
 *  than 512 bytes. 1 if it was written. */
int uvm2_sd_overwrite(const char *path, const unsigned char *data, uint32_t n);

/** A sector of scratch shared by the SDK (the two above pad into it, the config reader reads
 *  into it): borrowed by one at a time, never across a call that may take it. */
extern unsigned char uvm2_sd_sector[520];

/** Writes a file of ANY size; missing folders are created and an existing file is replaced.
 *  1 if it was written. This is the one for dumping traces, saved games or captures. */
int uvm2_sd_write(const char *path, const unsigned char *data, uint32_t n);
/** The same file written from TWO pieces, one after the other (a header and a body kept
 *  apart). 1 if it was written. */
int uvm2_sd_write2(const char *path, const unsigned char *a, uint32_t na,
                   const unsigned char *b, uint32_t nb);

/** Deletes a file, or a folder that is empty. 1 if it was there and is gone. */
int uvm2_sd_remove(const char *path);

/** A file written in pieces as they arrive (UVM2_USB_MONITOR / UVM2_SD_STREAM builds): open, puts, close.
 *  Missing folders are created, an existing file is replaced. Each returns 1 if it worked. */
int uvm2_sd_stream_open(const char *path);
int uvm2_sd_stream_put(const unsigned char *data, uint32_t n);
int uvm2_sd_stream_close(void);

/* A CHUNK of the file, starting `from` bytes in. Returns what was copied, which may be less
 * than `max` without that being a failure (unlike uvm2_sd_read, where not fitting IS one). It
 * exists so long captures can be replayed without loading them whole into RAM. */
uint32_t uvm2_sd_read_from(const char *path, unsigned char *dst, uint32_t max, uint32_t from);

/* ── AN OPEN FILE, TO READ IT IN SLICES WITHOUT PAYING FOR IT N TIMES ─────────────────────
 *
 * uvm2_sd_read_from is O(n^2) as soon as the file is large: every call mounts the volume
 * again, walks the directory, and seeks from the start of the file to the offset. Measured on
 * the console loading 1.8 MB of audio: minutes.
 *
 * This opens once and keeps reading: the next slice starts exactly where the previous one
 * ended. While ANY file is open the volume is not remounted by the other calls — a remount
 * would invalidate the open file — so a game that streams also skips the per-call card
 * re-initialisation; uvm2_sd_diag.streams says how many are open.
 *
 * Closing is optional: it only lets the other calls go back to remounting on every call. The
 * first five fields are read and written by the IDE's emulator and by games (`ok`), so they
 * keep their place. */
typedef struct {
    uint32_t cluster;    /* the file's first cluster                        */
    uint32_t sec;        /* unused since FatFs; kept for the layout          */
    uint32_t pos;        /* bytes delivered so far                           */
    uint32_t len;        /* file size                                        */
    int      ok;         /* 0 = not open, exhausted, or failed               */
    uint32_t magic;      /* set while open, so a reopen closes the old one   */
    /* FatFs's FIL, opaque so this header does not drag ff.h into every game. uvm2_sd.c
     * asserts at compile time that it fits. */
    uint64_t fil[16];
} uvm2_sd_file;

/* 1 if found. Paths as everywhere else: any depth, long names, case-insensitive. */
int      uvm2_sd_open(const char *path, uvm2_sd_file *f);
/* The next bytes, up to `max`. Returns what was copied; 0 is the end of the file (or an
 * error: then `ok` is 0 and uvm2_sd_error says which). */
uint32_t uvm2_sd_next(uvm2_sd_file *f, unsigned char *dst, uint32_t max);
/* Moves to `pos` bytes in (at most the file's size); the next uvm2_sd_next reads from there.
 * 1 if it went. For files read in pieces out of order, like a pack of sounds of which a
 * screen needs only some. FatFs walks the cluster chain to get there: cheap for a few MB. */
int      uvm2_sd_seek(uvm2_sd_file *f, uint32_t pos);
/* Optional; see above. */
void     uvm2_sd_close(uvm2_sd_file *f);

/* ── A FOLDER, TO LIST WHAT IS IN IT ─────────────────────────────────────────────────────
 *
 * For a game that offers a choice of what is on the card (a menu of games, of saved games).
 * Open, ask for the entries one by one, close. Like an open file, an open folder keeps the
 * volume from being remounted (it counts in uvm2_sd_diag.streams), so close it when done.
 *
 * Hidden and system entries, and every name starting with '.', are skipped: the "." and
 * ".." of a sub-folder, and the ._* and .Spotlight-V100 a Mac leaves behind. Names come as
 * they are on the card (long names, original case), in the card's order, not sorted. */
typedef struct {
    uint32_t magic;      /* set while open; the IDE's emulator reads and writes it */
    uint32_t count;      /* entries delivered so far                                */
    /* FatFs's DIR, opaque for the same reason as uvm2_sd_file.fil. */
    uint64_t dir[12];
} uvm2_sd_dir;

/* ── A FILE BY ITS NAME, WHEREVER IT IS ON THE CARD ─────────────────────────────────────
 *
 * The romset loader's search (uvm2_romzip.c), for any other file a game carries: a pack of
 * samples or music, a data file. In this order, and the first that opens wins:
 *
 *   1. the path remembered in .conf/<name minus extension>.loc
 *   2. .roms/<name>   3. roms/<name>   4. <name> at the root
 *   5. every folder of the card, UVM2_SD_FIND_DEPTH deep, names starting with '.' skipped;
 *      what is found there is written to the .loc, so the next start goes straight to it.
 *
 * Leaves the path in `out` (max bytes, 96 is plenty) and returns 1, or 0 with `out` empty.
 * `scratch` is the scan's stack, UVM2_SD_FIND_SCRATCH bytes aligned to 8; it is free again
 * when this returns. Step 5 lists folders, so call it where the card can be read at length:
 * in setup, not inside a frame. */
#define UVM2_SD_FIND_DEPTH    6
#define UVM2_SD_FIND_SCRATCH  (UVM2_SD_FIND_DEPTH * (sizeof(uvm2_sd_dir) + sizeof(int)))
int uvm2_sd_find(const char *name, char *out, int max, void *scratch);

#define UVM2_SD_DIR_END     0   /* no more entries (or an error: uvm2_sd_error says which) */
#define UVM2_SD_DIR_FILE    1
#define UVM2_SD_DIR_FOLDER  2

/* 1 if the folder is there. "" or "/" is the root. */
int      uvm2_sd_dir_open(const char *path, uvm2_sd_dir *d);
/* The next entry: its name into `name` (NUL-terminated, cut to max-1 bytes) and, when `size`
 * is not NULL, its size in bytes (0 for a folder). Returns UVM2_SD_DIR_FILE, _FOLDER or _END. */
int      uvm2_sd_dir_next(uvm2_sd_dir *d, char *name, uint32_t max, uint32_t *size);
void     uvm2_sd_dir_close(uvm2_sd_dir *d);

/* What the mount understood about the disk, so it can be inspected over SWD without guessing.
 * A MISSING can be an absent file or a misread volume, and from outside they look identical;
 * this separates them. It is read in one go:
 *
 *     tools/probe.sh <&uvm2_sd_diag> 16
 */
struct uvm2_sd_diag {
    uint32_t magic;          /* 'SDDG' = 0x47444453; 0 if nothing was ever tried */
    uint32_t step;           /* last call got to: 1 mount, 2 open, 3 data       */
    uint32_t fresult;        /* FatFs FRESULT of the last call (0 = FR_OK)      */
    uint32_t fs_type;        /* 0 none, 1 FAT12, 2 FAT16, 3 FAT32, 4 exFAT       */
    uint32_t volbase;        /* first sector of the volume; 0 = no partition table */
    uint32_t csize;          /* sectors per cluster                             */
    uint32_t n_fatent;       /* clusters + 2                                    */
    uint32_t fatbase, dirbase, database;   /* sectors (dirbase: root cluster on FAT32/exFAT) */
    uint32_t reads, writes;  /* blocks moved since boot: proof the card was touched */
    uint32_t streams;        /* files open through uvm2_sd_open: no remount while > 0 */
    uint32_t baud;           /* SPI clock in Hz, as the divider ACTUALLY landed          */
    uint32_t multi;          /* runs read with CMD18 (their blocks are counted in reads) */
    uint32_t multi_fail;     /* CMD18 runs that failed and were read again with CMD17    */
};
extern struct uvm2_sd_diag uvm2_sd_diag;

/* Last failure, so "no card" and "file missing" do not look the same. */
extern int uvm2_sd_error;
#define UVM2_SD_OK          0
#define UVM2_SD_NO_CARD     1
#define UVM2_SD_NO_INIT     2
#define UVM2_SD_NO_FAT      3
#define UVM2_SD_MISSING     4
#define UVM2_SD_TOO_BIG     5   /* also: card or directory full */
#define UVM2_SD_IO_ERROR    6   /* a block failed mid-way; FatFs's reason in uvm2_sd_diag.fresult */

#endif
